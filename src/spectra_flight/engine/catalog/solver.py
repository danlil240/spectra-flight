"""Two-tier static propulsion physics solver, compatibility checks, and mass rollup.

Tier 1 (`catalog_bench`): uses published manufacturer static bench combo tables when a
compatible (motor, propeller, voltage within +/-15%) entry exists.
Tier 2 (`catalog_derived`): solves steady-state motor + ESC + propeller + battery equilibrium:

    V_m = u * V_oc - (N * u^2 * R_batt / eta_e) * I_m = (R_m + R_esc) * I_m + K_e * Omega
    tau_m = K_t * (I_m - I_0) = k_Q * Omega^2

where K_e = K_t = 60 / (2 * pi * Kv), k_T = C_T0 * rho * D^4 / (2*pi)^2, and
k_Q = C_Q0 * rho * D^5 / (2*pi)^2.

Partial-spec hardware (missing unpublished R_m, I_0, C_T0, or C_Q0) degrades gracefully without
fabricating a thrust curve.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from statistics import median

from .loader import Catalog
from .schema import BatterySpec, BenchComboSpec, CatalogError, EscSpec, MotorSpec, PropellerSpec

RHO_ISA = 1.225
GRAVITY_MS2 = 9.80665
SPEED_OF_SOUND_MS = 343.0
DEFAULT_ESC_RESISTANCE_OHM = 0.005
DEFAULT_ESC_EFFICIENCY = 0.95
LIPO_NOMINAL_CELL_V = 3.70
BENCH_EXACT_VOLTAGE_TOL = 0.02
BENCH_SCALE_VOLTAGE_TOL = 0.15
DEFAULT_THROTTLE_GRID = (0.0, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)
MIN_RECOMMENDED_TWR = 1.8
MAX_RECOMMENDED_HOVER_THROTTLE = 0.65


@dataclass(frozen=True)
class PropulsionSpec:
    motor_id: str | None = None
    esc_id: str | None = None
    propeller_id: str | None = None
    battery_id: str | None = None
    battery_cells: int | None = None
    voltage_v: float | None = None
    rotor_count: int = 1
    mass_kg: float | None = None
    rho_kg_m3: float = RHO_ISA
    physics_only: bool = False
    vehicle_type: str | None = None
    airspeed_m_s: float = 0.0


@dataclass(frozen=True)
class SolvedPoint:
    throttle: float
    thrust_n: float
    rpm: float | None = None
    current_a: float | None = None
    torque_nm: float | None = None
    power_w: float | None = None
    voltage_v: float | None = None


@dataclass(frozen=True)
class PropulsionSolution:
    tier: str  # "catalog_bench" | "catalog_derived" | "partial"
    voltage_v: float | None
    voltage_source: str
    cells_s: int | None
    rho_kg_m3: float
    prop_diameter_m: float | None
    thrust_curve: tuple[tuple[float, float], ...]
    thrust_curve_source: str | None  # "catalog_bench" | "catalog_derived" | None
    torque_to_thrust_m: float | None
    torque_to_thrust_source: str | None  # "catalog_bench" | "catalog_derived" | None
    torque_to_thrust_note: str
    points: tuple[SolvedPoint, ...]
    max_thrust_per_rotor_n: float | None
    total_max_thrust_n: float | None
    max_current_per_motor_a: float | None
    hover_throttle: float | None
    twr: float | None
    propulsion_mass_kg: float | None
    combo_id: str | None
    warnings: tuple[str, ...]
    notes: tuple[str, ...]
    airspeed_m_s: float = 0.0
    v_zero_thrust_m_s: float | None = None


def propeller_coeffs_at_j(prop: PropellerSpec, j: float) -> tuple[float, float]:
    """Evaluate `(C_T(J), C_Q(J))` at advance ratio `j >= 0`.

    Interpolates `prop.advance_curve` when present; otherwise uses linear pitch-speed decay
    from `(ct0, cq0)` toward `prop.j_zero_thrust`.
    """
    j_clamped = max(0.0, float(j))
    if len(prop.advance_curve) >= 2:
        pts = prop.advance_curve
        if j_clamped <= pts[0].j:
            return pts[0].ct, max(0.0, pts[0].cq)
        for p0, p1 in zip(pts, pts[1:], strict=False):
            if p0.j <= j_clamped <= p1.j:
                frac = (j_clamped - p0.j) / max(p1.j - p0.j, 1e-12)
                ct = p0.ct + frac * (p1.ct - p0.ct)
                cq = p0.cq + frac * (p1.cq - p0.cq)
                return ct, max(0.0, cq)
        # Extrapolate cleanly past last point (clamping thrust to >= 0 when windmilling)
        p0, p1 = pts[-2], pts[-1]
        slope_t = (p1.ct - p0.ct) / max(p1.j - p0.j, 1e-12)
        ct_ext = p1.ct + slope_t * (j_clamped - p1.j)
        return max(0.0, ct_ext), max(0.0, p1.cq)
    ct0 = float(prop.ct0 or 0.0)
    cq0 = float(prop.cq0 or 0.0)
    if j_clamped <= 1e-9:
        return ct0, cq0
    j0 = prop.j_zero_thrust
    ratio = j_clamped / max(j0, 1e-6)
    ct = ct0 * max(0.0, 1.0 - ratio)
    cq = cq0 * max(0.15, 1.0 - 0.5 * min(ratio, 1.3) ** 2)
    return ct, cq


def _resolve_voltage(
    spec: PropulsionSpec,
    motor: MotorSpec | None,
    battery: BatterySpec | None,
    warnings: list[str],
) -> tuple[float | None, str, int | None]:
    cells = battery.cells_s if battery is not None else spec.battery_cells
    if spec.voltage_v is not None:
        return float(spec.voltage_v), "explicit voltage_v", cells
    if battery is not None:
        return battery.nominal_voltage_v, f"battery {battery.id} ({battery.cells_s}S)", cells
    if spec.battery_cells is not None:
        return (
            spec.battery_cells * LIPO_NOMINAL_CELL_V,
            f"battery_cells ({spec.battery_cells}S LiPo nominal)",
            spec.battery_cells,
        )
    if motor is not None:
        if motor.cells_min is not None and motor.cells_max is not None:
            mid = (motor.cells_min + motor.cells_max) // 2
            v = mid * LIPO_NOMINAL_CELL_V
            warnings.append(
                f"No battery or voltage_v specified; assumed {mid}S nominal ({v:.1f} V) "
                f"from motor {motor.id} range ({motor.cells_min}-{motor.cells_max}S)."
            )
            return v, f"assumed {mid}S from motor range", mid
        v = 4 * LIPO_NOMINAL_CELL_V
        warnings.append(
            f"No battery or voltage_v specified; assumed 4S LiPo nominal ({v:.1f} V)."
        )
        return v, "assumed 4S LiPo nominal", 4
    return None, "not specified", None


def _select_combo(
    combos: list[BenchComboSpec],
    voltage_v: float,
    esc_id: str | None,
) -> tuple[BenchComboSpec, float] | None:
    eligible: list[tuple[int, float, BenchComboSpec]] = []
    for combo in combos:
        rel = abs(voltage_v - combo.voltage_v) / combo.voltage_v
        if rel <= BENCH_SCALE_VOLTAGE_TOL:
            esc_rank = 0 if (esc_id is not None and combo.esc_id == esc_id) else 1
            eligible.append((esc_rank, rel, combo))
    if not eligible:
        return None
    eligible.sort(key=lambda item: (item[0], item[1]))
    _, rel, best = eligible[0]
    return best, rel


def _prop_kappa(prop: PropellerSpec | None) -> tuple[float | None, str | None, str]:
    if prop is None or prop.ct0 is None or prop.cq0 is None:
        return None, None, ""
    kappa = (prop.cq0 / prop.ct0) * prop.diameter_m
    src_tag = prop.coeff_source or "catalog"
    note = (
        f"from propeller {prop.id} (C_Q0/C_T0 * D, {src_tag}); "
        "measure on a thrust stand for higher yaw inertia confidence"
    )
    return kappa, "catalog_derived", note


def _solve_tier1_bench(
    combo: BenchComboSpec,
    rel_v_diff: float,
    voltage_v: float,
    rho: float,
    prop: PropellerSpec | None,
    notes: list[str],
) -> tuple[tuple[SolvedPoint, ...], float | None, str | None, str]:
    v_ratio = 1.0 if rel_v_diff <= BENCH_EXACT_VOLTAGE_TOL else (voltage_v / combo.voltage_v)
    v_scale = v_ratio * v_ratio
    rho_scale = rho / combo.rho_kg_m3
    t_scale = v_scale * rho_scale
    if rel_v_diff > BENCH_EXACT_VOLTAGE_TOL:
        notes.append(
            f"Bench table {combo.id} ({combo.voltage_v:g} V) scaled to {voltage_v:g} V "
            f"by (V/V_ref)^2 = {v_scale:.3f}."
        )
    if abs(rho_scale - 1.0) > 0.01:
        notes.append(
            f"Bench table {combo.id} scaled for air density {rho:.3f} vs "
            f"{combo.rho_kg_m3:.3f} kg/m^3."
        )

    points: list[SolvedPoint] = []
    torque_ratios: list[float] = []
    for pt in combo.points:
        thrust = pt.thrust_n * t_scale
        rpm = None if pt.rpm is None else pt.rpm * v_ratio
        current = None if pt.current_a is None else pt.current_a * v_scale
        torque = None if pt.torque_nm is None else pt.torque_nm * t_scale
        power = (
            pt.power_w * (v_ratio ** 3) * rho_scale
            if pt.power_w is not None
            else (None if current is None else voltage_v * current)
        )
        points.append(
            SolvedPoint(
                throttle=pt.throttle,
                thrust_n=thrust,
                rpm=rpm,
                current_a=current,
                torque_nm=torque,
                power_w=power,
                voltage_v=voltage_v,
            )
        )
        if pt.throttle >= 0.4 and thrust > 0.0 and torque is not None and torque > 0.0:
            torque_ratios.append(torque / thrust)

    if len(torque_ratios) >= 2:
        kappa = float(median(torque_ratios))
        return (
            tuple(points),
            kappa,
            "catalog_bench",
            f"from catalog bench table {combo.id} (median Q/T for throttle >= 0.4)",
        )
    kappa, k_src, k_note = _prop_kappa(prop)
    return tuple(points), kappa, k_src, k_note


def _solve_tier2_physics(
    motor: MotorSpec,
    esc: EscSpec | None,
    prop: PropellerSpec,
    battery: BatterySpec | None,
    voltage_v: float,
    rotor_count: int,
    rho: float,
    airspeed_m_s: float = 0.0,
) -> tuple[SolvedPoint, ...]:
    assert motor.resistance_ohm is not None and motor.no_load_current_a is not None
    assert prop.ct0 is not None and prop.cq0 is not None

    ke = 60.0 / (2.0 * math.pi * motor.kv_rpm_v)
    kt = ke
    d = prop.diameter_m
    inv_2pi2 = 1.0 / ((2.0 * math.pi) ** 2)
    k_t0 = prop.ct0 * rho * (d ** 4) * inv_2pi2
    k_q0 = prop.cq0 * rho * (d ** 5) * inv_2pi2
    v_air = max(0.0, float(airspeed_m_s))

    r_esc = esc.resistance_ohm if esc is not None else DEFAULT_ESC_RESISTANCE_OHM
    eta_e = esc.efficiency if esc is not None else DEFAULT_ESC_EFFICIENCY
    r_batt = (
        (battery.internal_resistance_mohm / 1000.0)
        if (battery is not None and battery.internal_resistance_mohm is not None)
        else 0.0
    )

    points: list[SolvedPoint] = []
    for u in DEFAULT_THROTTLE_GRID:
        if u <= 0.0:
            points.append(
                SolvedPoint(
                    throttle=0.0,
                    thrust_n=0.0,
                    rpm=0.0,
                    current_a=0.0,
                    torque_nm=0.0,
                    power_w=0.0,
                    voltage_v=voltage_v,
                )
            )
            continue
        r_tot = motor.resistance_ohm + r_esc + (rotor_count * (u * u) * r_batt / eta_e)
        rhs = (u * voltage_v / r_tot) - motor.no_load_current_a
        if rhs <= 0.0:
            omega = 0.0
            i_m = max(0.0, u * voltage_v / r_tot)
            thrust = 0.0
            torque = 0.0
        elif v_air <= 1e-6:
            b = (kt * ke) / r_tot
            c = -kt * rhs
            disc = b * b - 4.0 * k_q0 * c
            omega = (-b + math.sqrt(max(disc, 0.0))) / (2.0 * k_q0)
            i_m = (u * voltage_v - ke * omega) / r_tot
            thrust = k_t0 * omega * omega
            torque = k_q0 * omega * omega
        else:
            # Solve tau_motor(omega) = tau_prop(omega, J(omega)) on [0, omega_noload] via bisection
            omega_hi = max(0.0, (u * voltage_v - r_tot * motor.no_load_current_a) / ke)
            lo, hi = 0.0, omega_hi
            for _ in range(36):
                mid = 0.5 * (lo + hi)
                if mid <= 1e-6:
                    lo = mid
                    continue
                j_mid = (2.0 * math.pi * v_air) / (mid * d)
                _, cq_mid = propeller_coeffs_at_j(prop, j_mid)
                kq_mid = cq_mid * rho * (d ** 5) * inv_2pi2
                i_mid = (u * voltage_v - ke * mid) / r_tot
                tau_m = kt * (i_mid - motor.no_load_current_a)
                tau_p = kq_mid * mid * mid
                if tau_m > tau_p:
                    lo = mid
                else:
                    hi = mid
            omega = 0.5 * (lo + hi)
            i_m = (u * voltage_v - ke * omega) / r_tot
            j_eq = (2.0 * math.pi * v_air) / max(omega * d, 1e-9)
            ct_eq, cq_eq = propeller_coeffs_at_j(prop, j_eq)
            thrust = max(0.0, ct_eq * rho * (d ** 4) * inv_2pi2 * omega * omega)
            torque = max(0.0, cq_eq * rho * (d ** 5) * inv_2pi2 * omega * omega)
        rpm = omega * 60.0 / (2.0 * math.pi)
        i_batt_per_motor = (u * i_m) / eta_e
        v_batt_loaded = max(0.0, voltage_v - r_batt * rotor_count * i_batt_per_motor)
        power_w = v_batt_loaded * i_batt_per_motor
        points.append(
            SolvedPoint(
                throttle=u,
                thrust_n=thrust,
                rpm=rpm,
                current_a=i_m,
                torque_nm=torque,
                power_w=power_w,
                voltage_v=v_batt_loaded,
            )
        )
    return tuple(points)


def _interpolate_hover_throttle(
    thrust_curve: tuple[tuple[float, float], ...], target_thrust_n: float
) -> float | None:
    if len(thrust_curve) < 2 or target_thrust_n <= 0.0:
        return None
    if target_thrust_n > thrust_curve[-1][1]:
        return None
    for (u0, t0), (u1, t1) in zip(thrust_curve, thrust_curve[1:], strict=False):
        if t0 <= target_thrust_n <= t1 and t1 > t0:
            frac = (target_thrust_n - t0) / (t1 - t0)
            return u0 + frac * (u1 - u0)
    return None


def _compute_mass_rollup(
    motor: MotorSpec | None,
    esc: EscSpec | None,
    prop: PropellerSpec | None,
    battery: BatterySpec | None,
    rotor_count: int,
) -> float | None:
    per_rotor_g = 0.0
    has_any = False
    for part in (motor, esc, prop):
        if part is not None and part.mass_g is not None:
            per_rotor_g += part.mass_g
            has_any = True
    batt_g = 0.0
    if battery is not None:
        batt_g = battery.mass_g
        has_any = True
    if not has_any:
        return None
    return (rotor_count * per_rotor_g + batt_g) / 1000.0


def solve_propulsion(catalog: Catalog, spec: PropulsionSpec) -> PropulsionSolution:
    """Resolve propulsion parameters, thrust curve, kappa, mass rollup, and safety warnings."""
    if not math.isfinite(spec.rho_kg_m3) or spec.rho_kg_m3 <= 0.0:
        raise CatalogError(f"rho_kg_m3 must be a positive finite number, not {spec.rho_kg_m3!r}")
    if spec.voltage_v is not None and (not math.isfinite(spec.voltage_v) or spec.voltage_v <= 0.0):
        raise CatalogError(f"voltage_v must be a positive finite number, not {spec.voltage_v!r}")
    if spec.mass_kg is not None and (not math.isfinite(spec.mass_kg) or spec.mass_kg <= 0.0):
        raise CatalogError(f"mass_kg must be a positive finite number, not {spec.mass_kg!r}")
    if isinstance(spec.rotor_count, bool) or spec.rotor_count < 1:
        raise CatalogError(f"rotor_count must be at least 1, not {spec.rotor_count!r}")
    if spec.battery_cells is not None and (
        isinstance(spec.battery_cells, bool) or spec.battery_cells < 1
    ):
        raise CatalogError(f"battery_cells must be at least 1, not {spec.battery_cells!r}")

    motor = (
        catalog.require(spec.motor_id, category="motor") if spec.motor_id is not None else None
    )
    esc = catalog.require(spec.esc_id, category="esc") if spec.esc_id is not None else None
    prop = (
        catalog.require(spec.propeller_id, category="propeller")
        if spec.propeller_id is not None
        else None
    )
    battery = (
        catalog.require(spec.battery_id, category="battery")
        if spec.battery_id is not None
        else None
    )
    assert motor is None or isinstance(motor, MotorSpec)
    assert esc is None or isinstance(esc, EscSpec)
    assert prop is None or isinstance(prop, PropellerSpec)
    assert battery is None or isinstance(battery, BatterySpec)
    if battery is not None and spec.battery_cells is not None:
        if spec.battery_cells != battery.cells_s:
            raise CatalogError(
                f"battery_cells ({spec.battery_cells}) disagrees with battery "
                f"{battery.id} ({battery.cells_s}S)"
            )

    rotor_count = max(1, int(spec.rotor_count))
    rho = float(spec.rho_kg_m3)
    airspeed_m_s = float(spec.airspeed_m_s)
    if not math.isfinite(airspeed_m_s) or airspeed_m_s < 0.0:
        raise CatalogError(
            f"airspeed_m_s must be a non-negative finite number, not {spec.airspeed_m_s!r}"
        )
    warnings: list[str] = []
    notes: list[str] = []

    voltage_v, voltage_source, cells_s = _resolve_voltage(spec, motor, battery, warnings)
    prop_diameter_m = prop.diameter_m if prop is not None else None

    tier = "partial"
    points: tuple[SolvedPoint, ...] = ()
    thrust_curve: tuple[tuple[float, float], ...] = ()
    thrust_source: str | None = None
    kappa: float | None = None
    kappa_source: str | None = None
    kappa_note = ""
    combo_id: str | None = None

    # Tier 1: published bench combo match (static only; airspeed_m_s > 0 prefers dynamic physics
    # when the propeller has advance-ratio data, or scales bench thrust by pitch speed)
    use_tier1 = (
        motor is not None
        and prop is not None
        and voltage_v is not None
        and not spec.physics_only
        and not (airspeed_m_s > 0.0 and len(prop.advance_curve) >= 2)
    )
    if use_tier1:
        combos = catalog.find_combos(motor.id, prop.id)
        match = _select_combo(combos, voltage_v, esc.id if esc is not None else None)
        if match is not None:
            combo, rel_diff = match
            points, kappa, kappa_source, kappa_note = _solve_tier1_bench(
                combo, rel_diff, voltage_v, rho, prop, notes
            )
            if airspeed_m_s > 0.0 and points and points[-1].rpm:
                v0_est = (points[-1].rpm / 60.0) * prop.diameter_m * prop.j_zero_thrust
                scale_v = max(0.0, 1.0 - airspeed_m_s / max(v0_est, 1e-6))
                points = tuple(
                    SolvedPoint(
                        throttle=pt.throttle,
                        thrust_n=pt.thrust_n * scale_v,
                        rpm=pt.rpm,
                        current_a=pt.current_a,
                        torque_nm=pt.torque_nm,
                        power_w=pt.power_w,
                        voltage_v=pt.voltage_v,
                    )
                    for pt in points
                )
                notes.append(
                    f"Scaled static bench thrust to V={airspeed_m_s:.1f} m/s using pitch speed "
                    f"V_0={v0_est:.1f} m/s (factor {scale_v:.2f})."
                )
            tier = "catalog_bench"
            thrust_source = "catalog_bench"
            combo_id = combo.id
            thrust_curve = tuple((pt.throttle, round(pt.thrust_n, 4)) for pt in points)
            notes.insert(0, f"Matched bench table {combo.id} ({combo.source_note}).")

    # Tier 2: coupled electromechanical solver (supports static V=0 and cruise V>0 via C_T(J))
    if tier == "partial" and motor is not None and prop is not None and voltage_v is not None:
        missing: list[str] = []
        if motor.resistance_ohm is None:
            missing.append(f"{motor.id}.resistance_ohm")
        if motor.no_load_current_a is None:
            missing.append(f"{motor.id}.no_load_current_a")
        if prop.ct0 is None:
            missing.append(f"{prop.id}.ct0")
        if prop.cq0 is None:
            missing.append(f"{prop.id}.cq0")
        if missing:
            warnings.append(
                "No matching bench table and cannot run physics thrust solver; "
                f"missing datasheet parameter(s): {', '.join(missing)}."
            )
            kappa, kappa_source, kappa_note = _prop_kappa(prop)
        else:
            points = _solve_tier2_physics(
                motor, esc, prop, battery, voltage_v, rotor_count, rho, airspeed_m_s=airspeed_m_s
            )
            tier = "catalog_derived"
            thrust_source = "catalog_derived"
            thrust_curve = tuple((pt.throttle, round(pt.thrust_n, 4)) for pt in points)
            kappa, kappa_source, kappa_note = _prop_kappa(prop)
            v_str = f", V={airspeed_m_s:.1f} m/s" if airspeed_m_s > 0.0 else ""
            notes.append(
                f"Solved coupled steady-state motor+prop model at {voltage_v:.2f} V, "
                f"rho={rho:.3f} kg/m^3{v_str} ({prop.coeff_source or 'catalog'})."
            )
    elif tier == "partial":
        kappa, kappa_source, kappa_note = _prop_kappa(prop)

    # Derived summary metrics
    max_pt = points[-1] if points else None
    max_thrust = max_pt.thrust_n if max_pt is not None else None
    total_max_thrust = None if max_thrust is None else max_thrust * rotor_count
    max_current = max_pt.current_a if max_pt is not None else None
    max_rpm = max_pt.rpm if max_pt is not None else None

    twr: float | None = None
    hover_throttle: float | None = None
    if spec.mass_kg is not None and spec.mass_kg > 0.0 and total_max_thrust is not None:
        weight_n = spec.mass_kg * GRAVITY_MS2
        twr = total_max_thrust / weight_n
        hover_throttle = _interpolate_hover_throttle(thrust_curve, weight_n / rotor_count)

    # Compatibility diagnostics (all non-blocking warnings)
    if cells_s is not None:
        if motor is not None and motor.cells_min is not None and motor.cells_max is not None:
            if cells_s < motor.cells_min or cells_s > motor.cells_max:
                warnings.append(
                    f"Battery {cells_s}S is outside motor {motor.id} cell rating "
                    f"({motor.cells_min}-{motor.cells_max}S)."
                )
        if esc is not None and (cells_s < esc.cells_min or cells_s > esc.cells_max):
            warnings.append(
                f"Battery {cells_s}S is outside ESC {esc.id} cell rating "
                f"({esc.cells_min}-{esc.cells_max}S)."
            )

    if max_current is not None:
        if motor is not None and max_current > motor.max_current_a:
            warnings.append(
                f"Full-throttle current ({max_current:.1f} A) exceeds motor {motor.id} "
                f"max current rating ({motor.max_current_a:g} A); motor may be over-propped."
            )
        elif (
            motor is not None
            and motor.max_continuous_current_a is not None
            and max_current > motor.max_continuous_current_a
        ):
            warnings.append(
                f"Full-throttle current ({max_current:.1f} A) exceeds motor {motor.id} "
                f"continuous rating ({motor.max_continuous_current_a:g} A)."
            )
        if esc is not None and max_current > esc.max_current_a:
            warnings.append(
                f"Full-throttle current ({max_current:.1f} A) exceeds ESC {esc.id} "
                f"continuous current rating ({esc.max_current_a:g} A)."
            )
        if battery is not None and battery.effective_max_discharge_a is not None:
            eta_e = esc.efficiency if esc is not None else DEFAULT_ESC_EFFICIENCY
            pack_current = rotor_count * (max_current / eta_e)
            if pack_current > battery.effective_max_discharge_a:
                warnings.append(
                    f"Full-throttle pack draw ({pack_current:.1f} A across {rotor_count} rotors) "
                    f"exceeds battery {battery.id} max discharge "
                    f"({battery.effective_max_discharge_a:g} A)."
                )

    if max_rpm is not None and prop is not None:
        tip_speed = (max_rpm * 2.0 * math.pi / 60.0) * (prop.diameter_m / 2.0)
        tip_mach = tip_speed / SPEED_OF_SOUND_MS
        if tip_mach > prop.max_tip_mach:
            warnings.append(
                f"Full-throttle tip speed ({tip_speed:.0f} m/s, Mach {tip_mach:.2f}) exceeds "
                f"recommended limit (Mach {prop.max_tip_mach:.2f}) for {prop.id}."
            )
        if prop.max_rpm is not None and max_rpm > prop.max_rpm:
            warnings.append(
                f"Full-throttle RPM ({max_rpm:.0f}) exceeds max RPM limit "
                f"({prop.max_rpm:.0f}) for {prop.id}."
            )

    if spec.vehicle_type != "fixed_wing":
        if twr is not None and twr < MIN_RECOMMENDED_TWR:
            warnings.append(
                f"Low thrust-to-weight ratio (TWR {twr:.2f} < {MIN_RECOMMENDED_TWR:.1f}); "
                "vehicle may lack control authority."
            )
        if hover_throttle is not None and hover_throttle > MAX_RECOMMENDED_HOVER_THROTTLE:
            warnings.append(
                f"High estimated hover throttle ({hover_throttle:.2f} > "
                f"{MAX_RECOMMENDED_HOVER_THROTTLE:.2f})."
            )

    prop_mass_kg = _compute_mass_rollup(motor, esc, prop, battery, rotor_count)
    v_zero_thrust_m_s: float | None = None
    if prop is not None and max_rpm is not None and max_rpm > 0.0:
        v_zero_thrust_m_s = (max_rpm / 60.0) * prop.diameter_m * prop.j_zero_thrust

    return PropulsionSolution(
        tier=tier,
        voltage_v=voltage_v,
        voltage_source=voltage_source,
        cells_s=cells_s,
        rho_kg_m3=rho,
        prop_diameter_m=prop_diameter_m,
        thrust_curve=thrust_curve,
        thrust_curve_source=thrust_source,
        torque_to_thrust_m=kappa,
        torque_to_thrust_source=kappa_source,
        torque_to_thrust_note=kappa_note,
        points=points,
        max_thrust_per_rotor_n=max_thrust,
        total_max_thrust_n=total_max_thrust,
        max_current_per_motor_a=max_current,
        hover_throttle=hover_throttle,
        twr=twr,
        propulsion_mass_kg=prop_mass_kg,
        combo_id=combo_id,
        warnings=tuple(warnings),
        notes=tuple(notes),
        airspeed_m_s=airspeed_m_s,
        v_zero_thrust_m_s=v_zero_thrust_m_s,
    )
