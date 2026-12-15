"""Pre-flight vehicle model assembly from hardware catalog & vehicle YAML (before first flight).

Constructs a complete, exportable, simulation-ready multicopter ``ModelFile`` (version 3)
plus Bayesian physical priors for Level-2 output-error refinement using only a ``VehicleData``
specification and the propulsion hardware catalog — no flight log required.
"""

from __future__ import annotations

import datetime as _dt
import hashlib
import math
from dataclasses import dataclass, field

import numpy as np

from spectra_flight import __version__

from .model_file import Coefficient, ModelFile
from .vehicle_file import VehicleData

G = 9.80665
DEFAULT_KAPPA_OVER_D = 0.062  # typical multicopter propeller Q / (T * D)
DEFAULT_KAPPA_M = 0.016
DEFAULT_THRUST_CURVE_A = 0.65
DEFAULT_MOTOR_LAG_S = 0.035


class PreflightError(ValueError):
    """Raised when a vehicle specification lacks the minimum data to assemble a preflight model."""


@dataclass(frozen=True)
class PreflightAssembly:
    """Result of assembling a pre-flight vehicle model from hardware specs."""

    model: ModelFile
    priors: dict[str, tuple[float, float]]  # coefficient -> (prior_mean, prior_std)
    hover_throttle: float
    twr: float
    warnings: list[str] = field(default_factory=list)


def _fit_thrust_curve(
    curve: tuple[tuple[float, float], ...],
) -> tuple[float, float]:
    """Fit T(u) = T_max * ((1 - a) * u + a * u^2) to (throttle, thrust_n) points.

    Returns (t_max_n, a) with a clamped to [0, 1].
    """
    pts = [(float(u), float(t)) for u, t in curve if u > 0.0 and t > 0.0]
    if not pts:
        raise PreflightError("propulsion thrust_curve has no positive (throttle, thrust_n) points")
    us = np.array([p[0] for p in pts], dtype=np.float64)
    ts = np.array([p[1] for p in pts], dtype=np.float64)
    if len(pts) == 1:
        u0, t0 = float(us[0]), float(ts[0])
        a = DEFAULT_THRUST_CURVE_A
        denom = (1.0 - a) * u0 + a * u0 * u0
        return t0 / max(denom, 1e-6), a

    # Linear least squares for T(u) = b1 * u + b2 * u^2 -> T_max = b1 + b2, a = b2 / T_max
    design = np.column_stack([us, us * us])
    coef, _, _, _ = np.linalg.lstsq(design, ts, rcond=None)
    b1, b2 = float(coef[0]), float(coef[1])
    t_max = b1 + b2
    if t_max <= 0.0 or not math.isfinite(t_max):
        idx_max = int(np.argmax(us))
        u_m, t_m = float(us[idx_max]), float(ts[idx_max])
        a = DEFAULT_THRUST_CURVE_A
        return t_m / max((1.0 - a) * u_m + a * u_m * u_m, 1e-6), a

    a = min(max(b2 / t_max, 0.0), 1.0)
    # Re-solve T_max cleanly at clamped a
    f_u = (1.0 - a) * us + a * us * us
    t_max = float(np.dot(f_u, ts) / max(float(np.dot(f_u, f_u)), 1e-12))
    return t_max, a


def _default_spins(n_rotors: int) -> list[int]:
    """PX4 CA_ROTOR spin convention (+1 CCW, -1 CW): quad-X is [+1, +1, -1, -1]."""
    if n_rotors == 4:
        return [1, 1, -1, -1]
    return [1 if i % 2 == 0 else -1 for i in range(n_rotors)]


def _default_rotor_positions(n_rotors: int, prop_d: float | None) -> list[tuple[float, float]]:
    """Generate symmetric multirotor arm layout when rotor_positions_m is absent."""
    d = 0.254 if prop_d is None or prop_d <= 0.0 else float(prop_d)
    # Place tips with ~25% clearance
    min_chord = 1.25 * d
    arm = min_chord / max(2.0 * math.sin(math.pi / max(n_rotors, 3)), 0.5)
    if n_rotors == 4:
        c = arm / math.sqrt(2.0)
        return [(c, c), (-c, -c), (c, -c), (-c, c)]
    out = []
    for i in range(n_rotors):
        ang = (2.0 * math.pi * i / n_rotors) + (math.pi / n_rotors)
        out.append((arm * math.cos(ang), arm * math.sin(ang)))
    return out


def _estimate_inertia(
    mass_kg: float,
    rotors: list[tuple[float, float]],
    prop_mass_kg: float | None,
) -> tuple[float, float, float]:
    """Parallel-axis rigid-body inertia estimate guaranteed to satisfy the triangle inequality.

    Models vehicle as a central cuboid body (core mass) plus N arm-tip motor/prop point masses.
    """
    n = len(rotors)
    arm_r = float(np.mean([math.hypot(x, y) for x, y in rotors])) if rotors else 0.20
    # Arm-tip mass per rotor (motor + prop + ESC tip ~ 30% of propulsion mass or 8% of total mass)
    if prop_mass_kg is not None and prop_mass_kg > 0.0:
        m_tip = min(0.45 * prop_mass_kg / max(n, 1), 0.14 * mass_kg / max(n, 1))
    else:
        m_tip = 0.08 * mass_kg / max(n, 1)
    m_core = max(mass_kg - n * m_tip, 0.4 * mass_kg)

    # Compact central body (battery + frame + avionics): width/length ~0.65 arm, height ~0.35 arm
    lx = max(0.65 * arm_r, 0.08)
    ly = max(0.65 * arm_r, 0.08)
    lz = max(0.35 * arm_r, 0.04)
    ix_core = m_core * (ly * ly + lz * lz) / 12.0
    iy_core = m_core * (lx * lx + lz * lz) / 12.0
    iz_core = m_core * (lx * lx + ly * ly) / 12.0

    ixx = ix_core + sum(m_tip * (y * y) for _, y in rotors)
    iyy = iy_core + sum(m_tip * (x * x) for x, _ in rotors)
    izz = iz_core + sum(m_tip * (x * x + y * y) for x, y in rotors)
    return float(ixx), float(iyy), float(izz)


def _estimate_motor_lag_s(prop_d: float | None) -> float:
    """First-order motor/propeller time constant prior from propeller diameter."""
    if prop_d is None or prop_d <= 0.0:
        return DEFAULT_MOTOR_LAG_S
    return float(min(max(0.012 + 0.11 * float(prop_d), 0.015), 0.12))


def _hover_throttle(t_max_n: float, a: float, mass_kg: float, n_rotors: int) -> float:
    f_req = (mass_kg * G) / max(n_rotors * t_max_n, 1e-9)
    if f_req >= 1.0:
        return 1.0
    if a <= 1e-9:
        return max(f_req, 0.0)
    disc = (1.0 - a) ** 2 + 4.0 * a * f_req
    return float(min(max((-(1.0 - a) + math.sqrt(max(disc, 0.0))) / (2.0 * a), 0.0), 1.0))


def assemble_preflight_model(
    vehicle_data: VehicleData,
    *,
    mass_kg: float | None = None,
) -> PreflightAssembly:
    """Assemble a multicopter ModelFile + physical priors from VehicleData before first flight."""
    warnings: list[str] = []
    if vehicle_data.type is not None and vehicle_data.type != "multicopter":
        raise PreflightError(
            f"preflight assembly currently supports multicopter vehicles, got {vehicle_data.type!r}"
        )

    # 1. Resolve thrust curve & propulsion source
    sol = vehicle_data.propulsion_solution
    curve = vehicle_data.thrust_curve
    if not curve and sol is not None and sol.thrust_curve:
        curve = sol.thrust_curve
    if not curve:
        raise PreflightError(
            "cannot assemble preflight model without a propulsion thrust_curve or resolvable "
            "catalog components (motor + propeller + battery/voltage)"
        )
    t_max_n, a_val = _fit_thrust_curve(curve)

    curve_src = (
        vehicle_data.derived_sources.get("thrust_curve")
        or (sol.thrust_curve_source if sol is not None else None)
        or "vehicle_file"
    )
    if curve_src not in ("vehicle_file", "catalog_bench", "catalog_derived", "default"):
        curve_src = "vehicle_file"

    # 2. Rotor count & geometry
    if vehicle_data.rotor_positions_m:
        positions = [(float(x), float(y)) for x, y in vehicle_data.rotor_positions_m]
        n_rotors = len(positions)
        geom_source = "vehicle_file"
    else:
        n_rotors = int(vehicle_data.rotor_count or 4)
        positions = _default_rotor_positions(n_rotors, vehicle_data.prop_diameter_m)
        geom_source = "vehicle_file"
        warnings.append(
            f"rotor_positions_m absent: assumed symmetric {n_rotors}-rotor layout from prop size"
        )
    spins = _default_spins(n_rotors)

    # 3. Mass
    prop_mass = sol.propulsion_mass_kg if sol is not None else None
    if mass_kg is not None:
        if mass_kg <= 0.0 or not math.isfinite(mass_kg):
            raise PreflightError(f"mass_kg must be positive, got {mass_kg!r}")
        mass = float(mass_kg)
        mass_source = "override"
    elif vehicle_data.mass_kg is not None:
        mass = float(vehicle_data.mass_kg)
        mass_source = "vehicle_file"
    elif prop_mass is not None and prop_mass > 0.0:
        mass = float(2.4 * prop_mass)
        mass_source = "default"
        warnings.append(
            f"mass_kg absent: estimated {mass:.2f} kg from propulsion mass ({prop_mass:.2f} kg)"
        )
    else:
        raise PreflightError("mass_kg is required when propulsion mass cannot be resolved")

    # 4. Inertia tensor
    has_measured_inertia = (
        vehicle_data.inertia_xx_kg_m2 is not None
        and vehicle_data.inertia_yy_kg_m2 is not None
        and vehicle_data.inertia_zz_kg_m2 is not None
    )
    if has_measured_inertia:
        ixx = float(vehicle_data.inertia_xx_kg_m2)  # type: ignore[arg-type]
        iyy = float(vehicle_data.inertia_yy_kg_m2)  # type: ignore[arg-type]
        izz = float(vehicle_data.inertia_zz_kg_m2)  # type: ignore[arg-type]
        inertia_source = "vehicle_file"
        inertia_note = ""
    else:
        ixx, iyy, izz = _estimate_inertia(mass, positions, prop_mass)
        inertia_source = "default"
        inertia_note = "estimated pre-flight from mass and rotor arm geometry (parallel-axis model)"
        warnings.append(inertia_note)

    # 5. Torque-to-thrust kappa
    if vehicle_data.torque_to_thrust_m is not None:
        kappa = float(vehicle_data.torque_to_thrust_m)
        kappa_source = (
            vehicle_data.derived_sources.get("torque_to_thrust_m")
            or (sol.torque_to_thrust_source if sol is not None else None)
            or "vehicle_file"
        )
        if kappa_source not in ("vehicle_file", "catalog_bench", "catalog_derived", "default"):
            kappa_source = "vehicle_file"
        kappa_note = ""
    elif vehicle_data.prop_diameter_m is not None:
        kappa = DEFAULT_KAPPA_OVER_D * float(vehicle_data.prop_diameter_m)
        kappa_source = "default"
        kappa_note = "estimated pre-flight from propeller diameter (0.062 * D)"
    else:
        kappa = DEFAULT_KAPPA_M
        kappa_source = "default"
        kappa_note = "nominal pre-flight torque-to-thrust ratio"

    # 6. Motor lag prior & derived effectiveness
    tau_m = _estimate_motor_lag_s(vehicle_data.prop_diameter_m)
    thrust_per_kg = t_max_n / mass
    eff_x = t_max_n / ixx
    eff_y = t_max_n / iyy
    eff_z = (t_max_n * kappa) / izz
    twr = (n_rotors * t_max_n) / (mass * G)
    hover_u = _hover_throttle(t_max_n, a_val, mass, n_rotors)
    if twr < 1.8:
        warnings.append(f"low thrust-to-weight ratio ({twr:.2f} < 1.80 recommended)")

    # 7. Assemble strict schema-v3 ModelFile
    nd = lambda unit, note: Coefficient(None, unit, "none", "not_determined", None, note)  # noqa: E731
    pre_note = "pre-flight estimate (no flight log fitted yet)"
    der_src = curve_src if has_measured_inertia else "default"

    coefficients: dict[str, Coefficient] = {
        "thrust_per_kg": Coefficient(thrust_per_kg, "m/s^2", "n/a", curve_src, None, pre_note),
        "thrust_max": Coefficient(t_max_n, "N", "n/a", curve_src, None, pre_note),
        "a": Coefficient(a_val, "", "n/a", curve_src, None, pre_note),
        "c": nd("", "battery voltage exponent requires flight data"),
        "tau_d": nd("s", "transport delay requires flight data"),
        "tau_m": Coefficient(tau_m, "s", "n/a", "default", None,
                             "pre-flight motor lag estimate from propeller diameter"),
        "lag_total": Coefficient(tau_m, "s", "n/a", "default", None,
                                 "pre-flight lag estimate (delay assumed 0 before flight)"),
        "eff_x": Coefficient(eff_x, "rad/s^2/m", "n/a", der_src, None, pre_note),
        "eff_y": Coefficient(eff_y, "rad/s^2/m", "n/a", der_src, None, pre_note),
        "eff_z": Coefficient(eff_z, "rad/s^2", "n/a", der_src, None, pre_note),
        "damp_x": nd("1/s", "rotational damping requires flight data"),
        "damp_y": nd("1/s", "rotational damping requires flight data"),
        "damp_z": nd("1/s", "rotational damping requires flight data"),
        "speed_x": nd("rad/s^2/(m/s)", "speed stability requires flight data"),
        "speed_y": nd("rad/s^2/(m/s)", "speed stability requires flight data"),
        "mu_z": nd("1/s", "vertical rotor drag requires flight data"),
        "mass": Coefficient(mass, "kg", "n/a", mass_source, None, ""),
        "inertia_xx": Coefficient(ixx, "kg m^2", "n/a", inertia_source, None, inertia_note),
        "inertia_yy": Coefficient(iyy, "kg m^2", "n/a", inertia_source, None, inertia_note),
        "inertia_zz": Coefficient(izz, "kg m^2", "n/a", inertia_source, None, inertia_note),
        "torque_to_thrust": Coefficient(kappa, "m", "n/a", kappa_source, None, kappa_note),
        "bcoef_x": nd("kg/m^2", "body drag requires forward flight data"),
        "bcoef_y": nd("kg/m^2", "body drag requires sideways flight data"),
        "mcoef": nd("1/s", "rotor momentum drag requires flight data"),
    }

    spec_digest = hashlib.sha256(
        f"{vehicle_data.vehicle}|{mass:.6f}|{t_max_n:.6f}|{positions}".encode()
    ).hexdigest()
    flight_entry = {
        "log": vehicle_data.source or "<preflight>",
        "sha256": spec_digest,
        "duration_s": None,
        "mass_kg": mass,
        "mass_source": mass_source,
        "trim_rad_s2": None,
        "v_ref": None if sol is None else sol.voltage_v,
        "w_z_source": None,
        "thr_mdl_fac": None,
        "holdout_s": [],
        "fitted": False,
    }
    geometry = {
        "source": geom_source,
        "rotor_count": n_rotors,
        "rotors": [
            {"x": float(x), "y": float(y), "spin": int(spin)}
            for (x, y), spin in zip(positions, spins, strict=True)
        ],
    }
    model = ModelFile(
        vehicle=vehicle_data.vehicle or "preflight_multicopter",
        type="multicopter",
        engine_version=__version__,
        created=_dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        flights=[flight_entry],
        geometry=geometry,
        coefficients=coefficients,
        not_modelled=[
            "pre-flight model (no flight logs fitted yet)",
            "rotational damping",
            "aerodynamic drag",
            "speed stability",
            "transport delay",
        ],
        excitation=None,
    )

    # 8. Bayesian physical priors ready for Level-2 output-error refinement
    eff_rel_sd = 0.15 if has_measured_inertia else 0.30
    priors: dict[str, tuple[float, float]] = {
        "thrust_per_kg": (thrust_per_kg, 0.15 * thrust_per_kg),
        "eff_x": (eff_x, eff_rel_sd * eff_x),
        "eff_y": (eff_y, eff_rel_sd * eff_y),
        "eff_z": (eff_z, max(eff_rel_sd, 0.25) * eff_z),
        "tau_m": (tau_m, 0.40 * tau_m),
        "lag_total": (tau_m, 0.40 * tau_m),
    }

    return PreflightAssembly(
        model=model,
        priors=priors,
        hover_throttle=hover_u,
        twr=twr,
        warnings=warnings,
    )
