"""Multicopter vertical drag in axial climb and descent.

Models body-z specific force in FRD (+z down, thrust acts along -z, w_z < 0 in climb, w_z > 0 in
descent):

    f_z = b_z - a_thrust(c, V_batt, rho) - 0.5 * rho * k_z * w_z * |w_z|
          - mu_z * sqrt(rho / RHO_REF) * w_z

with k_z = 1 / BCOEF_Z >= 0 and mu_z >= 0. Three-tier thrust source cascade:
  1. `model_file`: identified `ModelFile` (`--model`) with determined `thrust_per_kg`.
  2. `thrust_curve`: vehicle file's bench `propulsion.thrust_curve` + `mass_kg`.
  3. `self_fit`: joint fit of thrust and vertical drag from `actuator_motors` (no constant b_z,
     capped at grade C with an explicit thrust-drag coupling caveat).

Samples are restricted to low horizontal airspeed (|u_xy| <= MAX_HORIZ_SPEED_MS) so forward-flight
translational lift does not masquerade as vertical drag. Always lower confidence (max grade B for
external thrust sources, max C for joint self-fit) because it rests on the thrust model.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ... import topic_map
from ...results import Finding, PlotPanel, PlotSpec
from ...rotors import GeometryError, hover_rotor_geometry, rotor_geometry
from ...signals import Signal, parse_ref
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ..model.samples import MAX_ROTORS, esc_command
from .fit import RHO_REF, block_weights
from .grade import LETTERS
from .power import BATTERY_MIN_VALID_V, _resolve_wind
from .samples import FIT_RATE_HZ, DragSamples, _bin_of, prepare_samples

MAX_HORIZ_SPEED_MS = 3.5  # m/s, avoid translational lift in fast forward flight
MIN_SAMPLES = 100  # 10 s of low-horizontal-speed axial samples
MIN_VZ_P95_MS = 1.5  # m/s, 95th percentile of |w_z|
MIN_VZ_MAX_MS = 2.0  # m/s, peak |w_z|
VORTEX_RING_DESCENT_MS = 3.5  # m/s, warn about rotor wake / vortex ring in fast descent
OFFSET_WARN_MS2 = 1.0  # m/s^2, static offset indicating thrust-model or mass mismatch
CURVE_BIN_MS = 0.5  # m/s, vertical speed bin width for plotting
CURVE_MIN_SAMPLES = 10  # 1 s per bin

VZ_P95_GRADES = (3.0, MIN_VZ_P95_MS)  # B, C
R2_GRADES = (0.50, 0.20)  # B, C
INTERVAL_REL_GRADES = (0.35, 0.70)  # B, C
BOOTSTRAP = 200
SEED = 0

# Faces where k_z (index 0) and mu_z (index 1) are non-negative, while index 2 (b_z or tau) is
# always free.
_FACES_2 = (
    np.array([False, False, True]),
    np.array([True, False, True]),
    np.array([False, True, True]),
    np.array([True, True, True]),
)

CANONICALS = tuple(dict.fromkeys((
    *(f"motors.output{i}" for i in range(MAX_ROTORS)),
    *(f"attitude.q{i}" for i in range(4)),
    *(f"specific_force.{axis}" for axis in "xyz"),
    *(f"velocity.{axis}" for axis in "xyz"),
    "position.z",
    *(f"rate.{axis}.measured" for axis in topic_map.AXES),
    "air.rho",
    "wind.north",
    "wind.east",
    "air.true_airspeed",
    "battery.voltage",
)))


@dataclass(frozen=True, eq=False)
class VerticalDragFit:
    k_z: float  # 1 / BCOEF_Z, m^2/kg
    mu_z: float  # linear vertical drag, 1/s
    offset_ms2: float | None  # static bias (external thrust sources only)
    tau_per_kg: float | None  # fitted thrust scale (self_fit only)
    k_z_ci: tuple[float, float]
    mu_z_ci: tuple[float, float]
    k_z_resolved: bool
    mu_z_resolved: bool
    r2: float
    rms_ms2: float
    vz_p95: float
    max_climb_ms: float
    max_descent_ms: float
    samples: int
    thrust_source: str  # "model_file" | "thrust_curve" | "self_fit"
    thrust_note: str
    grade: str  # "B" | "C"
    grade_reason: str
    w_z: np.ndarray  # signed vertical airspeed (n,) m/s
    drag_measured: np.ndarray  # measured vertical drag (n,) m/s^2 (offset removed)
    drag_predicted: np.ndarray  # fitted vertical drag (n,) m/s^2 (offset removed)
    vortex_ring_descent: bool


# --- helpers ---------------------------------------------------------------------------------


def _coeff_value(model, key: str) -> float | None:
    """Numeric value of a coefficient on a ModelFile (Coefficient dataclass or dict), or None."""
    entry = model.coefficients.get(key)
    if entry is None:
        return None
    val = entry["value"] if isinstance(entry, dict) else getattr(entry, "value", None)
    return float(val) if (val is not None and math.isfinite(val)) else None


def _first_order_lag(t: np.ndarray, x: np.ndarray, tau: float) -> np.ndarray:
    """Causal first-order lag filter on (n, m) array `x`, resetting across gaps > 0.2 s."""
    if tau <= 1e-4 or len(t) < 2:
        return x
    out = x.copy()
    dt = np.diff(t)
    for k in range(len(dt)):
        if dt[k] <= 0.0 or dt[k] > 0.2:
            out[k + 1] = x[k + 1]
        else:
            alpha = 1.0 - math.exp(-dt[k] / tau)
            out[k + 1] = out[k] + alpha * (x[k + 1] - out[k])
    return out


def _motors_on_grid(
    ctx: AnalysisContext, t_grid: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Return (c_bin, u_bin, valid_mask, thr_mdl_fac) for lift rotors mapped onto `t_grid`."""
    log = ctx.log
    try:
        if ctx.vehicle.vtol_type is not None:
            geom, lift_indices, _ = hover_rotor_geometry(log.params, ctx.vehicle_data)
        else:
            geom = rotor_geometry(log.params, ctx.vehicle_data)
            lift_indices = tuple(range(geom.count))
    except GeometryError as exc:
        raise NotApplicable(str(exc)) from exc

    n_rotors = geom.count
    if max(lift_indices, default=-1) >= MAX_ROTORS or n_rotors > MAX_ROTORS:
        raise NotApplicable(f"{n_rotors} rotors exceeds supported motor channels ({MAX_ROTORS})")

    ref0 = topic_map.resolve(log, "motors.output0")
    if ref0 is None or parse_ref(ref0)[1] != "actuator_motors":
        raise NotApplicable("no actuator_motors (normalised motor commands) in the log")
    motors = [topic_map.get(log, f"motors.output{i}") for i in lift_indices]
    if any(m is None for m in motors):
        raise NotApplicable(f"actuator_motors does not log all {n_rotors} lift motor channels")

    tm = np.asarray(motors[0].t, dtype=np.float64)
    if len(tm) < 2:
        raise NotApplicable("actuator_motors holds too few samples")
    u_cols = []
    for m in motors:
        assert m is not None
        my = np.asarray(m.y, dtype=np.float64)
        mt = np.asarray(m.t, dtype=np.float64)
        if len(mt) == len(tm) and np.array_equal(mt, tm):
            u_cols.append(my)
        else:
            u_cols.append(np.interp(tm, mt, my))
    u_raw = np.stack(u_cols, axis=1)
    ok_raw = np.isfinite(tm) & np.all(np.isfinite(u_raw), axis=1)
    tm, u_raw = tm[ok_raw], u_raw[ok_raw]
    if len(tm) < 2:
        raise NotApplicable("actuator_motors holds no finite samples")

    order = np.argsort(tm, kind="stable")
    tm, u_raw = tm[order], u_raw[order]
    keep_u = np.append(tm[1:] != tm[:-1], True)
    tm, u_raw = tm[keep_u], u_raw[keep_u]

    thr_mdl_fac = float(log.params.get("THR_MDL_FAC", 0.0))
    c_raw = esc_command(u_raw, thr_mdl_fac)

    # Optional motor lag when model_file provides tau_m or lag_total
    if ctx.model is not None and ctx.model.type in ("multicopter", "vtol"):
        lag_val = None
        for key in ("tau_m", "lag_total"):
            val = _coeff_value(ctx.model, key)
            if val is not None and val > 0.005:
                lag_val = val
                break
        if lag_val is not None:
            c_raw = _first_order_lag(tm, c_raw, lag_val)

    bin_s = 1.0 / FIT_RATE_HZ
    lo = t_grid - 0.5 * bin_s
    hi = t_grid + 0.5 * bin_s
    dt_med = float(np.median(np.diff(tm))) if len(tm) > 1 else 1.0

    c_bin = np.full((len(t_grid), n_rotors), np.nan, dtype=np.float64)
    u_bin = np.full((len(t_grid), n_rotors), np.nan, dtype=np.float64)
    sat_bin = np.zeros(len(t_grid), dtype=bool)

    if dt_med <= bin_s * 1.1:
        idx, inside = _bin_of(tm, lo, hi)
        counts = np.bincount(idx[inside], minlength=len(t_grid))
        has = counts > 0
        sat_raw = np.any((u_raw <= 0.0) | (u_raw >= 1.0), axis=1)
        sat_counts = np.bincount(idx[inside], weights=sat_raw[inside].astype(np.float64),
                                 minlength=len(t_grid))
        sat_bin = sat_counts > 0
        for r in range(n_rotors):
            c_sums = np.bincount(idx[inside], weights=c_raw[inside, r], minlength=len(t_grid))
            u_sums = np.bincount(idx[inside], weights=u_raw[inside, r], minlength=len(t_grid))
            c_bin[has, r] = c_sums[has] / counts[has]
            u_bin[has, r] = u_sums[has] / counts[has]
    else:
        in_span = (t_grid >= tm[0]) & (t_grid <= tm[-1])
        for r in range(n_rotors):
            c_bin[in_span, r] = np.interp(t_grid[in_span], tm, c_raw[:, r])
            u_bin[in_span, r] = np.interp(t_grid[in_span], tm, u_raw[:, r])
        sat_bin = np.any((u_bin <= 0.0) | (u_bin >= 1.0), axis=1)

    valid = np.all(np.isfinite(c_bin) & np.isfinite(u_bin), axis=1) & ~sat_bin
    return c_bin, u_bin, valid, thr_mdl_fac


def _voltage_on_grid(ctx: AnalysisContext, t_grid: np.ndarray) -> np.ndarray | None:
    sig = topic_map.get(ctx.log, "battery.voltage")
    if sig is None:
        return None
    tv = np.asarray(sig.t, dtype=np.float64)
    vy = np.asarray(sig.y, dtype=np.float64)
    ok = np.isfinite(tv) & np.isfinite(vy) & (vy > BATTERY_MIN_VALID_V)
    if ok.sum() < 2:
        return None
    tv, vy = tv[ok], vy[ok]
    order = np.argsort(tv, kind="stable")
    tv, vy = tv[order], vy[order]
    out = np.full(len(t_grid), np.nan, dtype=np.float64)
    in_span = (t_grid >= tv[0]) & (t_grid <= tv[-1])
    if in_span.any():
        out[in_span] = np.interp(t_grid[in_span], tv, vy)
    return out


def _solve_bounded_3(
    gram: np.ndarray, rhs: np.ndarray, yy: float, require_third_positive: bool
) -> tuple[np.ndarray, float]:
    """Solve min ||A theta - y||^2 with theta[0] >= 0, theta[1] >= 0, theta[2] free (or > 0)."""
    best = np.zeros(3, dtype=np.float64)
    best_ssr = math.inf
    for face in _FACES_2:
        idx = np.flatnonzero(face)
        g_sub = gram[np.ix_(idx, idx)]
        h_sub = rhs[idx]
        try:
            sol = np.linalg.solve(g_sub, h_sub)
        except np.linalg.LinAlgError:
            continue
        if not np.all(np.isfinite(sol)):
            continue
        cand = np.zeros(3, dtype=np.float64)
        cand[idx] = sol
        if cand[0] < -1e-12 or cand[1] < -1e-12:
            continue
        if require_third_positive and cand[2] <= 0.0:
            continue
        cand[0] = max(cand[0], 0.0)
        cand[1] = max(cand[1], 0.0)
        ssr = float(yy - 2.0 * np.dot(cand[idx], h_sub) + cand[idx] @ g_sub @ cand[idx])
        if ssr < best_ssr:
            best_ssr = ssr
            best = cand
    return best, max(best_ssr, 0.0)


def _fit_columns(
    a: np.ndarray, y: np.ndarray, w: np.ndarray, require_third_positive: bool
) -> tuple[np.ndarray, float]:
    aw = a * w[:, None]
    gram = a.T @ aw
    rhs = aw.T @ y
    yy = float(np.dot(w, y * y))
    return _solve_bounded_3(gram, rhs, yy, require_third_positive)


def _select_thrust_source(
    ctx: AnalysisContext,
    c_bin: np.ndarray,
    u_bin: np.ndarray,
    rho: np.ndarray,
    t_grid: np.ndarray,
    thr_mdl_fac: float,
) -> tuple[str, np.ndarray | None, str]:
    """Cascade: model_file -> vehicle_file thrust_curve -> self_fit.

    Returns (source, a_thrust_or_None, human_note).
    """
    # 1. Identified ModelFile (--model)
    if ctx.model is not None and ctx.model.type in ("multicopter", "vtol"):
        t_per_kg = _coeff_value(ctx.model, "thrust_per_kg")
        if t_per_kg is not None and t_per_kg > 0.0:
            a_val = _coeff_value(ctx.model, "a")
            a_use = a_val if a_val is not None else thr_mdl_fac
            c_val = _coeff_value(ctx.model, "c")
            volt_factor = np.ones(len(t_grid), dtype=np.float64)
            if c_val is not None and abs(c_val) > 1e-6:
                v_grid = _voltage_on_grid(ctx, t_grid)
                if v_grid is not None and np.isfinite(v_grid).any():
                    v_ref = float(np.nanmedian(v_grid))
                    ok_v = np.isfinite(v_grid) & (v_grid > BATTERY_MIN_VALID_V)
                    volt_factor[ok_v] = (v_grid[ok_v] / v_ref) ** c_val
            g_sum = np.sum((1.0 - a_use) * c_bin + a_use * (c_bin ** 2), axis=1)
            a_thrust = t_per_kg * g_sum * volt_factor
            return (
                "model_file",
                a_thrust,
                f"thrust from the vehicle model ({t_per_kg:.1f} m/s² per rotor at full "
                "command)",
            )

    # 2. Vehicle file / catalog static thrust_curve + mass_kg
    vd = ctx.vehicle_data
    if (
        vd is not None
        and len(vd.thrust_curve) >= 2
        and vd.mass_kg is not None
        and vd.mass_kg > 0.0
    ):
        pts = sorted(vd.thrust_curve, key=lambda p: p[0])
        thr_pts = np.array([p[0] for p in pts], dtype=np.float64)
        f_pts = np.array([p[1] for p in pts], dtype=np.float64)
        t_rotors = np.interp(c_bin, thr_pts, f_pts)
        a_thrust = np.sum(t_rotors, axis=1) * (rho / RHO_REF) / vd.mass_kg
        curve_src = vd.field_sources.get("thrust_curve", "vehicle_file")
        if curve_src == "catalog_derived":
            return (
                "catalog_derived",
                a_thrust,
                f"thrust from physics-solved catalog thrust_curve ({len(pts)} points) with mass "
                f"{vd.mass_kg:g} kg (capped at grade C)",
            )
        if curve_src == "catalog_bench":
            return (
                "thrust_curve",
                a_thrust,
                f"thrust from catalog bench table ({len(pts)} points) with mass "
                f"{vd.mass_kg:g} kg",
            )
        return (
            "thrust_curve",
            a_thrust,
            f"thrust from vehicle file thrust_curve ({len(pts)} points) with mass "
            f"{vd.mass_kg:g} kg",
        )

    # 3. Joint self-fit fallback
    return (
        "self_fit",
        None,
        "thrust solved jointly from actuator_motors (no --model or thrust_curve provided; "
        "carries thrust-drag coupling uncertainty)",
    )


def _grade_vertical(
    source: str,
    vz_p95: float,
    r2: float,
    k_z: float,
    k_z_ci: tuple[float, float],
    k_z_resolved: bool,
    mu_z: float,
    mu_z_ci: tuple[float, float],
    mu_z_resolved: bool,
) -> tuple[str, str]:
    """Grade B or C (never A), or 'none' if too uncertain."""
    rels: dict[str, float] = {}
    if k_z_resolved and k_z > 0.0:
        rels["BCOEF_Z"] = (k_z_ci[1] - k_z_ci[0]) / (2.0 * k_z)
    if mu_z_resolved and mu_z > 0.0:
        rels["mu_z"] = (mu_z_ci[1] - mu_z_ci[0]) / (2.0 * mu_z)
    if not rels:
        return "none", "neither quadratic nor linear vertical drag was resolved above zero"
    worst_name = max(rels, key=rels.__getitem__)
    worst_rel = rels[worst_name]

    def _bc_ge(val: float, thr: tuple[float, float]) -> str:
        if val >= thr[0]:
            return "B"
        if val >= thr[1]:
            return "C"
        return "none"

    def _bc_le(val: float, thr: tuple[float, float]) -> str:
        if val <= thr[0]:
            return "B"
        if val <= thr[1]:
            return "C"
        return "none"

    thrust_reason = (
        "vertical drag rests on the thrust model"
        if source in ("model_file", "thrust_curve")
        else (
            "vertical drag rests on a physics-solved catalog thrust curve"
            if source == "catalog_derived"
            else "thrust and vertical drag were fitted jointly without an external thrust model"
        )
    )
    parts: dict[str, tuple[str, str]] = {
        "thrust": (
            "B" if source in ("model_file", "thrust_curve") else "C",
            thrust_reason,
        ),
        "speed": (
            _bc_ge(vz_p95, VZ_P95_GRADES),
            f"vertical airspeed reached {vz_p95:.1f} m/s (95th percentile)",
        ),
        "r2": (
            _bc_ge(r2, R2_GRADES),
            f"the fit explains {math.floor(max(r2, 0.0) * 100):.0f} % of the vertical drag signal",
        ),
        "interval": (
            _bc_le(worst_rel, INTERVAL_REL_GRADES),
            f"the 95 % interval on {worst_name} is ±{worst_rel:.0%}",
        ),
    }
    worst_score = min(LETTERS.index(letter) for letter, _ in parts.values())
    limiting = next(k for k, (letter, _) in parts.items() if LETTERS.index(letter) == worst_score)
    return LETTERS[worst_score], parts[limiting][1]


# --- main fit --------------------------------------------------------------------------------


def fit_vertical_drag(
    ctx: AnalysisContext, s: DragSamples, bootstrap: int = BOOTSTRAP
) -> VerticalDragFit:
    c_bin, u_bin, motor_ok, thr_mdl_fac = _motors_on_grid(ctx, s.t)

    wind_sub, _, _, _ = _resolve_wind(s)
    v_air_ned = s.v_ned.copy()
    if wind_sub.ndim == 2:
        v_air_ned[:, :2] -= wind_sub
    else:
        v_air_ned[:, :2] -= wind_sub[None, :]
    u_body = np.einsum("nji,nj->ni", s.r_bn, v_air_ned)
    u_xy_speed = np.hypot(u_body[:, 0], u_body[:, 1])
    w_z_all = u_body[:, 2]

    keep = motor_ok & (u_xy_speed <= MAX_HORIZ_SPEED_MS) & np.isfinite(s.f_z) & np.isfinite(w_z_all)
    idx = np.nonzero(keep)[0]
    if len(idx) < MIN_SAMPLES:
        raise NotApplicable(
            f"only {len(idx) / FIT_RATE_HZ:.1f} s of unsaturated low-horizontal-speed samples "
            f"(need at least {MIN_SAMPLES / FIT_RATE_HZ:g} s)"
        )

    w_z = w_z_all[idx]
    vz_p95 = float(np.percentile(np.abs(w_z), 95))
    vz_max = float(np.max(np.abs(w_z)))
    if vz_p95 < MIN_VZ_P95_MS or vz_max < MIN_VZ_MAX_MS:
        raise NotApplicable(
            f"vertical airspeed reached only {vz_p95:.1f} m/s (95th percentile, peak "
            f"{vz_max:.1f} m/s); climb and descend at 2 m/s or faster with low horizontal speed "
            "to measure vertical drag"
        )

    rho = s.rho[idx]
    f_z = s.f_z[idx]
    source, a_thrust_all, thrust_note = _select_thrust_source(
        ctx, c_bin, u_bin, s.rho, s.t, thr_mdl_fac
    )

    col_q = -0.5 * rho * w_z * np.abs(w_z)
    col_l = -np.sqrt(rho / RHO_REF) * w_z
    unit_w = np.ones(len(idx), dtype=np.float64)

    if source in ("model_file", "thrust_curve", "catalog_derived"):
        assert a_thrust_all is not None
        y = f_z + a_thrust_all[idx]
        design = np.column_stack([col_q, col_l, np.ones_like(w_z)])
        require_pos = False
    else:
        s_u = np.sum(u_bin[idx], axis=1)
        y = f_z
        design = np.column_stack([col_q, col_l, -s_u])
        require_pos = True

    theta, _ = _fit_columns(design, y, unit_w, require_pos)
    k_z, mu_z, third = float(theta[0]), float(theta[1]), float(theta[2])

    if source in ("model_file", "thrust_curve", "catalog_derived"):
        offset_ms2: float | None = third
        tau_per_kg: float | None = None
        drag_meas = y - third
        drag_pred = k_z * col_q + mu_z * col_l
    else:
        offset_ms2 = None
        tau_per_kg = third
        drag_meas = f_z + third * np.sum(u_bin[idx], axis=1)
        drag_pred = k_z * col_q + mu_z * col_l

    resid = drag_meas - drag_pred
    sst = float(np.sum((drag_meas - np.mean(drag_meas)) ** 2))
    r2 = 1.0 - float(np.sum(resid ** 2)) / sst if sst > 0.0 else 0.0
    rms_ms2 = math.sqrt(float(np.mean(resid ** 2)))

    if bootstrap > 0:
        weights = block_weights(s, idx, bootstrap, np.random.default_rng(SEED))
        b_kz = np.empty(bootstrap, dtype=np.float64)
        b_muz = np.empty(bootstrap, dtype=np.float64)
        for k in range(bootstrap):
            th_k, _ = _fit_columns(design, y, weights[k], require_pos)
            b_kz[k] = float(th_k[0])
            b_muz[k] = float(th_k[1])
        kz_lo, kz_hi = np.percentile(b_kz, [2.5, 97.5])
        mu_lo, mu_hi = np.percentile(b_muz, [2.5, 97.5])
        k_z_ci = (float(kz_lo), float(kz_hi))
        mu_z_ci = (float(mu_lo), float(mu_hi))
    else:
        k_z_ci = (k_z, k_z)
        mu_z_ci = (mu_z, mu_z)

    k_z_resolved = k_z > 0.0 and k_z_ci[0] > 0.0
    mu_z_resolved = mu_z > 0.0 and mu_z_ci[0] > 0.0

    grade_letter, grade_reason = _grade_vertical(
        source, vz_p95, r2, k_z, k_z_ci, k_z_resolved, mu_z, mu_z_ci, mu_z_resolved
    )
    if grade_letter == "none":
        raise NotApplicable(f"vertical drag not measured: {grade_reason}")

    max_climb = float(max(0.0, np.max(-w_z)))
    max_descent = float(max(0.0, np.max(w_z)))
    vortex_ring = bool(np.any((w_z > VORTEX_RING_DESCENT_MS) & (u_xy_speed[idx] < 2.0)))

    return VerticalDragFit(
        k_z=k_z,
        mu_z=mu_z,
        offset_ms2=offset_ms2,
        tau_per_kg=tau_per_kg,
        k_z_ci=k_z_ci,
        mu_z_ci=mu_z_ci,
        k_z_resolved=k_z_resolved,
        mu_z_resolved=mu_z_resolved,
        r2=r2,
        rms_ms2=rms_ms2,
        vz_p95=vz_p95,
        max_climb_ms=max_climb,
        max_descent_ms=max_descent,
        samples=len(idx),
        thrust_source=source,
        thrust_note=thrust_note,
        grade=grade_letter,
        grade_reason=grade_reason,
        w_z=w_z,
        drag_measured=drag_meas,
        drag_predicted=drag_pred,
        vortex_ring_descent=vortex_ring,
    )


# --- analyzer --------------------------------------------------------------------------------


def _num(value: float) -> str:
    if not math.isfinite(value):
        return str(value)
    if abs(value) >= 100.0:
        return f"{value:.0f}"
    return f"{value:#.3g}"


def _bin_curve(w_z: np.ndarray, y: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    idx = np.floor(w_z / CURVE_BIN_MS).astype(np.int64)
    bins, inv, counts = np.unique(idx, return_inverse=True, return_counts=True)
    means = np.bincount(inv, weights=y) / counts
    keep = counts >= CURVE_MIN_SAMPLES
    return (bins[keep] + 0.5) * CURVE_BIN_MS, means[keep]


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    s, why = prepare_samples(ctx)
    if s is None:
        raise NotApplicable(why)
    fit = fit_vertical_drag(ctx, s)
    window = (s.stretches[0][0], s.stretches[-1][1])

    out = AnalyzerOutput()
    parts = [f"Grade {fit.grade} ({fit.grade_reason}; {fit.thrust_note})."]

    bcoef_z: float | None = None
    vd = ctx.vehicle_data
    mass = vd.mass_kg if vd is not None else None
    area_top = vd.area_top_m2 if vd is not None else None

    if fit.k_z_resolved:
        bcoef_z = 1.0 / fit.k_z
        lo_b, hi_b = 1.0 / fit.k_z_ci[1], 1.0 / fit.k_z_ci[0]
        out.measures["drag.bcoef_z"] = bcoef_z
        b_parts = [f"BCOEF_Z {_num(bcoef_z)} kg/m² (95 %: {_num(lo_b)} to {_num(hi_b)})"]
        if mass is None:
            b_parts.append("no CdA_z or Cd_z without mass_kg")
        else:
            cda_z = mass / bcoef_z
            out.measures["drag.cda_z_m2"] = cda_z
            b_parts.append(f"CdA_z {cda_z:.3f} m² with {mass:g} kg")
            if area_top is None:
                b_parts.append("no Cd_z: vehicle file gives no reference_area_m2.top")
            else:
                cd_z = cda_z / area_top
                out.measures["drag.cd_z"] = cd_z
                b_parts.append(f"Cd_z {cd_z:.2f} on reference_area_m2.top = {area_top:g} m²")
        parts.append("; ".join(b_parts) + ".")
    else:
        hi_k = fit.k_z_ci[1]
        above = f" (above {_num(1.0 / hi_k)} kg/m²)" if hi_k > 0.0 else ""
        parts.append(f"Quadratic vertical drag BCOEF_Z not resolved at the speeds flown{above}.")

    if fit.mu_z_resolved:
        out.measures["drag.mu_z"] = fit.mu_z
        parts.append(
            f"Linear vertical drag mu_z {_num(fit.mu_z)} 1/s "
            f"(95 %: {_num(fit.mu_z_ci[0])} to {_num(fit.mu_z_ci[1])})."
        )
    else:
        parts.append("Linear vertical drag mu_z not resolved separately from quadratic drag.")

    parts.append(
        f"Fitted over {fit.samples / FIT_RATE_HZ:.0f} s of axial flight "
        f"(climb up to {fit.max_climb_ms:.1f} m/s, descent up to {fit.max_descent_ms:.1f} m/s): "
        f"R² {fit.r2:.2f}, residual {fit.rms_ms2:.2f} m/s²."
    )
    if fit.offset_ms2 is not None and abs(fit.offset_ms2) > OFFSET_WARN_MS2:
        parts.append(
            f"Static thrust/accel offset {fit.offset_ms2:+.2f} m/s²: check mass_kg or the thrust "
            "model calibration."
        )
    if fit.vortex_ring_descent:
        parts.append(
            f"Axial descent exceeded {VORTEX_RING_DESCENT_MS:g} m/s, where rotor-wake / "
            "vortex-ring turbulence can increase vertical drag scatter."
        )

    out.measures["drag.vertical_grade"] = float(LETTERS.index(fit.grade))

    plot_id: str | None = None
    signals: list[str] = []
    centres, binned = _bin_curve(fit.w_z, fit.drag_measured)
    if len(centres):
        _, fitted = _bin_curve(fit.w_z, fit.drag_predicted)
        refs = ["derived:drag.vertical.binned", "derived:drag.vertical.fitted"]
        out.derived["drag.vertical.binned"] = Signal(refs[0], centres, binned, "m/s^2")
        out.derived["drag.vertical.fitted"] = Signal(refs[1], centres, fitted, "m/s^2")
        out.plots.append(
            PlotSpec(
                "drag.vertical",
                "drag",
                "Vertical drag",
                [
                    PlotPanel(
                        "body z drag [m/s^2]",
                        refs,
                        ["measured (binned)", "fitted"],
                        x="airspeed",
                    )
                ],
                window,
            )
        )
        plot_id = "drag.vertical"
        signals = refs

    f_measures = {"drag.bcoef_z": 1.0} if bcoef_z is not None else {"drag.vertical_grade": 1.0}
    out.findings.append(
        Finding(
            id="drag.vertical",
            job="drag",
            level="info",
            title="Vertical drag",
            detail=" ".join(parts),
            value=bcoef_z,
            unit="kg/m²",
            limit=None,
            limit_kind=None,
            window=window,
            signals=signals,
            plot=plot_id,
            measures=f_measures,
        )
    )
    return out


def _flight(name: str, unit: str, description: str) -> MeasureInfo:
    return MeasureInfo(name, unit, description, selection="flight")


MEASURES = (
    _flight("drag.bcoef_z", "kg/m^2", "Ballistic coefficient along body z (vertical drag)"),
    _flight("drag.mu_z", "1/s", "Linear vertical drag coefficient along body z"),
    _flight("drag.cda_z_m2", "m^2", "Vertical drag area: mass over BCOEF_Z"),
    _flight("drag.cd_z", "", "Vertical drag coefficient on reference_area_m2.top"),
    _flight("drag.vertical_grade", "", "Grade of the vertical drag fit: 2 = B, 1 = C"),
)

ANALYZER = Analyzer("vertical_drag", "drag", ("multicopter",), CANONICALS, run, MEASURES)
