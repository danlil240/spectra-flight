"""Multicopter electric power curve against airspeed in steady, level flight.

Fits a smooth actuator-disk / momentum-theory power curve to steady, level, in-air stretches:

    P(V) = P_0 + P_i * phi(V / v_h) + c_3 * V^3
    phi(x) = sqrt(sqrt(1 + x^4 / 4) - x^2 / 2)

with P_0, P_i, c_3 >= 0. At V = 0, phi(0) = 1 so P(0) = P_0 + P_i is hover power; translational
lift lowers induced power P_i * phi(V / v_h) as speed increases, creating a power minimum at the
best-endurance speed V_be, before parasitic drag c_3 * V^3 dominates and sets the best-range
speed V_br (minimum P(V) / V, tangent from the origin).

v_h is computed from disk loading when mass_kg, prop_diameter_m and rotor count are known, and
otherwise found by bounded 1D variable projection. Wind comes from autopilot airspeed fusion or
a quick drag fit when separated; otherwise speeds are flagged as ground speeds and the grade is
capped at C. Unresolved speeds (whose true minimum lies above the highest speed flown) are
reported honestly rather than extrapolated.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize_scalar

from ... import topic_map
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal, parse_ref
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from .fit import block_weights, fit_drag
from .grade import LETTERS
from .samples import FIT_RATE_HZ, GAP_S, DragSamples, _bin_of, prepare_samples
from .tilt import MAX_CLIMB_MS, _kinematic_acceleration

G = 9.80665  # m/s^2
BATTERY_MIN_VALID_V = 2.0  # V, matches summary/flight.py
MAX_ACCEL_MS2 = 0.4  # m/s^2, steady horizontal/vertical acceleration bound
BIN_MS = 0.5  # m/s, speed bin width
BIN_MIN_SAMPLES = 15  # 1.5 s per speed bin
MIN_STEADY_SAMPLES = 150  # 15 s of steady level flight with valid power
MIN_BINS = 5  # distinct filled speed bins
MIN_SPEED_SPAN_MS = 3.0  # m/s across filled bin centres
HOVER_EXTRAP_MS = 2.5  # m/s, note extrapolation if lowest filled bin exceeds this
ENERGY_MIN_SPEED_MS = 1.0  # m/s, avoid 1/V blow-up near hover on Wh/km curve

VH_BOUNDS_MS = (2.0, 20.0)  # m/s, physical hover induced-velocity range when geometry is unknown
VH_GRID_POINTS = 25  # grid points for variable projection / bootstrap
BOOTSTRAP = 200
SEED = 0

SPEED_SPAN_GRADES = (8.0, 5.0, MIN_SPEED_SPAN_MS)  # m/s for A, B, C
R2_GRADES = (0.80, 0.60, 0.30)  # R^2 for A, B, C
INTERVAL_REL_GRADES = (0.15, 0.30, 0.60)  # relative 95 % half-width for A, B, C

# Active-set faces for 3-variable NNLS (P_0, P_i, c_3 >= 0), excluding all-zero.
_FACES = tuple(
    np.array([bool(m & 1), bool(m & 2), bool(m & 4)])
    for m in range(1, 8)
)

CANONICALS = tuple(dict.fromkeys((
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
    "battery.current",
)))


@dataclass(frozen=True, eq=False)
class PowerFit:
    p0: float  # W, profile + avionics constant power
    pi: float  # W, hover induced power component
    c3: float  # W / (m/s)^3, parasitic drag power factor
    vh: float  # m/s, hover induced velocity scale
    vh_source: str  # "disk_loading" | "fitted"
    hover_w: float
    hover_ci: tuple[float, float]
    v_be: float | None  # m/s, None when minimum lies above v_max
    v_be_ci: tuple[float, float] | None
    p_be: float | None  # W
    v_br: float | None  # m/s, None when tangent lies above v_max
    v_br_ci: tuple[float, float] | None
    e_br_wh_km: float | None  # Wh/km
    r2: float
    rms_w: float
    v_min: float  # lowest filled bin centre, m/s
    v_max: float  # highest filled bin centre, m/s
    bin_v: np.ndarray  # filled bin centres, m/s
    bin_p: np.ndarray  # mean power per bin, W
    samples: int
    n_packs: int
    speed_source: str  # "autopilot" | "solved" | "ground"
    wind_changing: bool
    wind_ne: np.ndarray  # (2,) m/s
    grade: str  # "A" | "B" | "C"
    grade_reason: str


# --- momentum-theory curve math --------------------------------------------------------------


def induced_factor(speed: np.ndarray, vh: float) -> np.ndarray:
    """Glauert forward-flight induced-velocity ratio phi(V / v_h) in (0, 1]."""
    x2 = (np.asarray(speed, dtype=np.float64) / vh) ** 2
    return np.sqrt(np.maximum(np.sqrt(1.0 + 0.25 * x2 * x2) - 0.5 * x2, 0.0))


def eval_power(speed: np.ndarray, p0: float, pi: float, c3: float, vh: float) -> np.ndarray:
    v = np.asarray(speed, dtype=np.float64)
    return p0 + pi * induced_factor(v, vh) + c3 * (v ** 3)


def _dpower_dv(v: float, pi: float, c3: float, vh: float) -> float:
    """Exact derivative dP/dV = -pi*(v/vh^2)*phi(v/vh)/(2*sqrt(1+(v/vh)^4/4)) + 3*c3*v^2."""
    x = v / vh
    x2 = x * x
    r = math.sqrt(1.0 + 0.25 * x2 * x2)
    phi = math.sqrt(max(r - 0.5 * x2, 0.0))
    return -pi * (x * phi) / (2.0 * vh * r) + 3.0 * c3 * v * v


def _bisect_root(fn, lo: float, hi: float, steps: int = 60) -> float:
    f_lo = fn(lo)
    for _ in range(steps):
        mid = 0.5 * (lo + hi)
        if (fn(mid) >= 0.0) == (f_lo >= 0.0):
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def key_speeds(
    p0: float, pi: float, c3: float, vh: float, v_max: float
) -> tuple[float | None, float | None]:
    """Best-endurance speed V_be and best-range speed V_br within [0, v_max], or None if above."""
    if v_max <= 0.0:
        return None, None

    # Best endurance: argmin P(v) on [0, v_max].
    if pi <= 1e-12:
        v_be: float | None = 0.0
    elif c3 <= 1e-12 or _dpower_dv(v_max, pi, c3, vh) < 0.0:
        v_be = None
    else:
        # P'(v) < 0 near 0+ and >= 0 at v_max; unique root in (0, v_max].
        v_be = _bisect_root(lambda v: _dpower_dv(v, pi, c3, vh), 1e-9, v_max)

    # Best range: argmin P(v) / v on (0, v_max] <=> v P'(v) - P(v) = 0.
    def g(v: float) -> float:
        p = float(eval_power(v, p0, pi, c3, vh))
        return v * _dpower_dv(v, pi, c3, vh) - p

    if c3 <= 1e-12 or g(v_max) < 0.0:
        v_br: float | None = None
    else:
        v_br = _bisect_root(g, 1e-9, v_max)
    return v_be, v_br


def _solve_nnls_3(gram: np.ndarray, rhs: np.ndarray, yy: float) -> tuple[np.ndarray, float]:
    """Exact 3-variable non-negative least squares from normal equations G theta = h."""
    best_theta = np.zeros(3, dtype=np.float64)
    best_ssr = yy
    for face in _FACES:
        idx = np.flatnonzero(face)
        g_sub = gram[np.ix_(idx, idx)]
        h_sub = rhs[idx]
        try:
            sol = np.linalg.solve(g_sub, h_sub)
        except np.linalg.LinAlgError:
            continue
        if np.any(sol < -1e-12) or not np.all(np.isfinite(sol)):
            continue
        sol = np.maximum(sol, 0.0)
        ssr = float(yy - 2.0 * np.dot(sol, h_sub) + sol @ g_sub @ sol)
        if ssr < best_ssr:
            best_ssr = ssr
            best_theta = np.zeros(3, dtype=np.float64)
            best_theta[idx] = sol
    return best_theta, max(best_ssr, 0.0)


def _fit_for_vh(
    v: np.ndarray, p: np.ndarray, w: np.ndarray, vh: float
) -> tuple[np.ndarray, float]:
    phi = induced_factor(v, vh)
    a = np.column_stack([np.ones_like(v), phi, v ** 3])
    aw = a * w[:, None]
    gram = a.T @ aw
    rhs = aw.T @ p
    yy = float(np.dot(w, p * p))
    return _solve_nnls_3(gram, rhs, yy)


def _disk_loading_vh(ctx: AnalysisContext, rho_mean: float) -> float | None:
    """Hover induced velocity v_h = sqrt(m g / (2 rho N A_disk)) when geometry and mass exist."""
    vd = ctx.vehicle_data
    if vd is None or vd.mass_kg is None or vd.prop_diameter_m is None:
        return None
    n_rotors = vd.rotor_count
    if n_rotors is None:
        raw = ctx.log.params.get("CA_ROTOR_COUNT")
        if raw is not None and raw >= 1:
            n_rotors = int(round(raw))
    if not n_rotors or n_rotors < 1:
        return None
    area_total = n_rotors * math.pi * (0.5 * vd.prop_diameter_m) ** 2
    vh = math.sqrt((vd.mass_kg * G) / (2.0 * rho_mean * area_total))
    if VH_BOUNDS_MS[0] * 0.5 <= vh <= VH_BOUNDS_MS[1] * 2.0:
        return vh
    return None


def _fit_curve_weighted(
    v: np.ndarray, p: np.ndarray, w: np.ndarray, fixed_vh: float | None
) -> tuple[float, float, float, float, float]:
    """Fit (p0, pi, c3, vh, ssr) on weighted samples."""
    if fixed_vh is not None:
        theta, ssr = _fit_for_vh(v, p, w, fixed_vh)
        return float(theta[0]), float(theta[1]), float(theta[2]), fixed_vh, ssr

    grid = np.geomspace(VH_BOUNDS_MS[0], VH_BOUNDS_MS[1], VH_GRID_POINTS)
    best_vh = float(grid[0])
    best_ssr = math.inf
    for vh in grid:
        _, ssr = _fit_for_vh(v, p, w, float(vh))
        if ssr < best_ssr:
            best_ssr = ssr
            best_vh = float(vh)
    # Refine around best grid point
    i = int(np.argmin(np.abs(grid - best_vh)))
    lo = float(grid[max(0, i - 1)])
    hi = float(grid[min(len(grid) - 1, i + 1)])
    res = minimize_scalar(
        lambda x: _fit_for_vh(v, p, w, float(x))[1],
        bounds=(lo, hi),
        method="bounded",
        options={"xatol": 1e-2, "maxiter": 40},
    )
    vh = float(res.x) if res.success and math.isfinite(res.x) else best_vh
    theta, ssr = _fit_for_vh(v, p, w, vh)
    return float(theta[0]), float(theta[1]), float(theta[2]), vh, ssr


# --- battery power extraction ----------------------------------------------------------------


def _pack_power_on_grid(
    v_sig: Signal, i_sig: Signal, t_grid: np.ndarray
) -> np.ndarray | None:
    """One battery pack's electrical power [W] mapped onto `t_grid`, NaN outside valid spans.

    Returns None when the pack has no finite positive voltage (> BATTERY_MIN_VALID_V) and
    positive current (> 0 A) — rejecting unconnected packs and simulators such as SIH (-1 A).
    """
    ti = np.asarray(i_sig.t, dtype=np.float64)
    iy = np.asarray(i_sig.y, dtype=np.float64)
    tv = np.asarray(v_sig.t, dtype=np.float64)
    vy = np.asarray(v_sig.y, dtype=np.float64)

    ok_i = np.isfinite(ti) & np.isfinite(iy) & (iy > 0.0)
    ok_v = np.isfinite(tv) & np.isfinite(vy) & (vy > BATTERY_MIN_VALID_V)
    if not ok_i.any() or not ok_v.any():
        return None
    ti, iy = ti[ok_i], iy[ok_i]
    tv, vy = tv[ok_v], vy[ok_v]

    # Sort and deduplicate
    oi = np.argsort(ti, kind="stable")
    ti, iy = ti[oi], iy[oi]
    ki = np.append(ti[1:] != ti[:-1], True)
    ti, iy = ti[ki], iy[ki]

    ov = np.argsort(tv, kind="stable")
    tv, vy = tv[ov], vy[ov]
    kv = np.append(tv[1:] != tv[:-1], True)
    tv, vy = tv[kv], vy[kv]

    if len(ti) < 2 or len(tv) < 2:
        return None

    # Interpolate voltage onto current timestamps (strictly inside voltage time span)
    in_v = (ti >= tv[0]) & (ti <= tv[-1])
    if not in_v.any():
        return None
    ti = ti[in_v]
    iy = iy[in_v]
    vi = np.interp(ti, tv, vy)
    p_raw = vi * iy

    dt_med = float(np.median(np.diff(ti))) if len(ti) > 1 else 1.0
    bin_s = 1.0 / FIT_RATE_HZ
    out = np.full(len(t_grid), np.nan, dtype=np.float64)

    if dt_med <= bin_s * 1.1:
        # Fast battery logging: average samples within each 10 Hz bin
        lo = t_grid - 0.5 * bin_s
        hi = t_grid + 0.5 * bin_s
        idx, inside = _bin_of(ti, lo, hi)
        counts = np.bincount(idx[inside], minlength=len(t_grid))
        sums = np.bincount(idx[inside], weights=p_raw[inside], minlength=len(t_grid))
        has = counts > 0
        out[has] = sums[has] / counts[has]
    else:
        # Slow battery logging (e.g. 1-5 Hz): linearly interpolate while masking gaps
        gap_thr = max(2.0, 2.5 * dt_med, GAP_S)
        in_span = (t_grid >= ti[0]) & (t_grid <= ti[-1])
        gap = np.zeros(len(t_grid), dtype=bool)
        for k in np.nonzero(np.diff(ti) > gap_thr)[0]:
            gap |= (t_grid > ti[k]) & (t_grid < ti[k + 1])
        valid = in_span & ~gap
        if valid.any():
            out[valid] = np.interp(t_grid[valid], ti, p_raw)
    return out


def _total_power(ctx: AnalysisContext, t_grid: np.ndarray) -> tuple[np.ndarray | None, int]:
    """Total electrical power [W] summed across all connected valid battery packs."""
    log = ctx.log
    volts = {parse_ref(r)[2]: log.signal(r) for r in topic_map.resolve_all(log, "battery.voltage")}
    currs = {parse_ref(r)[2]: log.signal(r) for r in topic_map.resolve_all(log, "battery.current")}

    packs: list[np.ndarray] = []
    for inst in sorted(set(volts) & set(currs)):
        arr = _pack_power_on_grid(volts[inst], currs[inst], t_grid)
        if arr is not None and np.isfinite(arr).any():
            packs.append(arr)
    if not packs:
        return None, 0
    stacked = np.stack(packs, axis=1)
    # Require all valid packs to report finite positive power at a sample so multi-pack power
    # is never undercounted.
    ok = np.all(np.isfinite(stacked) & (stacked > 0.0), axis=1)
    total = np.full(len(t_grid), np.nan, dtype=np.float64)
    total[ok] = stacked[ok].sum(axis=1)
    return total, len(packs)


# --- wind & binning --------------------------------------------------------------------------


def _resolve_wind(s: DragSamples) -> tuple[np.ndarray, str, bool, np.ndarray]:
    """Return (wind_for_subtraction, speed_source, wind_changing, mean_wind_ne)."""
    if s.wind_fusion == "airspeed" and s.autopilot_wind is not None:
        ok = np.all(np.isfinite(s.autopilot_wind), axis=1)
        if ok.all():
            return s.autopilot_wind, "autopilot", False, s.autopilot_wind.mean(axis=0)
    quick = fit_drag(s, bootstrap=0)
    if (
        quick.wind_mode == "solved"
        and quick.wind_ne is not None
        and quick.r2 >= 0.3
        and float(min(quick.airspeed_p95)) >= 3.0
    ):
        return quick.wind_ne, "solved", quick.wind_changing, quick.wind_ne
    return np.zeros(2, dtype=np.float64), "ground", False, np.zeros(2, dtype=np.float64)


def _bin_power(speed: np.ndarray, power: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    idx = np.floor(speed / BIN_MS).astype(np.int64)
    bins, inv, counts = np.unique(idx, return_inverse=True, return_counts=True)
    means = np.bincount(inv, weights=power) / counts
    keep = counts >= BIN_MIN_SAMPLES
    return (bins[keep] + 0.5) * BIN_MS, means[keep]


# --- grading ---------------------------------------------------------------------------------


def _at_least(val: float, thresholds: tuple[float, float, float]) -> str:
    for letter, thr in zip(("A", "B", "C"), thresholds, strict=True):
        if val >= thr:
            return letter
    return "none"


def _at_most(val: float, thresholds: tuple[float, float, float]) -> str:
    for letter, thr in zip(("A", "B", "C"), thresholds, strict=True):
        if val <= thr:
            return letter
    return "none"


def _grade_power(
    speed_span: float,
    speed_source: str,
    wind_changing: bool,
    r2: float,
    hover_w: float,
    hover_ci: tuple[float, float],
) -> tuple[str, str]:
    rel_hw = (hover_ci[1] - hover_ci[0]) / (2.0 * hover_w) if hover_w > 0.0 else math.inf

    parts: dict[str, tuple[str, str]] = {}
    parts["speed"] = (
        _at_least(speed_span, SPEED_SPAN_GRADES),
        f"steady speed span was {speed_span:.1f} m/s",
    )
    if speed_source == "ground":
        parts["wind"] = ("C", "wind was not solved, so speeds are ground speeds")
    elif wind_changing:
        parts["wind"] = ("B", "the wind was changing over the flight")
    else:
        parts["wind"] = ("A", f"airspeed used {speed_source} wind")
    parts["r2"] = (
        _at_least(r2, R2_GRADES),
        f"the curve explains {math.floor(max(r2, 0.0) * 100):.0f} % of the power variance",
    )
    parts["interval"] = (
        _at_most(rel_hw, INTERVAL_REL_GRADES),
        f"the 95 % hover-power interval is ±{rel_hw:.0%}",
    )

    worst_score = min(LETTERS.index(letter) for letter, _ in parts.values())
    limiting = next(k for k, (letter, _) in parts.items() if LETTERS.index(letter) == worst_score)
    return LETTERS[worst_score], parts[limiting][1]


# --- fitting entry point ---------------------------------------------------------------------


def fit_power_curve(
    ctx: AnalysisContext, s: DragSamples, bootstrap: int = BOOTSTRAP
) -> PowerFit:
    """Fit the multicopter power curve on steady, level, in-air stretches."""
    power_all, n_packs = _total_power(ctx, s.t)
    if power_all is None:
        raise NotApplicable(
            "no valid battery current logged (e.g. simulator without current sensor)"
        )

    accel = _kinematic_acceleration(s)
    with np.errstate(invalid="ignore"):
        steady = (
            (accel < MAX_ACCEL_MS2)
            & (np.abs(s.v_ned[:, 2]) < MAX_CLIMB_MS)
            & np.isfinite(power_all)
            & (power_all > 0.0)
        )
    idx = np.nonzero(steady)[0]
    if len(idx) < MIN_STEADY_SAMPLES:
        raise NotApplicable(
            f"only {len(idx) / FIT_RATE_HZ:.1f} s of steady level flight with valid power "
            f"(need at least {MIN_STEADY_SAMPLES / FIT_RATE_HZ:g} s)"
        )

    wind_sub, speed_source, wind_changing, wind_ne = _resolve_wind(s)
    w_at = wind_sub[idx] if wind_sub.ndim == 2 else wind_sub
    v_rel = s.v_ned[idx, :2] - w_at
    speed = np.hypot(v_rel[:, 0], v_rel[:, 1])
    power = power_all[idx]

    bin_v, bin_p = _bin_power(speed, power)
    if len(bin_v) < MIN_BINS:
        raise NotApplicable(
            f"only {len(bin_v)} filled steady speed bins of {BIN_MS:g} m/s "
            f"(need at least {MIN_BINS} bins across a speed sweep)"
        )
    v_min, v_max = float(bin_v[0]), float(bin_v[-1])
    speed_span = v_max - v_min
    if speed_span < MIN_SPEED_SPAN_MS:
        raise NotApplicable(
            f"steady level speed span was only {speed_span:.1f} m/s "
            f"(need at least {MIN_SPEED_SPAN_MS:g} m/s to fit a power curve)"
        )

    fixed_vh = _disk_loading_vh(ctx, float(np.mean(s.rho[idx])))
    vh_source = "disk_loading" if fixed_vh is not None else "fitted"
    unit_w = np.ones(len(speed), dtype=np.float64)
    p0, pi, c3, vh, ssr = _fit_curve_weighted(speed, power, unit_w, fixed_vh)

    sst = float(np.sum((power - np.mean(power)) ** 2))
    r2 = 1.0 - ssr / sst if sst > 0.0 else 0.0
    rms_w = math.sqrt(ssr / len(speed))
    if r2 < R2_GRADES[2]:
        raise NotApplicable(
            f"power curve fit explained only {math.floor(max(r2, 0.0) * 100):.0f} % of the power "
            f"variance (R² {r2:.2f} < {R2_GRADES[2]:g})"
        )

    hover_w = p0 + pi
    v_be, v_br = key_speeds(p0, pi, c3, vh, v_max)
    p_be = float(eval_power(v_be, p0, pi, c3, vh)) if v_be is not None else None
    e_br = (
        float(eval_power(v_br, p0, pi, c3, vh)) / (3.6 * v_br)
        if v_br is not None and v_br > 0.0
        else None
    )

    # Moving-block bootstrap for 95 % intervals
    if bootstrap > 0:
        weights = block_weights(s, idx, bootstrap, np.random.default_rng(SEED))
        b_hover = np.empty(bootstrap, dtype=np.float64)
        b_vbe: list[float] = []
        b_vbr: list[float] = []
        # Keep vh fixed to the point estimate during bootstrap when disk-loading is known, or
        # re-search coarsely on a small neighbourhood when fitted so runtime stays < 50 ms.
        vh_grid = (
            None
            if fixed_vh is not None
            else np.geomspace(
                max(VH_BOUNDS_MS[0], vh * 0.6), min(VH_BOUNDS_MS[1], vh * 1.6), 9
            )
        )
        for k in range(bootstrap):
            wk = weights[k]
            if vh_grid is None:
                th, _ = _fit_for_vh(speed, power, wk, vh)
                vh_k = vh
            else:
                best_th, best_s, vh_k = np.zeros(3), math.inf, vh
                for cand in vh_grid:
                    th_c, s_c = _fit_for_vh(speed, power, wk, float(cand))
                    if s_c < best_s:
                        best_s, best_th, vh_k = s_c, th_c, float(cand)
                th = best_th
            b_hover[k] = float(th[0] + th[1])
            be_k, br_k = key_speeds(float(th[0]), float(th[1]), float(th[2]), vh_k, v_max)
            if be_k is not None:
                b_vbe.append(be_k)
            if br_k is not None:
                b_vbr.append(br_k)
        h_lo, h_hi = np.percentile(b_hover, [2.5, 97.5])
        hover_ci = (float(h_lo), float(h_hi))
        v_be_ci = (
            tuple(float(x) for x in np.percentile(b_vbe, [2.5, 97.5]))
            if v_be is not None and len(b_vbe) >= max(10, bootstrap // 4)
            else None
        )
        v_br_ci = (
            tuple(float(x) for x in np.percentile(b_vbr, [2.5, 97.5]))
            if v_br is not None and len(b_vbr) >= max(10, bootstrap // 4)
            else None
        )
    else:
        hover_ci = (hover_w, hover_w)
        v_be_ci = None if v_be is None else (v_be, v_be)
        v_br_ci = None if v_br is None else (v_br, v_br)

    grade_letter, grade_reason = _grade_power(
        speed_span, speed_source, wind_changing, r2, hover_w, hover_ci
    )
    if grade_letter == "none":
        raise NotApplicable(f"power curve could not be graded: {grade_reason}")

    return PowerFit(
        p0=p0,
        pi=pi,
        c3=c3,
        vh=vh,
        vh_source=vh_source,
        hover_w=hover_w,
        hover_ci=hover_ci,
        v_be=v_be,
        v_be_ci=v_be_ci,
        p_be=p_be,
        v_br=v_br,
        v_br_ci=v_br_ci,
        e_br_wh_km=e_br,
        r2=r2,
        rms_w=rms_w,
        v_min=v_min,
        v_max=v_max,
        bin_v=bin_v,
        bin_p=bin_p,
        samples=len(idx),
        n_packs=n_packs,
        speed_source=speed_source,
        wind_changing=wind_changing,
        wind_ne=wind_ne,
        grade=grade_letter,
        grade_reason=grade_reason,
    )


# --- analyzer --------------------------------------------------------------------------------


def _ci_text(ci: tuple[float, float] | None, decimals: int = 1) -> str:
    if ci is None or not all(math.isfinite(x) for x in ci):
        return ""
    return f" (95 %: {ci[0]:.{decimals}f} to {ci[1]:.{decimals}f})"


def _detail(fit: PowerFit) -> str:
    speed_word = "ground speed" if fit.speed_source == "ground" else "airspeed"
    parts = [f"Grade {fit.grade}" + (f" ({fit.grade_reason})." if fit.grade != "A" else ".")]
    if fit.speed_source == "ground":
        parts.append(
            "Wind was not solved, so all speeds are horizontal ground speeds rather than airspeeds."
        )
    elif fit.speed_source == "autopilot":
        parts.append("Speeds use the autopilot's airspeed-fused wind.")
    else:
        w = float(math.hypot(*fit.wind_ne))
        suffix = " (changing over the flight)" if fit.wind_changing else ""
        parts.append(f"Airspeeds use the solved {w:.1f} m/s wind{suffix}.")

    hover_note = (
        f" (extrapolated below {fit.v_min:.1f} m/s)"
        if fit.v_min > HOVER_EXTRAP_MS
        else ""
    )
    parts.append(
        f"Hover power {fit.hover_w:.0f} W{_ci_text(fit.hover_ci, 0)}{hover_note}."
    )

    if fit.v_be is not None and fit.p_be is not None:
        parts.append(
            f"Best endurance at {fit.v_be:.1f} m/s {speed_word}{_ci_text(fit.v_be_ci, 1)} "
            f"({fit.p_be:.0f} W)."
        )
    else:
        parts.append(
            f"Best-endurance speed lies above the speeds flown (> {fit.v_max:.1f} m/s)."
        )

    if fit.v_br is not None and fit.e_br_wh_km is not None:
        parts.append(
            f"Best range at {fit.v_br:.1f} m/s {speed_word}{_ci_text(fit.v_br_ci, 1)} "
            f"({fit.e_br_wh_km:.1f} Wh/km)."
        )
    else:
        parts.append(
            f"Best-range speed lies above the speeds flown (> {fit.v_max:.1f} m/s)."
        )

    pack_text = f"{fit.n_packs} battery pack" + ("" if fit.n_packs == 1 else "s")
    vh_text = (
        f"disk-loading v_h {fit.vh:.1f} m/s"
        if fit.vh_source == "disk_loading"
        else f"fitted v_h {fit.vh:.1f} m/s"
    )
    parts.append(
        f"Momentum-theory fit ({vh_text}, {pack_text}) over {fit.samples / FIT_RATE_HZ:.0f} s "
        f"of steady level flight ({fit.v_min:.1f}–{fit.v_max:.1f} m/s): "
        f"R² {fit.r2:.2f}, residual {fit.rms_w:.1f} W."
    )
    return " ".join(parts)


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    s, why = prepare_samples(ctx)
    if s is None:
        raise NotApplicable(why)
    fit = fit_power_curve(ctx, s)
    window = (s.stretches[0][0], s.stretches[-1][1])

    out = AnalyzerOutput()
    v_curve = np.linspace(0.0, fit.v_max, 80)
    p_curve = eval_power(v_curve, fit.p0, fit.pi, fit.c3, fit.vh)

    out.derived["drag.power.binned"] = Signal(
        "derived:drag.power.binned", fit.bin_v, fit.bin_p, "W"
    )
    out.derived["drag.power.fitted"] = Signal(
        "derived:drag.power.fitted", v_curve, p_curve, "W"
    )
    panels = [
        PlotPanel(
            "electrical power [W]",
            ["derived:drag.power.binned", "derived:drag.power.fitted"],
            ["measured (binned)", "fitted"],
            x="airspeed",
        )
    ]

    keep_e = fit.bin_v >= ENERGY_MIN_SPEED_MS
    if keep_e.any():
        v_e_bin = fit.bin_v[keep_e]
        e_bin = fit.bin_p[keep_e] / (3.6 * v_e_bin)
        v_e_fit = np.linspace(max(ENERGY_MIN_SPEED_MS, float(v_e_bin[0])), fit.v_max, 60)
        e_fit = eval_power(v_e_fit, fit.p0, fit.pi, fit.c3, fit.vh) / (3.6 * v_e_fit)
        out.derived["drag.energy_per_km.binned"] = Signal(
            "derived:drag.energy_per_km.binned", v_e_bin, e_bin, "Wh/km"
        )
        out.derived["drag.energy_per_km.fitted"] = Signal(
            "derived:drag.energy_per_km.fitted", v_e_fit, e_fit, "Wh/km"
        )
        panels.append(
            PlotPanel(
                "specific energy [Wh/km]",
                ["derived:drag.energy_per_km.binned", "derived:drag.energy_per_km.fitted"],
                ["measured (binned)", "fitted"],
                x="airspeed",
            )
        )

    out.plots.append(PlotSpec("drag.power_curve", "drag", "Power curve", panels, window))

    out.measures["drag.power_hover_w"] = fit.hover_w
    if fit.v_be is not None and fit.p_be is not None:
        out.measures["drag.speed_best_endurance_ms"] = fit.v_be
        out.measures["drag.power_best_endurance_w"] = fit.p_be
    if fit.v_br is not None and fit.e_br_wh_km is not None:
        out.measures["drag.speed_best_range_ms"] = fit.v_br
        out.measures["drag.energy_best_range_wh_km"] = fit.e_br_wh_km

    out.findings.append(
        Finding(
            id="drag.power_curve",
            job="drag",
            level="info",
            title="Power curve",
            detail=_detail(fit),
            value=fit.hover_w,
            unit="W",
            limit=None,
            limit_kind=None,
            window=window,
            signals=["derived:drag.power.binned", "derived:drag.power.fitted"],
            plot="drag.power_curve",
            measures={"drag.power_hover_w": 1.0},
        )
    )
    return out


def _flight(name: str, unit: str, description: str) -> MeasureInfo:
    return MeasureInfo(name, unit, description, selection="flight")


MEASURES = (
    _flight("drag.power_hover_w", "W", "Hover electrical power from the power curve fit"),
    _flight(
        "drag.speed_best_endurance_ms",
        "m/s",
        "Airspeed (or ground speed) for minimum electrical power (best endurance)",
    ),
    _flight(
        "drag.power_best_endurance_w",
        "W",
        "Minimum electrical power at the best-endurance speed",
    ),
    _flight(
        "drag.speed_best_range_ms",
        "m/s",
        "Airspeed (or ground speed) for minimum energy per distance (best range)",
    ),
    _flight(
        "drag.energy_best_range_wh_km",
        "Wh/km",
        "Minimum energy per kilometre at the best-range speed",
    ),
)

ANALYZER = Analyzer("power_curve", "drag", ("multicopter",), CANONICALS, run, MEASURES)
