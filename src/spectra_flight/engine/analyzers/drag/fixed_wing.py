"""Fixed-wing drag and aerodynamics: glide ratio, speed polar, and parabolic drag polar.

From unpowered (throttle-cut) glides — with zero vehicle-file data — fits the sea-level
equivalent speed polar:

    v_sink,e(V_e) = a * V_e^3 + b / V_e

using total-energy sink rate v_sink,eq = -(hdot + V * Vdot / g), giving max glide ratio
(L/D)_max, best glide speed V_bg, minimum sink speed V_ms, and minimum sink rate.

When `vehicle.yaml` supplies `mass_kg` and `wing.area_m2` (and optionally `wing.span_m`),
converts the exact same fit into zero-lift drag C_D0, induced drag factor k, and Oswald
efficiency factor e (C_D = C_D0 + k * C_L^2). Powered segments are only used as a
lower-confidence fallback (capped at grade C) when a thrust curve and mass are supplied.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import nnls
from scipy.signal import butter, sosfiltfilt

from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo
from ..tuning.attitude import quat_to_euler
from ..tuning.loops import split_spans
from .samples import _quaternion_at, stacked

G = 9.80665
RHO_SEA_LEVEL = 1.225

THROTTLE_GLIDE_MAX = 0.05  # normalized actuator_motors.control[0] at or below this = throttle off
BANK_MAX_DEG = 15.0  # exclude steep turns from straight-glide polar
ALT_MIN_M = 10.0  # stay above ground effect
AIRSPEED_MIN_M_S = 5.0
MIN_STRETCH_S = 2.0  # minimum contiguous glide stretch before edge trim
EDGE_TRIM_S = 0.5  # ignore prop spin-down and glide entry/exit transients
SMOOTH_CUTOFF_HZ = 0.8  # gentle low-pass on airspeed before differentiating Vdot
MIN_SINK_M_S = 0.05  # drop updrafts / negative sink
MAX_SINK_M_S = 15.0
BIN_WIDTH_M_S = 1.0
BIN_MIN_SAMPLES = 5
BOOTSTRAP_DRAWS = 50
BLOCK_S = 1.0

WHAT_TO_FLY = (
    "To measure fixed-wing glide ratio and drag polar, climb above 50 m on a calm day, "
    "cut throttle, and fly steady straight glides (bank < 15 deg) across at least three "
    "airspeeds from near minimum speed to cruise."
)

CANONICALS = (
    "air.true_airspeed",
    "air.indicated_airspeed",
    "air.rho",
    "velocity.z",
    "position.z",
    "tecs.height_rate",
    *(f"motors.output{i}" for i in range(12)),
    *(f"attitude.q{i}" for i in range(4)),
)


@dataclass(frozen=True)
class GlideSamples:
    t: np.ndarray
    v_e: np.ndarray  # sea-level equivalent airspeed [m/s]
    sink_e: np.ndarray  # sea-level equivalent total-energy sink rate [m/s]
    rho_mean: float
    rho_source: str  # "logged" | "isa_default"
    powered: bool
    pure_glider: bool
    duration_s: float
    stretches: list[Span]


@dataclass(frozen=True)
class PolarFit:
    a: float  # parasitic term in v_sink,e = a*V_e^3 + b/V_e
    b: float  # induced term
    ld_max: float
    v_bg: float  # best glide airspeed (sea-level equivalent, m/s)
    v_ms: float  # minimum sink airspeed (m/s)
    sink_min: float  # minimum sink rate (m/s)
    rms_m_s: float
    v_spread_m_s: float
    ci_ld: tuple[float, float] | None
    ci_vbg: tuple[float, float] | None


def _smooth_vdot(t: np.ndarray, v: np.ndarray) -> np.ndarray:
    if len(t) < 5:
        return np.zeros_like(v)
    dt = float(np.median(np.diff(t)))
    if not (dt > 0 and math.isfinite(dt)):
        return np.zeros_like(v)
    fs = 1.0 / dt
    if fs > 4.0 * SMOOTH_CUTOFF_HZ and len(t) >= 15:
        sos = butter(2, SMOOTH_CUTOFF_HZ / (0.5 * fs), btype="low", output="sos")
        vs = sosfiltfilt(sos, v)
    else:
        vs = v
    return np.gradient(vs, t)


def _interp_finite(t: np.ndarray, s: Signal) -> np.ndarray:
    """Linearly interpolate finite samples of `s` onto `t`, returning NaN outside `s`'s span."""
    ts = np.asarray(s.t, dtype=np.float64)
    ys = np.asarray(s.y, dtype=np.float64)
    ok = np.isfinite(ts) & np.isfinite(ys)
    if np.sum(ok) < 2:
        return np.full(len(t), np.nan)
    ts, ys = ts[ok], ys[ok]
    order = np.argsort(ts, kind="stable")
    ts, ys = ts[order], ys[order]
    keep = np.append(ts[1:] != ts[:-1], True)
    ts, ys = ts[keep], ys[keep]
    out = np.interp(t, ts, ys)
    out[(t < ts[0]) | (t > ts[-1])] = np.nan
    return out


def _contiguous_runs(t: np.ndarray, mask: np.ndarray, min_s: float) -> list[tuple[int, int]]:
    """Index ranges (i0, i1) of contiguous `mask` stretches with no time gaps and span >= min_s."""
    if len(t) < 2 or not np.any(mask):
        return []
    m = np.asarray(mask, dtype=bool)
    dt = np.diff(t)
    pos_dt = dt[dt > 0]
    max_gap = max(0.5, 5.0 * float(np.median(pos_dt))) if len(pos_dt) else 0.5
    gap = np.concatenate([[False], dt > max_gap])

    out: list[tuple[int, int]] = []
    start: int | None = None
    for i in range(len(t)):
        if m[i]:
            if start is None:
                start = i
            elif gap[i]:
                if float(t[i - 1] - t[start]) >= min_s:
                    out.append((start, i - 1))
                start = i
        elif start is not None:
            if float(t[i - 1] - t[start]) >= min_s:
                out.append((start, i - 1))
            start = None
    if start is not None and float(t[-1] - t[start]) >= min_s:
        out.append((start, len(t) - 1))
    return out


def _extract_glides(ctx: AnalysisContext) -> GlideSamples | str:
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        return "the log has no in-air time"

    rho_s = sig(ctx, "air.rho")
    tas_s = sig(ctx, "air.true_airspeed")
    ias_s = sig(ctx, "air.indicated_airspeed")
    if tas_s is None and ias_s is None:
        return "the log has no airspeed sensor (airspeed_validated or airspeed)"

    v_sig = tas_s if tas_s is not None else ias_s
    assert v_sig is not None
    t_raw = np.asarray(v_sig.t, dtype=np.float64)
    v_raw = np.asarray(v_sig.y, dtype=np.float64)
    v_ok = np.isfinite(t_raw)
    t, v_raw = t_raw[v_ok], v_raw[v_ok]
    if len(t) < 10:
        return "too few airspeed samples"
    order = np.argsort(t, kind="stable")
    t, v_raw = t[order], v_raw[order]
    uniq = np.append(t[1:] != t[:-1], True)
    t, v_raw = t[uniq], v_raw[uniq]

    if rho_s is not None and len(rho_s.t) >= 1:
        r_valid = np.isfinite(rho_s.y) & (rho_s.y > 0.3) & (rho_s.y < 1.8)
        if np.any(r_valid):
            rho = np.interp(t, rho_s.t[r_valid], rho_s.y.astype(np.float64)[r_valid])
            rho_source = "logged"
        else:
            rho = np.full_like(t, RHO_SEA_LEVEL)
            rho_source = "isa_default"
    else:
        rho = np.full_like(t, RHO_SEA_LEVEL)
        rho_source = "isa_default"

    v_tas = v_raw if tas_s is not None else v_raw * np.sqrt(RHO_SEA_LEVEL / rho)

    # Vertical velocity hdot (positive up), filtering NaNs and out-of-range timestamps
    vz_s = sig(ctx, "velocity.z")
    hr_s = sig(ctx, "tecs.height_rate")
    pos_z = sig(ctx, "position.z")
    if vz_s is not None and len(vz_s.t) >= 2:
        hdot = -_interp_finite(t, vz_s)
    elif hr_s is not None and len(hr_s.t) >= 2:
        hdot = _interp_finite(t, hr_s)
    elif pos_z is not None and len(pos_z.t) >= 5:
        z_interp = _interp_finite(t, pos_z)
        hdot = np.full(len(t), np.nan)
        z_fin = np.isfinite(z_interp)
        if np.sum(z_fin) >= 5:
            hdot[z_fin] = -_smooth_vdot(t[z_fin], z_interp[z_fin])
    else:
        return "the log has no vertical velocity or altitude signal (velocity.z / tecs.height_rate)"

    # Base air + altitude + bank + airspeed mask
    in_air = np.zeros(len(t), dtype=bool)
    for a, b in spans:
        in_air |= (t >= a) & (t <= b)
    if not np.any(in_air):
        return "no airspeed samples inside in-air spans"
    base_ok = in_air & np.isfinite(v_tas) & np.isfinite(hdot) & (v_tas >= AIRSPEED_MIN_M_S)

    if pos_z is not None and len(pos_z.t) >= 2:
        zp = _interp_finite(t, pos_z)
        z_fin = np.isfinite(pos_z.t) & np.isfinite(pos_z.y)
        if np.any(z_fin):
            ref_t = ctx.segments.takeoff_t if ctx.segments.takeoff_t is not None else spans[0][0]
            z_t0 = float(np.interp(ref_t, pos_z.t[z_fin], pos_z.y.astype(np.float64)[z_fin]))
            alt = z_t0 - zp
            alt_air = alt[in_air]
            if np.isfinite(alt_air).any() and float(np.nanmax(alt_air)) >= ALT_MIN_M:
                base_ok &= np.isfinite(alt) & (alt >= ALT_MIN_M)

    att = stacked(ctx, [f"attitude.q{i}" for i in range(4)])
    if att is not None and len(att[0]) >= 2:
        q_interp = _quaternion_at(att[0], att[1], t).T  # shape (4, n)
        euler = quat_to_euler(q_interp)
        bank_deg = np.degrees(np.abs(euler[0]))
        in_att = (t >= att[0][0]) & (t <= att[0][-1])
        base_ok &= in_att & np.isfinite(bank_deg) & (bank_deg <= BANK_MAX_DEG)

    # Check all normalized actuator_motors channels (supports multi-motor fixed-wings, gliders,
    # and quadplane VTOL pushers mapped above index 3). PX4 logs NaN on actuator_motors.control[i]
    # whenever a motor is stopped / disarmed (e.g. during unpowered glides or inactive VTOL phase);
    # map NaN samples inside the active topic span to 0.0 instead of interpolating across them.
    def _interp_motor(t_grid: np.ndarray, m_sig: Signal) -> np.ndarray:
        ts = np.asarray(m_sig.t, dtype=np.float64)
        ys = np.asarray(m_sig.y, dtype=np.float64)
        ok_t = np.isfinite(ts)
        if np.sum(ok_t) < 2:
            return np.full(len(t_grid), np.nan)
        ts, ys = ts[ok_t], ys[ok_t]
        order_m = np.argsort(ts, kind="stable")
        ts, ys = ts[order_m], ys[order_m]
        keep_m = np.append(ts[1:] != ts[:-1], True)
        ts, ys = ts[keep_m], ys[keep_m]
        y_clean = np.where(np.isfinite(ys), ys, 0.0)
        out_m = np.interp(t_grid, ts, y_clean)
        out_m[(t_grid < ts[0]) | (t_grid > ts[-1])] = np.nan
        return out_m

    motor_sigs = [
        m for i in range(12)
        if (m := sig(ctx, f"motors.output{i}")) is not None
        and m.name.startswith("actuator_motors.")
        and np.isfinite(m.y).any()
    ]
    thr_max_mat: np.ndarray | None = None
    thr_primary: np.ndarray | None = None
    if motor_sigs:
        cols = [_interp_motor(t, m) for m in motor_sigs]
        mat = np.stack(cols, axis=1)
        all_nan = np.all(np.isnan(mat), axis=1)
        safe_mat = np.where(np.isnan(mat), -np.inf, mat)
        thr_max_mat = np.max(safe_mat, axis=1)
        thr_max_mat[all_nan] = np.nan
        # Pick the most active channel inside in_air as primary throttle (e.g. quadplane pusher).
        in_air_mat = mat[in_air]
        if len(in_air_mat):
            with np.errstate(all="ignore"):
                finite_mat = np.where(np.isfinite(in_air_mat), in_air_mat, -np.inf)
                col_peaks = np.nanmax(finite_mat, axis=0)
            best_col = int(np.argmax(col_peaks)) if np.any(np.isfinite(col_peaks)) else 0
            thr_primary = cols[best_col]
        else:
            thr_primary = cols[0]

    dt_pos = np.diff(t)
    dt_pos = dt_pos[dt_pos > 0]
    max_step = max(0.5, 5.0 * float(np.median(dt_pos))) if len(dt_pos) else 0.5

    def collect(mask: np.ndarray, thrust_fn=None, pure_glider: bool = False) -> GlideSamples | None:
        runs = _contiguous_runs(t, mask, MIN_STRETCH_S)
        t_parts, ve_parts, sink_parts, rho_parts = [], [], [], []
        stretches: list[Span] = []
        total_s = 0.0
        for i0, i1 in runs:
            t_run = t[i0:i1 + 1]
            v_run = v_tas[i0:i1 + 1]
            h_run = hdot[i0:i1 + 1]
            r_run = rho[i0:i1 + 1]
            vdot = _smooth_vdot(t_run, v_run)
            sink_eq = -(h_run + (v_run * vdot) / G)
            if thrust_fn is not None and thr_primary is not None:
                sink_eq = sink_eq + thrust_fn(thr_primary[i0:i1 + 1], v_run)
            # Trim edges so prop spin-down / filter edge transients stay out, and drop
            # unphysical airspeed-step spikes (|Vdot| > 2.5 m/s^2).
            keep = (
                (t_run >= t_run[0] + EDGE_TRIM_S)
                & (t_run <= t_run[-1] - EDGE_TRIM_S)
                & (np.abs(vdot) <= 2.5)
            )
            if np.sum(keep) < 5:
                continue
            scale = np.sqrt(r_run[keep] / RHO_SEA_LEVEL)
            ve = v_run[keep] * scale
            se = sink_eq[keep] * scale
            pos = np.isfinite(ve) & np.isfinite(se) & (se > MIN_SINK_M_S) & (se < MAX_SINK_M_S)
            if np.sum(pos) < 5:
                continue
            tk = t_run[keep][pos]
            dt_k = np.diff(tk)
            kept_dur = float(np.sum(dt_k[dt_k <= max_step]))
            if kept_dur < 1.0:
                continue
            t_parts.append(tk)
            ve_parts.append(ve[pos])
            sink_parts.append(se[pos])
            rho_parts.append(r_run[keep][pos])
            stretches.append((float(tk[0]), float(tk[-1])))
            total_s += kept_dur
        if not t_parts:
            return None
        t_all = np.concatenate(t_parts)
        return GlideSamples(
            t=t_all,
            v_e=np.concatenate(ve_parts),
            sink_e=np.concatenate(sink_parts),
            rho_mean=float(np.mean(np.concatenate(rho_parts))),
            rho_source=rho_source,
            powered=thrust_fn is not None,
            pure_glider=pure_glider,
            duration_s=total_s,
            stretches=stretches,
        )

    # 1. Preferred: unpowered throttle-off glides (or pure glider with no motor topic)
    if thr_max_mat is not None:
        glide_mask = base_ok & np.isfinite(thr_max_mat) & (thr_max_mat <= THROTTLE_GLIDE_MAX)
        unpowered = collect(glide_mask)
        if unpowered is not None and unpowered.duration_s >= 6.0:
            return unpowered
    else:
        unpowered = collect(base_ok, pure_glider=True)
        if unpowered is not None and unpowered.duration_s >= 6.0:
            return unpowered
        dur = 0.0 if unpowered is None else unpowered.duration_s
        return f"only {dur:.1f} s of steady glider flight found (need at least 6 s)"

    # 2. Fallback: powered cruise segments ONLY when vehicle_data gives an explicit cruise
    #    thrust_curve (static V=0 catalog curves overestimate cruise thrust and are excluded).
    vd = ctx.vehicle_data
    if (
        thr_primary is not None
        and vd is not None
        and vd.mass_kg is not None
        and vd.mass_kg > 0
        and len(vd.thrust_curve) >= 2
        and vd.field_sources.get("thrust_curve", "vehicle_file") == "vehicle_file"
    ):
        pts = sorted(vd.thrust_curve, key=lambda p: p[0])
        curve_thr = np.array([p[0] for p in pts], dtype=np.float64)
        curve_n = np.array([p[1] for p in pts], dtype=np.float64)
        weight = vd.mass_kg * G

        def thrust_sink(thr_vals: np.ndarray, v_vals: np.ndarray) -> np.ndarray:
            thrust_n = np.interp(np.clip(thr_vals, curve_thr[0], curve_thr[-1]),
                                 curve_thr, curve_n)
            return thrust_n * v_vals / weight

        powered = collect(base_ok & np.isfinite(thr_primary), thrust_fn=thrust_sink)
        if powered is not None and powered.duration_s >= 6.0:
            return powered

    dur = 0.0 if unpowered is None else unpowered.duration_s
    return f"only {dur:.1f} s of steady unpowered glide found (need at least 6 s)"


def _fit_polar(samples: GlideSamples) -> PolarFit | None:
    ve, se = samples.v_e, samples.sink_e
    if len(ve) < 20:
        return None
    X = np.column_stack([ve ** 3, 1.0 / ve])
    coef, _ = nnls(X, se)
    a, b = float(coef[0]), float(coef[1])
    if a <= 1e-9 or b <= 1e-6:
        return None
    pred = a * (ve ** 3) + b / ve
    rms = float(np.sqrt(np.mean((se - pred) ** 2)))
    v_spread = float(np.percentile(ve, 95) - np.percentile(ve, 5))

    v_bg = (b / a) ** 0.25
    ld_max = 1.0 / (2.0 * math.sqrt(a * b))
    v_ms = (b / (3.0 * a)) ** 0.25
    sink_min = 4.0 * ((a * (b ** 3) / 27.0) ** 0.25)

    # Block bootstrap over ~1 s blocks for 95% confidence intervals
    block_ids = np.floor(samples.t / BLOCK_S).astype(np.int64)
    uniq_blocks = np.unique(block_ids)
    ci_ld = ci_vbg = None
    if len(uniq_blocks) >= 6:
        idx_by_block = [np.flatnonzero(block_ids == blk) for blk in uniq_blocks]
        rng = np.random.default_rng(0)
        lds, vbgs = [], []
        for _ in range(BOOTSTRAP_DRAWS):
            pick = rng.integers(0, len(idx_by_block), size=len(idx_by_block))
            sel = np.concatenate([idx_by_block[k] for k in pick])
            cb, _ = nnls(X[sel], se[sel])
            if cb[0] > 1e-9 and cb[1] > 1e-6:
                lds.append(1.0 / (2.0 * math.sqrt(float(cb[0] * cb[1]))))
                vbgs.append((float(cb[1]) / float(cb[0])) ** 0.25)
        if len(lds) >= 10:
            ci_ld = (float(np.percentile(lds, 2.5)), float(np.percentile(lds, 97.5)))
            ci_vbg = (float(np.percentile(vbgs, 2.5)), float(np.percentile(vbgs, 97.5)))

    return PolarFit(
        a=a, b=b, ld_max=ld_max, v_bg=v_bg, v_ms=v_ms, sink_min=sink_min,
        rms_m_s=rms, v_spread_m_s=v_spread, ci_ld=ci_ld, ci_vbg=ci_vbg,
    )


def _grade(fit: PolarFit, s: GlideSamples) -> tuple[str, str]:
    if s.duration_s < 6.0:
        return "none", f"only {s.duration_s:.1f} s of glide data (need at least 6 s)"
    if fit.v_spread_m_s < 3.0:
        return "none", (f"glide airspeed covered only {fit.v_spread_m_s:.1f} m/s "
                        "(need at least 3 m/s spread to separate parasitic and induced drag)")
    if fit.rms_m_s > 0.60:
        return "none", (f"polar fit residual is too high ({fit.rms_m_s:.2f} m/s RMS > 0.60 m/s; "
                        "likely strong vertical air motion or unsteady glides)")
    if s.powered:
        return "C", "capped at C because thrust-corrected powered segments were used"
    if s.duration_s >= 25.0 and fit.v_spread_m_s >= 8.0 and fit.rms_m_s <= 0.20:
        return "A", "long unpowered glides across wide airspeed range with tight residual"
    if s.duration_s >= 15.0 and fit.v_spread_m_s >= 5.0 and fit.rms_m_s <= 0.35:
        return "B", "good unpowered glides across moderate airspeed range"
    return "C", "limited glide duration or airspeed spread"


def _binned_polar(ve: np.ndarray, se: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    v_lo = math.floor(float(np.min(ve)))
    v_hi = math.ceil(float(np.max(ve)))
    edges = np.arange(v_lo, v_hi + BIN_WIDTH_M_S, BIN_WIDTH_M_S)
    vc, sc, ldc = [], [], []
    last_i = len(edges) - 2
    for idx, (a, b) in enumerate(zip(edges[:-1], edges[1:], strict=True)):
        m = (ve >= a) & (ve <= b if idx == last_i else ve < b)
        if np.sum(m) >= BIN_MIN_SAMPLES:
            vm = float(np.median(ve[m]))
            sm = float(np.median(se[m]))
            vc.append(vm)
            sc.append(sm)
            ldc.append(vm / sm)
    return np.array(vc), np.array(sc), np.array(ldc)


def _not_measured(reason: str, window: Span) -> AnalyzerOutput:
    out = AnalyzerOutput()
    out.findings.append(Finding(
        "drag.fw.not_measured", "drag", "info", "Fixed-wing drag polar not measured",
        f"Could not fit a fixed-wing glide polar: {reason}. {WHAT_TO_FLY}",
        window=window, measures={"drag.fw.grade": 1.0},
    ))
    out.measures["drag.fw.grade"] = 0.0
    return out


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    spans = air(ctx)
    hull: Span = (spans[0][0], spans[-1][1]) if spans else (0.0, float(ctx.log.duration_s))
    got = _extract_glides(ctx)
    if isinstance(got, str):
        return _not_measured(got, hull)
    fit = _fit_polar(got)
    if fit is None:
        return _not_measured(
            "the glide data could not separate parasitic (V^3) and induced (1/V) drag", hull
        )
    letter, why = _grade(fit, got)
    if letter == "none":
        return _not_measured(why, (got.stretches[0][0], got.stretches[-1][1]))

    grade_num = {"A": 3.0, "B": 2.0, "C": 1.0}[letter]
    win: Span = (got.stretches[0][0], got.stretches[-1][1])
    out = AnalyzerOutput()
    out.measures.update({
        "drag.fw.glide_ratio_max": fit.ld_max,
        "drag.fw.best_glide_airspeed_m_s": fit.v_bg,
        "drag.fw.min_sink_airspeed_m_s": fit.v_ms,
        "drag.fw.min_sink_rate_m_s": fit.sink_min,
        "drag.fw.glide_s": got.duration_s,
        "drag.fw.residual_m_s": fit.rms_m_s,
        "drag.fw.grade": grade_num,
    })

    # Polar curves for plotting (x = airspeed)
    v_grid = np.linspace(max(AIRSPEED_MIN_M_S, float(np.min(got.v_e)) * 0.9),
                         float(np.max(got.v_e)) * 1.05, 80)
    sink_grid = fit.a * (v_grid ** 3) + fit.b / v_grid
    ld_grid = v_grid / sink_grid
    vc, sc, ldc = _binned_polar(got.v_e, got.sink_e)

    out.derived["drag.fw.sink_fit"] = Signal("derived:drag.fw.sink_fit", v_grid, sink_grid, "m/s")
    out.derived["drag.fw.ld_fit"] = Signal("derived:drag.fw.ld_fit", v_grid, ld_grid, "")
    sink_refs = ["derived:drag.fw.sink_fit"]
    sink_lbls = ["fitted polar"]
    ld_refs = ["derived:drag.fw.ld_fit"]
    ld_lbls = ["fitted L/D"]
    if len(vc) >= 2:
        out.derived["drag.fw.sink_measured"] = Signal(
            "derived:drag.fw.sink_measured", vc, sc, "m/s"
        )
        out.derived["drag.fw.ld_measured"] = Signal("derived:drag.fw.ld_measured", vc, ldc, "")
        sink_refs.insert(0, "derived:drag.fw.sink_measured")
        sink_lbls.insert(0, "measured (binned)")
        ld_refs.insert(0, "derived:drag.fw.ld_measured")
        ld_lbls.insert(0, "measured (binned)")

    plot = PlotSpec(
        "drag.fw.polar", "drag", "Fixed-wing glide polar",
        [
            PlotPanel("Sink rate [m/s]", sink_refs, sink_lbls, x="airspeed"),
            PlotPanel("Glide ratio L/D", ld_refs, ld_lbls, x="airspeed"),
        ],
        win,
    )
    out.plots.append(plot)

    ci_ld_txt = (f" (95% CI {fit.ci_ld[0]:.1f}–{fit.ci_ld[1]:.1f})"
                 if fit.ci_ld is not None else "")
    mode_txt = (
        "powered (thrust-corrected, lower confidence)" if got.powered
        else ("unpowered (no throttle topic — pure glider assumed)" if got.pure_glider
              else "unpowered")
    )
    rho_txt = (f"logged rho {got.rho_mean:.3f} kg/m^3"
               if got.rho_source == "logged" else "ISA sea-level rho 1.225 kg/m^3")
    out.findings.append(Finding(
        "drag.fw.glide", "drag", "info",
        f"Glide polar (grade {letter}): L/D max {fit.ld_max:.1f}",
        f"Fitted from {got.duration_s:.0f} s of {mode_txt} glides ({fit.v_spread_m_s:.1f} m/s "
        f"airspeed spread, residual {fit.rms_m_s:.2f} m/s RMS, {rho_txt}): "
        f"max glide ratio {fit.ld_max:.1f}{ci_ld_txt} at best-glide speed {fit.v_bg:.1f} m/s; "
        f"minimum sink {fit.sink_min:.2f} m/s at {fit.v_ms:.1f} m/s. ({why}.)",
        fit.ld_max, "L/D", None, None, win, [*sink_refs, *ld_refs], "drag.fw.polar",
        measures={"drag.fw.glide_ratio_max": 1.0},
    ))

    # Aerodynamic drag polar C_D = C_D0 + k * C_L^2 when mass & wing area are provided
    vd = ctx.vehicle_data
    mass = None if vd is None else vd.mass_kg
    area = None if vd is None else vd.wing_area_m2
    span = None if vd is None else vd.wing_span_m
    if mass is not None and area is not None and mass > 0 and area > 0:
        weight = mass * G
        cd0 = (2.0 * weight * fit.a) / (RHO_SEA_LEVEL * area)
        k_ind = (RHO_SEA_LEVEL * area * fit.b) / (2.0 * weight)
        out.measures["drag.fw.cd0"] = cd0
        out.measures["drag.fw.induced_k"] = k_ind
        oswald_txt = ""
        if span is not None and span > 0:
            ar = (span ** 2) / area
            oswald_e = 1.0 / (math.pi * ar * k_ind)
            out.measures["drag.fw.oswald_e"] = oswald_e
            oswald_txt = f", aspect ratio {ar:.1f}, Oswald efficiency e = {oswald_e:.2f}"
        else:
            oswald_txt = " (add wing.span_m in vehicle.yaml for Oswald efficiency e)"
        out.findings.append(Finding(
            "drag.fw.aero", "drag", "info",
            f"Drag polar: C_D0 = {cd0:.4f}, k = {k_ind:.4f}",
            f"From mass {mass:.2f} kg and wing area {area:.3f} m^2: "
            f"zero-lift drag C_D0 = {cd0:.4f}, induced drag factor k = {k_ind:.4f}{oswald_txt}.",
            cd0, "", None, None, win, [*sink_refs, *ld_refs], "drag.fw.polar",
            measures={"drag.fw.cd0": 1.0},
        ))
    else:
        missing = [n for n, v in (("mass_kg", mass), ("wing.area_m2", area)) if v is None]
        out.findings.append(Finding(
            "drag.fw.aero", "drag", "info", "Drag coefficients C_D0 and k not computed",
            f"Supply {' and '.join(missing)} in a vehicle YAML file to convert the glide polar "
            "into C_D0, induced drag factor k, and Oswald efficiency e.",
            None, "", None, None, win, [], "drag.fw.polar",
        ))
    return out


def _flight(name: str, unit: str, description: str) -> MeasureInfo:
    return MeasureInfo(name, unit, description, selection="flight")


MEASURES = (
    _flight("drag.fw.glide_ratio_max", "", "Maximum fixed-wing glide ratio (L/D)_max"),
    _flight("drag.fw.best_glide_airspeed_m_s", "m/s",
            "Sea-level equivalent airspeed for maximum glide ratio"),
    _flight("drag.fw.min_sink_airspeed_m_s", "m/s",
            "Sea-level equivalent airspeed for minimum sink rate"),
    _flight("drag.fw.min_sink_rate_m_s", "m/s",
            "Minimum sea-level equivalent sink rate in unpowered glide"),
    _flight("drag.fw.cd0", "", "Fixed-wing zero-lift drag coefficient C_D0"),
    _flight("drag.fw.induced_k", "", "Fixed-wing induced drag factor k (C_D = C_D0 + k * C_L^2)"),
    _flight("drag.fw.oswald_e", "", "Fixed-wing Oswald span efficiency factor e"),
    _flight("drag.fw.glide_s", "s", "Total steady glide duration used in the fixed-wing polar fit"),
    _flight("drag.fw.residual_m_s", "m/s", "RMS sink-rate residual of the fixed-wing polar fit"),
    _flight(
        "drag.fw.grade", "", "Grade of the fixed-wing polar fit: 3 = A, 2 = B, 1 = C, 0 = none"
    ),
)

ANALYZER = Analyzer("fixed_wing_drag", "drag", ("fixed_wing",), CANONICALS, run, MEASURES)
