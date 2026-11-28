"""Fixed-wing TECS (Total Energy Control System) tuning: airspeed, altitude, height-rate
tracking, and throttle/pitch integrator saturation."""

from __future__ import annotations

import math

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, labels, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from .limits import INTEG_FRACTION, _busiest_window, _pct
from .loops import clean, hull, setpoint_silences, silent, split_spans
from .tracking import _worst_window

CANONICALS = (
    "tecs.airspeed_sp",
    "tecs.airspeed_filtered",
    "tecs.altitude_sp",
    "tecs.altitude_filtered",
    "tecs.height_rate_sp",
    "tecs.height_rate",
    "tecs.throttle_integ",
    "tecs.throttle_trim",
    "tecs.pitch_integ",
)

_TECS_LOOPS = (
    ("airspeed", "TECS airspeed hold", "m/s", "tecs.airspeed_sp", "tecs.airspeed_filtered"),
    ("altitude", "TECS altitude hold", "m", "tecs.altitude_sp", "tecs.altitude_filtered"),
    ("height_rate", "TECS climb/sink hold", "m/s", "tecs.height_rate_sp", "tecs.height_rate"),
)


def _track(
    key: str, title: str, unit: str, sp: Signal, meas: Signal, spans: list[Span]
) -> tuple[Finding, PlotSpec | None, dict[str, float], Signal | None]:
    t, y_m = clean(meas)
    t_sp, y_sp_raw = clean(sp)
    if len(t) == 0 or len(t_sp) == 0:
        y_sp = np.full(len(t), np.nan)
    else:
        y_sp = np.interp(t, t_sp, y_sp_raw)
        y_sp[silent(t, setpoint_silences(t_sp, hold=False))] = np.nan
    inside = labels(t, spans) >= 0
    err = np.where(inside & np.isfinite(y_sp) & np.isfinite(y_m), y_sp - y_m, np.nan)
    valid = np.isfinite(err)
    fid = f"tuning.tecs.{key}"
    measure = f"tecs.{key}.tracking_error_rms"
    if not valid.any():
        finding = Finding(
            f"{fid}.tracking", "tuning", "info", title,
            f"{title} not measured: no finite TECS setpoint in flight.",
            None, unit, None, None, hull(spans), [sp.name, meas.name],
            measures={measure: 1.0},
        )
        return finding, None, {}, None
    sq = err ** 2
    rms = float(np.sqrt(np.mean(sq[valid])))
    window, _ = _worst_window(t, sq, spans)
    err_ref = f"derived:tecs.{key}.error"
    detail = f"{title} follows its setpoint with {rms:.2f} {unit} RMS error."
    finding = Finding(
        f"{fid}.tracking", "tuning", "info", title, detail, rms, unit, None, None, window,
        [sp.name, meas.name, err_ref], fid, measures={measure: 1.0},
    )
    plot = PlotSpec(
        fid, "tuning", title,
        [
            PlotPanel(f"{title} [{unit}]", [sp.name, meas.name], ["setpoint", "measured"]),
            PlotPanel(f"{title} error [{unit}]", [err_ref]),
        ],
        window,
    )
    return finding, plot, {measure: rms}, Signal(err_ref, t, err, unit)


def _tecs_integ(
    key: str, title: str, unit: str, s: Signal, lo_lim: float, hi_lim: float,
    spans: list[Span], whole: Span,
) -> tuple[Finding, PlotSpec | None, dict[str, float]]:
    fid = f"tuning.tecs.{key}"
    measure = f"tecs.{key}.near_limit_fraction"
    t, y = clean(s)
    valid = (labels(t, spans) >= 0) & np.isfinite(y)
    flag = valid & ((y >= INTEG_FRACTION * hi_lim) | (y <= -INTEG_FRACTION * lo_lim))
    pct = _pct(flag, valid)
    if pct is None:
        finding = Finding(
            fid, "tuning", "info", title, f"{title}: no samples in the air.",
            None, "%", None, None, whole, [s.name], measures={measure: 100.0},
        )
        return finding, None, {}
    lim_txt = (
        f"{hi_lim:.2f}{' ' + unit if unit else ''}"
        if abs(hi_lim - lo_lim) < 1e-6
        else f"-{lo_lim:.2f}/+{hi_lim:.2f}{' ' + unit if unit else ''}"
    )
    detail = (
        f"{title} is at or above {INTEG_FRACTION * 100:.0f} % of its headroom "
        f"({lim_txt}) for {pct:.1f} % of the air time."
    )
    window = _busiest_window(t, flag, spans, whole)
    finding = Finding(
        fid, "tuning", "info", title, detail, float(pct), "%", None, None, window,
        [s.name], fid, measures={measure: 100.0},
    )
    plot = PlotSpec(fid, "tuning", title, [PlotPanel(f"{title} [{unit or 'norm'}]", [s.name])],
                    window)
    return finding, plot, {measure: float(pct) / 100.0}


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """TECS airspeed, altitude, and height-rate tracking plus throttle/pitch integrators."""
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    whole = hull(spans)
    out = AnalyzerOutput()

    for key, title, unit, sp_name, meas_name in _TECS_LOOPS:
        sp, meas = sig(ctx, sp_name), sig(ctx, meas_name)
        if sp is None or meas is None:
            missing = [n for n, s in ((sp_name, sp), (meas_name, meas)) if s is None]
            out.not_applicable.append(f"tecs {key}: the log has no {', '.join(missing)}")
            continue
        finding, plot, measures, err = _track(key, title, unit, sp, meas, spans)
        out.findings.append(finding)
        if plot is not None:
            out.plots.append(plot)
        out.measures.update(measures)
        if err is not None:
            out.derived[err.name.removeprefix("derived:")] = err

    thr_i = sig(ctx, "tecs.throttle_integ")
    if thr_i is not None:
        thr_max = float(ctx.log.params.get("FW_THR_MAX", 1.0))
        thr_min = float(ctx.log.params.get("FW_THR_MIN", 0.0))
        trim_s = sig(ctx, "tecs.throttle_trim")
        if trim_s is not None and np.isfinite(trim_s.y).any():
            thr_trim = float(np.nanmedian(trim_s.y))
        else:
            thr_trim = float(ctx.log.params.get("FW_THR_TRIM", 0.6))
        hi_lim = max(0.15, thr_max - thr_trim)
        lo_lim = max(0.15, thr_trim - thr_min)
        f, p, m = _tecs_integ("throttle_integ", "TECS throttle integrator", "", thr_i,
                              lo_lim, hi_lim, spans, whole)
        out.findings.append(f)
        if p is not None:
            out.plots.append(p)
        out.measures.update(m)

    pit_i = sig(ctx, "tecs.pitch_integ")
    if pit_i is not None:
        p_max = float(ctx.log.params.get("FW_P_LIM_MAX", 30.0))
        p_min = float(ctx.log.params.get("FW_P_LIM_MIN", -30.0))
        hi_rad = max(0.15, math.radians(p_max) if math.isfinite(p_max) and p_max > 0 else 0.5)
        lo_rad = max(0.15, math.radians(-p_min) if math.isfinite(p_min) and p_min < 0 else 0.5)
        f, p, m = _tecs_integ("pitch_integ", "TECS pitch integrator", "rad", pit_i,
                              lo_rad, hi_rad, spans, whole)
        out.findings.append(f)
        if p is not None:
            out.plots.append(p)
        out.measures.update(m)

    if not out.findings:
        raise NotApplicable("; ".join(out.not_applicable) or "no tecs_status topic in the log")
    return out


MEASURES = (
    MeasureInfo("tecs.airspeed.tracking_error_rms", "m/s",
                "RMS error of TECS filtered airspeed against its setpoint, in the air"),
    MeasureInfo("tecs.altitude.tracking_error_rms", "m",
                "RMS error of TECS filtered altitude against its setpoint, in the air"),
    MeasureInfo("tecs.height_rate.tracking_error_rms", "m/s",
                "RMS error of TECS height rate against its setpoint, in the air"),
    MeasureInfo("tecs.throttle_integ.near_limit_fraction", "fraction",
                "Share of the air time the TECS throttle integrator is near its limit"),
    MeasureInfo("tecs.pitch_integ.near_limit_fraction", "fraction",
                "Share of the air time the TECS pitch integrator is near its limit"),
)

ANALYZER = Analyzer("tecs_tuning", "tuning", ("fixed_wing",), CANONICALS, run, MEASURES)
