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
from .loops import clean, hull, split_spans
from .tracking import _worst_window

CANONICALS = (
    "tecs.airspeed_sp",
    "tecs.airspeed_filtered",
    "tecs.altitude_sp",
    "tecs.altitude_filtered",
    "tecs.height_rate_sp",
    "tecs.height_rate",
    "tecs.throttle_integ",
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
    t = np.asarray(meas.t, dtype=np.float64)
    y_m = np.asarray(meas.y, dtype=np.float64)
    y_sp = sp.at(t)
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
    key: str, title: str, unit: str, s: Signal, limit: float, spans: list[Span], whole: Span
) -> tuple[Finding, PlotSpec | None, dict[str, float]]:
    fid = f"tuning.tecs.{key}"
    measure = f"tecs.{key}.near_limit_fraction"
    t, y = clean(s)
    valid = (labels(t, spans) >= 0) & np.isfinite(y)
    flag = valid & (np.abs(y) >= INTEG_FRACTION * limit)
    pct = _pct(flag, valid)
    if pct is None:
        finding = Finding(
            fid, "tuning", "info", title, f"{title}: no samples in the air.",
            None, "%", None, None, whole, [s.name], measures={measure: 100.0},
        )
        return finding, None, {}
    detail = (
        f"{title} is at or above {INTEG_FRACTION * 100:.0f} % of its limit "
        f"({limit:.2f}{' ' + unit if unit else ''}) for {pct:.1f} % of the air time."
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
        thr_lim = max(0.2, thr_max - thr_min)
        f, p, m = _tecs_integ("throttle_integ", "TECS throttle integrator", "", thr_i, thr_lim,
                              spans, whole)
        out.findings.append(f)
        if p is not None:
            out.plots.append(p)
        out.measures.update(m)

    pit_i = sig(ctx, "tecs.pitch_integ")
    if pit_i is not None:
        p_max = abs(float(ctx.log.params.get("FW_P_LIM_MAX", 30.0)))
        p_min = abs(float(ctx.log.params.get("FW_P_LIM_MIN", -30.0)))
        pit_lim = max(0.15, math.radians(min(p_max, p_min)))
        f, p, m = _tecs_integ("pitch_integ", "TECS pitch integrator", "rad", pit_i, pit_lim,
                              spans, whole)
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
