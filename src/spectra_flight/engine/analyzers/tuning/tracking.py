"""The tuning job, first cut: how well each body rate follows its setpoint in flight."""

from __future__ import annotations

import math

import numpy as np
from scipy.signal import correlate

from ... import topic_map
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, labels
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, NotApplicable
from .loops import split_spans

AXES = ("roll", "pitch", "yaw")
# A setpoint that barely moves cannot show a delay: the correlation peak would be noise's.
MIN_EXCITATION_RAD_S = 0.05  # standard deviation of the setpoint in air (task brief)
MAX_DELAY_S = 0.3  # delay search range 0..0.3 s (task brief)
# A delay is reported only when the setpoint and the response look alike at the best lag. Both
# limits are Pearson coefficients; the synthetic flights reach 0.98 with prominence 0.26.
MIN_PEAK_COEFF = 0.5
MIN_PEAK_PROMINENCE = 0.1  # peak minus the median over the searched lags
# Warning when the RMS error exceeds max(0.15 rad/s, 25% of the setpoint RMS) (task brief).
WARN_ABS_RAD_S = 0.15
WARN_REL = 0.25
WINDOW_S = 10.0  # evidence window: the 10 s span with the largest RMS error
WINDOW_STEP_S = 1.0

CANONICALS = tuple(f"rate.{axis}.{kind}" for axis in AXES for kind in ("setpoint", "measured"))


def _air_samples(t: np.ndarray, spans: list[Span]) -> np.ndarray:
    return labels(t, spans) >= 0


def _segment_curve(
    sp: Signal, meas: Signal, t0: float, t1: float, fs: float, n_lags: int
) -> np.ndarray | None:
    """Normalised cross-correlation (Pearson, 1 = identical shape) of one in-air span at lags
    0..n_lags-1 samples, the span resampled to a uniform grid at `fs`; None when it is too short
    or one signal is flat."""
    n = int(math.floor((t1 - t0) * fs)) + 1
    if n <= n_lags:
        return None
    grid = t0 + np.arange(n) / fs
    x = np.interp(grid, sp.t, sp.y.astype(np.float64))
    y = np.interp(grid, meas.t, meas.y.astype(np.float64))
    x, y = x - x.mean(), y - y.mean()
    norm = math.sqrt(float(x @ x) * float(y @ y))
    if norm <= 0.0:
        return None
    full = correlate(y, x, mode="full", method="fft")  # index n-1+k: sum y[i+k] x[i]
    return full[n - 1:n - 1 + n_lags] / norm


def _delay_s(
    sp: Signal, meas: Signal, spans: list[Span], fs: float
) -> tuple[float | None, float, float]:
    """(delay, peak coefficient, peak minus median coefficient) of the lag, 0..MAX_DELAY_S, at
    which the measured rate best matches the setpoint; delay is None when it cannot be trusted.

    Each in-air span is resampled and correlated on its own, so no lag is ever measured across
    the gap between two flights. Only spans whose correlation passes the quality gate are kept
    (peak coefficient at least MIN_PEAK_COEFF, standing out of the median over the searched
    range by at least MIN_PEAK_PROMINENCE, and not at either end of the range, where the true
    lag lies outside or the signals are too slow to tell); the survivors are averaged weighted
    by span length and the peak of the average is refined by a parabola through it and its two
    neighbours.
    """
    n_lags = int(math.floor(MAX_DELAY_S * fs)) + 1
    kept: list[tuple[float, np.ndarray]] = []
    best = (0.0, -math.inf)  # (peak, prominence) of the best span, for the report
    for t0, t1 in spans:
        curve = _segment_curve(sp, meas, t0, t1, fs, n_lags)
        if curve is None:
            continue
        k = int(np.argmax(curve))
        peak, prominence = float(curve[k]), float(curve[k] - np.median(curve))
        if peak > best[0]:
            best = (peak, prominence)
        if 0 < k < n_lags - 1 and peak >= MIN_PEAK_COEFF and prominence >= MIN_PEAK_PROMINENCE:
            kept.append((t1 - t0, curve))
    if not kept:
        return None, best[0], best[1]
    weights = np.array([w for w, _ in kept])
    mean = np.average(np.stack([c for _, c in kept]), axis=0, weights=weights)
    k = int(np.argmax(mean))
    peak, prominence = float(mean[k]), float(mean[k] - np.median(mean))
    if k == 0 or k == n_lags - 1:
        return None, peak, prominence
    a, b, c = mean[k - 1], mean[k], mean[k + 1]
    denom = a - 2.0 * b + c
    offset = 0.5 * (a - c) / denom if denom < 0 else 0.0
    return float((k + offset) / fs), peak, prominence


def _worst_window(t: np.ndarray, sq: np.ndarray, spans: list[Span]) -> tuple[Span, float]:
    """The WINDOW_S window (stepped by WINDOW_STEP_S, inside one in-air span) with the largest
    RMS of the error; `sq` is the squared error, NaN outside the air. A span shorter than the
    window is taken whole."""
    csum = np.concatenate([[0.0], np.cumsum(np.nan_to_num(sq))])
    cnt = np.concatenate([[0.0], np.cumsum(np.isfinite(sq))])
    best: tuple[Span, float] | None = None
    for t0, t1 in spans:
        if t1 - t0 <= WINDOW_S:
            starts = [t0]
            length = t1 - t0
        else:
            starts = list(np.arange(t0, t1 - WINDOW_S + 1e-9, WINDOW_STEP_S))
            length = WINDOW_S
        for start in starts:
            i0, i1 = np.searchsorted(t, [start, start + length], side="left")
            n = cnt[i1] - cnt[i0]
            if n == 0:
                continue
            rms = math.sqrt((csum[i1] - csum[i0]) / n)
            if best is None or rms > best[1]:
                best = ((float(start), float(start + length)), rms)
    assert best is not None
    return best


def _axis(
    axis: str, sp: Signal, meas: Signal, sp_ref: str, meas_ref: str, spans: list[Span]
) -> tuple[Finding, PlotSpec, dict[str, float], Signal]:
    t = meas.t
    y = meas.y.astype(np.float64)
    inside = _air_samples(t, spans)
    error = np.where(inside, sp.at(t) - y, np.nan)  # NaN on the ground and outside the setpoint
    valid = np.isfinite(error)
    if not valid.any():
        raise NotApplicable(f"no {axis} rate setpoint and measurement overlap in flight")
    sq = error**2
    rms = float(np.sqrt(np.mean(sq[valid])))
    sp_air = sp.y.astype(np.float64)[_air_samples(sp.t, spans)]
    sp_rms = float(np.sqrt(np.mean(sp_air**2))) if len(sp_air) else 0.0
    excited = len(sp_air) > 1 and float(np.std(sp_air)) >= MIN_EXCITATION_RAD_S

    delay = None
    if excited:
        dt = np.diff(t[inside])
        fs = 1.0 / float(np.median(dt[dt > 0]))
        delay, _, _ = _delay_s(sp, meas, spans, fs)

    window, _ = _worst_window(t, sq, spans)
    limit = max(WARN_ABS_RAD_S, WARN_REL * sp_rms)
    name = axis.capitalize()
    detail = f"{name} rate follows its setpoint with {rms:.2f} rad/s RMS error"
    if delay is not None:
        detail += f" and {delay * 1000:.0f} ms delay."
    elif excited:
        detail += (
            "; setpoint and response not similar enough to measure delay."
        )
    else:
        detail += "; setpoint too quiet to measure delay."
    fid = f"tuning.rate.{axis}"
    derived_ref = f"derived:rate.{axis}.error"
    finding = Finding(
        f"{fid}.tracking", "tuning", "warning" if rms > limit else "info",
        f"{name} rate tracking", detail, rms, "rad/s", float(limit), "max", window,
        [sp_ref, meas_ref, derived_ref], fid,
    )
    plot = PlotSpec(
        fid, "tuning", f"{name} rate tracking",
        [
            PlotPanel(f"{name} rate [rad/s]", [sp_ref, meas_ref], ["setpoint", "measured"]),
            PlotPanel(f"{name} rate error [rad/s]", [derived_ref]),
        ],
        window,
    )
    measures = {f"rate.{axis}.tracking_error_rms": rms}
    if delay is not None:
        measures[f"rate.{axis}.delay_s"] = delay
    return finding, plot, measures, Signal(derived_ref, t, error, "rad/s")


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """One finding per axis that can be measured; the others are listed as not applicable.

    Raises NotApplicable only when no axis can be measured.
    """
    refs: dict[str, tuple[str, str]] = {}
    reasons: list[str] = []
    for axis in AXES:
        sp_ref = topic_map.resolve(ctx.log, f"rate.{axis}.setpoint")
        meas_ref = topic_map.resolve(ctx.log, f"rate.{axis}.measured")
        if sp_ref is None or meas_ref is None:
            missing = [
                f"rate.{axis}.{kind}"
                for kind, ref in (("setpoint", sp_ref), ("measured", meas_ref))
                if ref is None
            ]
            reasons.append(f"{axis}: the log has no {', '.join(missing)}")
        else:
            refs[axis] = (sp_ref, meas_ref)
    if not refs:
        raise NotApplicable("; ".join(reasons))
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    out = AnalyzerOutput()
    for axis, (sp_ref, meas_ref) in refs.items():
        try:
            finding, plot, measures, derived = _axis(
                axis, ctx.log.signal(sp_ref), ctx.log.signal(meas_ref), sp_ref, meas_ref, spans
            )
        except NotApplicable as exc:
            reasons.append(f"{axis}: {exc}")
            continue
        out.findings.append(finding)
        out.plots.append(plot)
        out.measures.update(measures)
        out.derived[f"rate.{axis}.error"] = derived
    if not out.findings:
        raise NotApplicable("; ".join(reasons))
    out.not_applicable = reasons
    return out


ANALYZER = Analyzer("rate_tracking", "tuning", ("multicopter",), CANONICALS, run)
