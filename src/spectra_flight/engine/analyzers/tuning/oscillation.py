"""Oscillation: spectral peaks in the body rates and in the motor commands while in the air.

Per body-rate axis, and once for the motors (the mean of the motors' spectra): one finding
with the largest peak's RMS amplitude, or 0.0 when there is no peak; any peak is a warning.
The plot shows the spectrum in dB over frequency and the signal over the window where the
largest peak is strongest.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, NotApplicable
from .loops import split_spans
from .spectrum import (
    MAX_PEAK_FRACTION,
    MIN_PEAK_HZ,
    SEGMENT_S,
    find_peaks_db,
    peak_band,
    sample_rate,
    strongest_window,
    to_db,
    welch_in_air,
)

AXES = ("roll", "pitch", "yaw")
N_MOTORS = 12
# A signal whose Nyquist frequency is under this cannot show the oscillations that matter.
MIN_NYQUIST_HZ = 25.0
WINDOW_S = 5.0  # evidence window: where the largest peak is strongest
_HINT = "log at a higher rate (SDLOG_PROFILE bit 4, High rate, value 16)"

CANONICALS = (
    *(f"rate.{axis}.measured" for axis in AXES),
    *(f"motors.output{i}" for i in range(N_MOTORS)),
)


@dataclass
class _Source:
    name: str  # finding id suffix and derived-name part: "roll", "motors"
    title: str  # "Roll rate", "Motor command"
    unit: str  # the signal's unit, "" for the normalised motor commands
    psd_unit: str  # the dB unit of its PSD
    signals: list[Signal]  # one for a body rate, one per motor


def _hull(spans: list[Span]) -> Span:
    return float(min(t0 for t0, _ in spans)), float(max(t1 for _, t1 in spans))


def _band_rms(f: np.ndarray, psd: np.ndarray, band: tuple[float, float]) -> float:
    inside = (f >= band[0] - 1e-9) & (f <= band[1] + 1e-9)
    return math.sqrt(float(np.sum(psd[inside])) * float(f[1] - f[0]))


def _amount(value: float, unit: str) -> str:
    return f"{value:.3g} {unit} RMS" if unit else f"{value:.3g} RMS"


def _mean_psd(source: _Source, spans: list[Span]) -> tuple[np.ndarray, np.ndarray, list] | None:
    """Frequency, the mean of the signals' PSDs, and each signal's own (None where a signal
    has no segment). None when no signal has one."""
    each = [welch_in_air(s, spans) for s in source.signals]
    have = [e for e in each if e is not None]
    if not have:
        return None
    f = have[0][0]
    same = [e[1] for e in have if len(e[0]) == len(f)]
    return f, np.mean(same, axis=0), each


def _finding(
    spans: list[Span], source: _Source, hull: Span
) -> tuple[Finding, PlotSpec | None, dict[str, float], dict[str, Signal]]:
    fid = f"tuning.oscillation.{source.name}"
    title = f"{source.title} oscillation"
    refs = [s.name for s in source.signals]
    psd_ref = f"derived:oscillation.{source.name}.psd"
    fs = sample_rate(source.signals[0].t)

    def no_number(why: str) -> Finding:
        return Finding(fid, "tuning", "info", title, f"{title}: {why}.", None, source.unit,
                       None, None, hull, refs)

    if not math.isfinite(fs) or fs / 2.0 < MIN_NYQUIST_HZ:
        rate = f"{fs:.0f} Hz" if math.isfinite(fs) else "too few samples"
        why = (
            f"logged too slowly ({rate}) to look for oscillations: frequencies above "
            f"{MIN_NYQUIST_HZ:.0f} Hz are not in the log; " + _HINT
        )
        return no_number(why), None, {}, {}
    spectrum = _mean_psd(source, spans)
    if spectrum is None:
        why = f"no in-air span is long enough for a {SEGMENT_S:.0f} s spectrum segment"
        return no_number(why), None, {}, {}
    f, psd, each = spectrum
    f_max = fs / 2.0
    peaks = find_peaks_db(f, psd, f_max)
    derived = {psd_ref[len("derived:"):]: Signal(psd_ref, f, to_db(psd), source.psd_unit)}
    measures: dict[str, float] = {}

    if not peaks:
        detail = (
            f"{title}: no oscillation peak between {MIN_PEAK_HZ:.0f} and "
            f"{MAX_PEAK_FRACTION * f_max:.0f} Hz (logged at {fs:.0f} Hz)."
        )
        value, level, window, time_signals = 0.0, "info", hull, source.signals
        measures[f"oscillation.{source.name}.peak_rms"] = 0.0
    else:
        hz, rms = peaks[0]
        band = peak_band(f, hz)
        # The signal that carries the peak most: the only one for a body rate, else the motor
        # whose own spectrum holds the most power in the peak's band.
        powers = [-1.0 if e is None else _band_rms(e[0], e[1], band) for e in each]
        k = int(np.argmax(powers))
        carrier = source.signals[k]
        window = strongest_window(carrier, spans, band, WINDOW_S)
        local = welch_in_air(carrier, [window])
        detail = f"{title} at {hz:.0f} Hz: {_amount(rms, source.unit)} over the air time"
        if local is not None:
            detail += f", {_amount(_band_rms(*local, band), source.unit)} in its strongest 5 s"
        if len(source.signals) > 1:
            detail += f"; strongest on motor {_motor_number(carrier.name)}"
        if len(peaks) > 1:
            others = ", ".join(f"{p:.0f} Hz ({_amount(a, source.unit)})" for p, a in peaks[1:])
            detail += f"; other peaks at {others}"
        detail += "."
        value, level, time_signals = float(rms), "warning", source.signals
        measures[f"oscillation.{source.name}.peak_hz"] = float(hz)
        measures[f"oscillation.{source.name}.peak_rms"] = float(rms)

    labels = (
        [f"motor {_motor_number(s.name)}" for s in time_signals]
        if len(source.signals) > 1 else []
    )
    plot = PlotSpec(
        fid, "tuning", title,
        [
            PlotPanel(f"{source.title} PSD [{source.psd_unit}]", [psd_ref], x="frequency"),
            PlotPanel(
                f"{source.title} [{source.unit}]" if source.unit else source.title,
                [s.name for s in time_signals], labels,
            ),
        ],
        window,
    )
    finding = Finding(fid, "tuning", level, title, detail, value, source.unit, None, None,
                      window, [*refs, psd_ref], fid)
    return finding, plot, measures, derived


def _motor_number(ref: str) -> int:
    """1-based motor number from "actuator_motors.control[i]"."""
    return int(ref[ref.index("[") + 1 : ref.index("]")]) + 1


def _sources(ctx: AnalysisContext) -> tuple[list[_Source], list[str]]:
    sources: list[_Source] = []
    reasons: list[str] = []
    for axis in AXES:
        canonical = f"rate.{axis}.measured"
        found = sig(ctx, canonical)
        if found is None:
            reasons.append(f"{axis}: the log has no {canonical}")
            continue
        sources.append(
            _Source(axis, f"{axis.capitalize()} rate", "rad/s", "dB re (rad/s)²/Hz", [found])
        )
    motors = [m for i in range(N_MOTORS) if (m := sig(ctx, f"motors.output{i}")) is not None]
    normalised = [m for m in motors if m.name.startswith("actuator_motors.")]
    if normalised:
        sources.append(_Source("motors", "Motor command", "", "dB re 1/Hz", normalised))
    elif motors:
        reasons.append(
            "motors: commands are logged only as actuator_outputs (raw output values), "
            "not as normalised actuator_motors"
        )
    else:
        reasons.append(f"motors: the log has no motors.output0..{N_MOTORS - 1}")
    return sources, reasons


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """One finding per body-rate axis and one for the motors; the ones the log cannot feed
    are listed as not applicable. Raises NotApplicable only when nothing can be looked at."""
    sources, reasons = _sources(ctx)
    if not sources:
        raise NotApplicable("; ".join(reasons))
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    hull = _hull(spans)
    out = AnalyzerOutput()
    for source in sources:
        finding, plot, measures, derived = _finding(spans, source, hull)
        out.findings.append(finding)
        if plot is not None:
            out.plots.append(plot)
        out.measures.update(measures)
        out.derived.update(derived)
    out.not_applicable = reasons
    return out


ANALYZER = Analyzer("oscillation", "tuning", ("multicopter",), CANONICALS, run)
