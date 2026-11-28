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
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from .loops import (
    AXES,
    N_MOTORS,
    RATE_HINT,
    hull,
    median_rate,
    motor_number,
    no_room,
    split_spans,
)
from .spectrum import (
    MAX_PEAK_FRACTION,
    MIN_PEAK_HZ,
    SEGMENT_S,
    band_rms,
    find_peaks_db,
    peak_band,
    strongest_window,
    to_db,
    welch_in_air,
)

# A signal whose Nyquist frequency is under this cannot show the oscillations that matter.
MIN_NYQUIST_HZ = 25.0
WINDOW_S = 5.0  # evidence window: where the largest peak is strongest

N_SERVOS = 8

CANONICALS = (
    *(f"rate.{axis}.measured" for axis in AXES),
    *(f"motors.output{i}" for i in range(N_MOTORS)),
    *(f"servos.output{i}" for i in range(N_SERVOS)),
)


@dataclass
class _Source:
    name: str  # finding id suffix and derived-name part: "roll", "motors"
    title: str  # "Roll rate", "Motor command"
    unit: str  # the signal's unit, "" for the normalised motor commands
    psd_unit: str  # the dB unit of its PSD
    signals: list[Signal]  # one for a body rate, one per motor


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
    spans: list[Span], source: _Source, in_air: list[Span]
) -> tuple[Finding, PlotSpec | None, dict[str, float], dict[str, Signal]]:
    """`spans`: the in-air spans cut at the logging dropouts; `in_air`: before the cut."""
    fid = f"tuning.oscillation.{source.name}"
    title = f"{source.title} oscillation"
    refs = [s.name for s in source.signals]
    psd_ref = f"derived:oscillation.{source.name}.psd"
    # A peak is a warning by detection, not by a limit. A check on the peak's amplitude, when a
    # file has one, decides the level instead.
    shown = {f"oscillation.{source.name}.peak_rms": 1.0}
    fs = median_rate(source.signals[0].t)
    whole = hull(spans)

    def no_number(why: str) -> Finding:
        return Finding(fid, "tuning", "info", title, f"{title}: {why}.", None, source.unit,
                       None, None, whole, refs, measures=shown)

    if not math.isfinite(fs) or fs / 2.0 < MIN_NYQUIST_HZ:
        rate = f"{fs:.0f} Hz" if math.isfinite(fs) else "too few samples"
        why = (
            f"logged too slowly ({rate}) to look for oscillations: frequencies above "
            f"{MIN_NYQUIST_HZ:.0f} Hz are not in the log; " + RATE_HINT
        )
        return no_number(why), None, {}, {}
    spectrum = _mean_psd(source, spans)
    if spectrum is None:
        why = no_room(f"a {SEGMENT_S:g} s spectrum segment", SEGMENT_S, spans, in_air)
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
        value, level, window, time_signals = 0.0, "info", whole, source.signals
        measures[f"oscillation.{source.name}.peak_rms"] = 0.0
    else:
        hz, rms = peaks[0]
        band = peak_band(f, hz)
        # The signal that carries the peak most: the only one for a body rate, else the motor
        # whose own spectrum holds the most power in the peak's band.
        powers = [-1.0 if e is None else band_rms(e[0], e[1], *band) for e in each]
        k = int(np.argmax(powers))
        carrier = source.signals[k]
        window = strongest_window(carrier, spans, band, WINDOW_S)
        local = welch_in_air(carrier, [window])
        detail = f"{title} at {hz:.0f} Hz: {_amount(rms, source.unit)} over the air time"
        if local is not None:
            detail += f", {_amount(band_rms(*local, *band), source.unit)} in its strongest 5 s"
        if len(source.signals) > 1:
            kind = "servo" if source.name == "servos" else "motor"
            detail += f"; strongest on {kind} {motor_number(carrier.name)}"
        if len(peaks) > 1:
            others = ", ".join(f"{p:.0f} Hz ({_amount(a, source.unit)})" for p, a in peaks[1:])
            detail += f"; other peaks at {others}"
        detail += "."
        value, level, time_signals = float(rms), "warning", source.signals
        measures[f"oscillation.{source.name}.peak_hz"] = float(hz)
        measures[f"oscillation.{source.name}.peak_rms"] = float(rms)

    kind_lbl = "servo" if source.name == "servos" else "motor"
    labels = (
        [f"{kind_lbl} {motor_number(s.name)}" for s in time_signals]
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
                      window, [*refs, psd_ref], fid, measures=shown)
    return finding, plot, measures, derived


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
    if ctx.vehicle.vehicle_class == "fixed_wing":
        servos = [
            s for i in range(N_SERVOS)
            if (s := sig(ctx, f"servos.output{i}")) is not None
            and np.isfinite(s.y).any()
        ]
        if servos:
            sources.append(_Source("servos", "Control surface command", "", "dB re 1/Hz", servos))
        else:
            reasons.append(f"servos: the log has no servos.output0..{N_SERVOS - 1}")
        return sources, reasons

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
    in_air = air(ctx)
    spans = split_spans(in_air, ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    out = AnalyzerOutput()
    for source in sources:
        finding, plot, measures, derived = _finding(spans, source, in_air)
        out.findings.append(finding)
        if plot is not None:
            out.plots.append(plot)
        out.measures.update(measures)
        out.derived.update(derived)
    out.not_applicable = reasons
    return out


MEASURES = tuple(
    info
    for name, what, unit in (
        *((axis, f"{axis} rate", "rad/s") for axis in AXES),
        ("motors", "motor commands", ""),
        ("servos", "control surface commands", ""),
    )
    for info in (
        MeasureInfo(f"oscillation.{name}.peak_rms", unit,
                    f"RMS amplitude of the strongest oscillation peak in the {what} "
                    "(0 when there is none)"),
        MeasureInfo(f"oscillation.{name}.peak_hz", "Hz",
                    f"Frequency of the strongest oscillation peak in the {what}"),
    )
)

ANALYZER = Analyzer(
    "oscillation", "tuning", ("multicopter", "fixed_wing"), CANONICALS, run, MEASURES
)
