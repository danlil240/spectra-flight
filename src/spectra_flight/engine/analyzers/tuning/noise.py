"""Gyro noise: the raw gyro's spectrum beside the filtered body rate's, per body axis.

The raw gyro is `sensor_gyro_fifo` unrolled into one time series (engine/fifo.py), or
`sensor_gyro` when it is logged at MIN_RAW_RATE_HZ or more; it is rotated from the board frame
to the body frame by SENS_BOARD_ROT. The filtered gyro is `vehicle_angular_velocity`. Per axis:
one info finding whose value is the raw noise RMS above NOISE_FROM_HZ, with the filtered RMS,
the dominant raw peaks and the gyro filter parameters in its detail, and one frequency panel
with both spectra in dB. Noise is measured over all of the air time, so each finding points at
the in-air hull.
"""

from __future__ import annotations

import math

import numpy as np

from ... import topic_map
from ...fifo import board_to_body, unroll_fifo
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal, parse_ref
from .._common import Span, air, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, NotApplicable
from .loops import split_spans
from .spectrum import MAX_PEAK_FRACTION, SEGMENT_S, find_peaks_db, sample_rate, to_db, welch_in_air

AXES = ("roll", "pitch", "yaw")
NOISE_FROM_HZ = 20.0  # below this the gyro sees the flight itself, not noise
MIN_RAW_RATE_HZ = 400.0  # sensor_gyro slower than this cannot show the noise the filters face
PSD_UNIT = "dB re (rad/s)²/Hz"
# The gyro filter chain, in the order the detail lists it, with each parameter's unit.
FILTER_PARAMS = (
    ("IMU_GYRO_CUTOFF", "Hz"),
    ("IMU_DGYRO_CUTOFF", "Hz"),
    ("IMU_GYRO_NF0_FRQ", "Hz"),
    ("IMU_GYRO_NF0_BW", "Hz"),
    ("IMU_GYRO_NF1_FRQ", "Hz"),
    ("IMU_GYRO_NF1_BW", "Hz"),
    ("IMU_GYRO_DNF_EN", ""),
)
_HINT = "log the raw gyro with SDLOG_PROFILE bit 8 (Raw FIFO high-rate IMU (Gyro), value 256)"

CANONICALS = (
    "gyro_fifo.dt",
    *(f"gyro.{c}" for c in "xyz"),
    *(f"rate.{axis}.measured" for axis in AXES),
)


def _hull(spans: list[Span]) -> Span:
    return float(min(t0 for t0, _ in spans)), float(max(t1 for _, t1 in spans))


def _raw_gyro(ctx: AnalysisContext) -> tuple[str, np.ndarray, np.ndarray] | str:
    """(source topic, times, board-frame rad/s of shape (3, n)) of the raw gyro; a str says
    why the log has none at a useful rate."""
    log = ctx.log
    ref = topic_map.resolve(log, "gyro_fifo.dt")
    if ref is not None:
        _, topic, multi_id, _ = parse_ref(ref)
        t, xyz = unroll_fifo(log.topics[(topic, multi_id)])
        if len(t) >= 2:
            return topic, t, xyz
    refs = [topic_map.resolve(log, f"gyro.{c}") for c in "xyz"]
    if any(r is None for r in refs):
        return "no raw gyro: the log has neither sensor_gyro_fifo nor sensor_gyro; " + _HINT
    signals = [log.signal(r) for r in refs]
    fs = sample_rate(signals[0].t)
    if not (math.isfinite(fs) and fs >= MIN_RAW_RATE_HZ):
        rate = f"{fs:.0f} Hz" if math.isfinite(fs) else "too few samples"
        return (
            f"no raw gyro at a useful rate: the log has no sensor_gyro_fifo and sensor_gyro "
            f"is logged at {rate} (needs {MIN_RAW_RATE_HZ:.0f} Hz or more); " + _HINT
        )
    t = np.asarray(signals[0].t, dtype=np.float64)
    return parse_ref(refs[0])[1], t, np.stack([np.asarray(s.y, dtype=np.float64) for s in signals])


def _rms_above(f: np.ndarray, psd: np.ndarray, lo: float) -> float:
    return math.sqrt(float(np.sum(psd[f >= lo])) * float(f[1] - f[0]))


def _filters(params: dict[str, float]) -> str:
    present = [
        f"{name} {params[name]:g}" + (f" {unit}" if unit else "")
        for name, unit in FILTER_PARAMS if name in params
    ]
    absent = [name for name, _ in FILTER_PARAMS if name not in params]
    text = "filter parameters: " + (", ".join(present) if present else "none in the log")
    if present and absent:
        text += f" ({', '.join(absent)} not in the log)"
    return text


def _axis(
    ctx: AnalysisContext, axis: str, raw: Signal, source: str, filtered: Signal,
    spans: list[Span], hull: Span,
) -> tuple[Finding, PlotSpec | None, dict[str, float], dict[str, Signal]]:
    fid = f"tuning.noise.{axis}"
    title = f"{axis.capitalize()} gyro noise"
    raw_ref, filt_ref = f"derived:noise.{axis}.raw_psd", f"derived:noise.{axis}.filtered_psd"
    filt_topic = parse_ref(filtered.name)[1]
    raw_spec = welch_in_air(raw, spans)
    if raw_spec is None:
        why = f"no in-air span is long enough for a {SEGMENT_S:.0f} s spectrum segment"
        finding = Finding(fid, "tuning", "info", title, f"{title}: {why}.", None, "rad/s",
                          None, None, hull, [filtered.name])
        return finding, None, {}, {}

    f, psd = raw_spec
    fs_raw = sample_rate(raw.t)
    raw_rms = _rms_above(f, psd, NOISE_FROM_HZ)
    above = f >= NOISE_FROM_HZ
    peaks = find_peaks_db(f[above], psd[above], fs_raw / 2.0)
    measures = {f"noise.{axis}.raw_rms": raw_rms}
    derived = {raw_ref[len("derived:"):]: Signal(raw_ref, f, to_db(psd), PSD_UNIT)}

    detail = (
        f"{title} above {NOISE_FROM_HZ:.0f} Hz: raw {raw_rms:.3g} rad/s RMS ({source} at "
        f"{fs_raw:.0f} Hz, up to {fs_raw / 2.0:.0f} Hz)"
    )
    fs_filt = sample_rate(filtered.t)
    filt_spec = (
        welch_in_air(filtered, spans)
        if math.isfinite(fs_filt) and fs_filt / 2.0 > NOISE_FROM_HZ else None
    )
    if filt_spec is not None:
        ff, fpsd = filt_spec
        filt_rms = _rms_above(ff, fpsd, NOISE_FROM_HZ)
        measures[f"noise.{axis}.filtered_rms"] = filt_rms
        derived[filt_ref[len("derived:"):]] = Signal(filt_ref, ff, to_db(fpsd), PSD_UNIT)
        detail += (
            f", filtered {filt_rms:.3g} rad/s RMS ({filt_topic} at {fs_filt:.0f} Hz, up to "
            f"{fs_filt / 2.0:.0f} Hz)"
        )
    else:
        rate = f"{fs_filt:.0f} Hz" if math.isfinite(fs_filt) else "too few samples"
        detail += f"; no filtered spectrum above {NOISE_FROM_HZ:.0f} Hz ({filt_topic}: {rate})"
    if peaks:
        listed = ", ".join(f"{hz:.0f} Hz ({rms:.3g} rad/s RMS)" for hz, rms in peaks)
        detail += f"; dominant raw peaks at {listed}"
        measures[f"noise.{axis}.peak_hz"] = float(peaks[0][0])
        measures[f"noise.{axis}.peak_rms"] = float(peaks[0][1])
    else:
        # Motor noise is often a hump tens of Hz wide, which the narrow-peak detector does not
        # call a peak; say where the raw power is greatest instead.
        strongest = float(f[above][int(np.argmax(psd[above]))])
        detail += (
            f"; no narrow raw peak between {NOISE_FROM_HZ:.0f} and "
            f"{MAX_PEAK_FRACTION * fs_raw / 2.0:.0f} Hz, the raw spectrum is highest at "
            f"{strongest:.0f} Hz"
        )
    detail += f"; {_filters(ctx.log.params)}."

    psd_refs = [raw_ref, *([filt_ref] if filt_spec is not None else [])]
    plot = PlotSpec(
        fid, "tuning", title,
        [PlotPanel(f"Gyro PSD [{PSD_UNIT}]", psd_refs, ["raw", "filtered"][: len(psd_refs)],
                   x="frequency")],
        hull,
    )
    finding = Finding(fid, "tuning", "info", title, detail, raw_rms, "rad/s", None, None, hull,
                      [filtered.name, *psd_refs], fid)
    return finding, plot, measures, derived


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """One finding per body axis; not applicable when the log has no raw gyro at a useful
    rate or a board rotation this analyzer does not know."""
    raw = _raw_gyro(ctx)
    if isinstance(raw, str):
        raise NotApplicable(raw)
    source, t, board = raw
    rotation = ctx.log.params.get("SENS_BOARD_ROT", 0.0)  # PX4 default: no rotation
    body = board_to_body(board, int(rotation)) if float(rotation).is_integer() else None
    if body is None:
        raise NotApplicable(
            f"SENS_BOARD_ROT is {rotation:g}: only board rotations 0 to 15 (yaw in 45 degree "
            f"steps, with or without roll 180) are supported, so the raw gyro cannot be put "
            f"in the body frame"
        )
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    hull = _hull(spans)
    out = AnalyzerOutput()
    for i, axis in enumerate(AXES):
        filtered = sig(ctx, f"rate.{axis}.measured")
        if filtered is None:
            out.not_applicable.append(f"{axis}: the log has no rate.{axis}.measured")
            continue
        raw_axis = Signal(f"derived:noise.{axis}.raw", t, body[i], "rad/s")
        finding, plot, measures, derived = _axis(ctx, axis, raw_axis, source, filtered, spans,
                                                 hull)
        out.findings.append(finding)
        if plot is not None:
            out.plots.append(plot)
        out.measures.update(measures)
        out.derived.update(derived)
    return out


ANALYZER = Analyzer("noise", "tuning", ("multicopter",), CANONICALS, run)
