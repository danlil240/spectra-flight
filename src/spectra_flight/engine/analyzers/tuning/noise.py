"""Gyro noise: the raw gyro's spectrum beside the filtered body rate's, per body axis.

The raw gyro is `sensor_gyro_fifo` unrolled into one time series (engine/fifo.py), or
`sensor_gyro` when it is logged at MIN_RAW_RATE_HZ or more; it is rotated from the board frame
to the body frame by SENS_BOARD_ROT. The filtered gyro is `vehicle_angular_velocity`.

Spectra are taken over the unbroken stretches of the raw series inside the in-air spans
(spectrum.unbroken_runs): a FIFO whose logger skipped messages has holes that are not logging
dropouts, and interpolating across them would move power into a false low-frequency floor.

Per axis: one info finding whose value is the raw noise RMS from NOISE_FROM_HZ to the raw
Nyquist frequency. The detail first compares raw and filtered over the band both show (up to
the lower of the two Nyquist frequencies, measure `raw_rms_common`), then gives the full-band
raw RMS, where the raw spectrum is highest, the dominant raw peaks and the gyro filter
parameters. One frequency panel holds both spectra in dB. Noise is measured over all of the air
time, so each finding points at the in-air hull.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ... import topic_map
from ...fifo import board_to_body, unroll_fifo
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal, parse_ref
from .._common import Span, air, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, NotApplicable
from .loops import split_spans
from .spectrum import (
    MAX_PEAK_FRACTION,
    SEGMENT_S,
    find_peaks_db,
    sample_rate,
    to_db,
    unbroken_runs,
    welch_in_air,
)

AXES = ("roll", "pitch", "yaw")
NOISE_FROM_HZ = 20.0  # below this the gyro sees the flight itself, not noise
MIN_RAW_RATE_HZ = 400.0  # sensor_gyro slower than this cannot show the noise the filters face
# A raw series missing at least this share of its samples outside the logging dropouts is
# called not continuous in the detail. Its spectra are taken on the unbroken runs either way.
MIN_MISSING = 0.01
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


@dataclass(frozen=True)
class _Raw:
    """The raw gyro of one body axis and where its spectrum may be taken."""

    signal: Signal
    source: str  # the topic it came from
    runs: list[Span]  # unbroken stretches inside the in-air spans (spectrum.unbroken_runs)
    missing: float  # share of the expected samples missing outside the logging dropouts


def _band_rms(f: np.ndarray, psd: np.ndarray, lo: float, hi: float) -> float:
    inside = (f >= lo) & (f <= hi + 1e-9)
    return math.sqrt(float(np.sum(psd[inside])) * float(f[1] - f[0]))


def _share(rms: float, total_rms: float) -> str:
    """A band's share of the total power in %, one significant figure below 1 %."""
    pct = 100.0 * (rms / total_rms) ** 2
    return f"{pct:.0f}" if pct >= 1.0 else f"{pct:.1g}"


def _no_spectrum(raw: _Raw) -> str:
    if raw.missing >= MIN_MISSING:
        return (
            f"the raw gyro ({raw.source}) is not continuous: {raw.missing * 100:.0f} % of its "
            f"samples are missing outside the logging dropouts, and no unbroken stretch is long "
            f"enough for a {SEGMENT_S:.0f} s spectrum segment"
        )
    return f"no in-air span is long enough for a {SEGMENT_S:.0f} s spectrum segment"


def _axis(
    ctx: AnalysisContext, axis: str, raw: _Raw, filtered: Signal, hull: Span
) -> tuple[Finding, PlotSpec | None, dict[str, float], dict[str, Signal]]:
    fid = f"tuning.noise.{axis}"
    title = f"{axis.capitalize()} gyro noise"
    raw_ref, filt_ref = f"derived:noise.{axis}.raw_psd", f"derived:noise.{axis}.filtered_psd"
    filt_topic = parse_ref(filtered.name)[1]
    raw_spec = welch_in_air(raw.signal, raw.runs)
    if raw_spec is None:
        finding = Finding(fid, "tuning", "info", title, f"{title}: {_no_spectrum(raw)}.", None,
                          "rad/s", None, None, hull, [filtered.name])
        return finding, None, {}, {}

    f, psd = raw_spec
    fs_raw = sample_rate(raw.signal.t)
    raw_nyquist = fs_raw / 2.0
    raw_rms = _band_rms(f, psd, NOISE_FROM_HZ, raw_nyquist)
    measures = {f"noise.{axis}.raw_rms": raw_rms}
    derived = {raw_ref[len("derived:"):]: Signal(raw_ref, f, to_db(psd), PSD_UNIT)}

    # Raw against filtered over the band both show, then the raw over its own full band.
    fs_filt = sample_rate(filtered.t)
    filt_spec = (
        welch_in_air(filtered, raw.runs)  # the same stretches of flight as the raw
        if math.isfinite(fs_filt) and fs_filt / 2.0 > NOISE_FROM_HZ else None
    )
    full = (
        f"raw up to {raw_nyquist:.0f} Hz: {raw_rms:.3g} rad/s RMS ({raw.source} at "
        f"{fs_raw:.0f} Hz)"
    )
    if filt_spec is not None:
        ff, fpsd = filt_spec
        common = min(raw_nyquist, fs_filt / 2.0)
        filt_rms = _band_rms(ff, fpsd, NOISE_FROM_HZ, common)
        raw_common = _band_rms(f, psd, NOISE_FROM_HZ, common)
        measures[f"noise.{axis}.raw_rms_common"] = raw_common
        measures[f"noise.{axis}.filtered_rms"] = filt_rms
        derived[filt_ref[len("derived:"):]] = Signal(filt_ref, ff, to_db(fpsd), PSD_UNIT)
        detail = (
            f"{title} from {NOISE_FROM_HZ:.0f} Hz up to {common:.0f} Hz, the band both show: "
            f"raw {raw_common:.3g} rad/s RMS, filtered {filt_rms:.3g} rad/s RMS ({filt_topic} at "
            f"{fs_filt:.0f} Hz); {full}"
        )
    else:
        rate = f"{fs_filt:.0f} Hz" if math.isfinite(fs_filt) else "too few samples"
        detail = (
            f"{title} above {NOISE_FROM_HZ:.0f} Hz: {full}; no filtered spectrum above "
            f"{NOISE_FROM_HZ:.0f} Hz ({filt_topic}: {rate})"
        )

    # The highest point and the peaks are sought in the same band.
    top = MAX_PEAK_FRACTION * raw_nyquist
    band = (f >= NOISE_FROM_HZ) & (f <= top)
    highest = float(f[band][int(np.argmax(psd[band]))])
    detail += f"; raw spectrum highest at {highest:.0f} Hz"
    above = f >= NOISE_FROM_HZ
    peaks = find_peaks_db(f[above], psd[above], raw_nyquist)
    if peaks:
        listed = ", ".join(
            f"{hz:.0f} Hz ({rms:.3g} rad/s RMS, {_share(rms, raw_rms)} % of the raw noise power)"
            for hz, rms in peaks
        )
        detail += f"; dominant raw peaks at {listed}"
        measures[f"noise.{axis}.peak_hz"] = float(peaks[0][0])
        measures[f"noise.{axis}.peak_rms"] = float(peaks[0][1])
    else:
        # Motor noise is often a hump tens of Hz wide, which the narrow-peak detector does not
        # call a peak: the highest point above says where it is.
        detail += f"; no narrow raw peak between {NOISE_FROM_HZ:.0f} and {top:.0f} Hz"
    detail += f"; {_filters(ctx.log.params)}"
    if "SENS_BOARD_ROT" not in ctx.log.params:
        detail += "; SENS_BOARD_ROT not in the log, no board rotation assumed"
    if raw.missing >= MIN_MISSING:
        kept_s = sum(t1 - t0 for t0, t1 in raw.runs)
        detail += (
            f"; spectra over the {kept_s:.0f} s of unbroken raw samples "
            f"({raw.missing * 100:.0f} % of the raw samples are missing outside the logging "
            f"dropouts)"
        )
    detail += "."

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
    # One clock for the three axes, so the holes (FIFO messages the logger skipped, which are
    # not logging dropouts) are found once. No spectrum interpolates across one.
    runs, missing = unbroken_runs(Signal("derived:noise.raw", t, body[0], "rad/s"), spans)
    out = AnalyzerOutput()
    for i, axis in enumerate(AXES):
        filtered = sig(ctx, f"rate.{axis}.measured")
        if filtered is None:
            out.not_applicable.append(f"{axis}: the log has no rate.{axis}.measured")
            continue
        raw_axis = _Raw(Signal(f"derived:noise.{axis}.raw", t, body[i], "rad/s"), source, runs,
                        missing)
        finding, plot, measures, derived = _axis(ctx, axis, raw_axis, filtered, hull)
        out.findings.append(finding)
        if plot is not None:
            out.plots.append(plot)
        out.measures.update(measures)
        out.derived.update(derived)
    return out


ANALYZER = Analyzer("noise", "tuning", ("multicopter",), CANONICALS, run)
