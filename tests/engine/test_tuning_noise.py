import dataclasses
import functools
import math
import re

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers import tuning
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.tuning import noise
from spectra_flight.engine.fifo import unroll_fifo
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import quad_hover_log

AXES = ("roll", "pitch", "yaw")
HULL = (8.0, 110.0)
PSD_UNIT = "dB re (rad/s)²/Hz"


def _run(log, segments=None):
    ctx = AnalysisContext(log, detect_vehicle(log), segments or segment_flight(log))
    return run_analyzers(ctx, [noise.ANALYZER])


@functools.cache
def _synth(**overrides):
    out, na = _run(quad_hover_log(gyro_fifo=True, **overrides))
    assert na == []
    return out


def _finding(out, axis):
    return next(f for f in out.findings if f.id == f"tuning.noise.{axis}")


def _with(log, topics=None, drop=(), params=None):
    """A copy of the log with topics added or replaced, some dropped, params overridden."""
    new_topics = {k: v for k, v in log.topics.items() if k[0] not in drop}
    new_topics.update(topics or {})
    return dataclasses.replace(
        log, topics=new_topics, logged_topics=sorted(new_topics),
        params={**log.params, **(params or {})},
    )


def _peak_hz(psd, lo=20.0):
    above = psd.t >= lo
    return float(psd.t[above][np.argmax(psd.y[above])])


# --- the synthetic 120 Hz line -----------------------------------------------------------------
def test_noise_finds_the_120_hz_line():
    out = _synth()
    for axis in AXES:
        f = _finding(out, axis)
        assert f.level == "info"
        assert f.job == "tuning"
        assert f.unit == "rad/s"
        raw = out.measures[f"noise.{axis}.raw_rms"]
        filtered = out.measures[f"noise.{axis}.filtered_rms"]
        assert f.value == raw
        assert raw > filtered > 0.0
        # the line alone is 0.05/sqrt(2) = 0.035 rad/s RMS
        assert raw == pytest.approx(math.hypot(0.05 / math.sqrt(2), filtered), rel=0.15)
        assert out.measures[f"noise.{axis}.peak_hz"] == pytest.approx(120.0, abs=2.0)
        assert out.measures[f"noise.{axis}.peak_rms"] == pytest.approx(0.05 / math.sqrt(2),
                                                                       rel=0.1)
        assert re.search(r"\b1[12]\d Hz", f.detail)
        assert _peak_hz(out.derived[f"noise.{axis}.raw_psd"]) == pytest.approx(120.0, abs=2.0)


def test_the_filtered_spectrum_has_no_120_hz_line():
    out = _synth()
    for axis in AXES:
        raw = out.derived[f"noise.{axis}.raw_psd"]
        filtered = out.derived[f"noise.{axis}.filtered_psd"]
        at = np.argmin(np.abs(filtered.t - 120.0))
        assert raw.y[np.argmin(np.abs(raw.t - 120.0))] > filtered.y[at] + 20.0


def test_the_detail_names_rms_and_the_filter_parameters():
    detail = _finding(_synth(), "roll").detail
    assert "20 Hz" in detail
    assert "raw" in detail and "filtered" in detail
    assert "IMU_GYRO_CUTOFF 30 Hz" in detail
    assert "IMU_DGYRO_CUTOFF 20 Hz" in detail
    for name in ("IMU_GYRO_NF0_FRQ", "IMU_GYRO_NF0_BW", "IMU_GYRO_NF1_FRQ", "IMU_GYRO_NF1_BW",
                 "IMU_GYRO_DNF_EN"):
        assert name in detail
    assert "sensor_gyro_fifo" in detail


def test_the_dynamic_notch_parameters_are_listed_when_present():
    dnf = {"IMU_GYRO_DNF_EN": 3.0, "IMU_GYRO_DNF_HMC": 3.0, "IMU_GYRO_DNF_BW": 15.0,
           "IMU_GYRO_DNF_MIN": 25.0}
    text = noise._filters({"IMU_GYRO_CUTOFF": 30.0, **dnf})
    assert ("IMU_GYRO_DNF_EN 3, IMU_GYRO_DNF_HMC 3, IMU_GYRO_DNF_BW 15 Hz, "
            "IMU_GYRO_DNF_MIN 25 Hz") in text
    # absent, the dynamic notch's details are not listed as missing; the switch still is
    text = noise._filters({"IMU_GYRO_CUTOFF": 30.0})
    assert "IMU_GYRO_DNF_EN" in text
    assert not any(n in text for n in ("DNF_HMC", "DNF_BW", "DNF_MIN"))


def test_findings_point_at_the_in_air_hull():
    out = _synth()
    for axis in AXES:
        f = _finding(out, axis)
        assert f.window == pytest.approx(HULL, abs=0.2)
        assert f.plot == f"tuning.noise.{axis}"
        assert f.signals == [
            f"vehicle_angular_velocity.xyz[{AXES.index(axis)}]",
            f"derived:noise.{axis}.raw_psd",
            f"derived:noise.{axis}.filtered_psd",
        ]


def test_the_noise_plot_is_one_frequency_panel_in_db():
    out = _synth()
    for axis in AXES:
        plot = next(p for p in out.plots if p.id == f"tuning.noise.{axis}")
        assert plot.job == "tuning"
        (panel,) = plot.panels
        assert panel.x == "frequency"
        assert panel.signals == [f"derived:noise.{axis}.raw_psd",
                                 f"derived:noise.{axis}.filtered_psd"]
        assert panel.labels == ["raw", "filtered"]
        assert "dB" in panel.ylabel and "(rad/s)²/Hz" in panel.ylabel
        assert plot.window == _finding(out, axis).window
        for kind in ("raw_psd", "filtered_psd"):
            psd = out.derived[f"noise.{axis}.{kind}"]
            assert psd.name == f"derived:noise.{axis}.{kind}"
            assert psd.unit == PSD_UNIT
            assert np.all(np.isfinite(psd.y))
            assert psd.t[0] == 0.0
        assert out.derived[f"noise.{axis}.raw_psd"].t[-1] == pytest.approx(1000.0, abs=1.0)
        assert out.derived[f"noise.{axis}.filtered_psd"].t[-1] == pytest.approx(125.0, abs=1.0)


def test_the_detail_names_where_the_raw_spectrum_is_highest_and_each_peak_share():
    detail = _finding(_synth(), "roll").detail
    assert re.search(r"highest at 1[12]\d Hz", detail)
    # the line holds nearly all the raw power above 20 Hz
    share = re.search(r"1[12]\d Hz \([\d.]+ rad/s RMS, (\d+) % of the raw noise power\)", detail)
    assert share and 80 <= int(share.group(1)) <= 100


def test_raw_rms_over_the_common_band_leaves_out_what_the_filtered_rate_cannot_show():
    base = _synth()
    log = quad_hover_log(gyro_fifo=True)
    out, na = _run(_with(log, _extra_line_on_board_x(log, hz=300.0, amp=0.1)))
    assert na == []
    # 300 Hz is above the 250 Hz filtered rate's 125 Hz Nyquist: in the full band only
    assert out.measures["noise.roll.raw_rms"] > 1.5 * base.measures["noise.roll.raw_rms"]
    assert out.measures["noise.roll.raw_rms_common"] == pytest.approx(
        base.measures["noise.roll.raw_rms_common"], rel=0.05)
    assert base.measures["noise.roll.raw_rms_common"] <= base.measures["noise.roll.raw_rms"]
    detail = _finding(out, "roll").detail
    assert "up to 125 Hz" in detail and "up to 1000 Hz" in detail
    assert _finding(out, "roll").value == out.measures["noise.roll.raw_rms"]


def test_a_missing_board_rotation_is_assumed_none_and_said_so():
    log = quad_hover_log(gyro_fifo=True)
    params = {k: v for k, v in log.params.items() if k != "SENS_BOARD_ROT"}
    out, na = _run(dataclasses.replace(log, params=params))
    assert na == []
    assert "SENS_BOARD_ROT not in the log" in _finding(out, "roll").detail
    assert "SENS_BOARD_ROT not in the log" not in _finding(_synth(), "roll").detail


# --- holes in the FIFO ---------------------------------------------------------------------
def _drop_messages(log, keep):
    """The log with only the FIFO messages where keep(timestamp_sample) is True."""
    fifo = log.topics[("sensor_gyro_fifo", 0)]
    mask = keep(fifo["timestamp_sample"])
    return _with(log, {("sensor_gyro_fifo", 0): {k: v[mask] for k, v in fifo.items()}})


def test_fifo_holes_are_not_interpolated_the_unbroken_runs_give_the_spectrum():
    rng = np.random.default_rng(3)
    log = quad_hover_log(gyro_fifo=True)
    n = len(log.topics[("sensor_gyro_fifo", 0)]["timestamp_sample"])
    random_keep = rng.random(n) < 0.4

    def keep(ts):
        # 8..60 s: 60 % of the messages lost at random (as on the octo logs); 60..110 s: one
        # message lost every 3 s, leaving unbroken runs of about 3 s
        holes = (ts >= 8.0) & (ts < 60.0) & ~random_keep
        every_3_s = (ts >= 60.0) & (np.abs(np.mod(ts, 3.0) - 1.5) < 0.0015)
        return ~holes & ~every_3_s

    out, na = _run(_drop_messages(log, keep))
    assert na == []
    full = _synth()
    for axis in AXES:
        # Tolerance 10 %: the runs cover 60..110 s instead of 8..110 s of the same flight.
        for name in ("raw_rms", "raw_rms_common", "filtered_rms"):
            key = f"noise.{axis}.{name}"
            assert out.measures[key] == pytest.approx(full.measures[key], rel=0.10), key
        assert out.measures[f"noise.{axis}.peak_hz"] == pytest.approx(120.0, abs=2.0)


def test_a_fifo_with_holes_everywhere_gives_value_none_naming_the_coverage():
    rng = np.random.default_rng(4)
    log = quad_hover_log(gyro_fifo=True)
    n = len(log.topics[("sensor_gyro_fifo", 0)]["timestamp_sample"])
    random_keep = rng.random(n) < 0.4
    out, na = _run(_drop_messages(log, lambda ts: random_keep))
    assert na == []
    for axis in AXES:
        f = _finding(out, axis)
        assert f.value is None and f.level == "info"
        assert f.window == pytest.approx(HULL, abs=0.2)
        m = re.search(r"not continuous: (\d+) % of its samples are missing", f.detail)
        assert m and 55 <= int(m.group(1)) <= 65
        assert "unbroken" in f.detail
    assert out.plots == []


# --- frames and sources --------------------------------------------------------------------
def _extra_line_on_board_x(log, hz=300.0, amp=0.05):
    """The log's FIFO with a line at `hz` added to the board x axis only."""
    fifo = dict(log.topics[("sensor_gyro_fifo", 0)])
    dt = fifo["dt"].astype(np.float64) * 1e-6
    n = fifo["samples"].astype(np.int64)
    scale = fifo["scale"].astype(np.float64)
    for k in range(32):
        t_k = fifo["timestamp_sample"] - (n - 1 - k) * dt
        line = np.round(amp * np.sin(2 * np.pi * hz * t_k) / scale)
        fifo[f"x[{k}]"] = np.where(k < n, fifo[f"x[{k}]"] + line, fifo[f"x[{k}]"]).astype(np.int16)
    return {("sensor_gyro_fifo", 0): fifo}


def test_board_rotation_moves_the_board_x_line_to_body_pitch():
    log = quad_hover_log(gyro_fifo=True)
    log = _with(log, _extra_line_on_board_x(log), params={"SENS_BOARD_ROT": 2.0})  # yaw 90
    out, na = _run(log)
    assert na == []
    pitch = out.derived["noise.pitch.raw_psd"]
    roll = out.derived["noise.roll.raw_psd"]
    at = np.argmin(np.abs(pitch.t - 300.0))
    assert pitch.y[at] > roll.y[at] + 20.0


def test_unsupported_board_rotation_is_not_applicable_naming_the_value():
    out, na = _run(_with(quad_hover_log(gyro_fifo=True), params={"SENS_BOARD_ROT": 34.0}))
    assert out.findings == []
    assert len(na) == 1 and na[0]["analyzer"] == "noise"
    assert "SENS_BOARD_ROT" in na[0]["reason"] and "34" in na[0]["reason"]


def test_no_raw_gyro_is_not_applicable_with_the_profile_bit():
    out, na = _run(quad_hover_log())
    assert out.findings == []
    assert len(na) == 1 and na[0]["analyzer"] == "noise"
    assert "SDLOG_PROFILE" in na[0]["reason"] and "256" in na[0]["reason"]


def _sensor_gyro(log, rate_hz):
    """sensor_gyro at `rate_hz`: the unrolled FIFO (board frame) taken every n-th sample."""
    t, xyz = unroll_fifo(log.topics[("sensor_gyro_fifo", 0)])
    step = int(round(2000.0 / rate_hz))
    t, xyz = t[::step], xyz[:, ::step]
    return {("sensor_gyro", 0): {"timestamp": t + 1e-4, "timestamp_sample": t,
                                 "x": xyz[0], "y": xyz[1], "z": xyz[2]}}


def test_sensor_gyro_at_its_native_rate_stands_in_for_the_fifo():
    log = quad_hover_log(gyro_fifo=True)
    log = _with(log, _sensor_gyro(log, 1000.0), drop=("sensor_gyro_fifo",))
    out, na = _run(log)
    assert na == []
    f = _finding(out, "roll")
    assert "sensor_gyro" in f.detail and "sensor_gyro_fifo" not in f.detail
    assert out.measures["noise.roll.peak_hz"] == pytest.approx(120.0, abs=2.0)
    assert out.measures["noise.roll.raw_rms"] > out.measures["noise.roll.filtered_rms"]


def test_slow_sensor_gyro_is_not_applicable_naming_its_rate_and_the_profile_bit():
    log = quad_hover_log(gyro_fifo=True)
    log = _with(log, _sensor_gyro(log, 100.0), drop=("sensor_gyro_fifo",))
    out, na = _run(log)
    assert out.findings == []
    assert "100 Hz" in na[0]["reason"] and "256" in na[0]["reason"]


def test_the_fifo_wins_over_a_slow_sensor_gyro():
    log = quad_hover_log(gyro_fifo=True)
    assert log.has("sensor_gyro")  # logged at about 1 Hz, as on the public logs
    assert "sensor_gyro_fifo" in _finding(_synth(), "roll").detail


def test_no_air_time_long_enough_gives_value_none_findings():
    log = quad_hover_log(gyro_fifo=True)
    # a dropout every 0.9 s: no in-air span holds one 1 s spectrum segment
    log = dataclasses.replace(log, dropouts=[(t, 0.05) for t in np.arange(8.0, 110.0, 0.9)])
    out, na = _run(log)
    assert na == []
    for axis in AXES:
        f = _finding(out, axis)
        assert f.value is None and f.level == "info"
        assert f.window == pytest.approx(HULL, abs=0.2)
        # the dropouts cut the air time, which held a segment before: they are named
        assert "no in-air span between logging dropouts holds a 1 s spectrum segment" in f.detail
    assert out.plots == []


def test_no_flight_is_not_applicable():
    out, na = _run(quad_hover_log(gyro_fifo=True, never_armed=True))
    assert out.findings == []
    assert "in-air" in na[0]["reason"]


def test_registered_and_its_topics_are_loaded():
    assert noise.ANALYZER in tuning.ANALYZERS
    assert noise.ANALYZER in analyzers.ALL
    assert noise.ANALYZER.name == "noise"
    assert noise.ANALYZER.job == "tuning"
    assert noise.ANALYZER.vehicle_classes == ("multicopter", "fixed_wing")
    topics = analyzers.required_topics(analyzers.ALL)
    assert {"sensor_gyro_fifo", "sensor_gyro", "vehicle_angular_velocity"} <= topics


# --- public logs -----------------------------------------------------------------------------
def _real(path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    return _run(load_ulog(path, topics))


@pytest.mark.reallog
def test_clean_quad_fifo_gives_noise_on_every_axis(fifo_clean_path):
    out, na = _real(fifo_clean_path)
    assert na == []
    for axis in AXES:
        f = _finding(out, axis)
        assert f.value is not None and math.isfinite(f.value)
        assert out.measures[f"noise.{axis}.raw_rms"] > out.measures[f"noise.{axis}.filtered_rms"]
        assert out.derived[f"noise.{axis}.raw_psd"].t[-1] == pytest.approx(1000.0, abs=1.0)
        assert "IMU_GYRO_CUTOFF 20 Hz" in f.detail
    # the motor-noise hump around 180 Hz on roll: too wide for a narrow peak, still named
    roll = _finding(out, "roll").detail
    assert re.search(r"highest at 1[5-9]\d Hz; no narrow raw peak", roll)
    # the motor hump lies below the 334 Hz Nyquist of the filtered rate: in the common band
    rc = out.measures["noise.roll.raw_rms_common"]
    assert 0.8 * out.measures["noise.roll.raw_rms"] < rc <= out.measures["noise.roll.raw_rms"]
    assert "not continuous" not in roll


@pytest.mark.reallog
def test_octo_fifo_with_large_dropouts_completes(fifo_octo_path):
    out, na = _real(fifo_octo_path)
    assert na == []
    assert {f.id for f in out.findings} == {f"tuning.noise.{axis}" for axis in AXES}
    for f in out.findings:
        assert f.level == "info" and f.window is not None and f.value is None
        # the binding cause is the logging dropouts (no span between them over 0.15 s); about
        # 44 % of the 8.4 kHz samples are not logged outside them besides
        assert (
            "no in-air span between logging dropouts holds a 1 s spectrum segment (the longest "
            "is 0.15 s)"
        ) in f.detail, f.detail
        m = re.search(r"also misses (\d+) % of its samples outside the dropouts", f.detail)
        assert m and 35 <= int(m.group(1)) <= 55


@pytest.mark.reallog
def test_unstable_quad_raw_noise_is_its_oscillation(fifo_unstable_path):
    out, na = _real(fifo_unstable_path)
    assert na == []
    roll = _finding(out, "roll")
    m = re.search(
        r"dominant raw peaks at (\d+) Hz \([\d.]+ rad/s RMS, (\d+) % of the raw", roll.detail
    )
    assert m, roll.detail
    assert 40 <= int(m.group(1)) <= 44 and int(m.group(2)) >= 70


@pytest.mark.reallog
def test_vibrating_quad_noise_names_its_37_hz_pitch_line(fifo_vibrating_path):
    out, na = _real(fifo_vibrating_path)
    assert na == []
    expected = {"roll": 0.640, "pitch": 0.274, "yaw": 0.0713}  # raw rad/s RMS up to 1 kHz
    for axis, value in expected.items():
        f = _finding(out, axis)
        assert f.level == "info" and f.value == pytest.approx(value, rel=0.10)
        assert "IMU_GYRO_CUTOFF 25 Hz" in f.detail
    assert re.search(r"dominant raw peaks at 3[6-8] Hz", _finding(out, "pitch").detail)
    assert "no narrow raw peak" in _finding(out, "roll").detail


@pytest.mark.reallog
def test_octo_quiet_fifo_and_octo_log_give_no_noise(fifo_octo_quiet_path, octo_log_path):
    out, na = _real(fifo_octo_quiet_path)
    assert na == []
    for axis in AXES:
        f = _finding(out, axis)
        assert f.value is None and f.level == "info"
        assert "no in-air span between logging dropouts holds a 1 s spectrum segment" in f.detail
        m = re.search(r"also misses (\d+) % of its samples outside the dropouts", f.detail)
        assert m and 35 <= int(m.group(1)) <= 55
    out, na = _real(octo_log_path)  # no FIFO, sensor_gyro at 1 Hz
    assert out.findings == []
    assert len(na) == 1 and "SDLOG_PROFILE bit 8" in na[0]["reason"]


@pytest.mark.reallog
def test_quad_log_without_raw_gyro_is_not_applicable(quad_log_path):
    out, na = _real(quad_log_path)
    assert out.findings == []
    assert len(na) == 1 and "no raw gyro at a useful rate" in na[0]["reason"]
    assert "SDLOG_PROFILE bit 8" in na[0]["reason"]
