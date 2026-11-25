"""Compare: a real log against its simulated replay, segment by segment (engine/compare.py)."""

from __future__ import annotations

import functools
import json

import pytest

from spectra_flight.engine.compare import (
    AGREE,
    COMPARISON_FORMAT,
    COMPARISON_VERSION,
    MIN_COMPARED_S,
    RATE_LOWPASS_HZ,
    SIGNALS,
    SKIP_S,
    CompareError,
    compare_logs,
    format_comparison,
    write_comparison,
)
from spectra_flight.engine.pipeline import build_context
from tests.synth import REPLAY_SHA256, quad_hover_log, replay_pair, replay_timeline

SIM_SHA = "cd" * 32


@functools.cache
def _pair(overrides: tuple = (), cut_short: int | None = None, doublets: tuple | None = None):
    kw = {} if doublets is None else {"angle_doublets": doublets}
    return replay_pair(dict(overrides) or None, cut_short, **kw)


@functools.cache
def _compared(overrides: tuple = (), cut_short: int | None = None,
              doublets: tuple | None = None):
    real, sim, plan = _pair(overrides, cut_short, doublets)
    return compare_logs(build_context(real), REPLAY_SHA256, build_context(sim), SIM_SHA, plan)


def test_the_same_vehicle_agrees():
    c = _compared()
    _, _, plan = _pair()
    truth = replay_timeline(plan)
    assert [p.index for p in c.segments] == list(range(len(plan.segments)))
    for placed, (t0, flown) in zip(c.segments, truth, strict=True):
        assert placed.t0_sim == pytest.approx(t0, abs=0.05)
        assert placed.flown_s == pytest.approx(flown, abs=0.05)
        assert placed.note == ""
    for name in ("roll", "pitch", "roll_rate", "pitch_rate"):
        s = c.signals[name]
        assert s.verdict == "agrees", (name, s)
        assert s.normalised < 0.15, (name, s)
    assert -1.0 <= c.vertical["thrust_pct"] <= 1.0, c.vertical


def test_a_changed_vehicle_differs():
    """Roll inertia tripled: a doubled one is worth only about 0.31 in closed loop (the rate
    loop gives most of it back), a hair over AGREE."""
    c = _compared((("inertia", (0.075, 0.028, 0.045)),))
    assert c.signals["roll_rate"].verdict == "differs", c.signals["roll_rate"]
    assert c.signals["roll_rate"].normalised >= 0.4, c.signals["roll_rate"]
    assert c.signals["pitch_rate"].verdict == "agrees", c.signals["pitch_rate"]
    assert c.signals["pitch_rate"].normalised < 0.15, c.signals["pitch_rate"]


def test_what_a_doubled_inertia_is_worth():
    """Pins the rate comparison's sensitivity to a doubled roll inertia, whatever AGREE
    becomes."""
    same = _compared().signals
    doubled = _compared((("inertia", (0.05, 0.028, 0.045)),)).signals
    roll = doubled["roll_rate"].normalised
    assert 0.25 <= roll <= 0.4, doubled["roll_rate"]
    assert roll >= 3.0 * same["roll_rate"].normalised, (roll, same["roll_rate"])
    assert doubled["pitch_rate"].normalised == pytest.approx(
        same["pitch_rate"].normalised, abs=0.05)


def test_a_thrust_error_is_vertical():
    c = _compared((("t_max_n", 5.25),))  # 5 % more thrust in the simulator
    assert 4.0 <= c.vertical["thrust_pct"] <= 6.0, c.vertical
    assert c.signals["roll"].verdict == "agrees", c.signals["roll"]
    assert c.signals["pitch"].verdict == "agrees", c.signals["pitch"]


def test_quiet_axes_are_not_compared():
    c = _compared(doublets=(0.15, 0.15, 0.0))  # no yaw setpoint change
    assert c.signals["yaw"].verdict == "not compared", c.signals["yaw"]
    assert c.signals["yaw"].normalised is None
    assert c.signals["roll"].verdict == "agrees"


def test_measures_side_by_side():
    c = _compared()
    rows = {m["name"]: m for m in c.measures}
    row = rows["rate.roll.tracking_error_rms"]
    assert row["real"] is not None and row["sim"] is not None
    assert row["difference"] == pytest.approx(row["sim"] - row["real"])
    assert all(set(m) == {"name", "real", "sim", "difference", "spread"} for m in c.measures)
    for m in c.measures:  # only the measures both logs give
        assert m["real"] is not None and m["sim"] is not None


def test_a_cut_segment_is_reported():
    """Review Focus 4: a segment cut short is reported and compared over what was flown; the
    others in full."""
    c = _compared(cut_short=1)
    _, _, plan = _pair(cut_short=1)
    assert len(c.segments) == len(plan.segments)
    cut = c.segments[1]
    assert cut.note.startswith("cut short at 6"), cut.note
    assert cut.flown_s - SKIP_S == pytest.approx(4.0, abs=0.1)
    for placed, segment in zip(c.segments, plan.segments, strict=True):
        if placed.index != 1:
            assert placed.note == ""
            assert placed.flown_s == pytest.approx(len(segment.roll_deg) / 50.0, abs=0.05)
    full = sum(len(s.roll_deg) / 50.0 - SKIP_S for k, s in enumerate(plan.segments) if k != 1)
    assert c.compared_s == pytest.approx(full + cut.flown_s - SKIP_S, abs=0.2)
    assert cut.flown_s - SKIP_S >= MIN_COMPARED_S
    assert c.per_segment[1]["roll"].rms_diff is not None  # compared over the 4 s flown
    assert 1 in [v["index"] for v in c.vertical["per_segment"]]


def test_a_log_with_no_offboard_span_raises():
    real, _, plan = _pair()
    with pytest.raises(CompareError, match="no segment"):
        compare_logs(build_context(real), REPLAY_SHA256, build_context(quad_hover_log()),
                     SIM_SHA, plan)


def test_a_plan_of_another_log():
    """Review Focus 5."""
    real, sim, plan = _pair()
    other = "ef" * 32
    with pytest.raises(CompareError) as raised:
        compare_logs(build_context(real), other, build_context(sim), SIM_SHA, plan)
    assert REPLAY_SHA256 in str(raised.value) and other in str(raised.value)


def test_comparison_file(tmp_path):
    c = _compared()
    path = tmp_path / "flight.comparison.json"
    write_comparison(c, path)
    raw = path.read_bytes()
    assert b"\r\n" not in raw and raw.endswith(b"\n")
    data = json.loads(raw.decode("utf-8"))
    assert data["format"] == COMPARISON_FORMAT and data["version"] == COMPARISON_VERSION
    assert list(data)[:2] == ["format", "version"]
    assert list(data["signals"]) == list(SIGNALS)
    for seg in data["segments"]:
        assert list(seg["signals"]) == list(SIGNALS)
    assert data["real"] == {"log": "real.ulg", "sha256": REPLAY_SHA256}
    assert data["sim"]["sha256"] == SIM_SHA
    assert data["agree"] == AGREE
    assert data["rate_lowpass_hz"] == RATE_LOWPASS_HZ
    for key in ("dv_diff_m_s", "thrust_pct", "drag_1_s", "per_segment"):
        assert key in data["vertical"]
    lines = format_comparison(c)
    text = "\n".join(lines)
    assert text.isascii()
    assert "roll_rate" in text and "thrust" in text and "rate.roll.tracking_error_rms" in text
