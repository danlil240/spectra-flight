"""Compare: a real log against its simulated replay, segment by segment (engine/compare.py)."""

from __future__ import annotations

import functools
import json
import re
import warnings
from dataclasses import replace

import numpy as np
import pytest

from spectra_flight.engine import compare
from spectra_flight.engine.compare import (
    AGREE,
    COMPARISON_FORMAT,
    COMPARISON_VERSION,
    FEED_FORWARD_NOTE,
    MIN_COMPARED_S,
    QUIET,
    RATE_LOWPASS_HZ,
    SIGNALS,
    SKIP_S,
    YAW_FF_MIN_RAD_S,
    YAW_FF_SETTLE_S,
    CompareError,
    Placed,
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
    """One thrust error and one vertical drag for the whole comparison; per segment a thrust
    error with the drag held at the pooled value, as a diagnostic of the spread."""
    c = _compared((("t_max_n", 5.25),))  # 5 % more thrust in the simulator
    assert 4.0 <= c.vertical["thrust_pct"] <= 6.0, c.vertical
    assert 0.0 <= c.vertical["drag_1_s"] <= 5.0, c.vertical
    per = c.vertical["per_segment"]
    assert len(per) == len(c.segments)
    assert all(set(v) == {"index", "dv_diff_m_s", "thrust_pct"} for v in per)
    assert all(3.0 <= v["thrust_pct"] <= 7.0 for v in per), per
    assert c.signals["roll"].verdict == "agrees", c.signals["roll"]
    assert c.signals["pitch"].verdict == "agrees", c.signals["pitch"]


def test_quiet_axes_are_not_compared():
    c = _compared(doublets=(0.15, 0.15, 0.0))  # no yaw setpoint change
    assert c.signals["yaw"].verdict == "not compared", c.signals["yaw"]
    assert c.signals["yaw"].normalised is None
    assert c.signals["roll"].verdict == "agrees"


YAW_DOUBLETS = (0.15, 0.15, 0.13)  # rad: the largest yaw doublet that pins no motor (0.14 does)


def _vertical_spans(eps: float, mu: float, climb_m_s: float) -> list:
    """Ten 14.5 s spans of the speed difference two vehicles of drag mu make when the simulated
    one has 1 + eps times the real one's thrust, solved from d' = -eps a_T - mu d with the real
    vehicle's whole vertical thrust acceleration a_T = g - v_real' - mu v_real, its vertical speed
    swinging +-climb_m_s (what compare leaves out of a_T is the mu v_real term)."""
    from scipy.integrate import solve_ivp

    spans = []
    for k in range(10):
        t = np.arange(0.0, 14.5, 1.0 / 125.0)

        def v_real(tt, k=k):
            return -climb_m_s * np.cos(0.4 * tt + k)

        def slope(tt, d, k=k):
            a_t = compare.GRAVITY - 0.4 * climb_m_s * np.sin(0.4 * tt + k) - mu * v_real(tt)
            return [-eps * a_t - mu * d[0]]

        d = solve_ivp(slope, (0.0, t[-1]), [0.5 * np.sin(k)], t_eval=t, rtol=1e-9,
                      atol=1e-11).y[0]
        spans.append(compare._VerticalSpan(k, t, d, compare.GRAVITY * np.diff(t)
                                           - np.diff(v_real(t)), 0.0))
    return spans


def test_the_thrust_fit_reads_the_speed_difference_itself():
    """SIH's changed vehicle's +40 % at its drag of 1 1/s, the real vehicle holding its height
    within +-0.5 m/s: one thrust error and one drag over all spans, from the speed difference
    the model makes (an equation-error fit of the integral form read 0.352 and 0.869: there the
    left-out drag of the real vehicle builds up over each span). At +-1.5 m/s it reads 0.355:
    the cost of leaving that term out."""
    eps, mu = compare.thrust_fit(_vertical_spans(0.4, 1.0, 0.5))
    assert eps == pytest.approx(0.4, abs=0.015) and mu == pytest.approx(1.0, abs=0.05)
    eps, mu = compare.thrust_fit(_vertical_spans(0.0, 1.0, 0.5))
    assert eps == pytest.approx(0.0, abs=1e-6) and mu == pytest.approx(1.0, abs=1e-3)
    eps, _ = compare.thrust_fit(_vertical_spans(0.4, 1.0, 1.5))
    assert 0.34 <= eps <= 0.37


def _response_as_built(span, mu: float) -> np.ndarray:
    """The first-order response as Task 7 wrote it, e^(-mu t) * cumsum(inc e^(mu mid)): exact,
    but it overflows past about 142 s at mu = 5."""
    mid = 0.5 * (span.t[:-1] + span.t[1:])
    return np.concatenate([[0.0], np.cumsum(span.inc * np.exp(mu * mid))]) * np.exp(-mu * span.t)


def test_the_thrust_response_cannot_overflow():
    """A span of 290 s (--segment-s is bounded only by --max-s) at the drag's bound: finite and
    without a warning; on a 15 s span the same value as the form it replaced."""
    t = np.arange(0.0, 290.0, 1.0 / 50.0)
    inc = compare.GRAVITY * np.diff(t) * (1.0 + 0.1 * np.sin(t[:-1]))
    long = compare._VerticalSpan(0, t, np.zeros(len(t)), inc, 0.0)
    with warnings.catch_warnings(), np.errstate(over="raise", invalid="raise"):
        warnings.simplefilter("error")
        x, y = long.response(compare.MAX_DRAG_1_S)  # y's tail underflows to 0, as it should
    assert np.isfinite(x).all() and np.isfinite(y).all()
    # settled at a_T / mu, a_T swinging by a tenth
    assert x[-1] == pytest.approx(compare.GRAVITY / compare.MAX_DRAG_1_S, rel=0.12)
    short = compare._VerticalSpan(0, t[:750], np.zeros(750), inc[:749], 0.0)
    for mu in (0.0, 1.0, compare.MAX_DRAG_1_S):
        assert short.response(mu)[0] == pytest.approx(_response_as_built(short, mu), rel=1e-9,
                                                      abs=1e-12)


def test_nothing_compared_says_why(monkeypatch):
    """When every placed segment has less than MIN_COMPARED_S to compare, the notes say so, not
    "not in both logs"."""
    monkeypatch.setattr(compare, "MIN_COMPARED_S", 100.0)
    real, sim, plan = _pair()
    c = compare_logs(build_context(real), REPLAY_SHA256, build_context(sim), SIM_SHA, plan)
    assert c.compared_s == 0.0
    for name in SIGNALS:
        assert c.signals[name].verdict == "not compared"
        assert c.signals[name].note == "no segment has 100 s or more to compare", c.signals[name]
    text = "\n".join(format_comparison(c))
    assert "Vertical: not compared (no segment has 100 s or more to compare)" in text
    assert "in both logs" not in text


def test_a_segment_with_still_setpoints_says_why_it_is_not_found():
    """A segment whose roll and pitch setpoints do not move cannot be placed by them."""
    real, sim, plan = _pair()
    still = replace(plan.segments[1], roll_deg=[0.0] * len(plan.segments[1].roll_deg),
                    pitch_deg=[1.0] * len(plan.segments[1].pitch_deg))
    plan = replace(plan, segments=[plan.segments[0], still, *plan.segments[2:]])
    c = compare_logs(build_context(real), REPLAY_SHA256, build_context(sim), SIM_SHA, plan)
    assert c.segments[1].t0_sim is None
    assert c.segments[1].note == ("not found in the simulated log (its roll and pitch setpoints "
                                  "do not move: nothing to place it by)"), c.segments[1]
    assert c.segments[2].t0_sim is not None


def test_the_same_vehicle_agrees_on_yaw():
    """A yaw doublet of 0.13 rad moves yaw just above QUIET (1.03 deg RMS over the compared
    spans; the default 0.1 rad leaves it at 0.80, not compared); the same vehicle agrees, and
    with no yaw feed-forward in the real log nothing is left out."""
    c = _compared(doublets=YAW_DOUBLETS)
    yaw = c.signals["yaw"]
    assert yaw.verdict == "agrees", yaw
    assert yaw.rms_diff / yaw.normalised > QUIET["angle_deg"], yaw  # the real yaw's RMS
    assert yaw.normalised < 0.15, yaw
    assert yaw.note == "", yaw


def _placed(flown_s: float = 10.0) -> Placed:
    return Placed(0, 100.0, 300.0, flown_s, "")


def test_yaw_is_the_absolute_difference_wrapped():
    """Each PX4 tracks the same absolute yaw setpoint in its own estimate: the difference is
    taken as it is, wrapped, never relative to the value SKIP_S into the segment (a transient
    there would become an offset for the whole segment)."""
    t_real = np.arange(99.0, 111.0, 0.01)
    t_sim = t_real + 200.0
    real = (t_real, np.full(len(t_real), 179.5))
    sim = (t_sim, np.full(len(t_sim), -179.5))  # one degree on, across the wrap
    sums = compare._segment_sums("yaw", real, sim, _placed())
    assert np.sqrt(sums.diff / sums.n) == pytest.approx(1.0, abs=1e-9)
    # a 10-degree spike 0.1 s long at SKIP_S on the simulated side, level otherwise
    spike = np.where(np.abs(t_sim - (300.0 + SKIP_S)) < 0.05, 10.0, 0.0)
    sums = compare._segment_sums("yaw", (t_real, np.zeros(len(t_real))), (t_sim, spike),
                                 _placed())
    assert np.sqrt(sums.diff / sums.n) < 1.5  # relative to SKIP_S it would be about 10


def test_a_step_inside_the_left_out_samples_is_not_motion():
    """The kept yaw samples sit on two levels, the step between them entirely inside the
    samples left out for the feed-forward (stock-1's segment 8: 344 deg before the turn, 358
    after): the real signal's spread is taken about each contiguous kept run's own mean, so
    the step does not count as motion and yaw is too quiet to judge."""
    t_real = np.arange(99.0, 111.0, 0.01)
    yaw_real = np.where(t_real < 105.5, -16.0, -2.0) + 0.1 * np.sin(3.0 * t_real)
    t_sim = t_real + 200.0
    yaw_sim = np.where(t_real < 105.5, -16.0, -2.0) + 0.1 * np.cos(3.0 * t_real)

    def free(times):  # the turn and its settle time left out
        return (times < 104.5) | (times > 107.0)

    sums = compare._segment_sums("yaw", (t_real, yaw_real), (t_sim, yaw_sim), _placed(), free)
    assert sums.left_out == pytest.approx(250, abs=2)
    rms_real = np.sqrt(sums.spread / sums.n)
    assert rms_real == pytest.approx(0.1 / np.sqrt(2.0), rel=0.15)  # the ripple, not the step
    judged = compare._judged("yaw", sums, "")
    assert judged.verdict == "not compared", judged
    assert judged.note.startswith("too little motion"), judged
    # with nothing left out the span is one run: its spread is about the segment's mean
    whole = compare._segment_sums("yaw", (t_real, yaw_real), (t_sim, yaw_sim), _placed())
    kept = (t_real >= 100.0 + SKIP_S) & (t_real <= 110.0)
    assert whole.spread == pytest.approx(
        float(np.sum((yaw_real[kept] - yaw_real[kept].mean()) ** 2)), rel=1e-12)


def _with_feed_forward(real, spans):
    """The real flight with vehicle_attitude_setpoint.yaw_sp_move_rate 0.3 rad/s over spans
    (log time, s) and 0 elsewhere."""
    key = ("vehicle_attitude_setpoint", 0)
    topic = real.topics[key]
    t = topic["timestamp"]
    ff = np.zeros(len(t))
    for t0, t1 in spans:
        ff[(t >= t0) & (t < t1)] = 0.3
    return replace(real, topics={**real.topics, key: {**topic, "yaw_sp_move_rate": ff}})


def test_the_yaw_feed_forward_is_left_out():
    """Samples where the real flight fed yaw forward (and YAW_FF_SETTLE_S after) are left out
    of yaw and yaw rate, and the note says how many and why; roll and pitch are untouched."""
    real, sim, plan = _pair()
    plain = _compared()
    t0 = plan.segments[0].t0
    ff_span = (t0 + SKIP_S, t0 + SKIP_S + 3.0)
    real_ff = _with_feed_forward(real, [ff_span])
    c = compare_logs(build_context(real_ff), REPLAY_SHA256, build_context(sim), SIM_SHA, plan)
    first = c.segments[0]
    compared = first.flown_s - SKIP_S
    expected = 100.0 * (3.0 + YAW_FF_SETTLE_S) / compared
    for name in ("yaw", "yaw_rate"):
        note = c.per_segment[0][name].note
        share = float(re.search(r"(\d+) % of the samples left out", note).group(1))
        assert share == pytest.approx(expected, abs=1.5), (name, note)
        assert note.endswith(FEED_FORWARD_NOTE), note
        assert "of the samples left out" in note
        assert c.signals[name].note.endswith(FEED_FORWARD_NOTE), c.signals[name]
        for k in range(1, len(c.segments)):  # the other segments: nothing left out
            assert c.per_segment[k][name].note == plain.per_segment[k][name].note
    for name in ("roll", "pitch", "roll_rate", "pitch_rate"):
        assert c.signals[name] == plain.signals[name]
    assert 0.0 < YAW_FF_MIN_RAD_S < 0.3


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
    assert data["yaw_feed_forward"] == {"min_rad_s": YAW_FF_MIN_RAD_S,
                                        "settle_s": YAW_FF_SETTLE_S}
    keys = list(data)
    assert keys[keys.index("skip_s"):keys.index("skip_s") + 3] == [
        "skip_s", "vertical_skip_s", "max_drag_1_s"]
    assert data["vertical_skip_s"] == compare.VERTICAL_SKIP_S
    assert data["max_drag_1_s"] == compare.MAX_DRAG_1_S
    lines = format_comparison(c)
    text = "\n".join(lines)
    assert text.isascii()
    assert "roll_rate" in text and "thrust" in text and "rate.roll.tracking_error_rms" in text
    # the pooled thrust with its per-segment range beside it
    per = [v["thrust_pct"] for v in c.vertical["per_segment"]]
    low, high = (f"{round(v, 1) + 0.0:+.1f}" for v in (min(per), max(per)))
    assert f"per segment {low} to {high} %" in text, text


# --- plan 3, Task 0 -------------------------------------------------------------------------

# compare_logs on replay_pair() as it was when the filters lived in the model fit (pinned
# before they moved to engine/filters.py)
_POOLED_NORMALISED = {
    "roll": 0.06302515946616873,
    "pitch": 0.06717973021364723,
    "yaw": None,
    "roll_rate": 0.062016867291408956,
    "pitch_rate": 0.07062769578330698,
    "yaw_rate": None,
}


def test_the_filters_did_not_change():
    c = _compared()
    assert set(c.signals) == set(_POOLED_NORMALISED)
    for name, pinned in _POOLED_NORMALISED.items():
        got = c.signals[name].normalised
        if pinned is None:
            assert got is None, name
        else:
            assert got == pytest.approx(pinned, abs=1e-12), name


def _thinned_to_10_hz(log):
    """The log with vehicle_angular_velocity cut to 10 Hz (every row whose 0.1 s slot is new)."""
    key = ("vehicle_angular_velocity", 0)
    topic = log.topics[key]
    slot = np.floor(np.asarray(topic["timestamp"], dtype=np.float64) * 10.0 + 1e-6)
    keep = np.concatenate(([True], np.diff(slot) > 0))
    return replace(log, topics={**log.topics,
                                key: {k: np.asarray(v)[keep] for k, v in topic.items()}})


def test_a_slow_rate_topic_is_noted():
    real, sim, plan = _pair()
    c = compare_logs(build_context(_thinned_to_10_hz(real)), REPLAY_SHA256, build_context(sim),
                     SIM_SHA, plan)
    for name in ("roll_rate", "pitch_rate"):
        assert "at 10 Hz: not low-passed" in c.signals[name].note, c.signals[name]
        assert "at 10 Hz: not low-passed" in c.per_segment[0][name].note
    for name in ("roll", "pitch"):
        assert "low-passed" not in c.signals[name].note
    plain = _compared()
    for name in ("roll_rate", "pitch_rate"):
        assert "low-passed" not in plain.signals[name].note, plain.signals[name]


def test_the_simulated_rate_filter_ends_at_what_was_flown():
    """R-36: the simulated log is in Hold after the span, and its levelling must not leak into
    the filtered rate: a jump of 1 rad/s at the span's end leaves the last 0.1 s unchanged."""
    t = np.arange(0.0, 30.0, 0.01)
    base = 0.3 * np.sin(2.0 * t)
    t0, t1 = 5.0, 20.0
    jumped = base + np.where(t > t1, 1.0, 0.0)
    t_a, y_a = compare._lowpassed((t, base), t0, t1)
    t_b, y_b = compare._lowpassed((t, jumped), t0, t1)
    assert t_a[-1] == pytest.approx(t1) and np.array_equal(t_a, t_b)
    last = t_a > t1 - 0.1
    assert last.sum() >= 10
    assert np.max(np.abs(y_a[last] - y_b[last])) < 0.001
    # the same through the segment's sums: the simulated side ends at what was flown
    t_real = np.arange(99.0, 125.0, 0.01)
    t_sim = t_real + 200.0
    flown = 14.0
    sim_y = 0.3 * np.sin(2.0 * t_real) + np.where(t_real > 100.0 + flown, 1.0, 0.0)
    flat = 0.3 * np.sin(2.0 * t_real)
    with_jump = compare._segment_sums("roll_rate", (t_real, flat), (t_sim, sim_y),
                                      Placed(0, 100.0, 300.0, flown, ""))
    without = compare._segment_sums("roll_rate", (t_real, flat), (t_sim, flat),
                                    Placed(0, 100.0, 300.0, flown, ""))
    assert with_jump.diff == pytest.approx(without.diff, abs=0.01 * with_jump.n * 1e-3)


def test_a_segment_never_flown_with_later_ones_placed():
    """Three segments, the second absent from the simulated log: it is "not found", the first
    and third are compared."""
    real, sim, plan = _pair()
    second = plan.segments[1]
    absent = replace(second, roll_deg=[-x - 3.0 for x in second.roll_deg],
                     pitch_deg=[x + 7.0 for x in reversed(second.pitch_deg)])
    plan = replace(plan, segments=[plan.segments[0], absent, plan.segments[2]])
    c = compare_logs(build_context(real), REPLAY_SHA256, build_context(sim), SIM_SHA, plan)
    assert c.segments[1].t0_sim is None
    assert c.segments[1].note.startswith("not found in the simulated log"), c.segments[1]
    assert c.segments[0].t0_sim is not None and c.segments[2].t0_sim is not None
    assert c.per_segment[1]["roll"].note == "not placed"
    assert c.per_segment[0]["roll"].rms_diff is not None
    assert c.per_segment[2]["roll"].rms_diff is not None
    assert c.signals["roll"].verdict == "agrees", c.signals["roll"]
