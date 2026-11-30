"""The `when` clause: its parser, the selection kind of every measure, how a check file with
`when` and `min_duration_s` is read and refused, and how a selected check is evaluated by
rerunning the analyzers on the selected spans."""

from __future__ import annotations

import numpy as np
import pytest
import yaml

from spectra_flight.engine import check_selection
from spectra_flight.engine.analyzers import ALL, base, catalogue
from spectra_flight.engine.analyzers.base import SELECTIONS, AnalysisContext
from spectra_flight.engine.check_selection import Clause, parse_when, selection_spans
from spectra_flight.engine.checks import (
    NOT_MEASURED,
    CheckFileError,
    CheckSet,
    apply_checks,
    load_checks,
    parse_checks,
)
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import Finding
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import _velocity_profile, quad_hover_log

BASE = {"name": "x", "measure": "rate.roll.overshoot", "max": 1}


def test_parse_when():
    assert parse_when("mode == POSITION and speed_setpoint < 0.2") == (
        Clause("mode", "==", "POSCTL"), Clause("speed_setpoint", "<", 0.2))
    assert parse_when("mode in [MISSION, HOLD]") == (
        Clause("mode", "in", ("AUTO_MISSION", "AUTO_LOITER")),)
    assert parse_when("in_air == false") == (Clause("in_air", "==", False),)


def test_every_measure_declares_a_valid_selection():
    kinds = {name: info.selection for name, (info, _job) in catalogue().items()}
    assert set(kinds.values()) <= set(SELECTIONS)
    assert kinds["summary.flight_time_s"] == "flight"
    assert kinds["rate.roll.overshoot"] == "mode"
    assert kinds["commands.position.horizontal_error_rms_m"] == "sample"
    assert kinds["commands.sent_count"] == "event"
    assert kinds["commands.offboard.time_s"] == "mode"
    assert kinds["commands.limits.speed_ratio"] == "mode"
    whole = (
        "summary.", "drag.", "hover.drag.", "cruise.drag.",
        "vtol.", "model.", "hover.model.", "cruise.model.", "validation.", "crash.",
    )
    assert {n for n, k in kinds.items() if n.startswith(whole)} == {
        n for n, k in kinds.items() if k == "flight"}


def _text(item: dict) -> str:
    lines = ["checks:"]
    first = True
    for key, value in {**BASE, **item}.items():
        text = f"{value!r}" if isinstance(value, str) else str(value)
        lines.append(f"  {'- ' if first else '  '}{key}: {text}")
        first = False
    return "\n".join(lines) + "\n"


def test_check_with_when_parses():
    checks, _ = parse_checks(_text({"when": "mode == POSITION", "min_duration_s": 20}), "f")
    (check,) = checks.checks
    assert check.when == (Clause("mode", "==", "POSCTL"),)
    assert check.when_text == "mode == POSITION"
    assert check.min_duration_s == 20.0


def test_a_check_without_when_has_none():
    (check,) = parse_checks(_text({}), "f")[0].checks
    assert (check.when, check.when_text, check.min_duration_s) == ((), "", 0.0)


def test_a_sample_clause_is_accepted_on_a_sample_measure():
    item = {"measure": "commands.position.horizontal_error_rms_m",
            "when": "mode == POSITION and speed < 1"}
    (check,) = parse_checks(_text(item), "f")[0].checks
    assert [c.name for c in check.when] == ["mode", "speed"]


def test_ground_is_accepted_on_an_event_measure():
    (check,) = parse_checks(
        _text({"measure": "commands.sent_count", "when": "in_air == false"}), "f")[0].checks
    assert check.when == (Clause("in_air", "==", False),)


@pytest.mark.parametrize("item, words", [
    ({"when": "mode == POSITON"}, ["POSITON"]),
    ({"when": "mode == POSCTL or mode == STAB"}, ["or"]),
    ({"when": "speed < 1"}, ["speed", "rate.roll.overshoot"]),
    ({"when": "in_air == false"}, ["in_air", "rate.roll.overshoot"]),
    ({"measure": "summary.flight_time_s", "when": "mode == POSCTL"}, ["summary.flight_time_s"]),
    ({"min_duration_s": 5}, ["min_duration_s", "when"]),
    ({"when": "mode == POSCTL", "min_duration_s": -1}, ["min_duration_s"]),
    ({"when": 3}, ["when"]),
])
def test_rejects(item, words):
    with pytest.raises(CheckFileError) as exc:
        parse_checks(_text(item), "f")
    for word in words:
        assert word in str(exc.value)
    assert "'x'" in str(exc.value)


def test_a_check_with_when_is_not_measured_until_it_is_evaluated():
    checks, _ = parse_checks(_text({"when": "mode == POSITION", "required": True}), "f")
    finding = Finding("rate.roll", "tuning", "info", "Roll", "", 0.5,
                      measures={"rate.roll.overshoot": 1.0})
    block = apply_checks(checks, [finding], {"rate.roll.overshoot": 0.5})
    (row,) = block["results"]
    assert (row["outcome"], row["value"], row["finding"]) == (NOT_MEASURED, None, None)
    assert (finding.level, finding.check, finding.limit) == ("info", None, None)
    assert isinstance(checks, CheckSet)


def test_a_selected_check_keeps_the_built_in_whole_flight_check(tmp_path):
    path = tmp_path / "checks.yaml"
    path.write_text(_text({"name": "Hover overshoot", "when": "mode == POSITION"}),
                    encoding="utf-8")
    checks = load_checks(path)
    on_measure = [c for c in checks.checks if c.measure == "rate.roll.overshoot"]
    assert sorted(bool(c.when) for c in on_measure) == [False, True]
    assert "Roll rate overshoot" in {c.name for c in on_measure}


def test_a_selected_check_cannot_reuse_a_kept_built_in_name(tmp_path):
    path = tmp_path / "checks.yaml"
    path.write_text(_text({"name": "Roll rate overshoot", "when": "mode == POSITION"}),
                    encoding="utf-8")
    with pytest.raises(CheckFileError, match="Roll rate overshoot"):
        load_checks(path)


# --- evaluation: the analyzers rerun on the selected spans ------------------------------------
def _run(log, items: list[dict]):
    checks, _ = parse_checks(yaml.safe_dump({"checks": items}), "test")
    return analyze_log(log, ALL, checks)[0]


def _finding(results, fid: str) -> Finding:
    return next(f for f in results.findings if f.id == fid)


def _row(results, name: str) -> dict:
    return next(r for r in results.checks["results"] if r["name"] == name)


def _context(log) -> AnalysisContext:
    return AnalysisContext(log, detect_vehicle(log), segment_flight(log))


def test_selection_spans():
    ctx = _context(quad_hover_log(commands=True))        # OFFBOARD 80-100 s
    assert ctx.selection is None

    def spans(text, kind="mode"):
        return [(round(a, 1), round(b, 1)) for a, b in selection_spans(parse_when(text), ctx, kind)]

    assert spans("mode == POSCTL") == [(8.0, 60.0)]
    assert spans("mode in [MISSION, OFFBOARD]") == [(60.0, 110.0)]
    assert spans("mode != POSCTL") == [(60.0, 110.0)]
    assert spans("in_air == true") == [(8.0, 110.0)]
    assert spans("in_air == false", "event")[0] == (0.0, 8.0)
    # an event measure's modes cover the whole log: the synthetic nav_state is POSCTL from 0 s
    assert spans("in_air != true and mode == POSCTL", "event") == [(0.0, 8.0)]
    assert spans("mode == OFFBOARD and in_air == true", "event") == [(80.0, 100.0)]
    # a sample clause intersects with the span clauses; the synth climbs straight up 8-16 s
    assert spans("mode == POSCTL and speed < 0.2", "sample")[0][0] == 8.0
    assert spans("mode == MISSION and speed < 0.2", "sample")[0][0] >= 98.0


def test_mode_selection_finds_the_oscillation_where_it_is():
    log = quad_hover_log(rate_osc_hz=12.0)               # burst 30-40 s, inside POSCTL (8-60 s)
    results = _run(log, [
        {"name": "Osc pos", "measure": "oscillation.roll.peak_rms", "max": 1e9,
         "when": "mode == POSCTL"},
        {"name": "Osc mis", "measure": "oscillation.roll.peak_rms", "max": 1e9,
         "when": "mode == MISSION"},
    ])
    pos, mis = _finding(results, "check.osc_pos"), _finding(results, "check.osc_mis")
    assert pos.value > 3 * (mis.value or 0.0)
    assert abs(_row(results, "Osc pos")["selected_s"] - 52.0) < 0.5
    assert (pos.job, pos.level, pos.check, pos.title) == ("tuning", "pass", "Osc pos", "Osc pos")
    assert pos.measures == {"oscillation.roll.peak_rms": 1.0}
    assert pos.window == pytest.approx((8.0, 60.0), abs=0.2)
    description = catalogue()["oscillation.roll.peak_rms"][0].description
    assert pos.detail == f"{description} over mode == POSCTL: 52 s selected."
    whole = _finding(results, "tuning.oscillation.roll")
    assert pos.plot == whole.plot and pos.signals == whole.signals
    row = _row(results, "Osc pos")
    assert (row["outcome"], row["finding"], row["when"]) == (
        "pass", "check.osc_pos", "mode == POSCTL")
    assert row["value"] == pytest.approx(pos.value)


def test_selected_check_leaves_the_whole_flight_finding_alone():
    log = quad_hover_log(rate_osc_hz=12.0)
    whole = {"name": "Osc whole", "measure": "oscillation.roll.peak_rms", "max": 1e9}
    alone = _finding(_run(log, [whole]), "tuning.oscillation.roll")
    results = _run(log, [whole, {"name": "Osc pos", "measure": "oscillation.roll.peak_rms",
                                 "max": 1e-12, "when": "mode == POSCTL"}])
    shared = _finding(results, "tuning.oscillation.roll")
    assert (shared.value, shared.level, shared.check, shared.limit) == (
        alone.value, "pass", "Osc whole", alone.limit)
    selected = _finding(results, "check.osc_pos")
    assert selected.level == "fail" and selected.value != shared.value
    assert results.measures["oscillation.roll.peak_rms"] == shared.value
    assert {"when", "selected_s"}.isdisjoint(_row(results, "Osc whole"))  # a whole-flight row


def test_unmatched_selection():
    log = quad_hover_log()                               # no commands knob: never in OFFBOARD
    item = {"name": "Off", "measure": "rate.roll.overshoot", "max": 1, "when": "mode == OFFBOARD"}
    results = _run(log, [item])
    finding = _finding(results, "check.off")
    assert (finding.level, finding.value, finding.window) == ("info", None, None)
    assert finding.detail == "Not measured over mode == OFFBOARD: the flight never matched."
    assert (_row(results, "Off")["outcome"], _row(results, "Off")["selected_s"]) == (
        NOT_MEASURED, 0.0)
    assert results.worst_level() != "fail"

    required = _run(log, [{**item, "required": True}])
    assert _finding(required, "check.off").level == "fail"
    assert _row(required, "Off")["outcome"] == "fail"
    assert required.worst_level() == "fail"              # the exit rule gives 1


def test_min_duration_not_met():
    results = _run(quad_hover_log(), [{"name": "Long hover", "measure": "rate.roll.overshoot",
                                       "max": 1, "when": "mode == POSCTL",
                                       "min_duration_s": 100}])
    finding = _finding(results, "check.long_hover")
    assert (finding.level, finding.value) == ("info", None)
    assert finding.detail == "Not measured over mode == POSCTL: 52.0 s selected, 100 s needed."
    assert _row(results, "Long hover")["outcome"] == NOT_MEASURED


def test_short_selection_is_not_measured_with_the_reason(monkeypatch):
    monkeypatch.setattr(check_selection, "selection_spans", lambda *args: [(30.0, 33.0)])
    results = _run(quad_hover_log(), [{"name": "Short", "measure": "rate.roll.overshoot",
                                       "max": 1, "when": "mode == POSCTL"}])
    finding = _finding(results, "check.short")
    assert (finding.level, finding.value) == ("info", None)
    assert finding.detail.startswith("Not measured over mode == POSCTL: ")
    # the step analyzer's own reason: 3 s holds too few step windows
    assert "Roll rate step response not measured: only 3 windows" in finding.detail
    assert _row(results, "Short")["selected_s"] == pytest.approx(3.0)
    assert not [f for f in results.findings if f.id.startswith("engine.")]


def test_a_sample_clause_on_a_missing_signal_is_not_measured():
    log = quad_hover_log()                    # no velocity_loop: no velocity setpoint
    results = _run(log, [{"name": "Slow", "measure": "commands.position.horizontal_error_rms_m",
                          "max": 1, "when": "mode == POSCTL and speed_setpoint < 1"}])
    finding = _finding(results, "check.slow")
    assert (finding.level, finding.value) == ("info", None)
    assert finding.detail == ("Not measured over mode == POSCTL and speed_setpoint < 1: "
                              "the log has no trajectory_setpoint.vx.")
    assert (_row(results, "Slow")["outcome"], _row(results, "Slow")["selected_s"]) == (
        NOT_MEASURED, 0.0)
    assert check_selection.selection_spans(
        parse_when("speed_setpoint < 1"), _context(log), "sample") == []


def test_hold_offset_is_the_rms_while_hovering():
    results = _run(quad_hover_log(commands=True, hold_offset_m=0.5), [{
        "name": "Hover hold", "measure": "commands.position.horizontal_error_rms_m",
        "max": 1.0, "when": "mode == POSITION and speed_setpoint < 0.2", "min_duration_s": 10}])
    assert abs(_finding(results, "check.hover_hold").value - 0.5) < 0.02


def test_hold_offset_needs_commands():
    with pytest.raises(ValueError, match="hold_offset_m needs commands"):
        quad_hover_log(hold_offset_m=0.5)


def _speed_setpoint(log):
    sp = log.topics[("trajectory_setpoint", 0)]
    return sp["timestamp"], np.hypot(sp["velocity[0]"], sp["velocity[1]"])


def test_setpoint_names_read_the_demand_not_the_controller_output():
    """speed_setpoint and climb_setpoint are trajectory_setpoint.velocity, what the flight
    asks for; vehicle_local_position_setpoint's velocity adds the position controller's
    correction of the very error a hover check measures."""
    log = quad_hover_log(velocity_loop=True)
    ctx = _context(log)
    want = {text: selection_spans(parse_when(text), ctx, "sample")
            for text in ("speed_setpoint < 0.2", "climb_setpoint > 1")}
    assert all(want.values())
    controller = log.topics[("vehicle_local_position_setpoint", 0)]
    for axis in ("vx", "vy", "vz"):                       # a large correction on every axis
        controller[axis] = controller[axis] + 5.0
    for text, spans in want.items():
        assert selection_spans(parse_when(text), _context(log), "sample") == spans
    demand = log.topics[("trajectory_setpoint", 0)]
    t = demand["timestamp"]
    up = -demand["velocity[2]"]                            # NED down, so up is its negative
    for t0, t1 in want["climb_setpoint > 1"]:
        inside = (t >= t0) & (t < t1 - 1e-6)
        assert inside.any() and (up[inside] > 1).all()


def test_sample_condition_selects_slow_setpoints_only():
    log = quad_hover_log(velocity_loop=True)
    measure = "commands.position.horizontal_error_rms_m"
    results = _run(log, [
        {"name": "Slow", "measure": measure, "max": 99,
         "when": "mode == POSCTL and speed_setpoint < 0.2"},
        {"name": "Pos", "measure": measure, "max": 99, "when": "mode == POSCTL"},
    ])
    slow, pos = _row(results, "Slow"), _row(results, "Pos")
    assert 0.0 < slow["selected_s"] < pos["selected_s"]
    assert slow["value"] is not None and slow["outcome"] == "pass"
    spans = selection_spans(parse_when("mode == POSCTL and speed_setpoint < 0.2"),
                            _context(log), "sample")
    assert sum(t1 - t0 for t0, t1 in spans) == pytest.approx(slow["selected_s"])
    t, speed = _speed_setpoint(log)
    for t0, t1 in spans:      # a span runs from its first sample to its last plus one period
        inside = (t >= t0) & (t < t1 - 1e-6)
        assert inside.any() and (speed[inside] < 0.2).all()


def test_nan_setpoint_is_not_selected():
    log = quad_hover_log(velocity_loop=True)
    sp = log.topics[("trajectory_setpoint", 0)]
    t, speed = _speed_setpoint(log)
    ctx = _context(log)
    vx = np.where((t >= 9.0) & (t < 10.0), np.nan, sp["velocity[0]"])  # one second of NaN
    sp["velocity[0]"] = vx
    nan_t = t[np.isnan(vx)]
    assert speed[(t >= 8.0) & (t < 12.0)].max() == 0.0                # hovering there otherwise
    for text in ("speed_setpoint < 0.2", "speed_setpoint != 99"):    # NaN != 99 is True in numpy
        spans = selection_spans(parse_when(text), ctx, "sample")
        assert spans
        assert not any(t0 <= x < t1 - 1e-6 for x in nan_t for t0, t1 in spans)

    sp["velocity[0]"] = np.full(len(t), np.nan)                       # NaN throughout
    sp["velocity[1]"] = np.full(len(t), np.nan)
    results = _run(log, [{"name": "Slow", "measure": "commands.position.horizontal_error_rms_m",
                          "max": 1, "when": "speed_setpoint < 0.2"}])
    finding = _finding(results, "check.slow")
    assert (finding.level, finding.value) == ("info", None)
    assert finding.detail == (
        "Not measured over speed_setpoint < 0.2: trajectory_setpoint velocity is not set "
        "there (position-only setpoints).")
    assert _row(results, "Slow")["outcome"] == NOT_MEASURED
    assert not [f for f in results.findings if f.id.startswith("engine.")]


def test_position_only_setpoints_are_not_measured_with_the_reason():
    """The synthetic offboard stream sends positions only (velocity NaN), as a position-only
    offboard does and as PX4's Hold does: speed_setpoint selects none of it, and says why."""
    log = quad_hover_log(commands=True, velocity_loop=True)        # OFFBOARD 80-100 s
    measure = "commands.position.horizontal_error_rms_m"
    results = _run(log, [
        {"name": "Off slow", "measure": measure, "max": 99,
         "when": "mode == OFFBOARD and speed_setpoint < 0.2"},
        {"name": "Off climb", "measure": measure, "max": 99,
         "when": "mode == OFFBOARD and climb_setpoint < 1"},
        {"name": "Off", "measure": measure, "max": 99, "when": "mode == OFFBOARD"},
        {"name": "Pos slow", "measure": measure, "max": 99,
         "when": "mode == POSCTL and speed_setpoint < 0.2"},
    ])
    why = "trajectory_setpoint velocity is not set there (position-only setpoints)."
    for name in ("Off slow", "Off climb"):
        row = _row(results, name)
        assert (row["outcome"], row["selected_s"]) == (NOT_MEASURED, 0.0)
        assert _finding(results, row["finding"]).detail.endswith(": " + why)
    assert _row(results, "Off")["value"] is not None             # mode == alone selects it
    assert _row(results, "Pos slow")["value"] is not None        # the demand is set in POSCTL


def test_sample_signals_are_loaded_with_the_analyzers_that_take_sample_clauses():
    """A filtered load (required_topics) keeps every topic a sample clause reads whenever an
    analyzer with a sample measure runs."""
    from spectra_flight.engine import topic_map
    from spectra_flight.engine.analyzers import required_topics

    wanted = topic_map.topics_for(
        name for names in check_selection.SAMPLE_SIGNALS.values() for name in names)
    assert "trajectory_setpoint" in wanted
    for analyzer in ALL:
        if any(info.selection == "sample" for info in analyzer.measures):
            assert wanted <= required_topics([analyzer]), analyzer.name


def test_height_condition():
    log = quad_hover_log()
    t = np.arange(0.0, 120.0, 0.001)
    height = -np.cumsum(_velocity_profile(t, False)[2]) * 0.001
    above = t[height > 1.0]
    spans = selection_spans(parse_when("height_m > 1"), _context(log), "sample")
    assert len(spans) == 1
    assert spans[0] == pytest.approx((above[0], above[-1]), abs=0.5)
    assert 8.0 < spans[0][0] and spans[0][1] < 110.0     # inside the air time, minus the climb
    assert selection_spans(parse_when("height_m > 20"), _context(log), "sample") == []
    climb = selection_spans(parse_when("climb_setpoint > 1"),
                            _context(quad_hover_log(velocity_loop=True)), "sample")
    assert climb and all(8.0 <= t0 and t1 <= 110.0 for t0, t1 in climb)


def test_event_selection_counts_ground_commands():
    results = _run(quad_hover_log(commands=True), [
        {"name": "Ground", "measure": "commands.sent_count", "max": 99, "when": "in_air == false"},
        {"name": "In pos", "measure": "commands.sent_count", "max": 99,
         "when": "in_air == true and mode == POSCTL"},
        {"name": "Pos", "measure": "commands.sent_count", "max": 99, "when": "mode == POSCTL"},
    ])
    assert _finding(results, "check.ground").value == 2   # arm 4.5 s, takeoff 7.0 s
    assert _finding(results, "check.in_pos").value == 1   # mission start 59.8 s
    # an event measure's modes cover the whole log, and the synthetic nav_state is POSCTL from
    # the log's start, so the ground commands count too
    assert _finding(results, "check.pos").value == 3
    assert results.measures["commands.sent_count"] == 3


def test_offboard_measures_follow_the_selection():
    results = _run(quad_hover_log(commands=True), [
        {"name": "Off time", "measure": "commands.offboard.time_s", "max": 99,
         "when": "mode == OFFBOARD"},
        {"name": "Off in pos", "measure": "commands.offboard.time_s", "max": 99,
         "when": "in_air == true and mode == POSCTL"},
    ])
    assert _finding(results, "check.off_time").value == pytest.approx(20.0, abs=0.5)
    missing = _finding(results, "check.off_in_pos")
    assert (missing.value, missing.level) == (None, "info")
    assert "never in Offboard mode" in missing.detail


def test_checks_without_when_are_unchanged(monkeypatch):
    log = quad_hover_log(commands=True)
    results = analyze_log(log, ALL)[0]

    def rerun_disabled(*args, **kwargs):
        raise AssertionError("no check has a when, so nothing is rerun")

    monkeypatch.setattr(base, "_evaluate_selected", rerun_disabled)
    again = analyze_log(log, ALL)[0]
    assert again.findings == results.findings and again.measures == results.measures
    assert again.checks == results.checks
    assert all({"when", "selected_s"}.isdisjoint(r) for r in results.checks["results"])


def test_selected_checks_with_one_slug_get_distinct_ids():
    log = quad_hover_log()
    item = {"measure": "rate.roll.overshoot", "max": 1, "when": "mode == POSCTL"}
    results = _run(log, [{"name": "Hover hold", **item}, {"name": "hover-hold", **item}])
    ids = [f.id for f in results.findings]
    assert len(ids) == len(set(ids))
    assert (_row(results, "Hover hold")["finding"], _row(results, "hover-hold")["finding"]) == (
        "check.hover_hold", "check.hover_hold_2")
    assert _finding(results, "check.hover_hold_2").check == "hover-hold"


def test_a_selected_check_named_after_a_checked_measure_gets_its_own_id():
    log = quad_hover_log()                    # no commands: no finding shows the measure
    measure = "commands.unanswered_count"
    results = _run(log, [
        {"name": "Every command answered", "measure": measure, "max": 0, "required": True},
        {"name": measure, "measure": measure, "max": 0, "when": "in_air == true"},
    ])
    ids = [f.id for f in results.findings]
    assert len(ids) == len(set(ids))
    assert _row(results, "Every command answered")["finding"] == "check.commands_unanswered_count"
    row = _row(results, measure)
    assert row["finding"] == "check.commands_unanswered_count_2"
    assert _finding(results, row["finding"]).check == measure
