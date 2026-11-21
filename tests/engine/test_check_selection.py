"""The `when` clause: its parser, the selection kind of every measure, and how a check file
with `when` and `min_duration_s` is read and refused."""

from __future__ import annotations

import pytest

from spectra_flight.engine.analyzers import catalogue
from spectra_flight.engine.analyzers.base import SELECTIONS
from spectra_flight.engine.check_selection import Clause, parse_when
from spectra_flight.engine.checks import (
    NOT_MEASURED,
    CheckFileError,
    CheckSet,
    apply_checks,
    load_checks,
    parse_checks,
)
from spectra_flight.engine.results import Finding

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
    assert {n for n, k in kinds.items() if n.startswith("summary.")} == {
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
