"""Check files: parsing and validation, merging with the built-in checks, and how a check
reaches a finding."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from spectra_flight.engine.analyzers import ALL, WITH_MODEL, catalogue
from spectra_flight.engine.checks import (
    NOT_MEASURED,
    Check,
    CheckFileError,
    CheckSet,
    apply_checks,
    count_outcomes,
    default_checks,
    load_checks,
    parse_checks,
)
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import Finding
from tests.synth import quad_hover_log

DATA = Path(__file__).parent / "data"


def _file(tmp_path, text: str) -> Path:
    path = tmp_path / "checks.yaml"
    path.write_text(text, encoding="utf-8")
    return path


def _finding(fid="tuning.rate.roll.step", level="info", value=12.0, measures=None, **kw):
    return Finding(fid, "tuning", level, "Roll rate step response", "detail", value, "%",
                   measures={"rate.roll.overshoot": 100.0} if measures is None else measures, **kw)


def _set(*checks: Check) -> CheckSet:
    return CheckSet(tuple(checks), "test")


# --- the file ---------------------------------------------------------------------------------
def test_a_file_is_read_with_its_defaults(tmp_path):
    path = _file(tmp_path, """
vehicle: quad_x500
checks:
  - name: Roll overshoot
    measure: rate.roll.overshoot
    max: 0.2
  - name: Satellites
    measure: summary.gps_min_satellites
    min: 10
    level: warning
    required: true
""")
    checks = load_checks(path)
    assert checks.source == str(path) and checks.vehicle == "quad_x500"
    own = {c.name: c for c in checks.checks}
    assert own["Roll overshoot"] == Check("Roll overshoot", "rate.roll.overshoot", 0.2)
    assert own["Satellites"] == Check(
        "Satellites", "summary.gps_min_satellites", None, 10.0, "warning", True
    )
    # the built-in checks run too, except those on a measure the file restates
    measures = [c.measure for c in checks.checks]
    assert measures.count("rate.roll.overshoot") == 1
    assert measures.count("summary.gps_min_satellites") == 1
    assert "summary.vibration_max_m_s2" in measures
    assert len(checks.checks) == len(default_checks().checks)


def test_defaults_replace_runs_only_the_files_checks(tmp_path):
    path = _file(tmp_path, """
defaults: replace
checks:
  - name: Roll overshoot
    measure: rate.roll.overshoot
    max: 0.2
""")
    assert [c.name for c in load_checks(path).checks] == ["Roll overshoot"]


def test_restating_a_measure_replaces_every_built_in_check_on_it(tmp_path):
    path = _file(tmp_path, """
checks:
  - name: Vibration for this frame
    measure: summary.vibration_max_m_s2
    max: 45
""")
    on_vibration = [c for c in load_checks(path).checks if "vibration" in c.measure]
    assert on_vibration == [Check("Vibration for this frame", "summary.vibration_max_m_s2", 45.0)]


@pytest.mark.parametrize(("text", "said"), [
    ("checks:\n  - name: A\n    measure: rate.roll.overshot\n    max: 1\n",
     "'rate.roll.overshot' is not a measure"),
    ("checks:\n  - name: A\n    measure: roll.overshoot\n    max: 1\n",
     "did you mean rate.roll.overshoot"),
    ("checks:\n  - name: A\n    measure: rate.roll.overshoot\n", "needs max, min or required"),
    ("checks:\n  - name: A\n    measure: rate.roll.overshoot\n    max: high\n",
     "max must be a number"),
    ("checks:\n  - name: A\n    measure: rate.roll.overshoot\n    max: true\n",
     "max must be a number"),
    ("checks:\n  - name: A\n    measure: rate.roll.overshoot\n    max: 1\n    min: 2\n",
     "min 2 is above max 1"),
    ("checks:\n  - name: A\n    measure: rate.roll.overshoot\n    max: 1\n    level: info\n",
     "level must be one of"),
    ("checks:\n  - name: A\n    measure: rate.roll.overshoot\n    max: 1\n    limit: 3\n",
     "unknown key limit"),
    ("checks:\n  - name: A\n    measure: rate.roll.overshoot\n    max: 1\n    required: soon\n",
     "required must be true or false"),
    ("checks:\n  - measure: rate.roll.overshoot\n    max: 1\n", "a check needs a name"),
    ("checks:\n  - name: A\n    max: 1\n", "a check needs a measure"),
    ("checks:\n  - name: A\n    measure: rate.roll.overshoot\n    max: 1\n"
     "  - name: A\n    measure: rate.pitch.overshoot\n    max: 1\n", "used by two checks"),
    ("checks: 3\n", "checks must be a list"),
    ("limits: []\n", "unknown key limits"),
    ("defaults: maybe\nchecks: []\n", "defaults must be extend or replace"),
    ("- a\n- b\n", "a check file is a mapping"),
    ("checks: [\n", "not valid YAML"),
])
def test_a_bad_file_is_an_error_that_names_the_problem(tmp_path, text, said):
    path = _file(tmp_path, text)
    with pytest.raises(CheckFileError) as exc:
        load_checks(path)
    assert said in str(exc.value) and str(path) in str(exc.value)


def test_an_error_names_the_check(tmp_path):
    path = _file(tmp_path, "checks:\n  - name: Hover hold\n    measure: nope\n    max: 1\n")
    with pytest.raises(CheckFileError, match="check 'Hover hold'"):
        load_checks(path)


def test_a_missing_file_is_a_check_file_error(tmp_path):
    with pytest.raises(CheckFileError, match="cannot read the check file"):
        load_checks(tmp_path / "nope.yaml")


def test_a_name_shared_with_a_built_in_check_on_another_measure_is_refused(tmp_path):
    path = _file(tmp_path, "checks:\n  - name: Vibration\n    measure: rate.roll.delay_s\n"
                           "    max: 1\n")
    with pytest.raises(CheckFileError, match="also a built-in check"):
        load_checks(path)


def test_the_built_in_file_is_valid_and_every_name_is_unique():
    checks = default_checks().checks
    assert len(checks) == 29 and len({c.name for c in checks}) == 29
    assert default_checks().source == "default"
    assert parse_checks("checks: []\n", "x")[1] == "extend"


# --- a check reaches a finding ----------------------------------------------------------------
def test_a_check_sets_the_level_and_the_limit_in_the_findings_unit():
    f = _finding()
    block = apply_checks(_set(Check("Roll overshoot", "rate.roll.overshoot", 0.2)), [f],
                         {"rate.roll.overshoot": 0.12})
    assert (f.level, f.limit, f.limit_kind, f.check) == ("pass", 20.0, "max", "Roll overshoot")
    assert block == {"file": "test", "vehicle": "", "results": [{
        "name": "Roll overshoot", "measure": "rate.roll.overshoot", "value": 0.12,
        "outcome": "pass", "finding": f.id,
    }]}


@pytest.mark.parametrize(("level", "value", "want"), [
    ("fail", 0.25, "fail"), ("warning", 0.25, "warning"), ("fail", 0.2, "pass"),
])
def test_a_broken_check_gives_its_level(level, value, want):
    f = _finding()
    check = Check("Roll overshoot", "rate.roll.overshoot", 0.2, level=level)
    apply_checks(_set(check), [f], {"rate.roll.overshoot": value})
    assert f.level == want


def test_min_and_max_show_the_bound_that_is_broken():
    check = Check("Gain", "rate.roll.step_gain", 1.2, 0.8)
    low = _finding(measures={"rate.roll.step_gain": 1.0})
    apply_checks(_set(check), [low], {"rate.roll.step_gain": 0.7})
    assert (low.level, low.limit, low.limit_kind) == ("fail", 0.8, "min")
    high = _finding(measures={"rate.roll.step_gain": 1.0})
    apply_checks(_set(check), [high], {"rate.roll.step_gain": 1.3})
    assert (high.level, high.limit, high.limit_kind) == ("fail", 1.2, "max")
    inside = _finding(measures={"rate.roll.step_gain": 1.0})
    apply_checks(_set(check), [inside], {"rate.roll.step_gain": 1.0})
    assert (inside.level, inside.limit, inside.limit_kind) == ("pass", 1.2, "max")


@pytest.mark.parametrize(("value", "level", "limit", "name"), [
    (10.0, "pass", 30.0, "Vibration"),
    (40.0, "warning", 30.0, "Vibration"),
    (70.0, "fail", 60.0, "Vibration harms the estimator"),
])
def test_of_several_checks_the_worst_decides(value, level, limit, name):
    f = Finding("summary.vibration", "summary", "info", "Vibration level", value=value,
                unit="m/s^2", measures={"summary.vibration_max_m_s2": 1.0})
    block = apply_checks(default_checks(), [f], {"summary.vibration_max_m_s2": value})
    assert (f.level, f.limit, f.check) == (level, limit, name)
    assert sum(r["finding"] == f.id for r in block["results"]) == 2


def test_a_missing_measure_keeps_the_findings_level_and_still_shows_the_limit():
    f = _finding(value=None)
    block = apply_checks(_set(Check("Roll overshoot", "rate.roll.overshoot", 0.2)), [f], {})
    assert (f.level, f.limit, f.limit_kind) == ("info", 20.0, "max")
    assert block["results"][0]["outcome"] == NOT_MEASURED
    assert block["results"][0]["value"] is None


def test_a_required_measure_that_is_missing_takes_the_checks_level():
    f = _finding(value=None)
    check = Check("Roll overshoot", "rate.roll.overshoot", 0.2, required=True)
    block = apply_checks(_set(check), [f], {})
    assert f.level == "fail" and block["results"][0]["outcome"] == "fail"
    nan = _finding(value=None)
    apply_checks(_set(check), [nan], {"rate.roll.overshoot": float("nan")})
    assert nan.level == "fail"


def test_a_check_no_finding_carries_gets_a_finding_of_its_own():
    findings: list[Finding] = []
    block = apply_checks(_set(Check("Roll delay", "rate.roll.delay_s", 0.04)), findings,
                         {"rate.roll.delay_s": 0.05})
    (f,) = findings
    assert (f.id, f.job, f.level, f.title) == ("check.rate_roll_delay_s", "tuning", "fail",
                                               "Roll delay")
    assert (f.value, f.unit, f.limit, f.limit_kind) == (0.05, "s", 0.04, "max")
    assert block["results"][0]["finding"] == f.id


def test_a_loose_check_on_a_missing_measure_makes_no_finding_unless_required():
    findings: list[Finding] = []
    block = apply_checks(_set(Check("Roll delay", "rate.roll.delay_s", 0.04)), findings, {})
    assert findings == [] and block["results"][0]["finding"] is None
    apply_checks(_set(Check("Roll delay", "rate.roll.delay_s", required=True)), findings, {})
    (f,) = findings
    assert f.level == "fail" and f.value is None and "not measured" in f.detail


def test_a_finding_without_a_check_keeps_its_level():
    warned = _finding(level="warning", measures={"oscillation.roll.peak_rms": 1.0})
    plain = Finding("summary.params_changed", "summary", "info", "Parameters changed")
    apply_checks(_set(Check("Roll overshoot", "rate.roll.overshoot", 0.2)), [warned, plain],
                 {"oscillation.roll.peak_rms": 0.3})
    assert (warned.level, warned.limit, warned.check) == ("warning", None, None)
    assert plain.level == "info"


def test_a_check_on_a_detected_warning_decides_it_instead():
    f = _finding(level="warning", measures={"oscillation.roll.peak_rms": 1.0})
    apply_checks(_set(Check("Roll oscillation", "oscillation.roll.peak_rms", 0.5)), [f],
                 {"oscillation.roll.peak_rms": 0.3})
    assert (f.level, f.limit) == ("pass", 0.5)


def test_outcomes_are_counted():
    f = _finding()
    block = apply_checks(
        _set(Check("A", "rate.roll.overshoot", 0.1), Check("B", "rate.roll.delay_s", 1.0),
             Check("C", "rate.pitch.overshoot", 0.5, level="warning")),
        [f], {"rate.roll.overshoot": 0.12, "rate.pitch.overshoot": 0.9},
    )
    assert count_outcomes(block) == {"fail": 1, "warning": 1, "pass": 0, NOT_MEASURED: 1}
    assert count_outcomes(None) == {"fail": 0, "warning": 0, "pass": 0, NOT_MEASURED: 0}


# --- the catalogue ----------------------------------------------------------------------------
SYNTH = {
    "plain": {},
    "commands": {"commands": True, "velocity_loop": True},
    "fifo": {"gyro_fifo": True},
    "closed_loop": {"closed_loop": True, "rate_disturbance": 0.3},
    "velocity": {"velocity_loop": True},
    "underdamped": {"damping": 0.2},
}


@pytest.fixture(scope="module")
def synth_results():
    return {name: analyze_log(quad_hover_log(**kw))[0] for name, kw in SYNTH.items()}


def test_every_measure_an_analyzer_publishes_is_in_the_catalogue(synth_results):
    known = catalogue()
    for name, results in synth_results.items():
        assert set(results.measures) <= set(known), name
        for f in results.findings:
            assert set(f.measures) <= set(known), (name, f.id)


def test_the_speed_stability_is_published_and_in_the_catalogue():
    """The flights above have no such moment, so they do not publish it."""
    from tests.synth import model_flight_log

    results = analyze_log(model_flight_log(speed_moment=(-2.6, 2.3)))[0]
    names = {"model.roll_speed_stability", "model.pitch_speed_stability"}
    assert names <= set(results.measures) <= set(catalogue())


def test_the_catalogue_has_one_entry_per_name_with_a_description():
    from spectra_flight.engine.analyzers.vtol import vtol_phase_measures

    known = catalogue()
    expected = sum(len(a.measures) for a in WITH_MODEL) + len(vtol_phase_measures(WITH_MODEL))
    assert expected == len(known)
    jobs = ("summary", "tuning", "crash", "commands", "drag", "model", "validation")
    assert all(info.description and job in jobs for info, job in known.values())
    assert known["rate.roll.overshoot"][0].unit == "fraction"
    assert known["summary.vibration_max_m_s2"][1] == "summary"


def test_a_finding_shows_its_measure_times_its_factor(synth_results):
    """What ties a check's limit to the number a finding shows."""
    for name, results in synth_results.items():
        for f in results.findings:
            if f.value is None or not f.measures:
                continue
            shown = [results.measures[m] * k for m, k in f.measures.items()
                     if m in results.measures]
            assert any(v == pytest.approx(f.value, rel=1e-9, abs=1e-12) for v in shown), (
                name, f.id)


def test_the_built_in_checks_give_the_levels_the_constants_gave(synth_results):
    """The levels of every finding on the synthetic flights, as recorded when the limits moved
    out of the analyzers (a finding under its limit became pass, nothing else changed)."""
    want = json.loads((DATA / "levels_synth.json").read_text())
    got = {name: {f.id: f.level for f in r.findings} for name, r in synth_results.items()}
    assert got == want


@pytest.mark.reallog
def test_the_built_in_checks_give_the_levels_the_constants_gave_on_the_public_logs(
    quad_log_path, octo_log_path, fifo_clean_path, fifo_vibrating_path, fifo_unstable_path,
    fifo_octo_path, fifo_octo_quiet_path,
):
    from spectra_flight.engine import segments, vehicle
    from spectra_flight.engine.analyzers import required_topics
    from spectra_flight.engine.reader import load_ulog

    want = json.loads((DATA / "levels_public_logs.json").read_text())
    topics = required_topics(ALL) | vehicle.REQUIRED_TOPICS | segments.REQUIRED_TOPICS
    known = catalogue()
    for path in (quad_log_path, octo_log_path, fifo_clean_path, fifo_vibrating_path,
                 fifo_unstable_path, fifo_octo_path, fifo_octo_quiet_path):
        results = analyze_log(load_ulog(path, topics))[0]
        assert {f.id: f.level for f in results.findings} == want[path.stem[:8]], path.name
        assert set(results.measures) <= set(known), path.name
