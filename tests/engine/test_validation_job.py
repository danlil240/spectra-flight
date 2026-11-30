"""The validation job: analyze_log with a model file, on the synthetic model flight scored
against its true model (tests/engine/test_validation.py's true_model) and against that model
made wrong on purpose."""

import dataclasses
import subprocess
import sys

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine import validation as scoring
from spectra_flight.engine.analyzers import validation as job
from spectra_flight.engine.checks import load_checks
from spectra_flight.engine.model_file import Coefficient, file_sha256
from spectra_flight.engine.pipeline import analyze_log, build_context
from spectra_flight.engine.results import JOBS
from tests.engine.test_validation import DRAG_TRUTH, SHA, changed, held_out, true_model
from tests.synth import drag_flight_log, model_flight_log

FINDINGS = ("validation.scope", "validation.roll", "validation.pitch", "validation.yaw",
            "validation.thrust", "validation.drag")
DOES_NOT_PREDICT = "the model does not predict this flight"
# roll's level 2 error on the model flight (a new flight to the model): 0.051 with the true
# eff_x (grade A), 0.504 at 60 % high and 0.836 at 100 % high (both grade none)
WRONG_EFF_X = 2.0


def validation_findings(results) -> list:
    return [f for f in results.findings if f.job == "validation"]


def by_id(results) -> dict:
    return {f.id: f for f in results.findings}


@pytest.fixture(scope="module")
def log():
    return model_flight_log()


@pytest.fixture(scope="module")
def without_model(log):
    return analyze_log(log)


@pytest.fixture(scope="module")
def with_model(log):
    return analyze_log(log, model=true_model(), model_sha256="ef" * 32)


def _eff_x(factor: float, grade: str):
    model = true_model()
    eff_x = model.coefficients["eff_x"]
    coefficients = {**model.coefficients,
                    "eff_x": dataclasses.replace(eff_x, value=factor * eff_x.value, grade=grade)}
    return dataclasses.replace(model, coefficients=coefficients)


def test_the_job_and_its_analyzer():
    assert JOBS[-1] == "validation" and JOBS.index("validation") == JOBS.index("model") + 1
    assert job.ANALYZER not in analyzers.ALL
    assert analyzers.WITH_MODEL == [*analyzers.ALL, job.ANALYZER]
    assert job.ANALYZER.name == "model_validation" and job.ANALYZER.job == "validation"
    assert job.ANALYZER.vehicle_classes == ("multicopter", "fixed_wing", "vtol")
    assert all(info.selection == "flight" for info in job.MEASURES)
    known = analyzers.catalogue()
    assert known["validation.roll_error"][1] == "validation"
    assert {info.name for info in job.MEASURES} == {
        f"validation.{name}" for name in (
            "roll_error", "pitch_error", "yaw_error", "roll_accel_error", "pitch_accel_error",
            "yaw_accel_error", "thrust_bias_pct", "thrust_error", "drag_error", "windows",
            "in_sample")}


@pytest.mark.parametrize("module", ["spectra_flight.engine.validation",
                                    "spectra_flight.engine.analyzers"])
def test_either_module_imports_first(module):
    """engine.validation imports modules under analyzers, whose package imports the validation
    job, which needs engine.validation (an import cycle by design: the job takes the scoring
    module's names at run time, and the scoring imports the pipeline inside functions): either
    may be imported first."""
    done = subprocess.run([sys.executable, "-c", f"import {module}"], capture_output=True,
                          text=True, check=False)
    assert done.returncode == 0, done.stderr


def test_the_validation_file_imports_nothing_of_the_scoring():
    """The validation file's I/O (validation_file.py) imports neither the analyzers nor the
    pipeline: the export reads a validation file without the scoring stack. engine.validation
    re-exports its names."""
    code = ("import sys, spectra_flight.engine.validation_file\n"
            "bad = sorted(m for m in sys.modules if m.startswith("
            "('spectra_flight.engine.analyzers', 'spectra_flight.engine.pipeline', "
            "'spectra_flight.engine.validation.')) or m == 'spectra_flight.engine.validation')\n"
            "assert not bad, bad\n")
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                          check=False)
    assert done.returncode == 0, done.stderr
    from spectra_flight.engine import validation_file

    for name in ("AxisScore", "Report", "ValidationError", "VALIDATION_FORMAT",
                 "VALIDATION_VERSION", "read_validation", "write_validation", "validation_path",
                 "AXES", "REGIMES", "SCOPES"):
        assert getattr(scoring, name) is getattr(validation_file, name), name


def test_without_a_model_nothing_changes(without_model):
    results, derived = without_model
    assert validation_findings(results) == []
    assert not any(name.startswith("validation.") for name in results.measures)
    assert not any(e["analyzer"] == "model_validation" for e in results.not_applicable)
    assert not any(name.startswith("validation.") for name in derived)
    assert not any(p.job == "validation" for p in results.plots)
    assert results.validation is None


def test_findings_measures_and_block(with_model, without_model):
    results, derived = with_model
    found = validation_findings(results)
    assert sorted(f.id for f in found) == sorted(FINDINGS)  # analyze_log sorts them by id
    assert all(f.level == "info" for f in found), [(f.id, f.level, f.detail) for f in found]
    assert by_id(results)["validation.scope"].title == "What was scored"

    block = results.validation
    assert block["model_sha256"] == "ef" * 32
    assert block["scope"] == "new_flight"
    assert by_id(results)["validation.scope"].detail == block["scope_note"]
    assert set(block) == {"model_sha256", "scope", "scope_note", "scored_s", "spans", "trim",
                          "trim_source", "axes", "regimes"}
    assert results.measures["validation.roll_error"] == block["axes"]["roll"]["error"]
    assert by_id(results)["validation.roll"].value == block["axes"]["roll"]["error"]
    assert by_id(results)["validation.thrust"].value == block["axes"]["thrust"]["bias_pct"]
    assert by_id(results)["validation.thrust"].unit == "%"
    assert results.measures["validation.windows"] == block["axes"]["roll"]["windows"]
    # the drag is not in the model: an info finding saying so, and no measure
    assert by_id(results)["validation.drag"].detail.startswith("not scored:")
    assert "validation.drag_error" not in results.measures

    plots = {p.id: p for p in results.plots if p.job == "validation"}
    assert set(plots) == {"validation.rates", "validation.thrust"}
    assert len(plots["validation.rates"].panels) == 5
    assert len(plots["validation.thrust"].panels) == 2
    for plot in plots.values():
        assert plot.panels[-1].signals == ["derived:validation.scored"]
        for panel in plot.panels:
            for ref in panel.signals:
                assert ref.removeprefix("derived:") in derived, ref
    for finding in found:
        for ref in finding.signals:
            assert ref.removeprefix("derived:") in derived, (finding.id, ref)
    assert by_id(results)["validation.roll"].plot == "validation.rates"
    assert by_id(results)["validation.thrust"].plot == "validation.thrust"
    scored = derived["validation.scored"]
    assert set(scored.y.tolist()) == {0.0, 1.0}

    # every other job's findings and measures are those of an analysis without the model
    others = [f for f in results.findings if f.job != "validation"]
    assert [(f.id, f.level, f.value) for f in others] == [
        (f.id, f.level, f.value) for f in without_model[0].findings]


def test_the_analyzer_gives_its_findings_in_order(log):
    out = job.run(build_context(log, model=true_model()))
    assert [f.id for f in out.findings] == list(FINDINGS)


def test_a_held_out_flight_names_its_scope(log):
    model = held_out(true_model(), [(60.0, 120.0)])
    results, _ = analyze_log(log, analyzers=[job.ANALYZER], model=model, log_sha256=SHA)
    assert results.validation["scope"] == "holdout"
    assert results.validation["model_sha256"] is None
    assert results.validation["spans"] == [[60.0, 120.0]]
    assert all(not s["in_sample"] for s in results.validation["axes"].values())
    in_sample, _ = analyze_log(log, analyzers=[job.ANALYZER], model=true_model(),
                               log_sha256=SHA)
    assert all(s["in_sample"] for s in in_sample.validation["axes"].values())
    assert in_sample.validation["regimes"]["hover"]["roll"]["in_sample"] is True


def test_a_model_that_does_not_predict_warns(log):
    results, _ = analyze_log(log, analyzers=[job.ANALYZER], model=_eff_x(WRONG_EFF_X, "A"))
    found = by_id(results)
    roll = found["validation.roll"]
    assert roll.level == "warning", roll
    assert roll.detail.rstrip(".").endswith(DOES_NOT_PREDICT), roll.detail
    assert found["validation.pitch"].level == "info"


def test_a_weak_coefficient_does_not_warn(log):
    results, _ = analyze_log(log, analyzers=[job.ANALYZER], model=_eff_x(WRONG_EFF_X, "C"))
    roll = by_id(results)["validation.roll"]
    assert roll.level == "info" and DOES_NOT_PREDICT not in roll.detail, roll


def test_a_model_of_another_vehicle(log, without_model):
    """Review Focus 1: an 8-rotor model on the quad flight is not applicable, and the other
    jobs are as without a model."""
    model = true_model()
    rotors = [*model.geometry["rotors"], *model.geometry["rotors"]]
    model = dataclasses.replace(model, geometry={**model.geometry, "rotor_count": 8,
                                                 "rotors": rotors})
    results, _ = analyze_log(log, model=model)
    (entry,) = [e for e in results.not_applicable if e["analyzer"] == "model_validation"]
    assert entry["reason"].endswith("it has 8 rotors, the log 4"), entry
    assert "another vehicle" in entry["reason"]
    assert validation_findings(results) == [] and results.validation is None
    assert [(f.id, f.level, f.value) for f in results.findings] == [
        (f.id, f.level, f.value) for f in without_model[0].findings]


def test_a_check_can_limit_a_validation_measure(log, tmp_path):
    path = tmp_path / "checks.yaml"
    path.write_text("checks:\n  - name: Roll model error\n    measure: validation.roll_error\n"
                    "    max: 0.1\n", encoding="utf-8")
    checks = load_checks(path)
    results, _ = analyze_log(log, analyzers=[job.ANALYZER], checks=checks,
                             model=_eff_x(1.6, "A"))
    roll = by_id(results)["validation.roll"]
    assert roll.level == "fail" and roll.check == "Roll model error", roll
    assert results.worst_level() == "fail"
    true, _ = analyze_log(log, analyzers=[job.ANALYZER], checks=checks, model=true_model())
    assert by_id(true)["validation.roll"].level == "pass"


def test_a_check_can_require_a_hold_out(log, tmp_path):
    """validation.in_sample: 1 when the rotational and thrust scores are on data the fit saw (an
    in-sample log, or one that could not be matched), else 0; a check of max 0 fails the
    first."""
    path = tmp_path / "checks.yaml"
    path.write_text("checks:\n  - name: Scored on a hold-out\n    measure: validation.in_sample\n"
                    "    max: 0\n", encoding="utf-8")
    checks = load_checks(path)
    for model, sha, expected in ((true_model(), SHA, 1.0),
                                 (held_out(true_model(), [(60.0, 120.0)]), SHA, 0.0),
                                 (true_model(), None, 1.0)):
        results, _ = analyze_log(log, analyzers=[job.ANALYZER], checks=checks, model=model,
                                 log_sha256=sha)
        assert results.measures["validation.in_sample"] == expected, sha
        scope = by_id(results)["validation.scope"]
        assert scope.level == ("fail" if expected else "pass"), scope
        assert scope.check == "Scored on a hold-out"


def test_a_rotational_finding_gives_its_reference_motion(log):
    """The RMS of the measured rate about its window starts (the level 2 error's denominator),
    so a reader can tell a wrong model from an axis that barely moved."""
    model = true_model()
    results, _ = analyze_log(log, analyzers=[job.ANALYZER], model=model, log_sha256="ef" * 32)
    score = scoring.score_log(build_context(log, model=model), model, "ef" * 32)
    for axis in ("roll", "pitch", "yaw"):
        refs = score.windows.rate_ref[axis]
        rms = float(np.sqrt(np.mean(refs * refs)))
        detail = by_id(results)[f"validation.{axis}"].detail
        assert (f"The measured rate moved {rms:.3g} rad/s about each window's start (RMS, the "
                "level 2 reference)") in detail, (axis, detail)


def test_an_axis_without_a_size_is_not_determined(log, monkeypatch):
    """A scored axis whose size is None (a rate reference summing to 0, a mean specific force of
    0) is worded "not determined" and has no measure, and the rest of the job is published."""
    model = true_model()
    score = scoring.score_log(build_context(log, model=model), model, None)
    axes = {**score.axes,
            "roll": dataclasses.replace(score.axes["roll"], error=None),
            "thrust": dataclasses.replace(score.axes["thrust"], bias_pct=None,
                                          note="too few windows (5)", windows=5)}
    monkeypatch.setattr(scoring, "score_log", lambda *a: dataclasses.replace(score, axes=axes))
    results, _ = analyze_log(log, analyzers=[job.ANALYZER], model=model)
    found = by_id(results)
    assert sorted(f.id for f in validation_findings(results)) == sorted(FINDINGS)
    for axis in ("roll", "thrust"):
        finding = found[f"validation.{axis}"]
        assert "not determined" in finding.detail and finding.value is None, finding
        assert finding.measures == {}
    assert "validation.roll_error" not in results.measures
    assert "validation.thrust_bias_pct" not in results.measures
    assert "validation.pitch_error" in results.measures


def test_analyze_log_hashes_the_log_on_disk(log, tmp_path):
    """With a model and no log_sha256, a log with a path on disk is hashed there: the fitted
    flight is scored on its hold-out spans; a log without one says it could not be matched."""
    path = tmp_path / "flight.ulg"
    path.write_bytes(b"the model flight")
    model = true_model()
    model = held_out(dataclasses.replace(model, flights=[
        {**model.flights[0], "sha256": file_sha256(path)}]), [(60.0, 120.0)])
    on_disk = dataclasses.replace(log, path=path)
    results, _ = analyze_log(on_disk, analyzers=[job.ANALYZER], model=model)
    assert results.validation["scope"] == "holdout"
    results, _ = analyze_log(log, analyzers=[job.ANALYZER], model=model)
    assert results.validation["scope"] == "new_flight"
    assert "could not be matched to the model's flights" in results.validation["scope_note"]
    # it may be in-sample: capped and marked so
    assert all(s["in_sample"] for s in results.validation["axes"].values())
    assert results.validation["axes"]["roll"]["grade"] in ("C", "none")


def _graded_drag(**values):
    """true_model with drag coefficients graded A (DRAG_TRUTH with `values` over it; None: not
    determined)."""
    model = true_model()
    units = {"bcoef_x": "kg/m^2", "bcoef_y": "kg/m^2", "mcoef": "1/s"}
    drag = {}
    for key, value in {**DRAG_TRUTH, **values}.items():
        drag[key] = (Coefficient(value, units[key], "A", "identified") if value is not None else
                     Coefficient(None, units[key], "none", "not_determined", None, "removed"))
    return dataclasses.replace(model, coefficients={**model.coefficients, **drag})


@pytest.mark.parametrize("log", [
    pytest.param(lambda: drag_flight_log(speeds=(0.3,), wind_ne=(0.0, 0.0)), id="0.3 m/s"),
    pytest.param(lambda: model_flight_log(), id="hover")])
def test_a_slow_flight_does_not_warn_against_a_right_drag(log):
    """The air barely moved: the drag is "not excited", an info finding with no measure, not a
    warning that the model does not predict the flight."""
    results, _ = analyze_log(log(), analyzers=[job.ANALYZER], model=_graded_drag())
    drag = by_id(results)["validation.drag"]
    assert drag.level == "info" and "Drag not excited: the air speed reached only" in drag.detail
    assert DOES_NOT_PREDICT not in drag.detail
    assert "validation.drag_error" not in results.measures
    # not excited is not a grade "none" of a scored axis
    assert "grade none" not in drag.detail and "body x and y" not in drag.detail, drag.detail


@pytest.mark.parametrize("log, said", [
    pytest.param(lambda: drag_flight_log(), "on body x and y specific force", id="both axes"),
    pytest.param(lambda: drag_flight_log(nose_first=True, wind_ne=(0.0, 0.0)),
                 "on body x specific force", id="body x only")])
def test_the_drag_finding_names_the_axes_it_was_scored_on(log, said):
    """A drag scored on one body axis names that axis only, not "body x and y"."""
    results, _ = analyze_log(log(), analyzers=[job.ANALYZER], model=_graded_drag())
    detail = by_id(results)["validation.drag"].detail
    assert said in detail, detail
    if "x and y" not in said:
        assert "body x and y" not in detail and "body y specific" not in detail, detail


def test_a_drag_model_graded_on_bcoef_alone_warns():
    """The drag warning takes the best grade among the drag coefficients the model has: here
    bcoef_x and bcoef_y (A), ten times too much drag, and no mcoef."""
    model = _graded_drag(bcoef_x=4.0, bcoef_y=5.0, mcoef=None)
    results, _ = analyze_log(drag_flight_log(), analyzers=[job.ANALYZER], model=model)
    drag = by_id(results)["validation.drag"]
    assert drag.level == "warning", drag
    assert "The model's bcoef_x is graded A" in drag.detail, drag.detail
    right, _ = analyze_log(drag_flight_log(), analyzers=[job.ANALYZER],
                           model=_graded_drag(mcoef=None))
    assert by_id(right)["validation.drag"].level == "info"


def test_without_model_samples_the_drag_is_still_published():
    """The drag flight logs no motor outputs: a score with no prediction. The model's parts
    have info findings saying why, with no plot, signal or measure; the drag is published."""
    model = changed(true_model(), **DRAG_TRUTH)
    results, derived = analyze_log(drag_flight_log(), analyzers=[job.ANALYZER], model=model)
    found = by_id(results)
    assert sorted(f.id for f in validation_findings(results)) == sorted(FINDINGS)
    for axis in ("roll", "pitch", "yaw", "thrust"):
        finding = found[f"validation.{axis}"]
        assert finding.level == "info" and finding.detail.startswith("not scored:"), finding
        assert finding.plot is None and finding.signals == [] and finding.value is None
    assert found["validation.drag"].value == results.measures["validation.drag_error"]
    assert found["validation.drag"].window is not None
    assert not any(p.job == "validation" for p in results.plots)
    # validation.in_sample whenever the job runs: 1 here, a log that could not be matched
    assert results.measures == {"validation.drag_error": found["validation.drag"].value,
                                "validation.in_sample": 1.0}
    assert not any(name.startswith("validation.") for name in derived)
