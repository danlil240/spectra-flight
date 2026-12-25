"""Validation's scoring: one log against one model, on data the fit did not see
(docs/design/2026-11-25-validation-export-multicopter.md, "Validation"). The flight tests score
the synthetic model flight, whose dynamics are exactly the model, against a model file built
from its true coefficients (true_model), and against that model made wrong on purpose."""

import dataclasses
import functools
import json
import math
import shutil
from pathlib import Path

import numpy as np
import pytest

from spectra_flight.engine import pipeline, validation
from spectra_flight.engine.analyzers.base import AnalysisContext, NotApplicable
from spectra_flight.engine.analyzers.model.build import NOT_MODELLED
from spectra_flight.engine.analyzers.model.fit import KEYS, Prediction
from spectra_flight.engine.analyzers.model.samples import holdout_spans
from spectra_flight.engine.model_file import (
    COEFFICIENTS,
    Coefficient,
    ModelFile,
    file_sha256,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.validation import (
    AXES,
    MIN_WINDOWS,
    REGIMES,
    VALIDATION_FORMAT,
    VALIDATION_VERSION,
    Flow,
    ValidationError,
    grade,
    read_validation,
    regime_of,
    score_log,
    score_prediction,
    validate_logs,
    validation_path,
    write_validation,
)
from spectra_flight.engine.vehicle import detect_vehicle
from tests import synth
from tests.synth import DRAG_KNOBS, MODEL_KNOBS, drag_flight_log, model_events, model_flight_log

SHA = "ab" * 32  # the model flight's entry in the model file
OTHER_SHA = "cd" * 32  # a log the model never saw
ROTATIONAL = ("roll", "pitch", "yaw")


# --- the true model ----------------------------------------------------------------------------


def _truth(**knobs) -> dict[str, float]:
    k = {**MODEL_KNOBS, **knobs}
    t_max, (ixx, iyy, izz) = k["t_max_n"], k["inertia"]
    return {
        "thrust_per_kg": t_max / k["mass_kg"], "a": k["a"], "c": k["volt_exp"],
        "tau_d": k["tau_d"], "tau_m": k["tau_m"], "lag_total": k["tau_d"] + k["tau_m"],
        "eff_x": t_max / ixx, "eff_y": t_max / iyy, "eff_z": t_max * k["kappa"] / izz,
        "damp_x": k["damping"][0], "damp_y": k["damping"][1], "damp_z": k["damping"][2],
        "speed_x": k["speed_moment"][0], "speed_y": k["speed_moment"][1], "mu_z": k["mu_z"],
    }


def true_model(**knobs) -> ModelFile:
    """A model file of the model flight's true coefficients (MODEL_KNOBS with `knobs`), the
    flight listed under SHA with its true trims and V_ref and no hold-out."""
    k = {**MODEL_KNOBS, **knobs}
    ev = model_events(float(k["duration_s"]))
    mid = 0.5 * (ev["takeoff"] + ev["land"])  # the linear voltage's median in the air
    v_ref = k["v_start"] + (k["v_end"] - k["v_start"]) * mid / k["duration_s"]
    coefficients = {name: Coefficient(None, "", "none", "not_determined", None,
                                      "not determined: not in the synthetic flight")
                    for name in COEFFICIENTS}
    coefficients.update({key: Coefficient(value, "", "A", "identified")
                         for key, value in _truth(**knobs).items()})
    coefficients.update(
        thrust_max=Coefficient(k["t_max_n"], "N", "A", "identified"),
        mass=Coefficient(k["mass_kg"], "kg", "n/a", "measured"),
        torque_to_thrust=Coefficient(k["kappa"], "m", "n/a", "vehicle_file"),
        **{f"inertia_{ii}": Coefficient(value, "kg m^2", "n/a", "measured")
           for ii, value in zip(("xx", "yy", "zz"), k["inertia"], strict=True)},
    )
    return ModelFile(
        vehicle="synthetic_quad", type="multicopter", engine_version="0.1.0.dev0",
        created="2026-11-25T10:00:00Z",
        flights=[{"log": "flights/model.ulg", "sha256": SHA, "duration_s": k["duration_s"],
                  "mass_kg": k["mass_kg"], "mass_source": "file",
                  "trim_rad_s2": list(k["trim"]), "v_ref": v_ref,
                  "w_z_source": "ground velocity", "thr_mdl_fac": k["thr_mdl_fac_param"],
                  "holdout_s": [], "fitted": True}],
        geometry={"source": "log_parameters", "rotor_count": len(k["spins"]),
                  "rotors": [{"x": x, "y": y, "spin": s}
                             for (x, y), s in zip(k["positions"], k["spins"], strict=True)]},
        coefficients=coefficients,
        not_modelled=list(NOT_MODELLED),
    )


def changed(model: ModelFile, **values: float | None) -> ModelFile:
    """The model with these coefficients' values (None: not determined)."""
    out = dict(model.coefficients)
    for name, value in values.items():
        out[name] = (dataclasses.replace(out[name], value=value) if value is not None else
                     Coefficient(None, out[name].unit, "none", "not_determined", None,
                                 "not determined: removed for the test"))
    return dataclasses.replace(model, coefficients=out)


def held_out(model: ModelFile, spans, fitted: bool = True) -> ModelFile:
    """The model with its flight's hold-out spans (fitted False: a log held out whole)."""
    flight = {**model.flights[0], "holdout_s": [tuple(s) for s in spans], "fitted": fitted}
    return dataclasses.replace(model, flights=[flight])


@pytest.fixture(scope="module")
def ctx():
    log = model_flight_log()
    return AnalysisContext(log, detect_vehicle(log), segment_flight(log))


@pytest.fixture(scope="module")
def spans(ctx):
    """Every second 20 s block of the in-air time: about half the flight."""
    return holdout_spans([(s.t0, s.t1) for s in ctx.segments.in_air], 2)


@pytest.fixture(scope="module")
def holdout_model(spans):
    return held_out(true_model(), spans)


@pytest.fixture(scope="module")
def true_score(ctx, holdout_model):
    return score_log(ctx, holdout_model, SHA)


@pytest.fixture(scope="module")
def new_flight_score(ctx):
    return score_log(ctx, true_model(), OTHER_SHA)


def test_the_true_model_reads_back(tmp_path):
    path = tmp_path / "model.yaml"
    model = held_out(true_model(), [(60.0, 80.0)])
    write_model_file(model, path)
    assert read_model_file(path) == model


# --- arrays, no log ----------------------------------------------------------------------------


def test_regime_order():
    assert regime_of(30, 0.1, 0, 0) == "aggressive"
    assert regime_of(5, 1.2, 8, 2) == "aggressive"
    assert regime_of(5, 0.1, 8, 2) == "climb_descent"
    assert regime_of(5, 0.1, 8, 0) == "forward"
    assert regime_of(5, 0.1, 0.5, 0.2) == "hover"
    assert regime_of(5, 0.1, 3, 0) == "other"
    assert regime_of(5, 0.1, 0, -2) == "climb_descent"  # either way


def _flat_prediction(t: np.ndarray, stretch: np.ndarray) -> tuple[Prediction, Flow]:
    n = len(t)
    zero = np.zeros(n)
    channels = {ch: zero for ch in ("z", "x", "y", "yaw")}
    p = Prediction(t=t, stretch=stretch, dynamic=True, measured=channels, predicted=channels,
                   drive=np.zeros((3, n)), rate=np.zeros((3, n)), command_sum=zero)
    return p, Flow(tilt_deg=zero, rate_rad_s=zero, speed_h=zero, speed_v=zero)


def test_windows_stay_inside_stretches():
    t = np.concatenate([np.arange(300) * 0.01, 10.0 + np.arange(120) * 0.01])
    stretch = np.repeat([0, 1], [300, 120])
    p, flow = _flat_prediction(t, stretch)
    windows, axes, regimes = score_prediction(p, flow, dict.fromkeys(KEYS, 1.0))
    assert windows.t0 == pytest.approx([0.5, 1.0, 1.5, 2.0])
    assert windows.t1 == pytest.approx([1.5, 2.0, 2.5, 3.0])
    assert windows.regime == ["hover"] * 4
    assert set(axes) == set(AXES) and set(regimes) == set(REGIMES)
    assert all(score.windows == 4 for name, score in axes.items() if name != "drag")
    assert axes["drag"].windows == 0 and axes["drag"].note == "not scored: drag scoring"


def test_thrust_with_no_mean_specific_force_is_not_scored():
    t = np.arange(2000) * 0.01
    p, flow = _flat_prediction(t, np.zeros(len(t), dtype=np.int64))
    _, axes, _ = score_prediction(p, flow, dict.fromkeys(KEYS, 1.0))
    thrust = axes["thrust"]
    assert thrust.windows >= MIN_WINDOWS and thrust.bias_pct is None
    assert (thrust.grade, thrust.note) == ("none", "not scored: no mean specific force")


def test_grades():
    # the record's R-11 and R-12: roll, pitch, yaw a scale by meaning, 0.1, 0.2, 0.3; thrust the
    # spec's 2, 5, 10 %; the drag the spec's starting values (not set from a measured floor)
    for error, expected in ((0.1, "A"), (0.11, "B"), (0.2, "B"), (0.3, "C"), (0.31, "none")):
        assert grade(error, validation.GRADE_ERROR) == expected, error
    for bias, expected in ((2.0, "A"), (-2.3, "B"), (-4.9, "B"), (10.0, "C"), (-10.1, "none")):
        assert grade(bias, validation.GRADE_BIAS_PCT) == expected, bias
    for error, expected in ((0.2, "A"), (0.4, "B"), (0.7, "C"), (0.71, "none")):
        assert grade(error, validation.GRADE_DRAG_ERROR) == expected, error
    # in-sample: A and B capped to C, so an error above C's limit is none
    for error, expected in ((0.05, "C"), (0.2, "C"), (0.3, "C"), (0.31, "none")):
        assert grade(error, validation.GRADE_ERROR, in_sample=True) == expected, error
    assert grade(-3.0, validation.GRADE_BIAS_PCT, in_sample=True) == "C"
    assert grade(math.nan, validation.GRADE_ERROR) == "none"


# --- the model flight --------------------------------------------------------------------------


def test_the_true_model_scores_at_the_floor(true_score):
    for axis in ROTATIONAL:
        score = true_score.axes[axis]
        assert score.grade == "A", (axis, score)
        assert score.error < 0.15, (axis, score)
        assert score.note == ""
    assert abs(true_score.axes["thrust"].bias_pct) < 1.0, true_score.axes["thrust"]
    assert true_score.axes["drag"].note == "not scored: the model has no drag"


def test_a_wrong_effectiveness_shows_on_its_axis(ctx, holdout_model, true_score):
    # roll's error: 0.046 true (A), 0.185 at 20 % high (B), 0.228 at 25 %, 0.272 at 30 % (C);
    # pitch and yaw do not move
    eff_x = holdout_model.coefficients["eff_x"].value
    wrong = score_log(ctx, changed(holdout_model, eff_x=1.2 * eff_x), SHA)
    true = true_score.axes
    assert wrong.axes["roll"].error >= 2.0 * true["roll"].error, wrong.axes["roll"]
    assert "ABC none".index(wrong.axes["roll"].grade) > "ABC none".index(true["roll"].grade)
    for axis in ("pitch", "yaw"):
        assert wrong.axes[axis].error == pytest.approx(true[axis].error, abs=0.02), axis


def test_a_wrong_lag_shows_in_level_2(ctx, holdout_model, true_score):
    v = holdout_model.coefficients
    wrong = score_log(ctx, changed(holdout_model, tau_m=v["tau_m"].value + 0.03,
                                   lag_total=v["lag_total"].value + 0.03), SHA)
    # Measured: level 2 0.046 -> 0.097 (x 2.11), level 1 0.312 -> 0.370 (x 1.18). In absolute
    # terms level 1 rises as much (its floor is the wdot noise); against its own floor level 2
    # rises six times as much
    true, roll = true_score.axes["roll"], wrong.axes["roll"]
    assert roll.error > 1.5 * true.error, (roll, true)
    level_2 = roll.error / true.error - 1.0
    level_1 = roll.accel_error / true.accel_error - 1.0
    assert level_1 < 0.5 * level_2, (roll, true)


def test_a_wrong_thrust_is_a_bias(ctx, holdout_model):
    value = holdout_model.coefficients["thrust_per_kg"].value
    # positive: the model predicts more thrust than the flight shows
    for factor, low, high in ((1.06, 5.0, 7.0), (0.94, -7.0, -5.0)):
        wrong = score_log(ctx, changed(holdout_model, thrust_per_kg=factor * value), SHA)
        thrust = wrong.axes["thrust"]
        assert low < thrust.bias_pct < high, (factor, thrust)
        assert thrust.grade == "C", (factor, thrust)


def test_holdout_scope(ctx, spans, true_score, new_flight_score):
    assert true_score.scope == "holdout" and true_score.trim_source == "model file"
    assert true_score.spans == spans
    assert true_score.trim == pytest.approx(MODEL_KNOBS["trim"])
    for t0, t1 in zip(true_score.windows.t0, true_score.windows.t1, strict=True):
        assert any(a <= t0 and t1 <= b + 1e-9 for a, b in spans), (t0, t1)
    assert true_score.scored_s > 0.3 * sum(b - a for a, b in spans)

    in_sample = score_log(ctx, true_model(), SHA)
    assert in_sample.scope == "in_sample" and "in-sample" in in_sample.scope_note
    for axis in AXES:
        assert in_sample.axes[axis].grade in ("C", "none"), axis
        for regime in REGIMES:
            assert in_sample.regimes[regime][axis].grade in ("C", "none"), (regime, axis)
    # the true model grades A out of sample: in-sample it is capped to exactly C
    assert all(in_sample.axes[axis].grade == "C" for axis in ROTATIONAL)

    assert new_flight_score.scope == "new_flight"
    assert new_flight_score.trim_source == "this flight"
    assert np.allclose(new_flight_score.trim, MODEL_KNOBS["trim"], atol=0.05)
    assert score_log(ctx, true_model(), None).scope == "new_flight"

    # trims from the file, V_ref not: the note says where each came from
    no_v_ref = true_model()
    no_v_ref = dataclasses.replace(no_v_ref, flights=[{**no_v_ref.flights[0], "v_ref": None}])
    note = score_log(ctx, no_v_ref, SHA).scope_note
    assert "its trims from the model file, V_ref from this flight" in note, note


def test_a_missing_damping_is_taken_as_zero(ctx, new_flight_score):
    """An axis with an effectiveness and no damping is scored with the damping as 0 at both
    levels, and says so. Measured on the new flight: roll's level 2 error 0.244 against the true
    model's 0.051 (the synthetic damping is 0.8 1/s), level 1 0.333 against 0.309; the
    recovered roll trim 0.3005."""
    score = score_log(ctx, changed(true_model(), damp_x=None), OTHER_SHA)
    roll, true = score.axes["roll"], new_flight_score.axes["roll"]
    assert roll.note == "damping taken as 0: the model has none", roll
    assert roll.windows == true.windows and roll.accel_error is not None
    assert score.trim[0] == pytest.approx(MODEL_KNOBS["trim"][0], abs=0.05)
    assert true.error < roll.error < 0.35, (roll, true)
    assert score.axes["pitch"] == new_flight_score.axes["pitch"]


def test_a_model_without_the_speed_moment_scores_as_before(ctx, new_flight_score):
    """A model file of an earlier version has none: nothing about its scores changes."""
    older = score_log(ctx, changed(true_model(), speed_x=None, speed_y=None), OTHER_SHA)
    assert older.axes == new_flight_score.axes


def test_the_speed_moment_is_scored():
    moment = {"speed_moment": (-2.6, 2.3), "duration_s": 150.0}
    log = model_flight_log(**moment)
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    right = score_log(ctx, true_model(**moment), OTHER_SHA)
    wrong = score_log(ctx, changed(true_model(**moment), speed_x=None, speed_y=None), OTHER_SHA)
    for axis in ("roll", "pitch"):
        assert right.axes[axis].grade == "A", right.axes[axis]
        assert wrong.axes[axis].error > 2.0 * right.axes[axis].error, axis
    assert wrong.axes["yaw"] == right.axes["yaw"]


def test_a_missing_lag_is_taken_as_zero_and_said(ctx, new_flight_score):
    """A model with neither the delay and lag apart nor their total is predicted with no lag (as
    fit.predict takes it), and every axis driven by the commands says so. Found on SIH (the
    record's R-10): model-stock fitted with --holdout-every 4 left its lag not determined, and
    its roll and pitch then scored worse than the changed vehicle's model with no word why."""
    score = score_log(ctx, changed(true_model(), tau_d=None, tau_m=None, lag_total=None),
                      OTHER_SHA)
    for axis in (*ROTATIONAL, "thrust"):
        assert score.axes[axis].note == "lag taken as 0: the model has none", axis
        for regime in REGIMES:
            assert "lag taken as 0: the model has none" in score.regimes[regime][axis].note
    roll, true = score.axes["roll"], new_flight_score.axes["roll"]
    assert roll.windows == true.windows and roll.error > 1.5 * true.error, (roll, true)
    # the total alone is a lag: nothing on axis.note, but nuisance records the unresolved split
    total = score_log(ctx, changed(true_model(), tau_d=None, tau_m=None), OTHER_SHA)
    assert all(total.axes[axis].note == "" for axis in (*ROTATIONAL, "thrust"))
    assert "tau_d" in total.nuisance
    assert (
        total.nuisance["tau_d"]["source"]
        == "split unresolved: lag_total taken as first-order motor lag"
    )


@pytest.fixture(scope="module")
def strong_doublets_score():
    """The model flight with 1.4 rad/s roll and pitch doublets. The default 1.0 rad/s reach a
    tilt of 18 to 20 degrees and a rate RMS of 0.8 to 0.9 rad/s in a window: under the spec's
    aggressive thresholds (25 degrees, 1 rad/s), so they label hover (27 of 31) or
    climb_descent (4, during a step); at 1.4 all 31 label aggressive."""
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(synth, "_MODEL_DOUBLET_RATE", (1.4, 1.4, 0.4))
        log = model_flight_log()
    strong = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    return score_log(strong, true_model(), OTHER_SHA)


def test_regimes_on_the_model_flight(strong_doublets_score):
    w = strong_doublets_score.windows
    ev = model_events(float(MODEL_KNOBS["duration_s"]))
    start, end = ev["programme"], ev["programme_end"]
    t0 = np.asarray(w.t0)
    regime = np.asarray(w.regime)
    k, checked = 0, 0
    while start + 6.0 * k + 1.0 <= end:  # the roll and pitch doublets (every 6 s, in turn)
        begin = start + 6.0 * k
        if k % 3 != 2:
            near = np.abs(t0 - begin) <= 0.25
            assert near.any() and (regime[near] == "aggressive").all(), (begin, regime[near])
            checked += 1
        k += 1
    assert checked >= 20
    steps = start + 20.0 * np.arange(1, int((end - start) // 20.0))
    held = [((t0 >= s) & (t0 < s + 5.0) & (regime == "climb_descent")).any() for s in steps]
    assert np.mean(held) >= 0.8, held
    assert strong_doublets_score.regimes["hover"]["roll"].windows >= MIN_WINDOWS


def test_a_missing_coefficient_is_not_scored(ctx, holdout_model, true_score):
    score = score_log(ctx, changed(holdout_model, eff_x=None), SHA)
    roll = score.axes["roll"]
    assert roll.note.startswith("not scored: the model has no roll effectiveness"), roll.note
    assert roll.grade == "none"
    for axis in ("pitch", "yaw", "thrust"):
        assert score.axes[axis] == true_score.axes[axis], axis
    w = score.windows
    arrays = [w.t0, w.t1, w.dv_err, *(v for d in (w.accel_err, w.rate_err, w.rate_end_err)
                                      for k, v in d.items() if k != "roll")]
    p = score.prediction
    arrays += [p.t, p.command_sum, p.rate, p.drive[1:],
               *(v for d in (p.measured, p.predicted) for k, v in d.items() if k != "x")]
    for array in arrays:
        assert np.isfinite(array).all()
    for axis in ("pitch", "yaw", "thrust"):
        s = score.axes[axis]
        assert all(math.isfinite(v) for v in (s.accel_error, s.error, s.bias_pct)
                   if v is not None), axis


def test_nothing_to_score(ctx):
    score = score_log(ctx, held_out(true_model(), [(60.0, 61.0)]), SHA)
    assert score.scope == "holdout"
    for axis in AXES:
        assert score.axes[axis].windows == 0 and score.axes[axis].grade == "none", axis
    assert score.scored_s == 0
    assert len(score.windows.t0) == 0
    assert "no window fits the held-out spans" in score.scope_note
    # nothing was predicted: every axis the prediction would carry says so, with the reason
    for axis in ("roll", "pitch", "yaw", "thrust"):
        assert score.axes[axis].note == "not scored: no stretch of at least 1 s to predict", axis
        assert axis in score.windows.not_scored, axis


def test_a_missing_mu_z_is_taken_as_zero(ctx, new_flight_score):
    """The thrust of a model with thrust per kg and no body z drag is scored with mu_z taken as
    0, and says so; without thrust per kg it is not scored."""
    score = score_log(ctx, changed(true_model(), mu_z=None), OTHER_SHA)
    zero = score_log(ctx, changed(true_model(), mu_z=0.0), OTHER_SHA)
    thrust = score.axes["thrust"]
    assert thrust.note == "body z drag taken as 0: the model has none", thrust
    assert thrust.windows == new_flight_score.axes["thrust"].windows
    assert thrust.grade in ("A", "B", "C") and math.isfinite(thrust.bias_pct), thrust
    assert thrust.bias_pct == pytest.approx(zero.axes["thrust"].bias_pct, abs=1e-9)
    assert thrust.grade == zero.axes["thrust"].grade
    for regime in REGIMES:
        if score.regimes[regime]["thrust"].windows:
            assert "body z drag taken as 0" in score.regimes[regime]["thrust"].note, regime
    lost = score_log(ctx, changed(true_model(), thrust_per_kg=None), OTHER_SHA).axes["thrust"]
    assert (lost.grade, lost.note) == ("none", "not scored: the model has no thrust per kg")


def test_a_file_trim_with_one_null_axis_keeps_the_others(ctx):
    """The file's trim is used per axis where it is a number; only the missing one is estimated
    from the scored data, and the scope note says which came from where."""
    true = MODEL_KNOBS["trim"]
    model = true_model()
    off = [true[0] + 0.2, None, true[2] - 0.1]  # the file's roll and yaw, on purpose not true
    model = dataclasses.replace(model, flights=[{**model.flights[0], "trim_rad_s2": off}])
    score = score_log(ctx, model, SHA)
    assert score.trim[0] == pytest.approx(off[0]) and score.trim[2] == pytest.approx(off[2])
    assert score.trim[1] == pytest.approx(true[1], abs=0.05), score.trim
    assert score.trim_source == "model file and this flight"
    assert ("its trims from the model file (roll, yaw) and this flight (pitch)"
            in score.scope_note), score.scope_note


# --- the drag ----------------------------------------------------------------------------------

DRAG_TRUTH = {"bcoef_x": DRAG_KNOBS["bcoef"][0], "bcoef_y": DRAG_KNOBS["bcoef"][1],
              "mcoef": DRAG_KNOBS["mcoef"]}


def drag_model(**values) -> ModelFile:
    """true_model with the drag flight's true drag coefficients (`values` over them)."""
    return changed(true_model(), **{**DRAG_TRUTH, **values})


def _context(log) -> AnalysisContext:
    return AnalysisContext(log, detect_vehicle(log), segment_flight(log))


@pytest.fixture(scope="module")
def drag_ctx():
    return _context(drag_flight_log())


def _in_air(ctx) -> list[tuple[float, float]]:
    return [(float(s.t0), float(s.t1)) for s in ctx.segments.in_air]


def test_drag_score_of_a_new_flight():
    """A second drag flight (seed 2; the default is seed 1), not in the model."""
    score = score_log(_context(drag_flight_log(seed=2)), drag_model(), OTHER_SHA)
    drag = score.axes["drag"]
    assert score.scope == "new_flight"
    assert drag.grade in ("A", "B"), drag
    assert drag.error == drag.accel_error and drag.windows > 1000, drag
    assert not drag.note.startswith("in-sample"), drag
    for regime in REGIMES:
        assert score.regimes[regime]["drag"].note == (
            "not scored: drag is scored over the whole flight")


def test_drag_score_of_a_fitted_flight_is_in_sample(drag_ctx, ctx, holdout_model):
    """The drag job fits the whole log, so a flight in the model is in-sample for the drag
    whatever its hold-out spans, while the model's own parts stay hold-out."""
    spans = holdout_spans(_in_air(drag_ctx), 2)
    score = score_log(drag_ctx, held_out(drag_model(), spans), SHA)
    drag = score.axes["drag"]
    assert score.scope == "holdout"
    assert drag.note.startswith("in-sample: the drag job fits the whole log"), drag
    assert drag.grade in ("C", "none"), drag
    assert drag.in_sample and score.drag_in_sample, drag
    assert not any(score.axes[axis].in_sample for axis in AXES if axis != "drag")
    # the model flight: roll is scored on its hold-out spans; the drag of its hover is not
    # excited, and in-sample
    model = changed(holdout_model, **DRAG_TRUTH)
    score = score_log(ctx, model, SHA)
    assert score.scope == "holdout" and score.axes["roll"].grade == "A", score.axes["roll"]
    assert score.axes["drag"].note.startswith("not excited"), score.axes["drag"]
    assert score.axes["drag"].in_sample and score.axes["drag"].grade == "none"
    assert not score.axes["roll"].in_sample


def test_in_sample_is_a_field_of_every_axis(ctx, true_score, new_flight_score):
    """An in-sample log: every axis, every regime. A log that could not be matched may be
    in-sample: capped and marked, its scope still new_flight."""
    in_sample = score_log(ctx, true_model(), SHA)
    assert in_sample.in_sample
    for axis in AXES:
        assert in_sample.axes[axis].in_sample, axis
        for regime in REGIMES:
            assert in_sample.regimes[regime][axis].in_sample, (regime, axis)
    for score in (true_score, new_flight_score):
        assert not score.in_sample
        assert not any(s.in_sample for s in score.axes.values())
    unmatched = score_log(ctx, true_model(), None)
    assert unmatched.scope == "new_flight" and unmatched.in_sample
    assert all(unmatched.axes[axis].in_sample for axis in AXES)
    assert all(unmatched.axes[axis].grade in ("C", "none") for axis in AXES)
    assert new_flight_score.axes["roll"].grade == "A"  # the same flight, matched: uncapped


def test_the_drag_of_an_unmatched_log_may_be_in_sample(drag_ctx):
    """A log that could not be matched to the model's flights (no SHA-256) is not known to be a
    fitted flight: its drag note says it may be in-sample, in the words of its scope note, not
    the fitted flight's "the drag job fits the whole log". Its grade and flag are as before."""
    score = score_log(drag_ctx, drag_model(), None)
    drag = score.axes["drag"]
    assert drag.in_sample and score.drag_in_sample and drag.grade in ("C", "none"), drag
    assert drag.note.startswith("may be in-sample: the log could not be matched to the model's "
                                "flights"), drag
    assert "the drag job fits the whole log" not in drag.note
    assert "could not be matched to the model's flights" in score.scope_note


def test_drag_score_of_a_flight_held_out_whole(drag_ctx):
    """A log held out whole (the model file's fitted: false) took no part in the drag
    coefficients: a hold-out drag score (the record's R-5). It is the flag that says so, not the
    spans: the same spans on a fitted flight leave its drag in-sample."""
    score = score_log(drag_ctx, held_out(drag_model(), _in_air(drag_ctx), fitted=False), SHA)
    drag = score.axes["drag"]
    assert score.scope == "holdout"
    assert not drag.note.startswith("in-sample") and not drag.in_sample, drag
    assert drag.grade in ("A", "B"), drag
    fitted = score_log(drag_ctx, held_out(drag_model(), _in_air(drag_ctx)), SHA).axes["drag"]
    assert fitted.in_sample and fitted.note.startswith("in-sample"), fitted


def test_no_drag_in_the_model(drag_ctx, true_score):
    score = score_log(drag_ctx, true_model(), OTHER_SHA)
    drag = score.axes["drag"]
    assert (drag.windows, drag.grade) == (0, "none")
    assert drag.note == "not scored: the model has no drag"
    assert true_score.axes["drag"].note == "not scored: the model has no drag"


def test_a_missing_drag_coefficient_is_taken_as_zero(drag_ctx):
    score = score_log(drag_ctx, drag_model(bcoef_y=None), OTHER_SHA)
    drag = score.axes["drag"]
    assert "the model has no bcoef_y" in drag.note, drag
    assert drag.windows > 0 and drag.error is not None


@pytest.mark.parametrize("speeds, error", [
    ((3, 6, 9, 12), None), ((1, 2), 2.0), ((0.5, 1), 1.0), ((0.3,), 0.3)])
def test_the_drag_is_graded_only_where_the_air_moved(speeds, error):
    """The drag job's rule for an axis that was flown (limits.flown: the air speed along it,
    95th percentile, at least FLOWN_MS) with the wind held_drag solved: a calm flight at
    walking pace is "not excited", not graded. With the true coefficients, measured before the
    rule: 0.036 (A) at 3 to 12 m/s, 0.284 (B) at 1 and 2, 0.534 (C) at 0.5 and 1, 0.862 (none)
    at 0.3."""
    score = score_log(_context(drag_flight_log(speeds=speeds, wind_ne=(0.0, 0.0))),
                      drag_model(), OTHER_SHA)
    drag = score.axes["drag"]
    if error is None:
        assert drag.grade == "A" and drag.note == "", drag
        assert score.drag_sums is not None
        return
    assert drag.grade == "none" and drag.error is None and drag.windows > 0, drag
    said = f"not excited: the air speed reached only {error:.1f} m/s"
    assert drag.note.startswith(said), drag.note
    assert score.drag_sums is None  # nothing to pool


def test_a_drag_flown_along_one_body_axis_scores_that_axis():
    """Nose first, calm: the air moves along body x only, so only x is scored, and said."""
    score = score_log(_context(drag_flight_log(nose_first=True, wind_ne=(0.0, 0.0))),
                      drag_model(), OTHER_SHA)
    drag = score.axes["drag"]
    assert drag.grade in ("A", "B") and drag.error is not None, drag
    assert drag.note.startswith("body x only: the air speed along body y reached only "), drag
    assert score.drag_flown == "x"


def test_the_drag_of_a_hover_is_not_excited(ctx):
    drag = score_log(ctx, drag_model(), OTHER_SHA).axes["drag"]
    assert drag.grade == "none" and drag.note.startswith("not excited:"), drag


@pytest.mark.parametrize("key", ["bcoef_x", "bcoef_y"])
@pytest.mark.parametrize("value", [0.0, -20.0, math.nan, math.inf])
def test_a_ballistic_coefficient_that_is_not_positive_is_not_scored(drag_ctx, key, value):
    score = score_log(drag_ctx, drag_model(**{key: value}), OTHER_SHA)
    drag = score.axes["drag"]
    assert (drag.windows, drag.grade) == (0, "none")
    assert drag.note == f"not scored: {key} must be positive"


def _moved(model: ModelFile, i: int, x: float, y: float, spin: int | None = None) -> ModelFile:
    rotors = [dict(r) for r in model.geometry["rotors"]]
    rotors[i].update(x=x, y=y, spin=rotors[i]["spin"] if spin is None else spin)
    return dataclasses.replace(model, geometry={**model.geometry, "rotors": rotors})


def test_a_model_of_another_vehicle_is_not_applicable(ctx):
    """Review Focus 1: the rotor count first, then each rotor's position and spin in order."""
    model = true_model()
    rotors = model.geometry["rotors"]
    eight = dataclasses.replace(model, geometry={**model.geometry, "rotor_count": 8,
                                                 "rotors": [*rotors, *rotors]})
    with pytest.raises(NotApplicable, match=r"^the model file is of another vehicle: it has 8 "
                                            r"rotors, the log 4$"):
        score_log(ctx, eight, OTHER_SHA)
    x, y = rotors[2]["x"], rotors[2]["y"]
    moved = _moved(model, 2, x + 0.05 * math.copysign(1, x), y + 0.05 * math.copysign(1, y))
    with pytest.raises(NotApplicable) as raised:
        score_log(ctx, moved, OTHER_SHA)
    shown = "(" + ", ".join(f"{v:.2f}".replace("-", "−") for v in (x, y)) + ") m"
    assert str(raised.value).startswith("the model file is of another vehicle: rotor 2 is at ")
    assert str(raised.value).endswith(f"m in the model and {shown} in the log")
    with pytest.raises(NotApplicable, match="rotor 1 spins"):
        score_log(ctx, _moved(model, 1, rotors[1]["x"], rotors[1]["y"], -rotors[1]["spin"]),
                  OTHER_SHA)
    # within POSITION_TOLERANCE_M (1 mm) it is the same vehicle
    score_log(ctx, _moved(model, 2, x + 0.0005, y), OTHER_SHA)


def test_drag_without_model_samples(drag_ctx):
    """The drag flight logs no motor outputs: the model's other parts are not scored, with
    model_samples' reason, and the drag is (the record's R-6)."""
    score = score_log(drag_ctx, drag_model(), OTHER_SHA)
    roll = score.axes["roll"]
    assert roll.note.startswith("not scored:") and "CA_ROTOR0_KM" in roll.note, roll
    for axis in ("roll", "pitch", "yaw", "thrust"):
        assert (score.axes[axis].windows, score.axes[axis].grade) == (0, "none"), axis
        assert score.axes[axis].note == roll.note
    assert score.prediction is None and len(score.windows.t0) == 0
    assert score.trim == (None, None, None)
    assert score.axes["drag"].grade in ("A", "B"), score.axes["drag"]
    assert "CA_ROTOR0_KM" in score.scope_note, score.scope_note


def test_nothing_at_all_to_score(drag_ctx):
    log = drag_ctx.log
    topics = {key: value for key, value in log.topics.items()
              if key[0] != "vehicle_local_position"}
    blind = _context(dataclasses.replace(log, topics=topics,
                                         logged_topics=sorted(topics)))
    with pytest.raises(NotApplicable, match="CA_ROTOR0_KM.*local position"):
        score_log(blind, drag_model(), OTHER_SHA)


def test_a_low_rate_log():
    log = model_flight_log(motor_rate_hz=10.0)
    slow = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    score = score_log(slow, true_model(), OTHER_SHA)
    for axis in ROTATIONAL:
        assert score.axes[axis].note == "not scored: logged at 10 Hz", score.axes[axis]
        assert score.axes[axis].grade == "none"
    assert math.isfinite(score.axes["thrust"].bias_pct)
    assert score.trim == (None, None, None)


def test_an_unknown_log_says_it_could_not_be_matched(new_flight_score, ctx):
    """A log whose SHA-256 is not known may be one the model was fitted on."""
    assert "could not be matched" not in new_flight_score.scope_note
    note = score_log(ctx, true_model(), None).scope_note
    assert "could not be matched to the model's flights" in note and "in-sample" in note, note


# --- several logs: validate_logs and the validation file ---------------------------------------

DURATION_S = 150.0  # the validate tests' flights: shorter than the default, for speed


@functools.cache
def _flight(name: str):
    """The synthetic flight a placeholder file holds the name of: "a" and "b" (seeds 1 and 2) of
    the one vehicle, "eight" an 8-rotor vehicle."""
    if name == "eight":
        positions = [(0.25 * math.cos(math.pi * i / 4), 0.25 * math.sin(math.pi * i / 4))
                     for i in range(8)]
        return model_flight_log(duration_s=DURATION_S, positions=positions,
                                spins=(1, -1) * 4)
    return model_flight_log(duration_s=DURATION_S, seed={"a": 1, "b": 2}[name])


def _load(path, topics=None):
    """pipeline.load_ulog's stand-in: the flight the file's content names."""
    return dataclasses.replace(_flight(Path(path).read_text(encoding="utf-8")), path=Path(path))


@pytest.fixture(scope="module")
def logs(tmp_path_factory):
    """Placeholder log files, a.ulg and b.ulg, and pipeline.load_ulog patched to read them."""
    folder = tmp_path_factory.mktemp("logs")
    paths = {}
    for name in ("a", "b", "eight"):
        paths[name] = folder / f"{name}.ulg"
        paths[name].write_text(name, encoding="utf-8")
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(pipeline, "load_ulog", _load)
        yield paths


def _model_of(*entries) -> ModelFile:
    """true_model with these flights: (path, hold-out spans) each, the spans [] for in-sample."""
    model = true_model(duration_s=DURATION_S)
    base = model.flights[0]
    flights = [{**base, "log": path.as_posix(), "sha256": file_sha256(path),
                "holdout_s": [tuple(s) for s in spans]} for path, spans in entries]
    return dataclasses.replace(model, flights=flights)


def _validate(model, *paths):
    return validate_logs(model, "ef" * 32, list(paths))


@pytest.fixture(scope="module")
def two_new_flights(logs):
    return _validate(true_model(duration_s=DURATION_S), logs["a"], logs["b"])


def test_report_pools_windows(two_new_flights):
    report = two_new_flights
    assert report.scope == "holdout" and report.model_sha256 == "ef" * 32
    assert [entry["scope"] for entry in report.logs] == ["new_flight", "new_flight"]
    for axis in ("roll", "pitch", "yaw", "thrust"):
        assert report.axes[axis].windows == sum(e["axes"][axis].windows for e in report.logs)
        for regime in REGIMES:
            assert report.regimes[regime][axis].windows == sum(
                e["regimes"][regime][axis].windows for e in report.logs), (regime, axis)
    own = sorted(e["axes"]["roll"].error for e in report.logs)
    assert own[0] < report.axes["roll"].error < own[1], (own, report.axes["roll"])
    bias = sorted(e["axes"]["thrust"].bias_pct for e in report.logs)
    assert bias[0] <= report.axes["thrust"].bias_pct <= bias[1]


def test_a_pool_of_one_log_is_that_logs_score(logs):
    report = _validate(true_model(duration_s=DURATION_S), logs["a"])
    (entry,) = report.logs
    assert report.axes == entry["axes"] and report.regimes == entry["regimes"]


def test_in_sample_logs_stay_out_of_the_pool(logs, two_new_flights):
    report = _validate(_model_of((logs["a"], [])), logs["a"], logs["b"])
    assert report.scope == "holdout"
    assert [entry["scope"] for entry in report.logs] == ["in_sample", "new_flight"]
    assert [entry["log"] for entry in report.logs] == [logs["a"].as_posix(),
                                                       logs["b"].as_posix()]
    new = report.logs[1]["axes"]
    for axis in ("roll", "pitch", "yaw", "thrust"):
        assert report.axes[axis].windows == new[axis].windows, axis
    assert report.axes["roll"] == two_new_flights.logs[1]["axes"]["roll"]


def test_all_in_sample(logs):
    report = _validate(_model_of((logs["a"], []), (logs["b"], [])), logs["a"], logs["b"])
    assert report.scope == "in_sample"
    assert report.axes["roll"].windows == sum(e["axes"]["roll"].windows for e in report.logs)
    for axis in AXES:
        assert report.axes[axis].grade in ("C", "none"), axis
        for regime in REGIMES:
            assert report.regimes[regime][axis].grade in ("C", "none"), (regime, axis)
    assert report.axes["roll"].grade == "C"


def test_pooled_drag_leaves_in_sample_drag_out():
    """The drag pools the sums of the logs' drag scores; a log whose drag is in-sample stays out
    when another log's is not."""
    def score(sse, ssr, n, in_sample):
        drag = validation.AxisScore(n, None, None, None, "none", "")
        return validation.Score("new_flight", "", 0.0, [], (None, None, None), "this flight",
                                {"drag": drag}, {}, validation.Windows(
                                    np.zeros(0), np.zeros(0), [], {}, {}, {}, np.zeros(0)),
                                None, drag_sums=(sse, ssr), drag_in_sample=in_sample)

    drag = {"bcoef_x": 20.0, "bcoef_y": 20.0, "mcoef": 0.2}
    pooled = validation.pooled_drag([score(1.0, 100.0, 10, False), score(3.0, 100.0, 30, False)],
                                    drag)
    assert pooled.windows == 40 and pooled.error == pytest.approx(math.sqrt(4.0 / 200.0))
    assert pooled.grade == "A" and pooled.note == ""
    mixed = validation.pooled_drag([score(1.0, 100.0, 10, False), score(90.0, 100.0, 30, True)],
                                   drag)
    assert mixed.windows == 10 and mixed.error == pytest.approx(0.1)
    only_in = validation.pooled_drag([score(1.0, 100.0, 10, True)], drag)
    assert only_in.grade == "C" and only_in.note.startswith("in-sample")


def test_pooled_drag_says_which_body_axes_were_scored():
    """A log's drag scored on one body axis says so; so does the pool, and says only what is
    true of it: "body x only" when every pooled log scored x alone, how many logs scored one
    axis when they differ, nothing when every log scored both."""
    def score(flown):
        drag = validation.AxisScore(10, None, None, None, "none", "")
        return validation.Score("new_flight", "", 0.0, [], (None, None, None), "this flight",
                                {"drag": drag}, {}, validation.Windows(
                                    np.zeros(0), np.zeros(0), [], {}, {}, {}, np.zeros(0)),
                                None, drag_sums=(1.0, 100.0), drag_flown=flown)

    drag = {"bcoef_x": 20.0, "bcoef_y": 20.0, "mcoef": 0.2}
    both = validation.pooled_drag([score("xy"), score("xy")], drag)
    assert both.note == ""
    same = validation.pooled_drag([score("x"), score("x")], drag)
    assert same.note.startswith("body x only: "), same.note
    mixed = validation.pooled_drag([score("x"), score("xy"), score("y")], drag)
    assert not mixed.note.startswith("body x only") and "body y only" not in mixed.note[:12]
    assert "body x only in 1 of 3 pooled logs" in mixed.note, mixed.note
    assert "body y only in 1 of 3 pooled logs" in mixed.note, mixed.note


def test_an_in_sample_log_stays_out_of_the_pooled_drag(logs):
    """A log held out in spans (its drag in-sample: the drag job fits whole logs) and a whole
    in-sample log: only the first is pooled, its drag too (here a hover's: not excited)."""
    spans = holdout_spans(_in_air(_context(_flight("a"))), 2)
    model = changed(_model_of((logs["a"], spans), (logs["b"], [])), **DRAG_TRUTH)
    report = _validate(model, logs["a"], logs["b"])
    assert [entry["scope"] for entry in report.logs] == ["holdout", "in_sample"]
    held = report.logs[0]["axes"]["drag"]
    assert held.windows > 0 and held.in_sample and held.note.startswith("not excited"), held
    assert report.axes["drag"] == held, report.axes["drag"]


def test_the_same_log_twice_is_refused(logs, tmp_path):
    copy = tmp_path / "copy.ulg"
    shutil.copyfile(logs["a"], copy)
    with pytest.raises(ValidationError, match="are the same log") as raised:
        _validate(true_model(duration_s=DURATION_S), logs["a"], logs["b"], copy)
    assert str(logs["a"]) in str(raised.value) and str(copy) in str(raised.value)


def test_validation_file_round_trip(two_new_flights, tmp_path):
    path = tmp_path / "M.validation.json"
    write_validation(two_new_flights, path)
    assert read_validation(path) == two_new_flights
    data = json.loads(path.read_text(encoding="utf-8"))
    assert list(data)[:3] == ["format", "version", "model_sha256"]
    assert data["format"] == VALIDATION_FORMAT and data["version"] == VALIDATION_VERSION == 1
    for key, value in (("format", "spectra-flight-results"), ("version", 2),
                       ("model_sha256", None)):
        broken = dict(data)
        if value is None:
            del broken[key]
        else:
            broken[key] = value
        bad = tmp_path / f"bad-{key}.json"
        bad.write_text(json.dumps(broken), encoding="utf-8")
        with pytest.raises(ValidationError, match=key) as raised:
            read_validation(bad)
        assert str(bad) in str(raised.value)


def test_in_sample_in_the_validation_file(logs, tmp_path):
    """A hold-out log of a fitted flight with drag in the model: in_sample on its drag only,
    written per axis and read back."""
    spans = holdout_spans(_in_air(_context(_flight("a"))), 2)
    report = _validate(changed(_model_of((logs["a"], spans)), **DRAG_TRUTH), logs["a"])
    (entry,) = report.logs
    assert entry["scope"] == "holdout"
    assert [axis for axis in AXES if entry["axes"][axis].in_sample] == ["drag"]
    assert report.axes["drag"].in_sample and not report.axes["roll"].in_sample
    path = tmp_path / "M.validation.json"
    write_validation(report, path)
    data = json.loads(path.read_text(encoding="utf-8"))
    assert data["axes"]["drag"]["in_sample"] is True
    assert data["logs"][0]["axes"]["roll"]["in_sample"] is False
    assert list(data["axes"]["roll"]) == ["windows", "accel_error", "error", "bias_pct", "grade",
                                          "note", "in_sample"]
    assert read_validation(path) == report
    data["axes"]["roll"]["in_sample"] = "no"
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ValidationError, match=r"axes\.roll\.in_sample"):
        read_validation(path)


def test_end_to_end_without_the_kept_logs(logs, tmp_path):
    """build_model with a hold-out, the model file written and read, validate_logs, the
    validation file written and read: on the synthetic flight, the held-out spans scored."""
    from spectra_flight.engine.analyzers.model.build import build_model

    model, warnings = build_model([logs["a"]], None, holdout_every=2)
    path = tmp_path / "M.yaml"
    write_model_file(model, path)
    model = read_model_file(path)
    (flight,) = model.flights
    spans = holdout_spans(_in_air(_context(_flight("a"))), 2)
    assert flight["holdout_s"] == [pytest.approx(s) for s in spans] and flight["fitted"]
    report = validate_logs(model, file_sha256(path), [logs["a"]])
    out = validation_path(path)
    write_validation(report, out)
    report = read_validation(out)
    (entry,) = report.logs
    assert report.scope == "holdout" and entry["scope"] == "holdout"
    assert report.model_sha256 == file_sha256(path) and entry["sha256"] == file_sha256(logs["a"])
    assert f"the held-out spans ({len(spans)}," in entry["scope_note"]
    for axis in ("roll", "pitch", "yaw", "thrust"):
        score = report.axes[axis]
        assert score.windows >= MIN_WINDOWS and not score.in_sample, (axis, score)
        assert score.grade in ("A", "B"), (axis, score)
    assert report.axes["drag"].note == "not scored: the model has no drag"


def test_validation_path():
    assert validation_path(Path("models/quad.yaml")) == Path("models/quad.validation.json")
    assert validation_path(Path("M.model.yaml")) == Path("M.model.validation.json")


def test_a_fitted_log_under_another_name(logs, tmp_path):
    """Review Focus 5: the log is matched by its content, not its name."""
    spans = holdout_spans(_in_air(_context(_flight("a"))), 2)
    model = _model_of((logs["a"], spans))
    renamed = tmp_path / "renamed.ulg"
    shutil.copyfile(logs["a"], renamed)
    report = _validate(model, renamed)
    (entry,) = report.logs
    assert entry["scope"] == "holdout" and report.scope == "holdout"
    assert entry["log"] == renamed.as_posix()


def test_another_vehicles_log_is_refused(logs):
    """Review Focus 1."""
    with pytest.raises(ValidationError, match="another vehicle") as raised:
        _validate(true_model(duration_s=DURATION_S), logs["a"], logs["eight"])
    assert str(logs["eight"]) in str(raised.value)


def test_a_missing_log_is_refused(logs, tmp_path):
    missing = tmp_path / "nope.ulg"
    with pytest.raises(ValidationError) as raised:
        _validate(true_model(duration_s=DURATION_S), missing)
    assert str(missing) in str(raised.value)


def test_a_log_with_nothing_to_score(logs):
    """Review Focus 3: a log whose hold-out spans fit no window is listed with 0 windows and its
    scope note says why."""
    report = _validate(_model_of((logs["a"], [(60.0, 61.0)])), logs["a"])
    (entry,) = report.logs
    assert entry["axes"]["roll"].windows == 0 and report.axes["roll"].windows == 0
    assert "no window fits the held-out spans" in entry["scope_note"]


def test_a_log_with_nothing_to_score_pooled_with_one_that_scores(logs):
    """A log whose prediction is empty takes no part in the pool: it is listed with its reason,
    and the pooled scores are the other log's alone."""
    model = _model_of((logs["a"], [(60.0, 61.0)]))
    report = _validate(model, logs["a"], logs["b"])
    empty, scored = report.logs
    assert empty["scope"] == "holdout" and empty["axes"]["roll"].windows == 0
    assert "no window fits the held-out spans" in empty["scope_note"]
    assert empty["axes"]["thrust"].note == "not scored: no stretch of at least 1 s to predict"
    alone = _validate(model, logs["b"])
    assert report.axes == alone.axes and report.regimes == alone.regimes
    assert report.axes["roll"] == scored["axes"]["roll"]
