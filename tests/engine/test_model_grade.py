"""Grades, excitation and the hover and inertia checks of the vehicle model."""

import dataclasses
import math

import numpy as np
import pytest

from spectra_flight.engine.analyzers.model.fit import CHANNELS, KEYS, fit_model
from spectra_flight.engine.analyzers.model.grade import (
    LAG_SPLIT_REASON,
    NEGATIVE_DAMPING,
    WHAT_TO_FLY,
    CoefficientGrade,
    excitation,
    grade_fit,
    hover_check,
    hover_command,
    inertia,
)
from spectra_flight.engine.rotors import RotorGeometry
from tests.engine.test_model_fit import flight
from tests.synth import MODEL_KNOBS


@pytest.fixture(scope="module")
def default_flight():
    return flight()


@pytest.fixture(scope="module")
def default_fit(default_flight):
    return fit_model([default_flight])


@pytest.fixture(scope="module")
def no_doublets():
    # without its gyro noise: fed back through the rate loop, the noise moves every axis by
    # itself, and the instruments fit what it moves (the flight is not unexcited then)
    f = flight(doublets=False, gyro_feedback_noise=0.0)
    return f, fit_model([f])


@pytest.fixture(scope="module")
def no_steps():
    f = flight(vertical_steps=False)
    return f, fit_model([f])


def test_default_flight_grades_every_coefficient_a(default_fit):
    # but the yaw damping, the noise-limited coefficient (test_model_fit's TOLERANCE): fitted by
    # instrumental variables, closed loop, its 90 % interval is 13 % of it either way, B
    grades = grade_fit(default_fit)
    assert set(grades) == set(KEYS)
    assert {k: g.grade for k, g in grades.items() if k not in ("tau_d", "tau_m")} == (
        dict.fromkeys(set(KEYS) - {"tau_d", "tau_m"}, "A") | {"damp_z": "B"})
    assert all(isinstance(g, CoefficientGrade) for g in grades.values())


def test_lag_parts_follow_the_split(default_fit):
    grades = grade_fit(default_fit)
    if default_fit.lag_split:
        assert grades["tau_d"].grade == grades["tau_m"].grade == grades["lag_total"].grade
    else:
        for key in ("tau_d", "tau_m"):
            assert grades[key] == CoefficientGrade("none", LAG_SPLIT_REASON)
    unsplit = dataclasses.replace(default_fit, lag_split=False)
    assert grade_fit(unsplit)["tau_m"] == CoefficientGrade("none", LAG_SPLIT_REASON)
    assert grade_fit(unsplit)["lag_total"].grade == "A"
    split = dataclasses.replace(default_fit, lag_split=True)
    assert grade_fit(split)["tau_d"].grade == "A"


def test_no_doublets_leaves_the_rotational_part_ungraded(no_doublets):
    _, fit = no_doublets
    grades = grade_fit(fit)
    for key in ("eff_x", "eff_y", "eff_z", "damp_x", "damp_y", "damp_z"):
        assert grades[key].grade == "none", key
        assert WHAT_TO_FLY["roll"] in grades[key].reason, key
    assert grades["thrust_per_kg"].grade == "A"


def test_what_to_fly_has_the_spec_sentences():
    assert set(WHAT_TO_FLY) == {"thrust_curve", "roll", "pitch", "yaw", "lag_split"}
    assert WHAT_TO_FLY["thrust_curve"] == (
        "climb and descend hard: the summed command must span more of its range")
    assert WHAT_TO_FLY["yaw"] == "doublets on each axis in Stabilized or Acro"
    assert WHAT_TO_FLY["lag_split"] == "short, sharp doublets"


def _with(fit, **kw):
    return dataclasses.replace(fit, **kw)


def test_thresholds_use_the_half_width_and_r2(default_fit):
    v = default_fit.values["eff_x"]

    def grade(half, r2):
        fit = _with(default_fit,
                    intervals={**default_fit.intervals, "eff_x": (v * (1 - half), v * (1 + half))},
                    r2={**default_fit.r2, "x": r2})
        return grade_fit(fit)["eff_x"].grade

    assert grade(0.09, 0.85) == "A"
    assert grade(0.09, 0.7) == "B"
    assert grade(0.2, 0.9) == "B"
    assert grade(0.2, 0.5) == "C"
    assert grade(0.45, 0.95) == "C"
    assert grade(0.6, 0.95) == "none"


def test_lag_grades_on_the_lowest_rotational_r2(default_fit):
    r2 = {**default_fit.r2, "yaw": 0.65}
    assert grade_fit(_with(default_fit, r2=r2))["lag_total"].grade == "B"
    only_z = {"z": 0.7, "x": math.nan, "y": math.nan, "yaw": math.nan}
    assert grade_fit(_with(default_fit, r2=only_z))["lag_total"].grade == "B"


def test_c_is_graded_on_its_absolute_half_width(default_fit):
    fit = _with(default_fit, values={**default_fit.values, "c": 0.01},
                intervals={**default_fit.intervals, "c": (-0.03, 0.05)})
    assert grade_fit(fit)["c"].grade == "A"  # half-width 0.04, though 400 % of the value
    fit = _with(default_fit, values={**default_fit.values, "c": 1.0},
                intervals={**default_fit.intervals, "c": (0.2, 1.8)})
    assert grade_fit(fit)["c"].grade == "none"


def test_held_nan_and_notes(default_fit):
    held = _with(default_fit, held={"a": "held at the autopilot's value"})
    assert grade_fit(held)["a"] == CoefficientGrade("none", "held at the autopilot's value")
    nan = _with(default_fit, values={**default_fit.values, "mu_z": math.nan})
    assert grade_fit(nan)["mu_z"].grade == "none"
    noted = _with(default_fit, notes={"eff_y": "widened to the bound"})
    g = grade_fit(noted)["eff_y"]
    assert g.grade == "C" and "widened to the bound" in g.reason
    # the fit's least squares fallback against closed-loop bias is a note: C at best
    bias = "closed-loop bias possible: no setpoints to use as instruments"
    biased = grade_fit(_with(default_fit, notes={"eff_x": bias, "damp_x": bias}))
    assert biased["eff_x"] == CoefficientGrade("C", bias)
    assert biased["damp_x"] == CoefficientGrade("C", bias)


def test_a_channel_worse_than_its_mean_grades_none(default_fit):
    """Instruments can leave a residual larger than the channel's own spread (R^2 below 0: the
    public log 34d336ff's roll at a first-stage F of 23); nothing on that channel is graded."""
    fit = _with(default_fit, r2={**default_fit.r2, "x": -3.8})
    grades = grade_fit(fit)
    for key in ("eff_x", "damp_x"):
        assert grades[key].grade == "none", key
        assert grades[key].reason.startswith("R² -3.80: the fit explains none of the motion"), key
    assert grades["eff_y"].grade == "A"
    assert grades["lag_total"].grade != "none"  # shared: graded on the weakest R^2 as before


def test_negative_damping_grades_none(default_fit):
    """A damping below 0 is not physical (the public log fe53b4ce gave -1.18 at C)."""
    fit = _with(default_fit, values={**default_fit.values, "damp_x": -1.18},
                intervals={**default_fit.intervals, "damp_x": (-1.3, -1.0)})
    g = grade_fit(fit)["damp_x"]
    assert g.grade == "none"
    assert g.reason == f"{NEGATIVE_DAMPING}; {WHAT_TO_FLY['roll']}"
    assert g.reason.startswith("negative damping is not physical")
    zero = _with(default_fit, values={**default_fit.values, "damp_y": 0.0})
    assert "not physical" not in (grade_fit(zero)["damp_y"].reason or "")  # 0 is physical


def test_no_bootstrap_grades_nothing(default_flight):
    fit = fit_model([default_flight], bootstrap=0)
    for g in grade_fit(fit).values():
        assert g == CoefficientGrade("none", "no intervals (bootstrap off)")


def test_excitation_rises_with_the_programme(default_flight, default_fit, no_doublets, no_steps):
    geometry = default_flight[1]
    full = excitation(default_fit, [default_flight[0]], geometry)
    flat = excitation(no_doublets[1], [no_doublets[0][0]], geometry)
    level = excitation(no_steps[1], [no_steps[0][0]], geometry)
    for axis in ("roll", "pitch", "yaw"):
        assert full[axis] > flat[axis] > 0.0, axis
    assert full["thrust"] > level["thrust"] > 0.0
    assert set(full) == {"thrust", "roll", "pitch", "yaw"}


def test_hover_command_inverts_the_curve():
    assert hover_command(5.0, 0.0, 4) == pytest.approx(0.4903, abs=1e-4)
    u = hover_command(5.0, 0.3, 4)
    assert (0.7 * u + 0.3 * u * u) * 4 * 5.0 == pytest.approx(9.80665)


def test_hover_check_against_the_logged_estimate(default_flight, default_fit):
    samples, geometry = default_flight
    command, pct = hover_check(default_fit, samples, geometry.count)
    assert command == pytest.approx(hover_command(5.0, 0.3, 4), rel=0.03)
    assert abs(pct) < 3.0
    biased, _ = flight(hover_thrust_error=0.2)
    _, pct = hover_check(default_fit, biased, geometry.count)
    assert pct == pytest.approx(20.0, abs=2.0)
    assert hover_check(default_fit, dataclasses.replace(samples, hover_thrust=None), 4) is None


def test_inertia_recovers_the_knobs(default_flight, default_fit):
    geometry = dataclasses.replace(default_flight[1], source="vehicle_file")
    out = inertia(default_fit, 1.0, geometry, MODEL_KNOBS["kappa"])
    for axis, truth in zip(("xx", "yy", "zz"), MODEL_KNOBS["inertia"], strict=True):
        assert out[axis][0] == pytest.approx(truth, rel=0.05), axis


def test_inertia_reasons(default_flight, default_fit):
    geometry = dataclasses.replace(default_flight[1], source="vehicle_file")
    out = inertia(default_fit, 1.0, geometry, None)
    assert out["zz"][0] is None and "torque_to_thrust_m" in out["zz"][1]
    assert out["xx"][0] is not None
    logged = RotorGeometry(geometry.x, geometry.y, geometry.spin, "log_parameters")
    out = inertia(default_fit, 1.0, logged, 0.016)
    assert out["xx"][0] is not None and "allocation parameters" in out["xx"][1]
    assert "allocation parameters" not in inertia(default_fit, 1.0, geometry, 0.016)["xx"][1]
    none = inertia(default_fit, None, geometry, 0.016)
    assert all(v is None and "mass" in why for v, why in none.values())


def test_channels_are_known():
    assert CHANNELS == ("z", "x", "y", "yaw")
    assert np.isfinite(hover_command(5.0, 0.3, 4))
