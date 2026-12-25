"""Grades, excitation and the hover and inertia checks of the vehicle model."""

import dataclasses
import math

import numpy as np
import pytest

from spectra_flight.engine.analyzers.model import (
    _inertia_check,
    coefficient_block,
    identified_inertia,
)
from spectra_flight.engine.analyzers.model.fit import CHANNELS, KEYS, fit_model
from spectra_flight.engine.analyzers.model.grade import (
    INERTIA_CURVE_HELD_REASON,
    LAG_SPLIT_REASON,
    NEGATIVE_DAMPING,
    NEGATIVE_DRAG,
    NEGATIVE_EFFECTIVENESS,
    THRUST_CURVE_HELD_REASON,
    WHAT_TO_FLY,
    CoefficientGrade,
    excitation,
    grade_fit,
    hover_check,
    hover_command,
    inertia,
)
from spectra_flight.engine.rotors import RotorGeometry
from spectra_flight.engine.vehicle_file import VehicleData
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
        dict.fromkeys(set(KEYS) - {"tau_d", "tau_m"}, "A")
        | {"damp_z": "B", "speed_x": "none", "speed_y": "none"})  # (the flight has no moment)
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
    # M4.0d: when thrust curve a is held (not fitted), thrust_per_kg cannot grade better than C
    t_held = grade_fit(held)["thrust_per_kg"]
    assert t_held.grade == "C"
    assert THRUST_CURVE_HELD_REASON in (t_held.reason or "")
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


def test_a_speed_moment_is_graded_unless_its_interval_holds_zero(default_fit):
    def graded(value, interval):
        return grade_fit(_with(default_fit, held={},
                               values={**default_fit.values, "speed_x": value},
                               intervals={**default_fit.intervals, "speed_x": interval}))["speed_x"]
    assert graded(-2.6, (-2.7, -2.5)).grade == "A"  # negative in roll, as a rotor on top gives
    assert graded(2.6, (2.5, 2.7)).grade == "A"  # and either sign: the rotors may sit below
    nothing = graded(0.02, (-0.1, 0.14))
    assert nothing.grade == "none" and "not distinguishable from 0" in nothing.reason


@pytest.fixture(scope="module")
def mirrored(default_flight):
    """The default flight fitted with the rotors' y positions mirrored: the roll torque
    regressor flips sign, as a wrong rotor order or a wrong position does."""
    samples, geometry = default_flight
    wrong = dataclasses.replace(geometry, y=-geometry.y, source="vehicle_file")
    return wrong, fit_model([(samples, wrong)])


def test_a_negative_effectiveness_grades_none_and_says_why(mirrored):
    geometry, fit = mirrored
    assert fit.values["eff_x"] < 0.0  # about -200: a narrow interval, R^2 0.87
    grades = grade_fit(fit)
    assert grades["eff_x"] == CoefficientGrade("none", NEGATIVE_EFFECTIVENESS["eff_x"])
    assert grades["eff_x"].reason.startswith("the effectiveness is negative: the rotor "
                                             "positions or their order do not match the motors")
    assert "CA_ROTORn" in grades["eff_x"].reason
    assert grades["eff_y"].grade == "A" and grades["eff_z"].grade == "A"
    out = inertia(fit, 1.0, geometry, MODEL_KNOBS["kappa"])
    assert out["xx"][0] is None
    assert "eff_x is negative" in out["xx"][1] and "not determined" not in out["xx"][1]
    assert out["yy"][0] is not None
    for key in ("eff_y", "eff_z"):  # the yaw's text names the spins
        fit_neg = _with(fit, values={**fit.values, key: -fit.values[key]},
                        intervals={**fit.intervals, key: tuple(sorted(
                            -v for v in fit.intervals[key]))})
        assert grade_fit(fit_neg)[key] == CoefficientGrade("none", NEGATIVE_EFFECTIVENESS[key])
    assert "CA_ROTORn_KM" in NEGATIVE_EFFECTIVENESS["eff_z"]
    # a negative value whose interval holds 0 is not determined, not the geometry
    unsure = _with(fit, intervals={**fit.intervals, "eff_x": (-400.0, 50.0)})
    g = grade_fit(unsure)["eff_x"]
    assert g.grade == "none" and g.reason.startswith("not distinguishable from 0")
    assert WHAT_TO_FLY["roll"] in g.reason
    assert inertia(unsure, 1.0, geometry, None)["xx"] == (None, "eff_x is not determined")


def test_a_negative_body_z_drag_grades_none(default_fit):
    fit = _with(default_fit, values={**default_fit.values, "mu_z": -0.3},
                intervals={**default_fit.intervals, "mu_z": (-0.35, -0.25)})
    assert grade_fit(fit)["mu_z"] == CoefficientGrade("none", NEGATIVE_DRAG)


@pytest.fixture(scope="module")
def linear_thrust():
    """A linear vehicle (a = 0) flown with the vertical steps: the fit puts a at about 0.0005,
    its interval [0, 0.005]."""
    f = flight(a=0.0)
    return f, fit_model([f])


def test_a_is_graded_on_its_absolute_half_width(default_fit, linear_thrust):
    _, fit = linear_thrust
    assert fit.values["a"] == pytest.approx(0.0, abs=0.01)
    assert grade_fit(fit)["a"].grade in ("A", "B")
    wide = _with(default_fit, values={**default_fit.values, "a": 0.02},
                 intervals={**default_fit.intervals, "a": (0.0, 0.06)})
    assert grade_fit(wide)["a"].grade == "A"  # half-width 0.03, though 150 % of the value
    wider = _with(default_fit, values={**default_fit.values, "a": 0.5},
                  intervals={**default_fit.intervals, "a": (0.0, 1.0)})
    assert grade_fit(wider)["a"].grade == "C"
    widest = _with(default_fit, values={**default_fit.values, "a": 0.0},
                   intervals={**default_fit.intervals, "a": (-0.6, 0.6)})
    reason = grade_fit(widest)["a"].reason
    assert "of the value" not in reason and "inf" not in reason
    assert reason.startswith("the interval's half-width 0.6 is over 0.5")


def test_the_relative_width_reason_at_a_zero_value(default_fit):
    fit = _with(default_fit, values={**default_fit.values, "damp_y": 0.0},
                intervals={**default_fit.intervals, "damp_y": (-0.5, 0.5)})
    reason = grade_fit(fit)["damp_y"].reason
    assert grade_fit(fit)["damp_y"].grade == "none"
    assert "inf" not in reason and reason.startswith("the value is 0")
    wide = _with(default_fit, intervals={**default_fit.intervals, "damp_x": (0.1, 1.5)})
    assert grade_fit(wide)["damp_x"].reason.startswith("the interval is 175 % of the value wide")


def test_no_bootstrap_grades_nothing(default_flight):
    fit = fit_model([default_flight], bootstrap=0)
    for g in grade_fit(fit).values():
        assert g == CoefficientGrade("none", "no intervals (bootstrap off)")


def test_excitation_rises_with_the_programme(default_flight, default_fit, no_doublets, no_steps):
    geometry = default_flight[1]
    full = excitation(default_fit, [(default_flight[0], geometry)])
    flat = excitation(no_doublets[1], [(no_doublets[0][0], geometry)])
    level = excitation(no_steps[1], [(no_steps[0][0], geometry)])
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


def test_an_inertia_from_an_assumed_thrust_curve_says_so(default_flight, default_fit):
    """The effectiveness and the thrust per kg are both slopes of the assumed curve: on the
    Crazyflie 2.0 logs, a held at 0 against the bench's 0.56 put the inertia about 25 % low
    while the entry named only its formula."""
    geometry = dataclasses.replace(default_flight[1], source="vehicle_file")
    data = VehicleData(mass_kg=1.0, torque_to_thrust_m=0.016)
    held = _with(default_fit, held={**default_fit.held, "a": "held at the autopilot's value"})
    for fit, expected in ((default_fit, False), (held, True)):
        grades = grade_fit(fit)
        found = identified_inertia(fit, grades, 1.0, geometry, 0.016)
        block = coefficient_block(data, fit, grades, found, {})
        for ii in ("xx", "yy", "zz"):
            assert found[ii][0] is not None
            assert (INERTIA_CURVE_HELD_REASON in found[ii][1]) is expected, ii
            entry = block[f"inertia_{ii}"]
            assert (INERTIA_CURVE_HELD_REASON in entry["note"]) is expected, ii
            assert (entry["grade"] == "C") is expected, ii


def test_the_inertia_check_names_an_assumed_thrust_curve(default_flight, default_fit):
    geometry = dataclasses.replace(default_flight[1], source="vehicle_file")
    held = _with(default_fit, held={**default_fit.held, "a": "held at the autopilot's value"})
    for fit, expected in ((default_fit, False), (held, True)):
        found = identified_inertia(fit, grade_fit(fit), 1.0, geometry, 0.016)
        check = _inertia_check(found, {"xx": 2.0 * found["xx"][0]}, None)
        assert check.level == "warning"
        assert ("assumed thrust curve" in check.detail) is expected


def test_an_inertia_that_is_not_identified_gives_only_its_own_reason(default_flight, default_fit):
    held = _with(default_fit, held={**default_fit.held, "a": "held at the autopilot's value"})
    found = identified_inertia(held, grade_fit(held), None, default_flight[1], 0.016)
    assert all(v is None and INERTIA_CURVE_HELD_REASON not in why for v, why in found.values())


def test_channels_are_known():
    assert CHANNELS == ("z", "x", "y", "yaw")
    assert np.isfinite(hover_command(5.0, 0.3, 4))
