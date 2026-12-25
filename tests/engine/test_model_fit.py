"""The vehicle model's fit: coefficients, intervals and what is held, on synthetic flights whose
dynamics are exactly the model with known coefficients, flown closed loop: the synthetic rate
loop feeds its gyro noise back into the motor commands (model_flight_log's gyro_feedback_noise),
which biases least squares, so the rotational axes are fitted by instrumental variables."""

import dataclasses
import math

import numpy as np
import pytest
from scipy.signal import butter, sosfilt

from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.model import fit as fit_module
from spectra_flight.engine.analyzers.model.fit import (
    BOOTSTRAP,
    FIT_RATE_HZ,
    KEYS,
    ModelFit,
    effective_command,
    fit_model,
    predict,
)
from spectra_flight.engine.analyzers.model.grade import grade_fit
from spectra_flight.engine.analyzers.model.samples import model_samples
from spectra_flight.engine.rotors import rotor_geometry
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import GYRO_FEEDBACK_NOISE, MODEL_KNOBS, model_flight_log

ROTATIONAL = ("eff_x", "eff_y", "eff_z", "damp_x", "damp_y", "damp_z")
LAGS = ("tau_d", "tau_m", "lag_total")
SPEED = ("speed_x", "speed_y")
MOMENT = (-2.6, 2.3)  # rad/s^2 per m/s: about what the public Eschmann logs show
X8_POSITIONS = tuple(p for p in MODEL_KNOBS["positions"] for _ in range(2))
X8_SPINS = tuple(s for p in MODEL_KNOBS["spins"] for s in (p, -p))


def flight(**knobs):
    log = model_flight_log(**knobs)
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    return model_samples(ctx), rotor_geometry(log.params, None)


def truth(**knobs) -> dict[str, float]:
    k = {**MODEL_KNOBS, **knobs}
    t_max, (ixx, iyy, izz) = k["t_max_n"], k["inertia"]
    return {
        "thrust_per_kg": t_max / k["mass_kg"], "a": k["a"], "c": k["volt_exp"],
        "tau_d": k["tau_d"], "tau_m": k["tau_m"], "lag_total": k["tau_d"] + k["tau_m"],
        "eff_x": t_max / ixx, "eff_y": t_max / iyy, "eff_z": t_max * k["kappa"] / izz,
        "damp_x": k["damping"][0], "damp_y": k["damping"][1], "damp_z": k["damping"][2],
        "speed_x": k["speed_moment"][0], "speed_y": k["speed_moment"][1], "mu_z": k["mu_z"],
    }


# The yaw damping is the noise-limited coefficient of the synthetic flight (yaw doublets of
# 0.4 rad/s give d_z w_z ~ 0.2 rad/s^2 against 0.5 rad/s^2 of noise): over noise seeds 1 to 12
# its estimate spreads 5.4 % (1 sigma), so 5 % would fail about a third of the seeds (seed 1:
# -7.7 %; the X8: -8.7 %). Every other coefficient spreads 0.7 % or less. 15 % is 2.8 sigma.
TOLERANCE = {"damp_z": 0.15}


def assert_close(fit: ModelFit, true: dict[str, float], keys) -> None:
    for key in keys:
        if key in LAGS:
            assert fit.values[key] == pytest.approx(true[key], abs=0.005), key
        elif key in SPEED:  # (the default flight has none)
            assert fit.values[key] == pytest.approx(true[key], abs=0.2), key
        else:
            assert fit.values[key] == pytest.approx(true[key], rel=TOLERANCE.get(key, 0.05)), key


def standard_errors_off(fit: ModelFit, key: str, true: float) -> float:
    """How many bootstrap standard errors (the 90 % interval's width / 3.29) the estimate is
    from the truth."""
    lo, hi = fit.intervals[key]
    return abs(fit.values[key] - true) / ((hi - lo) / (2 * 1.645))


@pytest.fixture(scope="module")
def default_flight():
    return flight()


@pytest.fixture(scope="module")
def default_fit(default_flight):
    return fit_model([default_flight])


def test_effective_command_is_the_delay_then_the_exact_lag():
    dt, tau_m = 0.004, 0.04
    t = np.arange(500) * dt
    u = np.where(t >= 0.4, 0.8, 0.2)[:, None] * np.ones((1, 2))
    u[:, 1] = 0.5  # a constant command stays where it is
    stretch = np.zeros(500, dtype=np.int64)
    ub = effective_command(u, t, stretch, 0.012, tau_m)
    assert np.allclose(ub[:, 1], 0.5)
    # the command held over each step: the step reaches the lag 3 samples later, then rises
    # exactly as the continuous lag does at the sample times
    k0 = 100 + 3
    assert np.allclose(ub[:k0 + 1, 0], 0.2)
    k = np.arange(k0 + 1, 500)
    expected = 0.8 - 0.6 * np.exp(-(t[k] - t[k0]) / tau_m)
    assert np.allclose(ub[k, 0], expected)
    # a new stretch restarts the delay and the lag at its own first command
    stretch[300:] = 1
    split = effective_command(u, t, stretch, 0.012, tau_m)
    assert np.allclose(split[300:, 0], 0.8)
    assert np.allclose(split[:300], ub[:300])


def test_effective_command_on_an_uneven_time_base_matches_the_even_one():
    t = np.arange(400) * 0.004
    jitter = t + np.random.default_rng(3).uniform(-1e-5, 1e-5, len(t)) * (np.arange(400) > 0)
    u = (0.5 + 0.3 * np.sin(2 * np.pi * 2.0 * t))[:, None]
    stretch = np.zeros(len(t), dtype=np.int64)
    even = effective_command(u, t, stretch, 0.01, 0.05)
    uneven = effective_command(u, jitter, stretch, 0.01, 0.05)
    assert np.max(np.abs(even - uneven)) < 1e-3
    assert np.allclose(effective_command(u, t, stretch, 0.0, 0.0)[1:], u[:-1])


def test_coefficients_come_back_inside_their_intervals(default_fit):
    true = truth()
    assert set(default_fit.values) == set(true)
    assert set(default_fit.held) == set(SPEED)  # it has no such moment: left out of the fit
    assert_close(default_fit, true, true)
    # The intervals are 90 % ones (5th to 95th percentile) and 13 of them cannot all hold the
    # truth for one noise draw: seed 1's specific-force noise moves mu_z 2.2 sigma (rank 5 of
    # 200 seeds), and thrust_per_kg and a with it, just outside theirs; the other ten hold it.
    # Every key is within 4 bootstrap standard errors (an unbiased fit, honest intervals).
    for key in set(true) - set(SPEED):
        value = true[key]
        lo, hi = default_fit.intervals[key]
        assert lo < default_fit.values[key] < hi, key
        assert standard_errors_off(default_fit, key, value) < 4.0, (key, (lo, hi))
    assert default_fit.lag_split


def test_r2_is_high_on_the_default_flight(default_fit):
    assert set(default_fit.r2) == {"z", "x", "y", "yaw"}
    for channel, r2 in default_fit.r2.items():
        assert r2 >= 0.8, channel
    assert set(default_fit.residual_rms) == {"z", "x", "y", "yaw"}
    assert all(rms > 0.0 for rms in default_fit.residual_rms.values())


def test_trims_v_ref_and_curves(default_flight, default_fit):
    samples, _ = default_flight
    assert len(default_fit.trims) == 1
    assert np.allclose(default_fit.trims[0], MODEL_KNOBS["trim"], atol=0.05)
    assert default_fit.v_ref == [pytest.approx(float(np.median(samples.voltage)))]
    for channel in ("z", "x", "y", "yaw"):
        t, measured, predicted = default_fit.curves[channel]
        assert t.shape == measured.shape == predicted.shape
        assert len(t) > 0.9 * len(samples.t)
        assert np.all(np.diff(t) > 0)


def test_without_voltage_c_is_held():
    bare = fit_model([flight(voltage=False, duration_s=120.0)], bootstrap=0)
    assert "c" in bare.held and "voltage" in bare.held["c"]
    assert bare.v_ref == [None]
    steady = fit_model([flight(v_end=MODEL_KNOBS["v_start"], duration_s=120.0)], bootstrap=0)
    assert "c" in steady.held and "did not change" in steady.held["c"]


def test_a_narrow_command_range_holds_a():
    knobs = {"vertical_steps": False, "doublets": False, "thr_mdl_fac_param": 0.25}
    calm = fit_model([flight(**knobs, duration_s=120.0)], bootstrap=0)
    assert "a" in calm.held and "THR_MDL_FAC" in calm.held["a"]
    assert calm.values["a"] == knobs["thr_mdl_fac_param"]


def test_a_coefficient_at_its_bound_in_every_resample_says_so(default_fit):
    """A voltage exponent of -1 (thrust rising as the battery sags) puts c at its lower bound,
    0, in the fit and in every resample: an interval of no width, which says why."""
    pinned = fit_model([flight(volt_exp=-1.0, duration_s=120.0)], bootstrap=50)
    assert pinned.values["c"] == 0.0 and pinned.intervals["c"] == (0.0, 0.0)
    assert pinned.at_bound["c"] == fit_module.AT_BOUND.format(bound=0)
    assert pinned.at_bound["c"].startswith("at its bound (0) in the fit and in every resample")
    assert "c" not in pinned.notes  # not a caveat on the interval: no cap on the grade
    assert default_fit.at_bound == {}


def test_low_rate_leaves_only_the_thrust_balance():
    slow = fit_model([flight(motor_rate_hz=50.0)], bootstrap=0)
    for key in (*ROTATIONAL, "tau_d", "tau_m"):
        assert key in slow.held, key
        assert "50 Hz" in slow.held[key]
    # Without the motor lag and delay (not fitted at 50 Hz) the thrust balance is biased low:
    # a 0.20 against 0.3, so the thrust at full command 4.6 to 5.2 % low over seeds 1 to 4
    # (seed 1 -4.85 % before the final review split stretches at every dropped sample, -5.01 %
    # after; seed 3 was beyond 5 % before it too, at -5.1 %). Not one of the spec's tolerances
    # (those are SIH's, on a dynamic fit); 6 % holds the structural bias, not the noise.
    assert slow.values["thrust_per_kg"] == pytest.approx(truth()["thrust_per_kg"], rel=0.06)
    assert not slow.lag_split


def test_an_octorotor_with_coaxial_pairs_fits():
    knobs = {"positions": X8_POSITIONS, "spins": X8_SPINS, "mass_kg": 2.0}
    x8 = fit_model([flight(**knobs)], bootstrap=0)
    assert x8.held == {}
    assert_close(x8, truth(**knobs), truth(**knobs))


FAST = {"rate_hz": 1000.0, "motor_rate_hz": 1000.0, "duration_s": 120.0}


@pytest.fixture(scope="module")
def fast_log():
    return model_flight_log(**FAST)


def samples_of(log):
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    return model_samples(ctx), rotor_geometry(log.params, None)


def vibrating(log, amplitude: float, hz: float):
    """The log with a vibration of `amplitude` rad/s at `hz` on every body rate, and its
    derivative through the logged derivative filter on xyz_derivative."""
    topics = dict(log.topics)
    rates = dict(topics[("vehicle_angular_velocity", 0)])
    t = rates["timestamp"]
    fs = FAST["rate_hz"]
    sos = butter(2, MODEL_KNOBS["dgyro_cutoff_hz"], fs=fs, output="sos")
    for i in range(3):
        phase = 2 * np.pi * hz * t + i
        rates[f"xyz[{i}]"] = rates[f"xyz[{i}]"] + amplitude * np.sin(phase)
        rates[f"xyz_derivative[{i}]"] = rates[f"xyz_derivative[{i}]"] + sosfilt(
            sos, amplitude * 2 * np.pi * hz * np.cos(phase))
    topics[("vehicle_angular_velocity", 0)] = rates
    return dataclasses.replace(log, topics=topics)


def test_a_fast_log_is_fitted_at_a_fraction_of_its_rate(fast_log):
    samples, geometry = samples_of(fast_log)
    assert samples.rate_hz == pytest.approx(1000.0, rel=0.01)
    fast = fit_model([(samples, geometry)], bootstrap=0)
    assert_close(fast, truth(), truth())
    t, _, _ = fast.curves["x"]
    assert np.median(np.diff(t)) == pytest.approx(1.0 / FIT_RATE_HZ, rel=0.01)


def test_vibration_near_the_fit_rate_does_not_fold_into_the_band(fast_log):
    # 0.1 rad/s at 253 Hz would land at 3 Hz if the 1000 Hz signals were cut to every 4th
    # sample before their filters: it costs the R^2 nothing against the same flight unshaken
    # (whose own R^2 the gyro noise fed back sets)
    samples, geometry = samples_of(vibrating(fast_log, 0.1, FIT_RATE_HZ + 3.0))
    shaken = fit_model([(samples, geometry)], bootstrap=0)
    still = fit_model([samples_of(fast_log)], bootstrap=0)
    assert_close(shaken, truth(), truth())
    for channel in ("x", "y"):
        assert shaken.r2[channel] >= still.r2[channel] - 0.01, channel


def test_two_flights_share_coefficients_and_keep_their_trims():
    one = {"trim": (0.3, -0.2, 0.1), "seed": 1}
    two = {"trim": (-0.4, 0.5, -0.2), "seed": 2}
    both = fit_model([flight(**one, duration_s=150.0), flight(**two, duration_s=150.0)],
                     bootstrap=0)
    assert both.values["thrust_per_kg"] == pytest.approx(truth()["thrust_per_kg"], rel=0.05)
    assert len(both.trims) == 2 and len(both.v_ref) == 2
    assert np.allclose(both.trims[0], one["trim"], atol=0.05)
    assert np.allclose(both.trims[1], two["trim"], atol=0.05)


def test_bootstrap_zero_and_a_fixed_seed(default_flight):
    assert BOOTSTRAP == 200
    plain = fit_model([default_flight], bootstrap=0)
    for key, value in plain.values.items():
        assert plain.intervals[key] == (value, value), key
    assert not plain.lag_split  # zero-width intervals are no evidence for the split
    assert plain.notes == {} and plain.at_bound == {}
    first = fit_model([default_flight], bootstrap=20, seed=7)
    again = fit_model([default_flight], bootstrap=20, seed=7)
    assert first.values == again.values
    assert first.intervals == again.intervals


def test_resamples_cut_short_by_the_search_widen_the_interval_to_the_bound(
        default_flight, monkeypatch):
    # a stencil a tenth of the delay's spread (0.1 ms), and no second pass to widen it
    monkeypatch.setattr(fit_module, "_STENCIL_PASSES", 1)
    monkeypatch.setitem(fit_module._STEP0, "tau_d", 2e-5)
    monkeypatch.setitem(fit_module._STEP_MIN, "tau_d", 2e-5)
    cut = fit_model([default_flight], bootstrap=20)
    assert cut.intervals["tau_d"] == (0.0, 0.1)
    assert "edge" in cut.notes["tau_d"] and "bound" in cut.notes["tau_d"]
    assert cut.intervals["lag_total"][1] >= 0.1
    assert "too narrow" in cut.notes["eff_x"]
    assert not cut.lag_split


def test_matched_filtering_matters(default_flight, default_fit, monkeypatch):
    # With the common FIT_BAND_HZ low-pass kept, the 30 Hz derivative filter is almost a pure
    # delay in the fitted band (about 7.5 ms). Left off the prediction (and off the rates and
    # the instruments, which pass the same filters), least squares let the delay absorb it (the
    # delay 7.5 ms long, the R^2 unmoved). The instrumental-variables channels weigh the lag
    # less than the thrust channel, whose prediction has no derivative filter, so the delay
    # stays (11.1 ms against 10.9 matched) and the mismatch lands on the damping (17 %
    # low on roll and pitch, 36 % on yaw) and the R^2 (0.83 to 0.68 on roll).
    monkeypatch.setattr(fit_module, "MATCH_DERIVATIVE_FILTER", False)
    unmatched = fit_model([default_flight], bootstrap=0)
    true = truth()
    assert default_fit.values["tau_d"] == pytest.approx(true["tau_d"], abs=0.002)
    for axis in "xy":
        assert default_fit.values[f"damp_{axis}"] == pytest.approx(true[f"damp_{axis}"], rel=0.05)
        assert unmatched.values[f"damp_{axis}"] < 0.9 * true[f"damp_{axis}"], axis
    for channel in ("x", "y"):
        assert unmatched.r2[channel] < default_fit.r2[channel] - 0.1, channel


# --- closed-loop bias: instrumental variables ----------------------------------------------


def test_fed_back_gyro_noise_biases_least_squares_and_instruments_remove_it(
        default_flight, default_fit, monkeypatch):
    """The record's R-16 on the synthetic flight: its rate loop (P on the noisy rate, D on its
    noisy filtered derivative) feeds the gyro's noise into the motor commands, as PX4's does on
    SIH. Least squares then comes out low on the roll and pitch effectiveness (beyond the 5 %
    tolerance) and the damping; instrumental variables on the rate setpoints recover every
    coefficient within the tolerances. Without the noise both are right."""
    true = truth()
    assert all(default_fit.method[ch] == "instruments" for ch in ("x", "y", "yaw"))
    assert_close(default_fit, true, true)
    monkeypatch.setattr(fit_module, "INSTRUMENTS", False)
    plain = fit_model([default_flight], bootstrap=0)
    assert plain.method == {"x": "least squares", "y": "least squares",
                            "yaw": "least squares"}
    assert plain.notes == {}  # forced: no caveat
    assert plain.values["eff_y"] < 0.95 * true["eff_y"], plain.values["eff_y"]
    assert plain.values["eff_x"] < 0.95 * true["eff_x"], plain.values["eff_x"]
    for axis in "xy":
        assert plain.values[f"damp_{axis}"] < 0.9 * true[f"damp_{axis}"], axis
    quiet = flight(gyro_feedback_noise=0.0, duration_s=150.0)
    assert_close(fit_model([quiet], bootstrap=0), true, ROTATIONAL)
    monkeypatch.setattr(fit_module, "INSTRUMENTS", True)
    assert_close(fit_model([quiet], bootstrap=0), true, ROTATIONAL)


@pytest.mark.parametrize("moment", (False, True))
def test_the_instrumental_solve_is_two_stage_least_squares(default_flight, moment):
    """The per-block sums give what two-stage least squares on the filtered signals gives: the
    regressors (torque, rate) projected on the instruments, the trim as the flight's mean."""
    p = fit_module._Problem([default_flight])
    p.iv = (True, True, True)
    assert p.speed == (True, True, False)  # the default flight's doublets move it enough
    p.speed = (moment, moment, False)
    x = np.array([0.012, 0.04, 0.3, 1.0])
    sol = p.solve(x)
    f = p.flights[0]
    a_part, b_part = f.filtered(x[0], x[1], x[3])
    reg = (1.0 - x[2]) * a_part + x[2] * b_part
    for i, axis in enumerate("xyz"):
        z = f.z[i].T - f.z[i].T.mean(axis=0)
        regressors = np.stack([reg[i + 1], f.w[i]], axis=1)
        if axis != "z" and moment:  # the velocity is a regressor and its own instrument
            regressors = np.column_stack([regressors, f.v[i]])
            z = np.column_stack([z, f.v[i] - f.v[i].mean()])
        regressors = regressors - regressors.mean(axis=0)
        y = f.wdot[i] - f.wdot[i].mean()
        fitted = z @ np.linalg.lstsq(z, regressors, rcond=None)[0]
        beta = np.linalg.lstsq(fitted, y, rcond=None)[0]
        assert float(sol[f"eff_{axis}"]) == pytest.approx(beta[0], rel=1e-6), axis
        assert float(sol[f"damp_{axis}"]) == pytest.approx(-beta[1], rel=1e-6), axis
        if axis != "z":
            expected = beta[2] if moment else 0.0
            assert float(sol[f"speed_{axis}"]) == pytest.approx(expected, rel=1e-6), axis
        residual = y - regressors @ beta
        projected = z @ np.linalg.lstsq(z, residual, rcond=None)[0]
        ch = ("x", "y", "yaw")[i]
        assert float(sol[f"q_{ch}"]) == pytest.approx(projected @ projected, rel=1e-6), axis
        assert float(sol[f"ssr_{ch}"]) == pytest.approx(residual @ residual, rel=1e-6), axis


def test_without_setpoints_least_squares_with_a_note(default_flight):
    samples, geometry = default_flight
    bare = fit_model([(dataclasses.replace(samples, w_sp=None), geometry)], bootstrap=0)
    assert bare.method == dict.fromkeys(("x", "y", "yaw"), fit_module.NO_SETPOINTS)
    assert bare.first_stage_f == {}
    for key in (*ROTATIONAL, *LAGS):
        assert fit_module.NO_SETPOINTS in bare.notes[key], key
    assert "thrust_per_kg" not in bare.notes and "mu_z" not in bare.notes


@pytest.fixture(scope="module")
def noisy_loop():
    """A flight with twice the gyro noise in the rate loop, with its setpoints and without."""
    samples, geometry = flight(gyro_feedback_noise=tuple(2.0 * v for v in GYRO_FEEDBACK_NOISE))
    return (samples, geometry), (dataclasses.replace(samples, w_sp=None), geometry)


def test_without_setpoints_the_thrust_channel_fixes_the_lag(noisy_loop, monkeypatch):
    """Fed-back gyro noise pulls the rotational channels' lag short, and least squares has no
    instruments against it: the thrust channel, in no rate loop, sets the total."""
    true = truth()["lag_total"]
    fit = fit_model([noisy_loop[1]])
    assert fit.values["lag_total"] == pytest.approx(true, abs=0.001)
    assert fit.values["tau_d"] + fit.values["tau_m"] == pytest.approx(fit.values["lag_total"])
    lo, hi = fit.intervals["lag_total"]
    assert lo <= true <= hi
    monkeypatch.setattr(fit_module, "THRUST_LAG_MAX_WIDTH_S", -1.0)
    joint = fit_model([noisy_loop[1]], bootstrap=0)
    assert joint.values["lag_total"] < true - 0.002
    # which of the two is biased is not certain: the interval holds both, with a note
    assert lo <= joint.values["lag_total"] + 1e-4
    assert "taken from the thrust channel" in fit.notes["lag_total"]
    assert fit.lag_diagnostics["joint_lag_s"] == pytest.approx(joint.values["lag_total"], abs=5e-4)
    assert grade_fit(fit)["lag_total"].grade == "C"


def test_with_setpoints_the_lag_is_not_held(noisy_loop):
    fit = fit_model([noisy_loop[0]], bootstrap=0)
    assert "thrust_lag_s" not in fit.lag_diagnostics
    assert fit.values["lag_total"] == pytest.approx(truth()["lag_total"], abs=0.001)


@pytest.mark.parametrize("limit, value", [("THRUST_LAG_MIN_R2", 1.0),
                                          ("THRUST_LAG_MAX_WIDTH_S", 0.0),
                                          ("THRUST_LAG_MIN_TAU_M_S", 1.0)])
def test_a_thrust_channel_that_does_not_fix_the_lag_leaves_it_to_all(
        noisy_loop, monkeypatch, limit, value):
    monkeypatch.setattr(fit_module, limit, value)
    fit = fit_model([noisy_loop[1]], bootstrap=0)
    assert "thrust_lag_s" not in fit.lag_diagnostics


def test_weak_instruments_fall_back_to_least_squares(default_flight, monkeypatch):
    monkeypatch.setattr(fit_module, "IV_MIN_F", 1e9)
    weak = fit_model([default_flight], bootstrap=0)
    for ch, axis in (("x", "x"), ("y", "y"), ("yaw", "z")):
        f_stat = weak.first_stage_f[ch]
        assert 100.0 < f_stat < 1e9, ch
        assert weak.method[ch].startswith("closed-loop bias possible: the rate setpoints are "
                                          "weak instruments"), ch
        assert f"first-stage F {f_stat:.1f}" in weak.notes[f"eff_{axis}"], ch
    assert "shared with an axis fitted without instruments" in weak.notes["lag_total"]


def test_instruments_must_be_strong_without_the_velocity_too(default_flight, monkeypatch):
    """The velocity taken out can lift the instruments past the limit, on an axis whose moment is
    then dropped: the solver must not depend on that. The weaker of the two counts."""
    limit = fit_module.IV_MIN_F
    strength = {True: 1.3 * limit, False: 0.5 * limit}  # the octorotor's pitch: 131 and 50

    def first_stage(self, x, speed=None):
        speed = self.speed if speed is None else speed
        return {ch: strength[bool(s)] for ch, s in zip(("x", "y", "yaw"), speed, strict=True)}

    monkeypatch.setattr(fit_module._Problem, "first_stage", first_stage)
    p = fit_module._Problem([default_flight])
    assert p.speed[:2] == (True, True)
    setup = fit_module._set_up(p, 0.0)
    assert p.iv[:2] == (False, False)
    assert setup.first_stage["y"] == pytest.approx(0.5 * limit)


def test_a_setpoint_that_never_moves_is_no_instrument(default_flight):
    samples, geometry = default_flight
    still = dataclasses.replace(samples, w_sp=np.zeros_like(samples.w_sp))
    fit = fit_model([(still, geometry)], bootstrap=0)
    assert fit.first_stage_f == {"x": 0.0, "y": 0.0, "yaw": 0.0}
    assert all("first-stage F 0.0" in why for why in fit.method.values())
    assert np.isfinite([fit.values[k] for k in ROTATIONAL]).all()


# --- speed stability: the moment of the air flowing across the rotors -------------------------


@pytest.fixture(scope="module")
def moment_flight():
    return flight(speed_moment=MOMENT)


def test_the_speed_moment_comes_back_and_leaves_the_damping_right(moment_flight):
    """Left out of the model, a moment this size turns the fitted damping negative, rate setpoints
    as instruments or not: +0.8 1/s came out as -0.77 and -0.59."""
    fit = fit_model([moment_flight], bootstrap=0)
    true = truth(speed_moment=MOMENT)
    assert all(fit.method[ch] == "instruments" for ch in ("x", "y", "yaw"))
    assert not set(SPEED) & set(fit.held)
    assert_close(fit, true, (*ROTATIONAL[:3], *LAGS))
    for axis in "xy":
        assert fit.values[f"damp_{axis}"] == pytest.approx(0.8, rel=0.15), axis
        assert fit.values[f"speed_{axis}"] == pytest.approx(true[f"speed_{axis}"], rel=0.1), axis


def test_the_speed_moment_without_setpoints(moment_flight):
    """Least squares: the closed loop's bias stays (its damping 12 to 15 % low without the
    moment), the sign and the size do not go."""
    samples, geometry = moment_flight
    fit = fit_model([(dataclasses.replace(samples, w_sp=None), geometry)], bootstrap=0)
    for axis, moment in zip("xy", MOMENT, strict=True):
        assert 0.5 < fit.values[f"damp_{axis}"] < 1.0, axis
        assert fit.values[f"speed_{axis}"] == pytest.approx(moment, rel=0.2), axis
        assert fit_module.NO_SETPOINTS in fit.notes[f"speed_{axis}"], axis


def test_a_moment_the_flight_does_not_show_is_left_out_of_the_fit(default_flight, default_fit):
    """The doublets' rate and speed move together, so an undetermined moment pulls the damping
    with it (half of a 150 s flight: 0.94 and -0.19 for 0.8 and 0). The fit is then the one
    without the term, not the one with it less a coefficient."""
    samples, geometry = default_flight
    fit = default_fit
    without = fit_model([(dataclasses.replace(samples, v_xy=None), geometry)])
    for key in SPEED:
        assert fit.values[key] == 0.0
        assert "not distinguishable from 0" in fit.held[key]
    for key in set(KEYS) - set(SPEED):
        assert fit.values[key] == without.values[key], key
        assert fit.intervals[key] == without.intervals[key], key


def test_a_fitted_moment_is_never_graded_none(moment_flight):
    """A moment past grade C's limit is held at what is kept of it, not graded none and lost."""
    from spectra_flight.engine.analyzers.model import grade
    assert fit_module.SPEED_MAX_HALF_WIDTH == grade._GRADES[-1][1]
    fit = fit_model([moment_flight])
    grades = grade.grade_fit(fit)
    for axis, moment in zip("xy", MOMENT, strict=True):
        key = f"speed_{axis}"
        assert key not in fit.held and grades[key].grade in ("A", "B"), grades[key]
        lo, hi = fit.intervals[key]
        assert lo <= moment <= hi, (key, fit.intervals[key])
        assert grades[f"damp_{axis}"].grade in ("A", "B", "C"), grades[f"damp_{axis}"]


def evidence_of(flights, weights=200):
    p = fit_module._Problem(flights)
    x = fit_module._without_speed(p, flights[0][0].thr_mdl_fac)
    return p, x, fit_module._Evidence(p, x, fit_module._resample_weights(
        p, weights, np.random.default_rng(0)))


def test_a_moment_in_a_fit_that_explains_nothing_is_left_out(moment_flight, monkeypatch):
    """The public octorotor 34d336ff: a narrow interval on a channel worse than its mean."""
    _, _, evidence = evidence_of([moment_flight])
    assert evidence.unexplained == {} and np.all(evidence.share > 0.95)
    real = fit_module._Problem.solve

    def worse(self, x, a=None):
        sol = real(self, x, a)
        return {**sol, "ssr_y": 2.29 * sol["sst_y"]}

    monkeypatch.setattr(fit_module._Problem, "solve", worse)
    _, _, evidence = evidence_of([moment_flight])
    assert set(evidence.unexplained) == {"speed_y"} and "R²" in evidence.unexplained["speed_y"]
    assert evidence.share[1] == 0.0 < evidence.share[0]


def test_a_kept_part_below_grade_c_stands_whatever_the_grade():
    """Graded none and not held, its value would be lost beside a damping fitted with it."""
    evidence = type("E", (), {"absent": dict.fromkeys(SPEED, "absent"),
                              "share": np.array([0.9, 0.0])})
    values, good = {"speed_x": -1.0, "speed_y": 0.0}, {"speed_x": (-1.2, -0.8),
                                                       "speed_y": (0.0, 0.4)}
    weak = fit_module._weak_speed
    assert weak(values, good, {"x": 0.9, "y": 0.9}, evidence) == {"speed_y": "absent"}
    assert "90%" in weak(values, good, {"x": -0.1, "y": 0.9}, evidence)["speed_x"]
    wide = good | {"speed_x": (-1.9, 0.1)}
    assert "90%" in weak(values, wide, {"x": 0.9, "y": 0.9}, evidence)["speed_x"]


def test_no_share_at_the_second_optimum_is_the_fit_without_the_term(moment_flight, monkeypatch):
    """The first look kept some, the optimum with the terms keeps none."""
    real, seen = fit_module._Evidence, []

    class Fading(real):
        def __init__(self, *args):
            super().__init__(*args)
            seen.append(1)
            if len(seen) > 1:
                self.share, self.shares = 0.0 * self.share, 0.0 * self.shares

    monkeypatch.setattr(fit_module, "_Evidence", Fading)
    samples, geometry = moment_flight
    fit = fit_model([moment_flight])
    without = fit_model([(dataclasses.replace(samples, v_xy=None), geometry)])
    assert set(SPEED) <= set(fit.held) and len(seen) == 2
    for key in set(KEYS) - set(SPEED):
        assert fit.values[key] == without.values[key], key
        assert fit.intervals[key] == without.intervals[key], key


def test_an_ungraded_moment_does_not_cost_the_damping_its_grade(monkeypatch):
    """A minute's flight that hardly shows a moment: when an ungraded part of it widens
    the damping's interval past grade C, the fallback drops the moment so the damping
    grades C instead of none."""
    from spectra_flight.engine.analyzers.model import grade

    monkeypatch.setattr(fit_module, "IV_MIN_F", 100.0)
    fit = fit_model([flight(seed=6, duration_s=60.0)])
    assert fit.values["speed_x"] == 0.0 and "left out of the fit" in fit.held["speed_x"]
    damping = grade.grade_fit(fit)["damp_x"]
    assert damping.grade == "C" and "cannot tell from it" in damping.reason
    assert fit.values["damp_x"] == pytest.approx(0.8, abs=0.1)


def test_holding_a_moment_can_be_taken_back(default_flight):
    """The fit tries without one axis's moment, and goes back when that does not help."""
    p = fit_module._Problem([default_flight])
    before = p.speed, p.speed_held
    p.hold_speed({"speed_x": "tried"})
    assert p.speed[0] is False and "speed_x" in p.speed_held
    p.speed, p.speed_held = before
    assert p.speed[0] and p.speed_held == {}


def test_a_kept_part_reaches_the_file_the_export_and_the_prediction(tmp_path):
    """Dropped on the way, it would leave the damping without the moment it was fitted beside."""
    from spectra_flight.engine.analyzers import model
    from spectra_flight.engine.analyzers.model import build, grade
    from spectra_flight.engine.export.physical import physical
    from spectra_flight.engine.model_file import read_model_file, write_model_file
    from tests.engine.test_export_physical import _model

    for seed in range(2, 12):
        samples, geometry = flight(seed=seed, duration_s=90.0, speed_moment=(-0.25, 0.25))
        fit = fit_model([(samples, geometry)])
        parts = [k for k in SPEED if k in fit.held and fit.values[k]]
        if parts:
            break
    key = parts[0]
    grades = grade.grade_fit(fit)
    block = model.coefficient_block(
        None, fit, grades, model.identified_inertia(fit, grades, None, geometry, None),
        model.measured_inertia(None))
    written = build._from_block(key, block[key], fit)
    assert written.value == fit.values[key] and written.grade == "none"
    assert "kept" in written.note
    write_model_file(_model(**{key: written}), tmp_path / "m.yaml")
    read = read_model_file(tmp_path / "m.yaml")
    assert read.coefficients[key].value == pytest.approx(fit.values[key])
    phys, _, _ = physical(read)
    axis = SPEED.index(key)
    assert phys.speed_moment[axis] == pytest.approx(fit.values[key] * phys.inertia[axis])


def test_the_share_kept_has_no_step():
    """1 - 1/z^2: nothing up to one spread, 3/4 at two, nearly all at five."""
    kept = fit_module._kept(np.array([0.0, 0.5, 1.0, -2.0, 5.0, math.nan]), 1.0)
    assert kept == pytest.approx([0.0, 0.0, 0.0, 0.75, 0.96, 0.0])


def test_a_slow_flight_is_not_trusted_with_a_small_moment():
    """What the model leaves out of the motion looks like a moment of that over the speed flown.
    SIH and Gazebo flown at 0.2 to 0.35 m/s gave 0.03 to 0.05 where the truth is 0, clear of 0 on
    the resamples, and the flights it was then used on move ten times as fast."""
    p, x, _ = evidence_of([flight(seed=3)])
    trace, floor = p.solve(x), p.speed_floor()
    assert floor == pytest.approx([0.02 / 0.21] * 2, rel=0.1)
    assert 0.02 < abs(trace["speed_x"]) < floor[0]
    assert not evidence_of([flight(seed=3)])[2].share.any()
    fast = fit_module._Problem([(dataclasses.replace(s, v_xy=10.0 * s.v_xy), g)
                                for s, g in [flight(seed=3)]])
    assert fast.speed_floor() == pytest.approx(np.array(floor) / 10.0)


def test_a_weak_moment_is_kept_in_part_and_the_damping_owns_the_doubt():
    """A moment of 0.25 on a 90 s flight."""
    from spectra_flight.engine.analyzers.model import grade

    moment, inside, weak = (-0.25, 0.25), 0, 0
    for seed in range(2, 8):
        fit = fit_model([flight(seed=seed, duration_s=90.0, speed_moment=moment)])
        grades = grade.grade_fit(fit)
        for axis in "xy":
            key = f"speed_{axis}"
            lo, hi = fit.intervals[f"damp_{axis}"]
            inside += lo <= 0.8 <= hi
            if key in fit.held and fit.values[key]:
                weak += 1
                assert grades[key].grade == "none" and "kept" in grades[key].reason
    assert inside >= 7 and weak, (inside, weak)  # of 12


def test_two_weak_moments_that_agree_count_together(moment_flight):
    """One rotor drag at one height: over the effectiveness, equal and opposite. A pair with the
    same sign keeps what each has on its own."""
    def shares(moment):
        return evidence_of([flight(duration_s=90.0, speed_moment=moment)])[2].share

    strong, alone = shares((-2.5, 0.0)), shares((0.0, 0.0))
    assert strong[0] > 0.95 and strong[1] >= alone[1]
    assert np.all(shares((-2.5, -2.5)) > 0.95)


def test_the_part_of_a_moment_is_the_same_part_of_everything(moment_flight):
    """Half the moment: half way between the fits without and with it, trims and all, and the
    residual is that of those coefficients."""
    p, x, _ = evidence_of([moment_flight])
    var = [fit_module._combine(t, x[2]) for t in p.totals(x)]
    none, half, full = (p.shared(var, p.fixed_total, (s, s)) for s in (0.0, 0.5, 1.0))
    for key in ("eff_x", "damp_x", "speed_x", "eff_y", "damp_y", "speed_y"):
        assert half[key] == pytest.approx((none[key] + full[key]) / 2), key
    assert none["speed_x"] == 0.0
    assert half["trim_0"][0] == pytest.approx((none["trim_0"][0] + full["trim_0"][0]) / 2)
    assert p.residual(x, full, 0) == pytest.approx(float(full["ssr_x"]), rel=1e-6)


def test_an_interval_holds_its_own_value(default_flight, monkeypatch):
    """The bootstrap finds the resamples' optima on a quadratic, which a kink in the cost puts
    to one side of the fitted value (the public octorotor's tau_d, by 7 us)."""
    real = fit_module._bootstrap

    def beside(p, x_star, *args):
        draws, cut = real(p, x_star, *args)
        draws["tau_d"] = x_star[0] + 7e-6 + np.abs(draws["tau_d"] - x_star[0])
        return draws, cut

    monkeypatch.setattr(fit_module, "_bootstrap", beside)
    fit = fit_model([default_flight])
    lo, hi = fit.intervals["tau_d"]
    assert lo == fit.values["tau_d"] < hi


def test_an_absent_moment_costs_no_second_search(default_flight, moment_flight, monkeypatch):
    """It is screened out at the optimum without it."""
    calls = []
    real = fit_module._outer_fit
    monkeypatch.setattr(fit_module, "_outer_fit", lambda *a, **k: calls.append(1) or real(*a, **k))
    fit_model([default_flight])
    assert len(calls) == 1
    fit_model([moment_flight])
    assert len(calls) == 3


def test_a_hover_holds_the_speed_moment_at_zero():
    """Too little speed to tell it by: the fit is then the one without the term."""
    samples, geometry = flight(doublets=False, duration_s=120.0)
    fit = fit_model([(samples, geometry)], bootstrap=0)
    for axis in "xy":
        assert fit.values[f"speed_{axis}"] == 0.0
        assert "held at 0" in fit.held[f"speed_{axis}"]
        assert "m/s" in fit.held[f"speed_{axis}"]


def test_samples_without_the_velocity_hold_the_speed_moment(default_flight):
    samples, geometry = default_flight
    fit = fit_model([(dataclasses.replace(samples, v_xy=None), geometry)], bootstrap=0)
    assert fit.values["speed_x"] == fit.values["speed_y"] == 0.0
    assert set(SPEED) <= set(fit.held)
    assert_close(fit, truth(), ROTATIONAL)


def test_predict_adds_the_speed_moment(moment_flight):
    samples, geometry = moment_flight
    true = truth(speed_moment=MOMENT)
    whole = predict(samples, geometry, true)
    for gone in ({k: v for k, v in true.items() if k not in SPEED},
                 {**true, "speed_x": float("nan"), "speed_y": float("nan")}):
        without = predict(samples, geometry, gone)  # a missing one is 0: the axis stays
        assert set(without.predicted) == set(whole.predicted)
        for i, channel in enumerate(("x", "y")):
            error = [np.std(p.measured[channel] - p.predicted[channel]) for p in (whole, without)]
            assert error[0] < 0.8 * error[1], channel
            added = whole.drive[i] - without.drive[i]
            body = samples.v_xy[:, 1 - i]  # roll by the body y velocity, pitch by the body x
            assert np.std(added) == pytest.approx(abs(MOMENT[i]) * np.std(body), rel=0.05)
        assert np.array_equal(whole.predicted["yaw"], without.predicted["yaw"])


# --- one flight's prediction ---------------------------------------------------------------


def test_predict_matches_the_fit_curves(default_flight, default_fit):
    samples, geometry = default_flight
    out = predict(samples, geometry, default_fit.values, default_fit.trims[0])
    assert out.dynamic and set(out.measured) == set(out.predicted) == set(default_fit.curves)
    for channel, (t, measured, predicted) in default_fit.curves.items():
        assert np.allclose(out.t, t, rtol=0.0, atol=1e-12), channel
        assert np.allclose(out.measured[channel], measured, rtol=0.0, atol=1e-12), channel
        assert np.allclose(out.predicted[channel], predicted, rtol=0.0, atol=1e-12), channel
    assert out.drive.shape == out.rate.shape == (3, len(out.t))
    assert out.stretch.shape == out.command_sum.shape == out.t.shape


def test_predict_drive_integrates_to_the_rate():
    """Without noise the model is the flight: the drive minus the damping on the rate plus the
    trim, integrated over 1 s from the measured rate, stays on the measured rate."""
    samples, geometry = flight(gyro_feedback_noise=0.0, wdot_noise=0.0)
    true = truth()
    out = predict(samples, geometry, true, MODEL_KNOBS["trim"])
    damping, trim = np.asarray(MODEL_KNOBS["damping"]), np.asarray(MODEL_KNOBS["trim"])
    rhs = out.drive - damping[:, None] * out.rate + trim[:, None]
    worst = np.zeros(3)
    for i0, i1 in fit_module._pieces(out.stretch):
        t = out.t[i0:i1]
        # 1 s windows, the first 1 s in (past the band's edge transient), to 1 s before the end
        for start in np.arange(t[0] + 1.0, t[-1] - 2.0, 1.0):
            k0, k1 = np.searchsorted(t, [start, start + 1.0]) + i0
            dt = np.diff(out.t[k0:k1 + 1])
            steps = 0.5 * (rhs[:, k0:k1] + rhs[:, k0 + 1:k1 + 1]) * dt
            integrated = out.rate[:, k0][:, None] + np.cumsum(steps, axis=1)
            worst = np.maximum(worst, np.abs(integrated - out.rate[:, k0 + 1:k1 + 1]).max(axis=1))
    assert np.all(worst < 0.02), worst


def test_predict_without_a_coefficient(default_flight):
    samples, geometry = default_flight
    true = truth()
    full = predict(samples, geometry, true, MODEL_KNOBS["trim"])
    partial = predict(samples, geometry, {**true, "eff_x": float("nan")}, MODEL_KNOBS["trim"])
    assert set(partial.measured) == set(partial.predicted) == {"z", "y", "yaw"}
    assert np.isnan(partial.drive[0]).all()
    assert np.allclose(partial.drive[1:], full.drive[1:])
    for channel in ("z", "y", "yaw"):
        assert np.array_equal(partial.measured[channel], full.measured[channel]), channel
        assert np.array_equal(partial.predicted[channel], full.predicted[channel]), channel


def test_predict_takes_v_ref(default_flight):
    samples, geometry = default_flight
    values = {**truth(), "c": 1.0}
    median = float(np.median(samples.voltage))
    at_median = predict(samples, geometry, values)
    higher = predict(samples, geometry, values, v_ref=1.05 * median)
    ratio = np.sqrt(np.mean(higher.predicted["z"] ** 2) / np.mean(at_median.predicted["z"] ** 2))
    assert ratio == pytest.approx(0.95, abs=0.005)


# --- outer optimizer and bootstrap robustness (0.1.0 pre-release fixes) --------------------


def test_outer_fit_escapes_collapsed_boundary_plane(default_flight, default_fit, monkeypatch):
    """When Nelder-Mead starts near tau_m = 0 (where exp(-dt / tau_m) is flat), bounded
    optimization with boundary-escape polish must reach the same interior optimum as the
    default grid instead of collapsing onto tau_m = 0."""
    # Seed the coarse grid on the flat tau_m = 0 boundary (the failure mode seen on gz-model-2)
    monkeypatch.setitem(fit_module._GRID, "tau_d", (0.04, 0.055))
    monkeypatch.setitem(fit_module._GRID, "tau_m", (0.0, 0.0002))
    fit = fit_model([default_flight], bootstrap=0)
    assert fit.values["tau_m"] == pytest.approx(default_fit.values["tau_m"], abs=0.002)
    assert fit.values["tau_d"] == pytest.approx(default_fit.values["tau_d"], abs=0.002)
    assert fit.values["lag_total"] == pytest.approx(default_fit.values["lag_total"], abs=0.001)
    # No small inward step around x_star may achieve a lower cost
    p = fit_module._Problem([default_flight])
    p.iv = tuple(fit.method[ch] == "instruments" for ch in ("x", "y", "yaw"))
    x_star = np.array([fit.values[k] for k in fit_module._OUTER])
    c0 = float(p.cost(p.solve(x_star)))
    for d_td, d_tm in ((-0.002, 0.0), (0.002, 0.0), (0.0, -0.002), (0.0, 0.002)):
        cand = fit_module._clip(x_star + np.array([d_td, d_tm, 0.0, 0.0]))
        assert float(p.cost(p.solve(cand))) >= c0 - 1e-6


def test_outer_fit_keeps_genuine_boundary_optimum():
    """Review Focus 2: boundary-escape polish must leave a true boundary optimum at 0."""
    samples, geometry = flight(volt_exp=-1.0, duration_s=120.0)
    fit = fit_model([(samples, geometry)], bootstrap=0)
    true = truth(volt_exp=-1.0)
    assert fit.values["c"] == 0.0
    assert fit.values["lag_total"] == pytest.approx(true["lag_total"], abs=0.008)


def test_bootstrap_never_exits_early_while_edge_flag_is_set(
    default_flight, default_fit, monkeypatch
):
    """Review Focus 1: when (3.0 * step) / step rounds to 2.9999999999999996 < 3.0 in IEEE 754,
    _bootstrap must keep expanding instead of breaking while resamples still hit the edge."""
    # Pick a step on tau_d where ~10-20 % of resamples hit the edge (so 2*std < 3, forcing
    # wanted = 3.0 * step) and where (3.0 * step) / step < 3.0 in IEEE 754.
    lo, hi = default_fit.intervals["tau_d"]
    target = (hi - lo) / 8.0  # ~0.4 sigma: enough edge hits to set low|high, 2*std < 3
    step0 = next(target + k * 1e-7 for k in range(1000)
                 if (3.0 * (target + k * 1e-7)) / (target + k * 1e-7) < 3.0)
    assert (3.0 * step0) / step0 < 3.0
    p = fit_module._Problem([default_flight])
    p.iv = (True, True, True)
    x_star = np.array([default_fit.values[k] for k in fit_module._OUTER])
    weights = fit_module._resample_weights(p, 40, np.random.default_rng(0))
    # Only tau_d free with that step0 so no other dimension's ratio rescues the early exit
    monkeypatch.setitem(fit_module._STEP0, "tau_d", step0)
    monkeypatch.setitem(fit_module._STEP_MIN, "tau_d", step0 / 10.0)
    _, cut = fit_module._bootstrap(p, x_star, [0], weights, ["thrust_per_kg"])
    assert cut == {}, cut


def test_bootstrap_at_zero_tau_m_includes_zero_in_interval():
    """Review Focus 3: at tau_m = 0 (where exp(-dt / tau_m) is flat to all orders), fitting a
    parabola on a boundary-shifted stencil must not fabricate a strictly positive lower bound."""
    samples, geometry = flight(tau_d=0.004, tau_m=0.0, gyro_feedback_noise=0.0, duration_s=120.0)
    fit = fit_model([(samples, geometry)], bootstrap=40, seed=0)
    assert fit.values["tau_m"] == 0.0, fit.values["tau_m"]
    lo, hi = fit.intervals["tau_m"]
    assert lo == 0.0 and lo <= fit.values["tau_m"] <= hi, (fit.values["tau_m"], (lo, hi))
    assert "tau_m" in fit.at_bound


def test_bootstrap_at_zero_tau_d_preserves_smooth_interior_resamples():
    """Smooth parameters (like tau_d) at their lower bound must NOT have genuine interior
    resamples in (0, 0.5 * step) suppressed by the tau_m super-quadratic clamp."""
    samples, geometry = flight(tau_d=0.0, tau_m=0.04, duration_s=120.0)
    p = fit_module._Problem([(samples, geometry)])
    p.iv = (True, True, True)
    x_star = np.array([0.0, 0.04, samples.thr_mdl_fac, 1.0])
    weights = fit_module._resample_weights(p, 40, np.random.default_rng(0))
    draws, cut = fit_module._bootstrap(p, x_star, [0], weights, ["thrust_per_kg"])
    assert cut == {}, cut
    # Resamples of a smooth parameter at tau_d = 0 with noise spread into positive tau_d
    assert np.nanpercentile(draws["tau_d"], 95) > 0.0, draws["tau_d"]
