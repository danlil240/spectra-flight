"""The drag fit and its grade, on synthetic drag flights with known coefficients and wind."""

import math
import time

import numpy as np
import pytest
from scipy.optimize import lsq_linear

from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.drag.fit import (
    _bounded_solve,
    _normal_equations,
    fit_drag,
    held_drag,
)
from spectra_flight.engine.analyzers.drag.grade import grade
from spectra_flight.engine.analyzers.drag.samples import prepare_samples
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import drag_flight_log

SCORE = {"A": 3, "B": 2, "C": 1, "none": 0}


def samples_of(**overrides):
    log = drag_flight_log(**overrides)
    s, reason = prepare_samples(AnalysisContext(log, detect_vehicle(log), segment_flight(log)))
    assert s is not None, reason
    return s


def fitted(**overrides):
    s = samples_of(**overrides)
    fit = fit_drag(s)
    return s, fit, grade(fit, s)


@pytest.fixture(scope="module")
def default_samples():
    return samples_of()


@pytest.fixture(scope="module")
def default_fit(default_samples):
    fit = fit_drag(default_samples)
    return fit, grade(fit, default_samples)


def inside(value, interval):
    return interval[0] <= value <= interval[1]


def window_offsets(fit):
    return [math.hypot(w_n - fit.wind_ne[0], w_e - fit.wind_ne[1])
            for _, _, w_n, w_e in fit.wind_windows]


def test_recovers_the_truth(default_samples, default_fit):
    fit, g = default_fit
    bcoef = 1.0 / fit.k
    assert bcoef == pytest.approx([40.0, 50.0], rel=0.10)
    assert fit.mcoef == pytest.approx(0.15, rel=0.10)
    assert inside(1 / 40.0, fit.interval["k_x"])
    assert inside(1 / 50.0, fit.interval["k_y"])
    assert inside(0.15, fit.interval["mcoef"])
    assert fit.resolved == {"k_x": True, "k_y": True}
    assert fit.wind_mode == "solved" and not fit.wind_changing
    # a steady wind: every window agrees with the global wind far inside WIND_CHANGE_MS
    assert len(fit.wind_windows) >= 3
    assert max(window_offsets(fit)) < 0.1
    assert np.hypot(*(fit.wind_ne - [3.0, -2.0])) < 0.3
    assert fit.bias is not None and fit.offset is None
    assert fit.predicted.shape == (len(default_samples.t), 2)
    assert fit.r2 > 0.9
    assert g.letter == "A" and g.score == 3, g


def test_ekf2s_blend_is_fitted():
    """EKF2 blends BCOEF_X and _Y to |(k_x u_x, k_y u_y)| / |(u_x, u_y)| on both axes whenever
    both are above 1 (drag_fusion.cpp). With unequal coefficients and the side wind every leg
    has, the blend is what the flight shows; the fit recovers the coefficients inside their
    intervals (measured 30.0 / 80.1 kg/m²). The per-axis fit before it gave 28.4 / 63.3."""
    _, fit, g = fitted(bcoef=(30.0, 80.0))
    assert 1.0 / fit.k == pytest.approx([30.0, 80.0], rel=0.02)
    assert inside(1 / 30.0, fit.interval["k_x"])
    assert inside(1 / 80.0, fit.interval["k_y"])
    assert inside(0.15, fit.interval["mcoef"])
    assert np.hypot(*(fit.wind_ne - [3.0, -2.0])) < 0.1
    assert g.letter == "A", g


def test_the_speed_is_the_3d_norm():
    """EKF2's |u| is the norm of the 3D body air velocity, the vertical included: the tilt of a
    fast leg puts some of it on body z (|u| / |u_x, u_y| up to about 1.2 on the 12 m/s legs of
    the default flight). Without noise the fit gives the truth; the horizontal pair, with the
    blend, gives 34.7 / 43.7 kg/m² and MCOEF 0.140 on the same samples."""
    s = samples_of(noise=0.0)
    fit = fit_drag(s, bootstrap=0)
    assert 1.0 / fit.k == pytest.approx([40.0, 50.0], rel=1e-3)
    assert fit.mcoef == pytest.approx(0.15, rel=1e-3)


def test_board_tilt_is_a_bias():
    # the accelerometer rotated +1 deg about body y reads c*f_x + s*f_z, and f_z is about -g:
    # a bias of -g*sin(1 deg) on body x
    _, fit, _ = fitted(board_tilt_deg=1.0)
    assert fit.bias[0] == pytest.approx(-9.80665 * math.sin(math.radians(1.0)), abs=0.03)
    assert fit.bias[1] == pytest.approx(0.0, abs=0.03)
    assert 1.0 / fit.k == pytest.approx([40.0, 50.0], rel=0.10)
    assert fit.mcoef == pytest.approx(0.15, rel=0.10)


def test_one_yaw_is_not_separated():
    _, fit, g = fitted(yaws_deg=(0,))
    assert fit.yaw_spread < 0.25
    assert fit.wind_mode == "not_separated"
    assert fit.bias is None and fit.wind_ne is None and fit.offset is not None
    assert g.score <= 1 and g.limiting == "wind", g
    assert "bias" in g.reason
    # the wind stays in the fit, so the speed-squared term sees the air velocity: the
    # coefficients are not skewed by it (measured within 0.6 %; seeds 1-3 within 1.3 %)
    assert 1.0 / fit.k == pytest.approx([40.0, 50.0], rel=0.03)
    assert fit.mcoef == pytest.approx(0.15, rel=0.03)
    assert inside(1 / 40.0, fit.interval["k_x"])
    assert inside(1 / 50.0, fit.interval["k_y"])
    assert inside(0.15, fit.interval["mcoef"])


def test_turning_wind_lowers_the_grade():
    _, fit, g = fitted(wind_turn_deg=120.0)
    assert fit.wind_changing
    # windows grow until they have their own yaw spread; two of three are well past 1 m/s
    assert len(fit.wind_windows) >= 3
    assert sum(off > 1.3 for off in window_offsets(fit)) >= 2
    assert g.score <= 2 and g.parts["wind"] == "B", g


def test_linear_only_drag_is_not_resolved():
    _, fit, g = fitted(bcoef=(1e9, 1e9), mcoef=0.3)
    assert fit.resolved == {"k_x": False, "k_y": False}
    assert fit.interval["k_x"][0] == 0.0 and fit.interval["k_y"][0] == 0.0
    assert fit.mcoef == pytest.approx(0.3, rel=0.10)
    assert g.letter in ("A", "B"), g


def test_slow_flight_is_none():
    # 1 and 2 m/s legs in calm air: the airspeed is the ground speed, 2 m/s at most
    _, fit, g = fitted(speeds=(1, 2), wind_ne=(0.0, 0.0))
    assert g.letter == "none" and g.score == 0, g
    assert g.limiting == "speed"
    assert "airspeed" in g.reason
    # the same legs in the default 3.6 m/s wind fly at up to 5.6 m/s through the air, and the
    # solved wind shows it: that measures the drag, at grade C for the speed
    _, fit, g = fitted(speeds=(1, 2))
    assert fit.wind_mode == "solved"
    assert max(fit.airspeed_p95) > 3.0
    assert 1.0 / fit.k == pytest.approx([40.0, 50.0], rel=0.10)
    assert (g.letter, g.limiting) == ("C", "speed"), g


@pytest.mark.parametrize(("override", "part"), [
    ({"log_rho": False}, "density"),
    ({"accel_topic": "sensor_combined"}, "accel"),
])
def test_density_and_accel_sources_cap_the_grade(override, part):
    _, _, g = fitted(**override)
    assert g.score <= 2, g
    assert g.parts[part] == "B"
    assert g.limiting == part, g


def test_autopilot_wind_used_only_with_airspeed():
    _, fit, _ = fitted(autopilot_wind="airspeed")
    assert fit.wind_mode == "autopilot"
    assert np.hypot(*(fit.wind_ne - [3.0, -2.0])) < 0.05
    assert 1.0 / fit.k == pytest.approx([40.0, 50.0], rel=0.03)  # phi solved with its wind
    assert inside(1 / 40.0, fit.interval["k_x"]) and inside(1 / 50.0, fit.interval["k_y"])
    _, fit, _ = fitted(autopilot_wind="drag")
    assert fit.wind_mode == "solved"


def test_fit_time(default_samples):
    assert default_samples.t[-1] - default_samples.t[0] > 500.0
    start = time.perf_counter()
    fit_drag(default_samples, bootstrap=100)
    assert time.perf_counter() - start < 10.0


def test_bounded_solve_matches_lsq_linear():
    # the fast active-set solve over the normal equations gives lsq_linear's answer: unknowns
    # (kappa, mu, b_x, b_y), kappa's column q_x on the x rows and q_y on the y rows
    rng = np.random.default_rng(3)
    n = 400
    q = rng.normal(size=(n, 2))
    lin = rng.normal(size=(n, 2))
    f = rng.normal(size=(n, 2)) + np.array([0.3, -0.2])
    cases = (f, -q * 0.02 + 0.1 * rng.normal(size=(n, 2)),  # kappa would be below 0
             q * 0.02 - lin * 0.1 + 0.1 * rng.normal(size=(n, 2)))  # kappa 0.02, mu below 0
    found = []
    for f_case in cases:
        a = np.zeros((2 * n, 4))
        a[:n, 0], a[n:, 0] = q[:, 0], q[:, 1]
        a[:n, 1], a[n:, 1] = lin[:, 0], lin[:, 1]
        a[:n, 2], a[n:, 3] = 1.0, 1.0
        b = np.concatenate([f_case[:, 0], f_case[:, 1]])
        ref = lsq_linear(a, b, bounds=([0, 0, -np.inf, -np.inf], np.inf), tol=1e-12).x
        g, h, ff = _normal_equations(q, lin, f_case, np.ones(n))
        x, _ = _bounded_solve(g, h, ff)
        assert x == pytest.approx(ref, abs=1e-8)
        found.append(x)
    assert found[1][0] == 0.0  # held at the bound exactly
    assert found[2][0] > 0.0 and found[2][1] == 0.0


def test_without_bootstrap(default_samples):
    # bootstrap=0 is the quick path: the same fit, no intervals, so nothing is resolved and
    # the interval part grades none
    fit = fit_drag(default_samples, bootstrap=0)
    assert 1.0 / fit.k == pytest.approx([40.0, 50.0], rel=0.10)
    assert fit.wind_mode == "solved"
    assert all(math.isnan(lo) and math.isnan(hi) for lo, hi in fit.interval.values())
    assert fit.resolved == {"k_x": False, "k_y": False}
    g = grade(fit, default_samples)
    assert g.parts["interval"] == "none"
    assert (g.letter, g.limiting) == ("none", "interval")
    # an interval with nothing to read says so, never "±inf%"
    assert g.reason == g.reasons["interval"] == "MCOEF could not be bounded at the speeds flown"
    assert list(g.reasons) == list(g.parts)
    one_yaw = samples_of(yaws_deg=(0,))
    fit = fit_drag(one_yaw, bootstrap=0)
    assert fit.wind_mode == "not_separated"
    assert math.isnan(fit.interval["offset_x"][0])
    assert fit.air_xy.shape == (len(one_yaw.t), 2)


def test_air_velocity_is_the_models():
    # noiseless: the fit's air velocity is R^T (v - wind) with the true wind
    s = samples_of(noise=0.0)
    fit = fit_drag(s, bootstrap=0)
    u = np.einsum("nji,nj->ni", s.r_bn, s.v_ned - np.array([3.0, -2.0, 0.0]))[:, :2]
    assert fit.air_xy.shape == (len(s.t), 2)
    assert np.abs(fit.air_xy - u).max() < 0.05
    assert fit.airspeed_p95 == pytest.approx(np.percentile(np.abs(fit.air_xy), 95.0, axis=0))


def _r2(measured, predicted):
    res = measured - predicted
    spread = measured - measured.mean(axis=0)
    return 1.0 - float((res * res).sum()) / float((spread * spread).sum())


def test_held_drag_recovers_the_wind(default_samples, default_fit):
    """With the flight's true coefficients held, only the wind and the bias are solved: the
    wind comes back and the model explains the flight as well as the free fit does."""
    held = held_drag(default_samples, 1.0 / np.array([40.0, 50.0]), 0.15)
    assert held.wind_ne.shape == (2,) and held.bias.shape == (2,)
    assert np.hypot(*(held.wind_ne - [3.0, -2.0])) < 0.2, held.wind_ne
    assert np.array_equal(held.measured, default_samples.f_xy)
    assert held.predicted.shape == held.measured.shape
    assert _r2(held.measured, held.predicted) >= default_fit[0].r2 - 0.02


def test_fixed_seed_is_deterministic(default_samples, default_fit):
    again = fit_drag(default_samples, seed=0)
    first = default_fit[0]
    assert again.interval == first.interval
    assert np.array_equal(again.k, first.k) and again.mcoef == first.mcoef
    assert again.wind_windows == first.wind_windows
    other = fit_drag(default_samples, bootstrap=20, seed=1)
    assert other.interval != first.interval  # the seed drives the resamples
