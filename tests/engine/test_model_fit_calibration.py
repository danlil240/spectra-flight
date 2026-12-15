"""Slow checks of the model fit's intervals (SPECTRA_FLIGHT_SLOW=1; minutes each).

- The bootstrap's quadratic-model outer search against re-running Nelder-Mead on every
  resample: the same resamples give the same draws.
- The intervals against a Monte Carlo over the synthetic flight's noise seeds: the bootstrap's
  standard errors against the spread of the estimates, and how often the truth is inside.
"""

import os

import numpy as np
import pytest
from scipy.optimize import minimize

from spectra_flight.engine.analyzers.model import fit as F
from tests.engine.test_model_fit import MOMENT, SPEED, flight, truth

pytestmark = [
    pytest.mark.slow,
    pytest.mark.skipif(not os.environ.get("SPECTRA_FLIGHT_SLOW"),
                       reason="slow: set SPECTRA_FLIGHT_SLOW=1"),
]

FREE = [0, 1, 2, 3]  # the default flight determines tau_d, tau_m, a and c
LINEAR = ["thrust_per_kg", "mu_z", *F.ROTATIONAL, *F.SPEED]
MOMENTS = ((0.0, 0.0), MOMENT)  # without the speed stability and with it
SEEDS = range(2, 42)  # 40 seeds keeps 13-key binomial sampling noise below the 75 % floor


def exact_draws(p: F._Problem, x_star: np.ndarray, weights: np.ndarray) -> dict[str, np.ndarray]:
    """Each resample's optimum by Nelder-Mead on its own exact cost, from the full fit's."""
    scale = np.array([0.001, 0.002, 0.01, 0.03])
    rows = []
    for w in weights:
        def solve(x, w=w):
            parts, fixed = p.weighted(x, w[None, :])
            return p.inner([F._combine(q, x[F._A]) for q in parts], fixed)

        def cost(z, solve=solve):
            return float(p.cost(solve(F._clip(x_star + z * scale)))[0])

        res = minimize(cost, np.zeros(4), method="Nelder-Mead", options={
            "initial_simplex": np.vstack([np.zeros(4), np.eye(4)]), "xatol": 1e-3,
            "fatol": 1e-9, "maxiter": 2000})
        x = F._clip(x_star + res.x * scale)
        sol = solve(x)
        rows.append([*x, *(float(np.asarray(sol[k])[0]) for k in LINEAR)])
    rows = np.array(rows)
    return dict(zip([*F._OUTER, *LINEAR], rows.T, strict=True))


@pytest.mark.parametrize("moment", MOMENTS)
def test_the_quadratic_search_matches_nelder_mead_on_every_resample(moment):
    samples, geometry = flight(speed_moment=moment)
    p = F._Problem([(samples, geometry)])
    p.iv = (True, True, True)  # as fit_model solves this flight
    if moment == MOMENTS[0]:
        p.hold_speed(dict.fromkeys(SPEED, "left out, as fit_model does"))
    x_star = F._outer_fit(p, np.array([0.0, 0.0, samples.thr_mdl_fac, 0.0]), FREE)
    weights = F._resample_weights(p, 40, np.random.default_rng(0))
    quick, cut = F._bootstrap(p, x_star, FREE, weights, LINEAR)
    exact = exact_draws(p, x_star, weights)
    assert cut == {}
    for key, column in exact.items():
        if key in SPEED and moment == MOMENTS[0]:
            assert not column.any() and not quick[key].any()
            continue
        sd = column.std()
        assert np.corrcoef(column, quick[key])[0, 1] > 0.99, key
        assert quick[key].std() == pytest.approx(sd, rel=0.15), key
        assert np.max(np.abs(quick[key] - column)) < 0.5 * sd, key


@pytest.mark.parametrize("moment", MOMENTS)
def test_intervals_against_a_monte_carlo_over_noise_seeds(moment):
    true = truth(speed_moment=moment)
    fits = [F.fit_model([flight(seed=seed, speed_moment=moment)]) for seed in SEEDS]
    kept = {k: sum(k not in f.held for f in fits) for k in SPEED}
    print(f"speed stability kept in the fit, of {len(fits)}: {kept}")
    if moment == MOMENTS[0]:  # kept by chance alone: a 90 % interval misses 0 in 10 %
        assert all(n <= 0.25 * len(fits) for n in kept.values()), kept
        true = {k: v for k, v in true.items() if k not in SPEED}
    else:
        assert all(n == len(fits) for n in kept.values()), kept
    keys = list(true)
    values = np.array([[f.values[k] for k in keys] for f in fits])
    se = np.array([[(f.intervals[k][1] - f.intervals[k][0]) / (2 * 1.645) for k in keys]
                   for f in fits])
    inside = np.array([[f.intervals[k][0] <= true[k] <= f.intervals[k][1] for k in keys]
                       for f in fits])
    spread = values.std(axis=0, ddof=1)
    ratio = se.mean(axis=0) / spread
    bias = (values.mean(axis=0) - np.array([true[k] for k in keys])) / spread
    table = {k: {"se/sd": round(float(r), 2), "bias/sd": round(float(b), 2), "inside": int(n)}
             for k, r, b, n in zip(keys, ratio, bias, inside.sum(0), strict=True)}
    print(f"{len(fits)} seeds:", table)
    failed = [k for j, k in enumerate(keys)
              # biased by less than one estimate's spread; intervals never narrower than the
              # spread by more than its sampling error; the truth inside at least 3/4 of them
              if abs(bias[j]) > 1.0 or ratio[j] < 0.7 or inside[:, j].sum() < 0.75 * len(fits)]
    assert not failed, (failed, table)
