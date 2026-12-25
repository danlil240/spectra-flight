"""The multicopter's reduced-form model fitted to one or more flights.

Per rotor, a delay tau_d then a first-order lag tau_m on the motor command u, a thrust curve and
the battery voltage (docs/design/2026-11-22-vehicle-model-multicopter.md, "Model and fit"):

    tau_m dub/dt = u(t - tau_d) - ub,   f = (1 - a) ub + a ub^2,   g = f (V / V_ref)^c

    f_z  = -(T_max/m) sum g - mu_z w_z
    wdot = (T_max/I_xx sum -y g, T_max/I_yy sum x g, T_max kappa/I_zz sum s g) - d w
           + (l v_y, m v_x, 0) + b

(l v_y, m v_x) is the speed stability: the moment of the air flowing across the rotors, v_x and
v_y the body air velocity. With the rotors above the centre of mass l is negative and m positive.
Left out, a moment of the size public logs show turns the fitted damping negative, with
instruments too (the record's "Speed stability").

The delay is taken by linear interpolation in time; the lag is discretised exactly per step
with the delayed command held over the step (the autopilot holds each command until the next),
so the effective command at t_k is the lag's state at the end of the step from t_(k-1). Both
restart at each stretch, from the stretch's first command at rest.

Matched filtering: the predicted angular acceleration passes PX4's derivative filter (a causal
2nd-order Butterworth at IMU_DGYRO_CUTOFF, as xyz_derivative was filtered; switched off by
MATCH_DERIVATIVE_FILTER), the predicted specific force passes vehicle_acceleration's filter
(IMU_ACCEL_CUTOFF) when the log gives one, and then measurement and prediction both pass one
zero-phase 2nd-order low-pass at FIT_BAND_HZ, per stretch. Causal filters start at rest at the
stretch's first value. A log at k times FIT_RATE_HZ or more (k an integer, 1 % jitter allowed)
is fitted at 1/k of its rate, never below FIT_RATE_HZ, and never so low that a derivative or
accel cutoff exceeds 1/_CUTOFF_MARGIN of it; which filters apply is decided at the log's rate.
The measured signals, and the measured columns of the prediction (body rates for the damping,
w_z), pass their filters at the log's rate and are only then cut to every k-th sample (the
band is their anti-alias filter); the command-driven columns are built at the fit's rate, each
motor command the mean over its k samples, so that holding it over the step keeps the lag
exact to first order, and filtered there.
Stretches shorter than MIN_STRETCH_S are left out.

For given (tau_d, tau_m, a, c) every channel is linear in its coefficients: thrust per kg and
mu_z (no constant: thrust is zero at zero command), and per rotational axis the effectiveness,
the damping, roll's and pitch's speed stability and one trim per flight. Each channel's least
squares is solved exactly from its normal equations (the trims eliminated as per-flight means).
The outer parameters minimise the
sum over channels of log(residual sum of squares): each channel is normalised by its own
residual spread (the Gaussian likelihood with an unknown variance per channel), so no axis and
no unit dominates. The filtered regressors are linear in `a` for given (tau_d, tau_m, c) (the
filters are linear), so `a` costs nothing to change: it is minimised exactly for each
(tau_d, tau_m, c), which a bounded Nelder-Mead (bounds by clipping) searches from the best
point of a coarse grid.

Closed-loop bias (the record's R-16): the rate loop feeds the gyro's noise into the motor
commands, so the noise in the measured angular acceleration is correlated with the torque
regressor and the rate, and least squares is biased (low effectiveness, damping and lag on
SIH). Each rotational axis is therefore solved by two-stage least squares, its instruments the
logged rate setpoint (vehicle_rates_setpoint, held between samples) at each delay of
IV_DELAYS_S and its derivative, through the measured rate's filters (derivative filter, band):
signals that drive the loop but that the noise does not. The delays start past the band's
window: a setpoint the autopilot computed from the noisy attitude carries noise of its own, and
with no delay that biased the damping on SIH. The trims are the per-flight means, as before. An
instrumented channel's part of the outer criterion is the residual's projection on its
instruments (the two-stage criterion) over the residual sum of squares, a GMM criterion with the
channel's own variance (continuously updated), in place of log(residual sum of squares); the z
channel stays least squares (no feedback bias there). Per-block sums of Z'Z, Z'(A, B), Z'w and
Z'y carry the bootstrap as the least squares sums do. Instruments are used on an axis only when
every flight that fits it logs the setpoints and its first-stage F (Cragg-Donald, on the band's
effective samples) reaches IV_MIN_F; otherwise least squares, with a note on the axis's
coefficients and the shared lag (graded no better than C). INSTRUMENTS False forces least
squares everywhere, with no note.

With an axis fitted without instruments that bias reaches the shared lag, and reads it short. The
thrust channel is in no rate loop: where it alone fixes the total tau_d + tau_m (THRUST_LAG_*),
the total is held at its value, in each resample at that resample's, and all the channels place
only the split (_anchor_lag). That is done only when the lag all of them would fit is below the
thrust's interval; the total's interval is then widened to hold both, with a note. The other
coefficients' bias stays, and so does its note.

The body velocity is a regressor and its own instrument: it is the motion's integral, which the
gyro's noise hardly reaches. Its part is taken out of every other signal first (partialled out,
after the per-flight means), which leaves the two regressors, the instruments and the first-stage
F of an axis without it, and gives the same coefficients as solving for all at once. It is fitted
on roll and pitch only when it varies by SPEED_MIN_M_S within the flights, else held at 0. In
doublets the rate and the speed move together, so a moment the flights do not determine pulls the
damping with it: the fit keeps the share of it that the resamples support, and less at a low
speed (_Evidence, SPEED_UNMODELLED), and the coefficients beside it are that far between the fit
without it and with it. With no share of either the fit is the one without the term; a channel
with R^2 below 0 keeps none, nor does one whose damping could be graded only without it.

`a` is fitted only when the summed command spans A_MIN_SPAN per rotor (1st to 99th
percentile), else held at THR_MDL_FAC; `c` only when the voltage spans V_MIN_SPAN of V_ref
(V_ref is each flight's median voltage over its kept samples), else held at 0 (g = f). Below
MIN_DYNAMIC_RATE_HZ only the thrust balance is fitted, with no delay and no lag.

Intervals: a block bootstrap. Each stretch is cut into BLOCK_S blocks and rebuilt from as many
blocks drawn at random within it; the 5th and 95th percentiles of the resampled coefficients.
Each resample's outer optimum is searched from the full fit's optimum on a local quadratic
model: the resample's exact cost (its inner least squares from per-block normal equations,
weighted by the block counts) on a 3-level factorial stencil about the optimum, fitted with a
quadratic and minimised within the bounds and one step beyond the stencil; its linear
coefficients are the quadratic fit of their exact values on the same stencil. The stencil's
step adapts to the resamples' spread. This replaces re-running Nelder-Mead on each resample
(about 200 times the full fit's cost) with a few dozen evaluations shared by all resamples.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import minimize
from scipy.signal import lfilter, lfilter_zi, sosfilt, sosfilt_zi

from ...filters import lowpass, prepare_zero_phase, zero_phase, zero_phase_prepared
from ...rotors import RotorGeometry
from .esc_motor import QUAD_MIN_SPAN, EscMotorId, identify_motor_from_rpm
from .samples import MIN_ESC_RPM_RATE_HZ, RPM_TO_RAD_S, ModelSamples

FIT_BAND_HZ = 8.0  # Hz, the common zero-phase low-pass on measurement and prediction
MIN_ESC_RPM_R2 = 0.70  # minimum direct u -> omega R^2 to activate omega^2 regressors
MIN_ESC_RPM_LAG_S = 0.003  # s; reject <3 ms un-lagged command-echo esc_status (e.g. Gazebo bridge)
BLOCK_S = 2.0  # s, the bootstrap's block length
BOOTSTRAP = 200  # resamples
A_MIN_SPAN = 0.4  # summed command span per rotor needed to fit the thrust curve's a
V_MIN_SPAN = 0.02  # voltage span, a fraction of V_ref, needed to fit c
LAG_SPLIT_MS = 10.0  # tau_d and tau_m are split when both intervals are narrower than this
# the thrust channel alone fixes the total lag when its 90 % interval is narrower than this and
# it explains this much of the vertical acceleration (_anchor_lag; what it leaves out biases its
# lag too: 64 ms for 48 at R^2 0.55 on a SIH flight without vertical steps)
THRUST_LAG_MAX_WIDTH_S = 0.010
THRUST_LAG_MIN_R2 = 0.8
# below this motor lag the thrust's resamples hardly move off the optimum and its interval says
# nothing: 0.4 ms wide on the Eschmann logs, where refitting each resample gives 9 to 12 ms
THRUST_LAG_MIN_TAU_M_S = 0.002
THRUST_LAG_MIN_GAP_S = 0.001  # and is held to when all the channels fit one this much shorter
THRUST_LAG_RESAMPLES = 60
_ANCHOR = 1e5  # the cost per s^2 of a total lag off the thrust channel's: 0.1 for 1 ms
# Multi-flight per-channel excitation gating: exclude a flight from channel c when its single-flight
# explained acceleration variance is below this share of the best flight's (when the best flight
# explains the axis). A closed-loop unexcited flight can have high spurious R^2 from feedback noise
# while having tiny explained signal power, so gating on explained power prevents feedback bias.
EXCITATION_MIN_POWER_RATIO = 0.10
EXCITATION_MIN_RATE_VAR_RATIO = 0.18
EXCITATION_MIN_BEST_R2 = 0.15
# Shared tau_m with per-log transport delay tau_d_j: adopted over shared tau_d only when the
# objective improves past both this floor and a BIC penalty, and delays spread by at least 5 ms.
PER_LOG_DELAY_MIN_DELTA_COST = 0.04
PER_LOG_DELAY_MIN_SPREAD_S = 0.005
PER_LOG_DELAY_NOTE = (
    "transport delay varies across flights; per-flight delays were fitted with a shared motor lag"
)
# Constant-total-lag ridge separability check: moving 5 ms between tau_d and tau_m must raise the
# objective by at least these amounts for lag_split to be reported as resolved.
LAG_SPLIT_RIDGE_SHIFT_S = 0.005
LAG_SPLIT_MIN_RIDGE_COST = 0.008
LAG_SPLIT_MIN_RIDGE_INFO = 10.0
SPAN_PERCENTILES = (1.0, 99.0)  # what "spans" means for the command and the voltage
MIN_STRETCH_S = 1.0  # shorter stretches are left out (their filters would only be edges)
FIT_RATE_HZ = 250.0  # a log k times as fast or more (1 % jitter) is fitted at 1/k of its rate
INTERVAL_PERCENTILES = (5.0, 95.0)
MATCH_DERIVATIVE_FILTER = True  # False: the prediction skips the IMU_DGYRO_CUTOFF filter
INSTRUMENTS = True  # False: ordinary least squares on every axis, closed-loop bias and all
IV_DELAYS_S = (0.1, 0.15, 0.2)  # s, the rate setpoint's delays the instruments are taken at
# Instrument strength gate (two endogenous regressors, six rate-setpoint instruments):
# - IV_MIN_F = 20 exceeds the Stock-Yogo 5% maximal relative-bias critical value (~15.7), so
#   well-excited short flights (45-60 s, F ~ 45-95, rho^2 ~ 0.4-0.5) use IV instead of biased OLS.
# - IV_MIN_RHO2 = 0.10 prevents long gentle flights (e.g. 15 min with rho^2 ~ 0.02-0.035) from
#   crossing IV_MIN_F purely through a large effective sample count n_eff.
IV_MIN_F = 20.0
IV_MIN_RHO2 = 0.10
# Short flights with fewer than this many bootstrap blocks apply a finite-block Student-t / DOF
# calibration factor to percentile intervals so 90% coverage stays calibrated at 45-60 s.
_FINITE_BLOCK_THRESHOLD = 40
# m/s: the body velocity's RMS about each flight's mean needed to fit the speed stability (the
# synthetic hover 0.01, its doublets 0.2, the public logs that show the moment 0.24 to 1.2)
SPEED_MIN_M_S = 0.1
# rad/s^2: what the model leaves out of the motion, in step with the speed. It looks like a moment
# of this over the speed's RMS, whatever the resamples say: on 34 simulated runs without a moment
# the fit found up to 0.063 rad/s^2 per m/s below 0.6 m/s and 0.017 above 1.9 m/s (the record)
SPEED_UNMODELLED = 0.02
# the interval's half-width, as a share of the value, over which a speed stability is not graded
# (the share of it that the fit keeps then stands with a note) and a damping is taken as lost to
# one: grade C's limit (grade._GRADES)
SPEED_MAX_HALF_WIDTH = 0.5
_ABSENT = ("not distinguishable from 0 ({value:.2g} rad/s^2 per m/s, interval {lo:.2g} to "
           "{hi:.2g}): held at 0 and left out of the fit")
_SMALL = ("too small to trust from {rms:.2f} m/s (RMS) of speed ({value:.2g} rad/s^2 per m/s, "
          "interval {lo:.2g} to {hi:.2g}; {floor:.2g} can come from what the model leaves out): "
          "held at 0 and left out of the fit; fly sideways and forward and back at several m/s")
_UNEXPLAINED = ("fitted with R² {r2:.2f}, which explains none of the motion ({value:.2g} rad/s^2 "
                "per m/s, interval {lo:.2g} to {hi:.2g}): held at 0 and left out of the fit")
_COSTLY = ("left out of the fit and held at 0: with the {value:.2g} rad/s^2 per m/s that it would "
           "keep, the damping is anywhere from {lo:.2g} to {hi:.2g} 1/s; fly sideways and forward "
           "and back at several m/s")
_ALONE = ("fitted without the speed stability, which these flights cannot tell from it: with it, "
          "{lo:.2g} to {hi:.2g} 1/s")
NO_SETPOINTS = "closed-loop bias possible: no setpoints to use as instruments"
THRUST_LAG_NOTE = ("taken from the thrust channel ({thrust:.1f} ms), which is in no rate loop; "
                   "fitted with roll, pitch and yaw it is {joint:.1f} ms, and the interval holds "
                   "both")
# an outer parameter at the same bound in the fit and in every resample
AT_BOUND = ("at its bound ({bound:g}) in the fit and in every resample: the flights put it at or "
            "beyond the limit, so its interval has no width")

BOUNDS: dict[str, tuple[float, float]] = {
    "tau_d": (0.0, 0.1), "tau_m": (0.0, 0.3), "a": (0.0, 1.0), "c": (0.0, 3.0)}
KEYS = ("thrust_per_kg", "a", "c", "tau_d", "tau_m", "lag_total", "eff_x", "eff_y", "eff_z",
        "damp_x", "damp_y", "damp_z", "speed_x", "speed_y", "mu_z")
CHANNELS = ("z", "x", "y", "yaw")
ROTATIONAL = ("eff_x", "eff_y", "eff_z", "damp_x", "damp_y", "damp_z")
SPEED = ("speed_x", "speed_y")  # the speed stability: roll by body y, pitch by body x velocity

_OUTER = ("tau_d", "tau_m", "a", "c")  # indices 0..3 of an outer point
_A = 2
_GRID = {"tau_d": (0.0, 0.02, 0.05), "tau_m": (0.01, 0.05, 0.15), "c": (0.5, 1.5)}
_SCALE = {"tau_d": 0.01, "tau_m": 0.02, "c": 0.3}  # Nelder-Mead's units
_XATOL = 1e-3  # in those units
_FATOL = 1e-8  # summed log residual
_STEP0 = {"tau_d": 5e-4, "tau_m": 1e-3, "a": 0.01, "c": 0.03}  # first bootstrap stencil
_STEP_MIN = {"tau_d": 2e-4, "tau_m": 2e-4, "a": 0.003, "c": 0.01}
_STENCIL_PASSES = 5
_AT_REACH = 0.05  # a larger share of resample optima at the search's reach widens the stencil
_LAG_LIMIT = 500.0  # the lag scan restarts its reference before exp() of this
_NO_LAG = 40.0  # dt / tau_m beyond which the lag keeps nothing of its state (e^-40)
_CUTOFF_MARGIN = 2.5  # the fit's rate stays at least this many times each filter's cutoff

# Per-block sums. The parts vary with (tau_d, tau_m, c): products of the filtered linear (A)
# and square (B) command sums with each other and with the fixed columns. For the specific
# force: AA AB BB Awz Bwz Afz Bfz; per rotational axis: AA AB BB Aw Bw A B Ay By Av Bv (v the
# axis's body velocity, 0 for yaw).
_PZ, _PR = 7, 11
_NPART = _PZ + 3 * _PR
# Combined at a given a into: z: RR Rwz Rfz; per axis: RR Rw R Ry Rv.
_VZ, _VR = 3, 5
# Fixed: z: wz.wz wz.fz fz.fz fz n; per axis: ww w wy y yy vv v vw vy.
_FZ, _FR = 5, 9


@dataclass(frozen=True, eq=False)
class ModelFit:
    values: dict[str, float]  # KEYS; nan where not determined
    intervals: dict[str, tuple[float, float]]  # 5th, 95th percentile of the resamples
    r2: dict[str, float]  # CHANNELS, filtered, all flights
    residual_rms: dict[str, float]  # CHANNELS, filtered residual RMS at the optimum
    held: dict[str, str]  # coefficient -> why it is not fitted
    trims: list[np.ndarray]  # per flight, (b_x, b_y, b_z) rad/s^2 (nan when not fitted)
    v_ref: list[float | None]  # per flight, V
    lag_split: bool  # tau_d and tau_m determined apart, not only their sum
    curves: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]]  # first flight, filtered
    notes: dict[str, str] = field(default_factory=dict)  # coefficient -> caveat on its interval
    fit_rate_hz: float = FIT_RATE_HZ  # the floor of the fit's rate it was fitted with
    # per rotational channel: "instruments" (the rate setpoints), or why least squares was used
    method: dict[str, str] = field(default_factory=dict)
    first_stage_f: dict[str, float] = field(default_factory=dict)  # per rotational channel
    # coefficient -> AT_BOUND: pinned at a bound in the fit and every resample (no cap on the
    # grade, unlike a note: the interval is right, it is the bound that holds it)
    at_bound: dict[str, str] = field(default_factory=dict)
    # per-flight transport delays (s) when evidence supports G_j(s) = exp(-tau_d_j s)/(tau_m s + 1)
    # over a single shared tau_d; None when a single shared tau_d was used
    tau_d_per_flight: list[float] | None = None
    # per-flight, per-channel weights used in the fit (empty or all-1.0 for single-flight fits)
    flight_weights: list[dict[str, float]] = field(default_factory=list)
    # structured motor-lag diagnostics (ridge separability, per-log delay comparison, etc.)
    lag_diagnostics: dict[str, object] = field(default_factory=dict)
    # joint block-bootstrap parameter draws (each array length `bootstrap`) for correlation /
    # observability analysis; empty when bootstrap == 0
    bootstrap_draws: dict[str, np.ndarray] = field(default_factory=dict)
    # optional asymmetric motor spin-up / spin-down time constants (s); None when symmetric
    tau_m_up: float | None = None
    tau_m_down: float | None = None
    motor_asymmetric: bool = False
    # optional cross-axis speed stability (rad/s^2 per m/s): roll by body x velocity (speed_x_vx),
    # pitch by body y velocity (speed_y_vy), e.g. rotor rolling moment along air velocity
    speed_x_vx: float | None = None
    speed_y_vy: float | None = None
    speed_cross_intervals: dict[str, tuple[float, float]] = field(default_factory=dict)
    # regressor source: "command" (u through motor lag & thrust curve) or "esc_rpm" (omega^2)
    regressor_source: str = "command"
    # direct motor identification from esc_status RPM when esc_rpm was logged
    esc_motor: EscMotorId | None = None
    # optional rotor spin-up inertial yaw reaction k_spin = J_r * omega_max / I_zz (rad/s)
    yaw_inertia: float | None = None
    yaw_inertia_interval: tuple[float, float] | None = None


@dataclass(frozen=True, eq=False)
class Prediction:
    """One flight's measured and predicted channels at given coefficients (predict)."""

    t: np.ndarray  # (n,) s, the fit's time base (its decimated samples)
    stretch: np.ndarray  # (n,) int, gap-free pieces
    dynamic: bool  # False: only "z" is present below
    measured: dict[str, np.ndarray]  # CHANNELS present -> (n,), filtered as the fit sees it
    # same keys, same filters; the rotational ones include the damping on the measured rate,
    # the speed stability on the measured velocity and the trim
    predicted: dict[str, np.ndarray]
    # (3, n) rad/s^2: eff_i times axis i's torque regressor plus its speed stability on the
    # measured velocity (roll and pitch), through the zero-phase
    # FIT_BAND_HZ low-pass only (no derivative filter, no damping, no trim); a nan row where
    # eff_i is nan. None when the flight is not dynamic
    drive: np.ndarray | None
    rate: np.ndarray | None  # (3, n) rad/s, measured, through the same zero-phase low-pass
    command_sum: np.ndarray  # (n,) summed effective command per rotor (unfiltered)
    # (n,) sum_i spin_i * ub_i through zero-phase FIT_BAND_HZ (for exact angular-momentum yaw)
    yaw_spin: np.ndarray | None = None


# --- the effective command --------------------------------------------------------------------


def _pieces(stretch: np.ndarray) -> list[tuple[int, int]]:
    """[i0, i1) of each run of one stretch id."""
    if len(stretch) == 0:
        return []
    edges = np.nonzero(np.diff(stretch) != 0)[0] + 1
    bounds = np.concatenate([[0], edges, [len(stretch)]])
    return [(int(a), int(b)) for a, b in zip(bounds[:-1], bounds[1:], strict=True)]


def _lag_scan_blocks(x: np.ndarray, r: np.ndarray) -> np.ndarray:
    """Vectorized chunked / 2-level scan for first-order exponential lag.

    Uses single-chunk or few-split ``np.cumsum`` when total ``r <= 32 * _LAG_LIMIT``,
    and fixed-block ``(K, blk, C)`` batched 2-level scan for larger ``sum(r)``.
    """
    n, cols = x.shape
    y = np.empty_like(x)
    y[0] = x[0]
    if n <= 1:
        return y
    r3 = r[:, None] if r.ndim == 1 else r
    gain = (1.0 - np.exp(-r3)) * x[:-1]
    r_row_max = r if r.ndim == 1 else np.max(r, axis=1)
    rmax = max(float(np.max(r_row_max)), 1e-9)
    total_r = float(np.sum(r_row_max))
    if total_r <= _LAG_LIMIT:
        ed = np.exp(np.cumsum(r3, axis=0))
        y[1:] = (1.0 / ed) * (y[0] + np.cumsum(gain * ed, axis=0))
        return y
    blk = max(2, min(2048, int(_LAG_LIMIT // rmax)))
    n_step = n - 1
    k_full = n_step // blk
    if total_r <= 32.0 * _LAG_LIMIT and k_full > 32:
        cum = np.concatenate([[0.0], np.cumsum(r_row_max)])
        targets = np.arange(_LAG_LIMIT, total_r, _LAG_LIMIT)
        pts = np.searchsorted(cum, targets, side="right") - 1
        bounds = [0, *(int(p) for p in pts), n_step]
        for idx in range(len(bounds) - 1):
            c0, c1 = bounds[idx], bounds[idx + 1]
            if c1 <= c0:
                continue
            ed = np.exp(np.cumsum(r3[c0:c1], axis=0))
            y[c0 + 1 : c1 + 1] = (1.0 / ed) * (y[c0] + np.cumsum(gain[c0:c1] * ed, axis=0))
        return y
    if k_full > 0:
        m = k_full * blk
        r_cols = 1 if r.ndim == 1 else cols
        d = np.cumsum(r3[:m].reshape(k_full, blk, r_cols), axis=1)
        ed = np.exp(d)
        emd = 1.0 / ed
        z = emd * np.cumsum(gain[:m].reshape(k_full, blk, cols) * ed, axis=1)
        att = emd[:, -1, :]
        z_end = z[:, -1, :]
        y_starts = np.empty((k_full, cols), dtype=np.float64)
        y_cur = y[0]
        if r_cols == 1:
            att_list = att[:, 0].tolist()
            for idx in range(k_full):
                y_starts[idx] = y_cur
                y_cur = att_list[idx] * y_cur + z_end[idx]
        else:
            for idx in range(k_full):
                y_starts[idx] = y_cur
                y_cur = att[idx] * y_cur + z_end[idx]
        y[1 : m + 1] = (z + emd * y_starts[:, None, :]).reshape(m, cols)
    rem = k_full * blk
    if rem < n_step:
        ed_r = np.exp(np.cumsum(r3[rem:], axis=0))
        y[rem + 1 :] = (1.0 / ed_r) * (y[rem] + np.cumsum(gain[rem:] * ed_r, axis=0))
    return y


def _lag(
    x: np.ndarray,
    t: np.ndarray,
    tau_m: float,
    *,
    dt_pre: np.ndarray | None = None,
    even_pre: bool | None = None,
) -> np.ndarray:
    """ub[0] = x[0]; ub[k] = e ub[k-1] + (1 - e) x[k-1], e = exp(-(t[k] - t[k-1]) / tau_m)."""
    n = len(x)
    if n <= 1:
        return x.copy()
    if tau_m <= 0.0:
        y = np.empty_like(x)
        y[0] = x[0]
        y[1:] = x[:-1]
        return y
    dt = np.diff(t) if dt_pre is None else dt_pre
    r = dt / tau_m
    if float(r.min()) > _NO_LAG:
        y = np.empty_like(x)
        y[0] = x[0]
        y[1:] = x[:-1]
        return y
    even = (np.ptp(r) <= 1e-9 * r[0]) if even_pre is None else even_pre
    if even:  # an even time base: one recursive filter
        e = math.exp(-float(r[0]))
        b, a = [0.0, 1.0 - e], [1.0, -e]
        zi = lfilter_zi(b, a)[:, None] * x[0][None, :]
        y = np.empty_like(x)
        y[:], _ = lfilter(b, a, x, axis=0, zi=zi)
        y[0] = x[0]
        return y
    return _lag_scan_blocks(x, np.minimum(r, _NO_LAG))


def _scalar_lag_asym_cols(
    x: np.ndarray,
    r_up: np.ndarray,
    r_dn: np.ndarray,
    cols: Sequence[int],
    y: np.ndarray,
) -> None:
    """Exact scalar asymmetric lag fallback for short pieces or rare oscillatory columns."""
    n = len(x)
    e_up = np.where(r_up > _NO_LAG, 0.0, np.exp(-np.minimum(r_up, _NO_LAG))).tolist()
    e_dn = np.where(r_dn > _NO_LAG, 0.0, np.exp(-np.minimum(r_dn, _NO_LAG))).tolist()
    for col in cols:
        xs = x[:, col].tolist()
        out = [0.0] * n
        yk = xs[0]
        out[0] = yk
        for k in range(1, n):
            xk = xs[k - 1]
            ek = e_up[k - 1] if xk > yk else e_dn[k - 1]
            yk = ek * yk + (1.0 - ek) * xk
            out[k] = yk
        y[:, col] = out


def _lag_asymmetric(
    x: np.ndarray,
    t: np.ndarray,
    tau_up: float,
    tau_down: float | None = None,
    *,
    dt_pre: np.ndarray | None = None,
    even_pre: bool | None = None,
) -> np.ndarray:
    """Exact per-step asymmetric motor lag:
        u_bar_dot = (u - u_bar) / tau_up   when u > u_bar
        u_bar_dot = (u - u_bar) / tau_down otherwise
    Falls back to `_lag` bit-for-bit when `tau_down is None` or equal to `tau_up`."""
    if tau_down is None or abs(float(tau_down) - float(tau_up)) <= 1e-9:
        return _lag(x, t, tau_up, dt_pre=dt_pre, even_pre=even_pre)
    n = len(x)
    if n <= 1:
        return x.copy()
    dt = np.diff(t) if dt_pre is None else dt_pre
    t_up = float(tau_up)
    t_dn = float(tau_down)
    r_up = dt / t_up if t_up > 0.0 else np.full(n - 1, _NO_LAG + 1.0)
    r_dn = dt / t_dn if t_dn > 0.0 else np.full(n - 1, _NO_LAG + 1.0)
    if n >= 256:
        r_up_c = np.minimum(r_up, _NO_LAG)[:, None]
        r_dn_c = np.minimum(r_dn, _NO_LAG)[:, None]
        y = _lag(x, t, 0.5 * (t_up + t_dn), dt_pre=dt, even_pre=even_pre)
        mode = x[:-1] > y[:-1]
        for _ in range(8):
            r_mat = np.where(mode, r_up_c, r_dn_c)
            y = _lag_scan_blocks(x, r_mat)
            mode_next = x[:-1] > y[:-1]
            diff = mode_next != mode
            if not np.any(diff):
                return y
            mode = mode_next
        bad = [int(c) for c in np.flatnonzero(np.any((x[:-1] > y[:-1]) != mode, axis=0))]
        if bad:
            _scalar_lag_asym_cols(x, r_up, r_dn, bad, y)
        return y

    y = np.empty_like(x)
    y[0] = x[0]
    _scalar_lag_asym_cols(x, r_up, r_dn, range(x.shape[1]), y)
    return y


def _interp_delayed(
    us: np.ndarray,
    ts: np.ndarray,
    tau_d: float,
    *,
    even: bool | None = None,
    dt0: float = 0.0,
) -> np.ndarray:
    """Vectorized 2D linear time-delay interpolation ``us(t - tau_d)`` across all rotors."""
    m = len(ts)
    if m <= 1 or tau_d <= 0.0:
        return us
    if even and dt0 > 0.0:
        s = tau_d / dt0
        step = int(math.floor(s))
        if step + 1 >= m:
            return np.broadcast_to(us[0], us.shape).copy()
        frac = s - step
        out = np.empty_like(us)
        out[: step + 1] = us[0]
        if frac == 0.0:
            out[step + 1 :] = us[1 : m - step]
        else:
            out[step + 1 :] = frac * us[: m - step - 1] + (1.0 - frac) * us[1 : m - step]
        return out
    tq = ts - tau_d
    k1 = np.minimum(np.searchsorted(ts, tq, side="right"), m - 1)
    k0 = np.where(tq >= ts[-1], m - 1, np.maximum(k1 - 1, 0))
    denom = ts[k1] - ts[k0]
    w = np.where(denom > 0.0, (tq - ts[k0]) / np.where(denom > 0.0, denom, 1.0), 0.0)
    w = np.where(tq <= ts[0], 0.0, w)[:, None]
    return us[k0] + w * (us[k1] - us[k0])


def effective_command(u: np.ndarray, t: np.ndarray, stretch: np.ndarray, tau_d: float,
                      tau_m: float, tau_m_down: float | None = None) -> np.ndarray:
    """(n, N) effective commands ub: each rotor's command u delayed tau_d (linear interpolation
    in time), then lagged tau_m (or asymmetric tau_m up / tau_m_down down, exact per step, the
    delayed command held over the step); restarting at each stretch from its first command at
    rest."""
    u = np.asarray(u, dtype=np.float64)
    t = np.asarray(t, dtype=np.float64)
    out = np.empty_like(u)
    for i0, i1 in _pieces(np.asarray(stretch)):
        ts, us = t[i0:i1], u[i0:i1]
        x = _interp_delayed(us, ts, tau_d) if tau_d > 0.0 else us
        out[i0:i1] = _lag_asymmetric(x, ts, tau_m, tau_m_down)
    return out


# --- filters (rows are signals, time along the last axis) ---------------------------------------


def _causal(
    sos: np.ndarray | None,
    x: np.ndarray,
    pieces: list[tuple[int, int]],
    zi0: np.ndarray | None = None,
) -> np.ndarray:
    if sos is None:
        return x
    out = np.empty_like(x)
    zi_base = sosfilt_zi(sos) if zi0 is None else zi0
    for i0, i1 in pieces:
        xs = x[:, i0:i1]
        zi = zi_base[:, None, :] * xs[:, 0][None, :, None]
        out[:, i0:i1], _ = sosfilt(sos, xs, axis=-1, zi=zi)
    return out


# --- one flight ---------------------------------------------------------------------------------


def _span(values: np.ndarray) -> float:
    lo, hi = np.percentile(values, SPAN_PERCENTILES)
    return float(hi - lo)


class _Flight:
    """One flight's kept samples, its fixed filtered signals and its per-block sums."""

    def __init__(self, s: ModelSamples, g: RotorGeometry, block_offset: int,
                 fit_rate_hz: float = FIT_RATE_HZ, instruments: bool = False,
                 v_ref: float | None = None, rpm_omega_max: float | None = None):
        if s.u.shape[1] != g.count:
            raise ValueError(f"{s.u.shape[1]} motor commands for {g.count} rotors")
        # The fit runs on every `step`-th sample of the stretches of at least MIN_STRETCH_S: the
        # log's rate reduced by the largest integer that keeps it at or above fit_rate_hz, and
        # every applicable derivative or accel cutoff below 1/2.5 of it. Each command is the
        # mean over its step, so that holding it over the step keeps the lag exact to first order.
        fs_log = s.rate_hz
        dgyro_hz = s.dgyro_cutoff_hz if MATCH_DERIVATIVE_FILTER else None
        dgyro_log, accel_log = lowpass(dgyro_hz, fs_log), lowpass(s.accel_cutoff_hz, fs_log)
        step = max(1, int(1.01 * fs_log / fit_rate_hz))  # 1 % for a rate's jitter
        for sos, hz in ((dgyro_log, dgyro_hz), (accel_log, s.accel_cutoff_hz)):
            if sos is not None:
                step = min(step, max(1, int(fs_log / (_CUTOFF_MARGIN * hz))))
        full = [(i0, i1) for i0, i1 in _pieces(s.stretch) if s.t[i1 - 1] - s.t[i0] >= MIN_STRETCH_S]
        use_rpm = (
            rpm_omega_max is not None
            and math.isfinite(rpm_omega_max)
            and rpm_omega_max > 0.0
            and s.esc_rpm is not None
            and s.esc_rpm.shape == s.u.shape
        )
        g_rpm_full = (
            (np.maximum(s.esc_rpm, 0.0) * (RPM_TO_RAD_S / float(rpm_omega_max))) ** 2
            if use_rpm
            else None
        )
        takes, means, rpm_means = [], [], []
        for i0, i1 in full:
            at = np.arange(i0, i1, step)
            counts = np.diff(np.append(at, i1))[:, None]
            takes.append(at)
            means.append(np.add.reduceat(s.u[i0:i1], at - i0, axis=0) / counts)
            if g_rpm_full is not None:
                rpm_means.append(np.add.reduceat(g_rpm_full[i0:i1], at - i0, axis=0) / counts)
        keep = np.concatenate(takes) if takes else np.zeros(0, dtype=np.int64)
        self.t = s.t[keep]
        self.u = np.concatenate(means) if means else s.u[keep]
        self.g_rpm: np.ndarray | None = (
            (np.concatenate(rpm_means) if rpm_means else g_rpm_full[keep])
            if g_rpm_full is not None
            else None
        )
        self.stretch = s.stretch[keep]
        self.pieces = _pieces(self.stretch)
        self.n = len(self.t)
        self.dynamic = bool(s.dynamic)
        self.rate = min(s.rate_hz, s.motor_rate_hz) if s.motor_rate_hz > 0 else s.rate_hz
        self.mix = np.stack([np.ones(g.count), -g.y, g.x, g.spin], axis=1)  # (N, 4)
        self.command_sum = self.u.sum(axis=1)
        self.v_ref: float | None = None
        self.v_ratio: np.ndarray | None = None
        if s.voltage is not None and self.n:
            volts = s.voltage[keep]
            self.v_ref = float(np.median(volts)) if v_ref is None else float(v_ref)
            self.v_ratio = volts / self.v_ref
        if self.n == 0:
            return

        # the measured signals and the measured columns of the prediction (body rates, w_z)
        # pass their filters at the log's rate, then are cut to the fit's samples: the band is
        # their anti-alias filter; the command-driven columns are filtered at the fit's rate
        fs = fs_log / step
        band_log = lowpass(min(FIT_BAND_HZ, 0.45 * fs_log), fs_log)
        self.band = lowpass(min(FIT_BAND_HZ, 0.45 * fs), fs)
        self.dgyro = None if dgyro_log is None else lowpass(dgyro_hz, fs)
        self.accel = None if accel_log is None else lowpass(s.accel_cutoff_hz, fs)

        def measured(x: np.ndarray, causal: np.ndarray | None = None) -> np.ndarray:
            return zero_phase(band_log, _causal(causal, x, full), full)[:, keep]

        self.f_z = measured(s.f_z[None, :])[0]
        self.w_z = measured(s.w_z[None, :], accel_log)[0]
        self.wdot = measured(np.ascontiguousarray(s.wdot.T))
        self.w = measured(np.ascontiguousarray(s.w.T), dgyro_log)
        # the body rates through the band alone, what the prediction's drive integrates to
        self.w_band = measured(np.ascontiguousarray(s.w.T)) if self.dynamic else None
        # rigid-body Euler cross-products (qr, pr, pq) computed before linear filtering
        w_cross_raw = np.stack(
            [s.w[:, 1] * s.w[:, 2], s.w[:, 0] * s.w[:, 2], s.w[:, 0] * s.w[:, 1]]
        )
        self.w_cross = measured(w_cross_raw, dgyro_log)
        self.w_cross_band = measured(w_cross_raw) if self.dynamic else None
        # each axis's body velocity (roll: y, pitch: x, yaw: none), filtered as the rates are
        self.has_velocity = s.v_xy is not None
        self.v = self.v_band = np.zeros((3, self.n))
        if self.has_velocity:
            v = np.stack([s.v_xy[:, 1], s.v_xy[:, 0], np.zeros(len(s.t))])
            self.v = measured(v, dgyro_log)
            self.v_band = measured(v) if self.dynamic else None
        # the instruments: (3, k, n) per axis, the rate setpoint at each of IV_DELAYS_S and its
        # derivative, through the measured rates' filters
        self.z: np.ndarray | None = None
        if instruments and self.dynamic and s.w_sp is not None:
            rows = []
            for delay in IV_DELAYS_S:
                x = np.zeros((3, len(s.t)))
                for i0, i1 in full:
                    ts = s.t[i0:i1]
                    for i in range(3):
                        x[i, i0:i1] = np.interp(ts - delay, ts, s.w_sp[i0:i1, i])
                x = zero_phase(band_log, _causal(dgyro_log, x, full), full)
                d = np.zeros_like(x)
                for i0, i1 in full:
                    d[:, i0:i1] = np.gradient(x[:, i0:i1], s.t[i0:i1], axis=-1)
                rows += [x[:, keep], d[:, keep]]
            self.z = np.stack(rows, axis=1)
        self.k_iv = 0 if self.z is None else self.z.shape[1]

        # blocks of BLOCK_S within each stretch, numbered from block_offset
        block = np.empty(self.n, dtype=np.int64)
        self.groups: list[np.ndarray] = []  # the block ids of each stretch
        nb = block_offset
        for i0, i1 in self.pieces:
            local = np.floor((self.t[i0:i1] - self.t[i0]) / BLOCK_S).astype(np.int64)
            _, local = np.unique(local, return_inverse=True)
            block[i0:i1] = nb + local
            self.groups.append(np.arange(nb, nb + local.max() + 1))
            nb += int(local.max()) + 1
        self.block_ids = np.arange(block_offset, nb)
        self.starts = np.searchsorted(block, self.block_ids)
        rows = [self.w_z * self.w_z, self.w_z * self.f_z, self.f_z * self.f_z, self.f_z,
                np.ones(self.n)]
        for i in range(3):
            w, y, v = self.w[i], self.wdot[i], self.v[i]
            rows += [w * w, w, w * y, y, y * y, v * v, v, v * w, v * y]
        for i in range(3 if self.z is not None else 0):  # per axis: ZZ (k x k), Z, Zw, Zy, Zv
            z = self.z[i]
            rows += list((z[:, None, :] * z[None, :, :]).reshape(-1, self.n))
            rows += [*z, *(z * self.w[i]), *(z * self.wdot[i]), *(z * self.v[i])]
        self.fixed = self._block_sums(np.stack(rows))  # (B, 32 [+ 3 (k^2 + 4k)])
        # the 8 filtered rows A0 B0 A1 A2 A3 B1 B2 B3 from [ub, ub^2]: (8, 2N)
        n_rot = self.mix.shape[0]
        spread = np.zeros((8, 2 * n_rot))
        spread[0, :n_rot] = spread[1, n_rot:] = self.mix[:, 0]
        spread[2:5, :n_rot] = spread[5:8, n_rot:] = self.mix[:, 1:].T
        self._spread = spread
        self._log_v = np.log(self.v_ratio) if self.v_ratio is not None else None
        self._buf = np.empty((_NPART + 6 * self.k_iv, self.n))
        self._mix_T = np.ascontiguousarray(self.mix.T)
        self._ub_buf = np.empty_like(self.u)
        self._ub2_buf = np.empty_like(self.u)
        self._a_buf = np.empty((4, self.n), dtype=np.float64)
        self._b_buf = np.empty((4, self.n), dtype=np.float64)
        self._rows_buf = np.empty((8, self.n), dtype=np.float64)
        self._ab_buf = np.empty((4, 2, self.n), dtype=np.float64)
        self._band_prep = prepare_zero_phase(self.band)
        self._dgyro_zi = None if self.dgyro is None else sosfilt_zi(self.dgyro)
        self._accel_zi = None if self.accel is None else sosfilt_zi(self.accel)
        max_p = max((i1 - i0 for i0, i1 in self.pieces), default=0)
        edge = self._band_prep[1] if self._band_prep is not None else 0
        self._zp_work = np.empty((8, max_p + 2 * edge), dtype=np.float64)
        self._zp_out = np.empty((8, self.n), dtype=np.float64)
        self._piece_meta = []
        for i0, i1 in self.pieces:
            ts = self.t[i0:i1]
            dt_p = np.diff(ts) if (i1 - i0) > 1 else np.zeros(0, dtype=np.float64)
            dt0_p = float(dt_p[0]) if len(dt_p) else 0.0
            even_p = (
                bool(float(np.ptp(dt_p)) <= 1e-9 * dt0_p)
                if len(dt_p) and dt0_p > 0.0
                else True
            )
            self._piece_meta.append((i0, i1, ts, self.u[i0:i1], dt_p, even_p, dt0_p))

        # Pre-pack fixed signal blocks for cache-resident BLAS block GEMM in parts()
        n_b = len(self.starts)
        ends = np.append(self.starts[1:], self.n)
        lens = ends - self.starts
        max_blk = int(lens.max()) if n_b else 0
        self._use_gemm = (
            self.n >= 512 and n_b >= 2 and max_blk <= 4096 and n_b * max_blk <= 2 * self.n + 4096
        )
        if self._use_gemm:
            valid_idx = np.flatnonzero(np.arange(max_blk)[None, :] < lens[:, None])
            f_z = np.zeros((n_b, max_blk, 2), dtype=np.float64)
            f_z.reshape(n_b * max_blk, 2)[valid_idx] = np.column_stack([self.w_z, self.f_z])
            self._F_z_blk = f_z
            f_rot = np.zeros((3, n_b, max_blk, 4 + self.k_iv), dtype=np.float64)
            ones_n = np.ones(self.n, dtype=np.float64)
            for i in range(3):
                cols = [self.w[i], ones_n, self.wdot[i], self.v[i]]
                if self.z is not None:
                    cols.extend(self.z[i])
                f_rot[i].reshape(n_b * max_blk, 4 + self.k_iv)[valid_idx] = np.column_stack(cols)
            self._F_rot_blk = f_rot
            self._D_blk = np.zeros((4, n_b, 2, max_blk), dtype=np.float64)
            self._blk_slices = [
                (int(self.starts[b_i]), int(ends[b_i]), int(lens[b_i])) for b_i in range(n_b)
            ]

    def _block_sums(self, rows: np.ndarray) -> np.ndarray:
        return np.add.reduceat(rows, self.starts, axis=1).T

    def _compute_rows(self, tau_d: float, tau_m: float, c: float,
                      tau_m_down: float | None = None) -> np.ndarray:
        """Compute effective commands (or normalized omega^2 in RPM mode) and populate
        ``self._ub_buf`` & ``self._rows_buf``."""
        if self.g_rpm is not None:
            np.copyto(self._ub_buf, self.g_rpm)
            np.matmul(self._mix_T, self.g_rpm.T, out=self._a_buf)
            rows = self._rows_buf
            rows[0] = rows[1] = self._a_buf[0]
            rows[2:5] = rows[5:8] = self._a_buf[1:]
            return rows
        ub = self._ub_buf
        for i0, i1, ts, us, dt_p, even_p, dt0_p in self._piece_meta:
            x = _interp_delayed(us, ts, tau_d, even=even_p, dt0=dt0_p) if tau_d > 0.0 else us
            ub[i0:i1] = _lag_asymmetric(
                x, ts, tau_m, tau_m_down, dt_pre=dt_p, even_pre=even_p
            )
        np.matmul(self._mix_T, ub.T, out=self._a_buf)
        np.multiply(ub, ub, out=self._ub2_buf)
        np.matmul(self._mix_T, self._ub2_buf.T, out=self._b_buf)
        rows = self._rows_buf
        rows[0] = self._a_buf[0]
        rows[1] = self._b_buf[0]
        rows[2:5] = self._a_buf[1:]
        rows[5:8] = self._b_buf[1:]
        if self.v_ratio is not None and c != 0.0:
            rows *= np.exp(c * self._log_v)
        return rows

    def commands(self, tau_d: float, tau_m: float, c: float,
                 tau_m_down: float | None = None) -> tuple[np.ndarray, np.ndarray]:
        """The effective commands ub (n, N), and the unfiltered (8, n) sums of the linear and
        the square ones times (V/V_ref)^c: A0 B0 A1 A2 A3 B1 B2 B3."""
        rows = self._compute_rows(tau_d, tau_m, c, tau_m_down)
        return self._ub_buf.copy(), rows.copy()

    def filtered(self, tau_d: float, tau_m: float, c: float,
                 tau_m_down: float | None = None) -> tuple[np.ndarray, np.ndarray]:
        """(4, n) filtered sums of the linear and the square effective commands (A, B), times
        (V/V_ref)^c: rows the specific force's sum, then the roll, pitch and yaw torques."""
        rows = self._compute_rows(tau_d, tau_m, c, tau_m_down)
        if self.accel is not None:
            rows[:2] = _causal(self.accel, rows[:2], self.pieces, self._accel_zi)
        if self.dynamic:
            if self.dgyro is not None:
                rows[2:] = _causal(self.dgyro, rows[2:], self.pieces, self._dgyro_zi)
            if self.band is not None:
                rows = zero_phase_prepared(
                    self.band, self._band_prep, rows, self.pieces,
                    out=self._zp_out, work=self._zp_work,
                )
        else:
            if self.band is not None:
                rows[:2] = zero_phase_prepared(
                    self.band, self._band_prep, rows[:2], self.pieces,
                    work=self._zp_work,
                )
            rows[2:] = 0.0
        return rows[[0, 2, 3, 4]], rows[[1, 5, 6, 7]]

    def parts(self, tau_d: float, tau_m: float, c: float,
              tau_m_down: float | None = None) -> np.ndarray:
        """(B, _NPART) block sums of the products that vary with (tau_d, tau_m, c)."""
        a, b = self.filtered(tau_d, tau_m, c, tau_m_down)
        if self._use_gemm:
            ab = self._ab_buf
            ab[:, 0, :] = a
            ab[:, 1, :] = b
            d_blk = self._D_blk
            for b_i, (s0, s1, ln) in enumerate(self._blk_slices):
                d_blk[:, b_i, :, :ln] = ab[:, :, s0:s1]
            dd = d_blk @ d_blk.swapaxes(-1, -2)
            df_z = d_blk[0] @ self._F_z_blk
            df_rot = d_blk[1:] @ self._F_rot_blk
            n_b = len(self.starts)
            k_iv = self.k_iv
            out = np.empty((n_b, _NPART + 6 * k_iv), dtype=np.float64)
            out[:, 0] = dd[0, :, 0, 0]
            out[:, 1] = dd[0, :, 0, 1]
            out[:, 2] = dd[0, :, 1, 1]
            out[:, 3] = df_z[:, 0, 0]
            out[:, 4] = df_z[:, 1, 0]
            out[:, 5] = df_z[:, 0, 1]
            out[:, 6] = df_z[:, 1, 1]
            for i in range(3):
                base = _PZ + _PR * i
                out[:, base] = dd[i + 1, :, 0, 0]
                out[:, base + 1] = dd[i + 1, :, 0, 1]
                out[:, base + 2] = dd[i + 1, :, 1, 1]
                out[:, base + 3] = df_rot[i, :, 0, 0]
                out[:, base + 4] = df_rot[i, :, 1, 0]
                out[:, base + 5] = df_rot[i, :, 0, 1]
                out[:, base + 6] = df_rot[i, :, 1, 1]
                out[:, base + 7] = df_rot[i, :, 0, 2]
                out[:, base + 8] = df_rot[i, :, 1, 2]
                out[:, base + 9] = df_rot[i, :, 0, 3]
                out[:, base + 10] = df_rot[i, :, 1, 3]
                if k_iv:
                    kb = _NPART + 2 * k_iv * i
                    out[:, kb : kb + k_iv] = df_rot[i, :, 0, 4:]
                    out[:, kb + k_iv : kb + 2 * k_iv] = df_rot[i, :, 1, 4:]
            return out

        buf = self._buf
        k = 0
        for x, y in ((a[0], a[0]), (a[0], b[0]), (b[0], b[0]), (a[0], self.w_z),
                     (b[0], self.w_z), (a[0], self.f_z), (b[0], self.f_z)):
            np.multiply(x, y, out=buf[k])
            k += 1
        for i in range(3):
            ai, bi, w, y = a[i + 1], b[i + 1], self.w[i], self.wdot[i]
            for u, v in ((ai, ai), (ai, bi), (bi, bi), (ai, w), (bi, w)):
                np.multiply(u, v, out=buf[k])
                k += 1
            buf[k], buf[k + 1] = ai, bi
            np.multiply(ai, y, out=buf[k + 2])
            np.multiply(bi, y, out=buf[k + 3])
            np.multiply(ai, self.v[i], out=buf[k + 4])
            np.multiply(bi, self.v[i], out=buf[k + 5])
            k += 6
        kk = self.k_iv
        for i in range(3 if self.z is not None else 0):  # per axis: ZA, ZB
            np.multiply(self.z[i], a[i + 1], out=buf[k:k + kk])
            np.multiply(self.z[i], b[i + 1], out=buf[k + kk:k + 2 * kk])
            k += 2 * kk
        return self._block_sums(buf)


def _combine(parts: np.ndarray, a) -> np.ndarray:
    """The regressors' sums at thrust curve a, from the parts' sums (..., _NPART); a
    broadcasts against the leading dimensions."""
    a_arr = np.asarray(a, dtype=np.float64)
    al, be = 1.0 - a_arr, a_arr
    al2 = al * al
    ab2 = 2.0 * al * be
    be2 = be * be
    kk = (parts.shape[-1] - _NPART) // 6
    bshape = np.broadcast_shapes(parts.shape[:-1], a_arr.shape)
    out = np.empty((*bshape, _VZ + 3 * _VR + 3 * kk), dtype=np.float64)
    out[..., 0] = al2 * parts[..., 0] + ab2 * parts[..., 1] + be2 * parts[..., 2]
    out[..., 1] = al * parts[..., 3] + be * parts[..., 4]
    out[..., 2] = al * parts[..., 5] + be * parts[..., 6]
    for i in range(3):
        kp = _PZ + _PR * i
        ko = _VZ + _VR * i
        out[..., ko] = al2 * parts[..., kp] + ab2 * parts[..., kp + 1] + be2 * parts[..., kp + 2]
        out[..., ko + 1] = al * parts[..., kp + 3] + be * parts[..., kp + 4]
        out[..., ko + 2] = al * parts[..., kp + 5] + be * parts[..., kp + 6]
        out[..., ko + 3] = al * parts[..., kp + 7] + be * parts[..., kp + 8]
        out[..., ko + 4] = al * parts[..., kp + 9] + be * parts[..., kp + 10]
    if kk:
        kb_out = _VZ + 3 * _VR
        al_e = al[..., None]
        be_e = be[..., None]
        for i in range(3):
            kp = _NPART + 2 * kk * i
            out[..., kb_out + kk * i : kb_out + kk * (i + 1)] = (
                al_e * parts[..., kp : kp + kk] + be_e * parts[..., kp + kk : kp + 2 * kk]
            )
    return out


def _axis_sums(var: list[np.ndarray], fix: list[np.ndarray], flights: list[int], axis: int,
               weights: Sequence[float] | None = None) -> dict[str, np.ndarray]:
    """One axis's products summed over the flights with the per-flight means taken out (the
    trims): of r the torque regressor, w the rate, v the body velocity and y the measured."""
    jv, jf = _VZ + _VR * axis, _FZ + _FR * axis
    s_rr = s_rw = s_ww = s_ry = s_wy = s_yy = s_rv = s_wv = s_vv = s_vy = 0.0
    for idx, i in enumerate(flights):
        wi = 1.0 if weights is None else float(weights[idx])
        if wi == 0.0:
            continue
        vi, fi = var[i], fix[i]
        rr, rw, r, ry, rv = (vi[..., jv], vi[..., jv + 1], vi[..., jv + 2],
                             vi[..., jv + 3], vi[..., jv + 4])
        ww, w, wy, y, yy, vv, v, wv, vy = (
            fi[..., jf], fi[..., jf + 1], fi[..., jf + 2], fi[..., jf + 3],
            fi[..., jf + 4], fi[..., jf + 5], fi[..., jf + 6], fi[..., jf + 7],
            fi[..., jf + 8],
        )
        nf = fi[..., 4]
        r_nf = r / nf
        w_nf = w / nf
        v_nf = v / nf
        s_rr = s_rr + wi * (rr - r * r_nf)
        s_rw = s_rw + wi * (rw - r * w_nf)
        s_ww = s_ww + wi * (ww - w * w_nf)
        s_ry = s_ry + wi * (ry - y * r_nf)
        s_wy = s_wy + wi * (wy - y * w_nf)
        s_yy = s_yy + wi * (yy - y * (y / nf))
        s_rv = s_rv + wi * (rv - r * v_nf)
        s_wv = s_wv + wi * (wv - w * v_nf)
        s_vv = s_vv + wi * (vv - v * v_nf)
        s_vy = s_vy + wi * (vy - y * v_nf)
    return {
        "rr": s_rr, "rw": s_rw, "ww": s_ww, "ry": s_ry, "wy": s_wy,
        "yy": s_yy, "rv": s_rv, "wv": s_wv, "vv": s_vv, "vy": s_vy,
    }


def _without_velocity(m: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    """_axis_sums with the body velocity partialled out of r, w and y."""
    out = dict(m)
    for p, q in (("r", "r"), ("r", "w"), ("w", "w"), ("r", "y"), ("w", "y"), ("y", "y")):
        pv, qv = (m["vy"] if x == "y" else m[f"{x}v"] for x in (p, q))
        out[p + q] = m[p + q] - pv * qv / m["vv"]
    return out


def _iv_sums(var: list[np.ndarray], fix: list[np.ndarray], flights: list[int], axis: int,
             k: int, speed: bool = False,
             weights: Sequence[float] | None = None,
             m_pre: dict[str, np.ndarray] | None = None,
             ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """One axis's instrument sums with the per-flight means taken out (the trims), and with
    `speed` the body velocity partialled out: Z'Z (..., k, k), Z'X (..., k, 2) for X = (torque
    regressor, rate), Z'y (..., k)."""
    jv, jf = _VZ + _VR * axis, _FZ + _FR * axis
    vb, fb = _VZ + 3 * _VR + k * axis, _FZ + 3 * _FR + (k * k + 4 * k) * axis
    zz = zx = zy = zv = 0.0
    for idx, i in enumerate(flights):
        wi = 1.0 if weights is None else float(weights[idx])
        if wi == 0.0:
            continue
        v, f = var[i], fix[i]
        nf = f[..., 4][..., None]
        r, w, y = v[..., jv + 2][..., None], f[..., jf + 1][..., None], f[..., jf + 3][..., None]
        z, z_w, z_y, z_v = (f[..., fb + k * k + j * k:fb + k * k + (j + 1) * k] for j in range(4))
        zz = zz + wi * (f[..., fb:fb + k * k].reshape(*f.shape[:-1], k, k)
                        - z[..., :, None] * z[..., None, :] / nf[..., None])
        zr = v[..., vb:vb + k] - z * r / nf
        zw = z_w - z * w / nf
        bshape = np.broadcast_shapes(zr.shape[:-1], zw.shape[:-1])
        zx_i = np.empty((*bshape, k, 2), dtype=np.float64)
        zx_i[..., 0] = zr
        zx_i[..., 1] = zw
        zx = zx + wi * zx_i
        zy = zy + wi * (z_y - z * y / nf)
        zv = zv + wi * (z_v - z * f[..., jf + 6][..., None] / nf)
    if speed:
        m = _axis_sums(var, fix, flights, axis, weights) if m_pre is None else m_pre
        scaled = zv / m["vv"][..., None]
        zz = zz - scaled[..., :, None] * zv[..., None, :]
        rv, wv = m["rv"], m["wv"]
        b_xv = np.broadcast_shapes(rv.shape, wv.shape)
        xv = np.empty((*b_xv, 2), dtype=np.float64)
        xv[..., 0] = rv
        xv[..., 1] = wv
        zx = zx - scaled[..., :, None] * xv[..., None, :]
        zy = zy - scaled * m["vy"][..., None]
    return zz, zx, zy


def _solve_m(m: np.ndarray, rhs: np.ndarray) -> np.ndarray:
    """m^-1 rhs over the leading dimensions; a pseudo-inverse where m is singular."""
    try:
        return np.linalg.solve(m, rhs)
    except np.linalg.LinAlgError:
        return np.linalg.pinv(m) @ rhs


def _two_stage(zz: np.ndarray, zx: np.ndarray, zy: np.ndarray
               ) -> tuple[np.ndarray, np.ndarray]:
    """Two-stage least squares from the instrument sums: the coefficients (..., 2) and the
    residual's sum of squares projected on the instruments (...)."""
    k = zz.shape[-1]
    batch = np.broadcast_shapes(zz.shape[:-2], zx.shape[:-2], zy.shape[:-1])
    zz = np.broadcast_to(zz, (*batch, k, k))
    zx = np.broadcast_to(zx, (*batch, k, 2))
    zy = np.broadcast_to(zy, (*batch, k))
    solved = _solve_m(zz, np.concatenate([zx, zy[..., None]], axis=-1))  # Z'Z^-1 (Z'X, Z'y)
    gram = np.einsum("...ki,...kj->...ij", zx, solved[..., :2])
    rhs = np.einsum("...ki,...k->...i", zx, solved[..., 2])
    beta = _solve_m(gram, rhs[..., None])[..., 0]
    q = (np.einsum("...k,...k->...", zy, solved[..., 2])
         - np.einsum("...i,...i->...", rhs, beta))
    return beta, q


def _solve(var: list[np.ndarray], fix: list[np.ndarray], rot: list[bool],
           iv: Sequence[bool] = (False, False, False), k: int = 0,
           speed: Sequence[bool] = (False, False, False),
           flight_weights: Sequence[Mapping[str, float]] | None = None) -> dict:
    """The inner solve from per-flight sums (leading dimensions broadcast: resamples, stencil
    points): coefficients, residual and total sums of squares, trims. Each rotational axis is
    least squares, or with iv[axis] two-stage least squares on its k instruments; then `q_ch`
    is the residual's sum of squares projected on the instruments, and the outer parameters
    minimise q_ch / ssr_ch on that channel (_Problem.cost). speed[axis]: with its body velocity
    as a further regressor (and its own instrument), else that coefficient is 0."""
    out: dict = {}
    wz = [1.0 if flight_weights is None else float(flight_weights[i]["z"])
          for i in range(len(var))]
    # f_z = th R0 + mz w_z, th = -thrust per kg, mz = -mu_z
    a00 = sum(w * v[..., 0] for w, v in zip(wz, var, strict=True))
    a01 = sum(w * v[..., 1] for w, v in zip(wz, var, strict=True))
    a11 = sum(w * f[..., 0] for w, f in zip(wz, fix, strict=True))
    h0 = sum(w * v[..., 2] for w, v in zip(wz, var, strict=True))
    h1 = sum(w * f[..., 1] for w, f in zip(wz, fix, strict=True))
    yy = sum(w * f[..., 2] for w, f in zip(wz, fix, strict=True))
    n = sum(w * f[..., 4] for w, f in zip(wz, fix, strict=True))
    sy = sum(w * f[..., 3] for w, f in zip(wz, fix, strict=True))
    with np.errstate(divide="ignore", invalid="ignore"):
        det = a00 * a11 - a01 * a01
        b0 = (h0 * a11 - h1 * a01) / det
        b1 = (a00 * h1 - a01 * h0) / det
        out["sst_z"] = yy - sy * sy / n
    out["thrust_per_kg"], out["mu_z"] = -b0, -b1
    out["ssr_z"] = yy - h0 * b0 - h1 * b1
    out["n_z"] = n
    flights = [i for i, r in enumerate(rot) if r]
    if not flights:
        return out
    for axis, ch in enumerate(CHANNELS[1:]):
        jv, jf = _VZ + _VR * axis, _FZ + _FR * axis
        name = "xyz"[axis]
        w_ax = ([1.0] * len(flights) if flight_weights is None
                else [float(flight_weights[i][ch]) for i in flights])
        if not any(w > 0.0 for w in w_ax):
            w_ax = [1.0] * len(flights)
        with np.errstate(divide="ignore", invalid="ignore"):
            whole = _axis_sums(var, fix, flights, axis, w_ax)
            m = _without_velocity(whole) if speed[axis] else whole
            if iv[axis]:
                beta, out[f"q_{ch}"] = _two_stage(
                    *_iv_sums(var, fix, flights, axis, k, speed[axis], w_ax, m_pre=whole))
                c0, c1 = beta[..., 0], beta[..., 1]
            else:
                det = m["rr"] * m["ww"] - m["rw"] * m["rw"]
                c0 = (m["ry"] * m["ww"] - m["wy"] * m["rw"]) / det
                c1 = (m["rr"] * m["wy"] - m["rw"] * m["ry"]) / det
            # what is left along the velocity (0 when the term is not fitted)
            cv = ((whole["vy"] - c0 * whole["rv"] - c1 * whole["wv"]) / whole["vv"]
                  if speed[axis] else np.zeros_like(c0))
            n_all = sum(w * fix[i][..., 4] for w, i in zip(w_ax, flights, strict=True) if w > 0.0)
            y_all = sum(w * fix[i][..., jf + 3] for w, i in zip(w_ax, flights, strict=True)
                        if w > 0.0)
            yy_all = sum(w * fix[i][..., jf + 4] for w, i in zip(w_ax, flights, strict=True)
                         if w > 0.0)
            out[f"sst_{ch}"] = yy_all - y_all * y_all / n_all
            out[f"trim_{axis}"] = [
                (fix[i][..., jf + 3] - c0 * var[i][..., jv + 2] - c1 * fix[i][..., jf + 1]
                 - cv * fix[i][..., jf + 6]) / fix[i][..., 4] for i in flights]
        out[f"eff_{name}"], out[f"damp_{name}"] = c0, -c1
        if axis < 2:
            out[f"speed_{name}"] = cv
        out[f"ssr_{ch}"] = (m["yy"] - 2.0 * (m["ry"] * c0 + m["wy"] * c1) + c0 * c0 * m["rr"]
                            + 2.0 * c0 * c1 * m["rw"] + c1 * c1 * m["ww"])
        out[f"n_{ch}"] = n_all
    return out


# --- all flights ---------------------------------------------------------------------------


def _flight_channel_weights(flights: Sequence[_Flight], thr_mdl_fac: float = 0.0
                            ) -> list[dict[str, float]]:
    """Per-flight, per-channel continuous-time and excitation weights for multi-flight fits.

    Single-flight fits return 1.0 on every channel (bit-for-bit invariant). For multi-flight fits:
    1. Normalizes by each flight's median sample period dt_j so higher logging rates do not
       over-weight a flight per second of data.
    2. Gates out flights that do not meaningfully excite a channel (single-flight explained
       acceleration variance < EXCITATION_MIN_POWER_RATIO of the best flight, when the best
       flight has R^2 > EXCITATION_MIN_BEST_R2).
    """
    nf = len(flights)
    if nf <= 1:
        return [{ch: 1.0 for ch in CHANNELS} for _ in range(nf)]
    dts = [float(np.median(np.diff(f.t))) if f.n > 1 else 0.004 for f in flights]
    dt_ref = float(np.median(dts))
    probes = ((0.01, 0.02), (0.03, 0.03), (0.06, 0.01))
    exp_var = [{ch: 0.0 for ch in CHANNELS} for _ in range(nf)]
    best_r2 = [{ch: 0.0 for ch in CHANNELS} for _ in range(nf)]
    rate_var = [{ch: 0.0 for ch in CHANNELS} for _ in range(nf)]
    for fi, f in enumerate(flights):
        var_y = {
            "z": float(np.var(f.f_z)),
            "x": float(np.var(f.wdot[0])) if f.dynamic else 0.0,
            "y": float(np.var(f.wdot[1])) if f.dynamic else 0.0,
            "yaw": float(np.var(f.wdot[2])) if f.dynamic else 0.0,
        }
        if f.dynamic:
            rate_var[fi]["x"] = float(np.var(f.w[0]))
            rate_var[fi]["y"] = float(np.var(f.w[1]))
            rate_var[fi]["yaw"] = float(np.var(f.w[2]))
        fix_sum = [f.fixed.sum(axis=0)]
        for td, tm in probes:
            pj = f.parts(td, tm, 0.0).sum(axis=0)
            sol = _solve([_combine(pj, thr_mdl_fac)], fix_sum, [f.dynamic],
                         (False, False, False), 0, (False, False, False))
            for ch in CHANNELS:
                if ch != "z" and not f.dynamic:
                    continue
                ssr = max(float(sol[f"ssr_{ch}"]), 1e-12)
                sst = max(float(sol[f"sst_{ch}"]), 1e-12)
                r2 = max(0.0, 1.0 - ssr / sst)
                if r2 > best_r2[fi][ch]:
                    best_r2[fi][ch] = r2
                    exp_var[fi][ch] = r2 * var_y[ch]

    out = [{ch: 0.0 for ch in CHANNELS} for _ in range(nf)]
    for ch in CHANNELS:
        active_candidates = [fi for fi, f in enumerate(flights) if ch == "z" or f.dynamic]
        if not active_candidates:
            continue
        max_ev = max(exp_var[fi][ch] for fi in active_candidates)
        max_r2 = max(best_r2[fi][ch] for fi in active_candidates)
        max_rw = max(rate_var[fi][ch] for fi in active_candidates)
        for fi in active_candidates:
            dt_w = dts[fi] / dt_ref
            # Never gate out flights on the thrust ("z") channel: it has no closed-loop gyro
            # noise bias, and steady/hover flights anchor hover thrust when another flight
            # performs extreme vertical drops.
            low_power = (ch != "z" and max_ev > 0.0 and max_r2 > EXCITATION_MIN_BEST_R2
                         and exp_var[fi][ch] < EXCITATION_MIN_POWER_RATIO * max_ev)
            low_rate = (ch != "z" and max_rw > 0.0
                        and rate_var[fi][ch] < EXCITATION_MIN_RATE_VAR_RATIO * max_rw)
            if low_power or low_rate:
                out[fi][ch] = 0.0
            else:
                out[fi][ch] = dt_w
        nz = [out[fi][ch] for fi in active_candidates if out[fi][ch] > 0.0]
        if nz:
            mean_w = sum(nz) / len(nz)
            for fi in active_candidates:
                if out[fi][ch] > 0.0:
                    out[fi][ch] /= mean_w
    return out


class _Problem:
    def __init__(self, flights: Sequence[tuple[ModelSamples, RotorGeometry]],
                 fit_rate_hz: float = FIT_RATE_HZ,
                 esc_motor: EscMotorId | None = None,
                 rpm_mode: bool = False):
        self.flights: list[_Flight] = []
        self.esc_motor = esc_motor
        self.rpm_mode = bool(rpm_mode and esc_motor is not None and esc_motor.omega_max_rad_s > 0.0)
        rpm_om = esc_motor.omega_max_rad_s if self.rpm_mode and esc_motor is not None else None
        offset = 0
        for s, g in flights:
            f = _Flight(s, g, offset, fit_rate_hz, bool(INSTRUMENTS and s.dynamic
                                                        and s.w_sp is not None),
                        rpm_omega_max=rpm_om)
            if f.n == 0:
                raise ValueError(f"no stretch of at least {MIN_STRETCH_S:g} s to fit")
            self.flights.append(f)
            offset = int(f.block_ids[-1]) + 1
        self.n_blocks = offset
        self.rot = [f.dynamic for f in self.flights]
        self.rotational = any(self.rot)
        self.channels = ["z", *(CHANNELS[1:] if self.rotational else ())]
        self.fixed_total = [f.fixed.sum(axis=0) for f in self.flights]
        self.k_iv = max(f.k_iv for f in self.flights)
        thr_mdl_fac = float(flights[0][0].thr_mdl_fac)
        self.flight_weights = _flight_channel_weights(self.flights, thr_mdl_fac)
        # Per-axis instrument availability: every active flight on an axis must carry setpoints.
        self.instrumented_axes = tuple(
            bool(INSTRUMENTS and self.rotational and self.k_iv > 0
                 and all(self.flights[i].z is not None
                         for i in self._active_flights(ch)))
            for ch in CHANNELS[1:]
        )
        self.instrumented = any(self.instrumented_axes)
        self.iv = (False, False, False)  # the axes solved by two-stage least squares
        # the total lag tau_d + tau_m is held at, and the thrust channel's outer optimum it
        # comes from (None: fitted, _anchor_lag)
        self.thrust_lag: float | None = None
        self.thrust_x: np.ndarray | None = None
        self.joint_lag: float | None = None  # the total lag all the channels fit without that
        # Optional per-flight delay offsets relative to x[0] (None: shared tau_d)
        self.tau_d_offsets: list[float] | None = None
        # Optional asymmetric spin-down offset tau_m_down - tau_m_up (None: symmetric)
        self.tau_m_down_offset: float | None = None
        # the axes whose speed stability is fitted, and why not for roll and pitch otherwise
        self.speed_held: dict[str, str] = {}
        self.hold_speed(self._speed_held())
        self._fparts: list[dict[tuple[float, float, float, float | None], np.ndarray]] = [
            {} for _ in self.flights
        ]
        self._ftotals: list[dict[tuple[float, float, float, float | None], np.ndarray]] = [
            {} for _ in self.flights
        ]
        self._w_fix_ref: np.ndarray | None = None
        self._w_fix_val: list[np.ndarray] | None = None

    def _active_flights(self, ch: str) -> list[int]:
        if ch == "z":
            active = [i for i in range(len(self.flights)) if self.flight_weights[i]["z"] > 0.0]
            return active or list(range(len(self.flights)))
        dyn = [i for i, r in enumerate(self.rot) if r]
        active = [i for i in dyn if self.flight_weights[i][ch] > 0.0]
        return active or dyn

    def hold_speed(self, why: dict[str, str]) -> None:
        """Hold these speed stabilities at 0 from here on, with the reasons."""
        self.speed_held = {**self.speed_held, **why}
        self.speed = tuple(
            self.rotational and key not in self.speed_held for key in SPEED) + (False,)

    def _speed_held(self) -> dict[str, str]:
        """Roll's and pitch's speed stability -> why it is held at 0, where it is."""
        dynamic = [f for f in self.flights if f.dynamic]
        if not all(f.has_velocity for f in dynamic):
            return dict.fromkeys(SPEED, (
                "not determined, held at 0: fitted for multicopters only, as a VTOL's wing and "
                "tail give moments with the speed that are not the rotors'"))
        out = {}
        for key, across, rms in zip(SPEED, ("sideways", "forward"), self.speed_rms(),
                                    strict=True):
            if rms < SPEED_MIN_M_S:
                out[key] = (f"not determined, held at 0: the {across} speed varies by only "
                            f"{rms:.2f} m/s (RMS), {SPEED_MIN_M_S:g} needed; fly {across} and "
                            "back at several m/s")
        return out

    def speed_rms(self) -> list[float]:
        """m/s, for roll and pitch: the RMS of the speed across about each flight's mean."""
        out = []
        for i, ch in enumerate(CHANNELS[1:3]):
            active = self._active_flights(ch)
            denom = max(sum(self.flight_weights[fi][ch] * self.flights[fi].n
                            for fi in active), 1e-12)
            num = sum(self.flight_weights[fi][ch] * self.flights[fi].n
                      * float(np.var(self.flights[fi].v[i])) for fi in active)
            out.append(math.sqrt(num / denom))
        return out

    def speed_floor(self) -> list[float]:
        """The speed stability that what the model leaves out can pass for (SPEED_UNMODELLED)."""
        return [SPEED_UNMODELLED / max(rms, 1e-9) for rms in self.speed_rms()]

    def _flight_parts(self, i: int, td: float, tm: float, c: float,
                      tm_down: float | None = None) -> np.ndarray:
        tmd = None if tm_down is None else float(tm_down)
        key = (float(td), float(tm), float(c), tmd)
        hit = self._fparts[i].get(key)
        if hit is None:
            hit = self._fparts[i][key] = self.flights[i].parts(*key)
        return hit

    def _flight_total(self, i: int, td: float, tm: float, c: float,
                      tm_down: float | None = None) -> np.ndarray:
        tmd = None if tm_down is None else float(tm_down)
        key = (float(td), float(tm), float(c), tmd)
        hit = self._ftotals[i].get(key)
        if hit is None:
            hit = self._ftotals[i][key] = self._flight_parts(i, *key).sum(axis=0)
        return hit

    def _tm_down(self, tm: float) -> float | None:
        if self.tau_m_down_offset is None:
            return None
        lo_m, hi_m = BOUNDS["tau_m"]
        return min(max(tm + self.tau_m_down_offset, lo_m), hi_m)

    def parts(self, x) -> list[np.ndarray]:
        """Per flight, (B, _NPART) block sums at the outer point x (its a is not used)."""
        td, tm, c = float(x[0]), float(x[1]), float(x[3])
        lo_d, hi_d = BOUNDS["tau_d"]
        tmd = self._tm_down(tm)
        return [
            self._flight_parts(
                i,
                td if self.tau_d_offsets is None
                else min(max(td + self.tau_d_offsets[i], lo_d), hi_d),
                tm, c, tmd,
            )
            for i in range(len(self.flights))
        ]

    def totals(self, x) -> list[np.ndarray]:
        td, tm, c = float(x[0]), float(x[1]), float(x[3])
        lo_d, hi_d = BOUNDS["tau_d"]
        tmd = self._tm_down(tm)
        return [
            self._flight_total(
                i,
                td if self.tau_d_offsets is None
                else min(max(td + self.tau_d_offsets[i], lo_d), hi_d),
                tm, c, tmd,
            )
            for i in range(len(self.flights))
        ]

    def totals_for(self, tds: Sequence[float], tm: float, c: float) -> list[np.ndarray]:
        return [self._flight_total(i, tds[i], tm, c) for i in range(len(self.flights))]

    def solve(self, x, a=None) -> dict:
        """The inner solve with all samples at x (a: x's, or any array of them)."""
        a = x[_A] if a is None else a
        var = [_combine(t, a) for t in self.totals(x)]
        return self.inner(var, self.fixed_total)

    def solve_per_flight_delay(self, tds: Sequence[float], tm: float, a, c: float) -> dict:
        var = [_combine(t, a) for t in self.totals_for(tds, tm, c)]
        return self.inner(var, self.fixed_total)

    def inner(self, var: list[np.ndarray], fix: list[np.ndarray]) -> dict:
        return _solve(var, fix, self.rot, self.iv, self.k_iv, self.speed, self.flight_weights)

    def shared(self, var: list[np.ndarray], fix: list[np.ndarray], share=None) -> dict:
        """The inner solve with `share[axis]` of roll's and pitch's speed stability kept (a
        number, or one per resample): the coefficients that far between those without the terms
        and with them. The residual sums, which the outer search minimises, stay those with the
        terms whole. None: whole."""
        sol = self.inner(var, fix)
        if share is None or not any(self.speed):
            return sol
        without = _solve(var, fix, self.rot, self.iv, self.k_iv,
                         flight_weights=self.flight_weights)
        for axis in range(len(SPEED)):
            if self.speed[axis]:
                s, name = share[axis], "xyz"[axis]
                for key in (f"eff_{name}", f"damp_{name}", f"speed_{name}"):
                    sol[key] = without[key] + s * (sol[key] - without[key])
                sol[f"trim_{axis}"] = [b + s * (w - b) for w, b in zip(
                    sol[f"trim_{axis}"], without[f"trim_{axis}"], strict=True)]
        return sol

    def residual(self, x, sol: dict, axis: int) -> float:
        """The residual sum of squares at x of roll's or pitch's coefficients in `sol`."""
        var = [_combine(t, x[_A]) for t in self.totals(x)]
        ch = CHANNELS[1 + axis]
        flights = [i for i, r in enumerate(self.rot) if r]
        w_ax = [float(self.flight_weights[i][ch]) for i in flights]
        if not any(w > 0.0 for w in w_ax):
            w_ax = [1.0] * len(flights)
        m = _axis_sums(var, self.fixed_total, flights, axis, w_ax)
        e, d, v = (float(sol[f"{k}_{'xyz'[axis]}"]) for k in ("eff", "damp", "speed"))
        return float(m["yy"] - 2.0 * (e * m["ry"] - d * m["wy"] + v * m["vy"])
                     + e * e * m["rr"] + d * d * m["ww"] + v * v * m["vv"]
                     + 2.0 * (e * v * m["rv"] - e * d * m["rw"] - d * v * m["wv"]))

    def weighted(self, x, weights: np.ndarray) -> tuple[list[np.ndarray], list[np.ndarray]]:
        """Per flight, the parts' and the fixed sums of (r, n_blocks) block-weighted
        resamples at x."""
        parts = [weights[:, f.block_ids] @ p
                 for f, p in zip(self.flights, self.parts(x), strict=True)]
        if weights is not self._w_fix_ref or self._w_fix_val is None:
            self._w_fix_ref = weights
            self._w_fix_val = [weights[:, f.block_ids] @ f.fixed for f in self.flights]
        return parts, self._w_fix_val

    def cost(self, sol: dict) -> np.ndarray:
        """Per fitted channel, the log residual sum of squares (least squares) or the residual's
        projection on the instruments over its residual sum of squares (instruments), summed."""
        total = 0.0
        with np.errstate(divide="ignore", invalid="ignore"):
            for ch in self.channels:
                ssr = np.maximum(sol[f"ssr_{ch}"], 1e-300)
                total = total + (sol[f"q_{ch}"] / ssr if f"q_{ch}" in sol else np.log(ssr))
        return np.asarray(total)

    def _canonical_stats(self, x, speed: Sequence[bool] | None = None
                         ) -> dict[str, tuple[float, float]]:
        """Per instrumented rotational channel, (smallest squared canonical correlation rho^2,
        effective sample count n_eff)."""
        if not (self.instrumented and self.k_iv):
            return {}
        speed = self.speed if speed is None else speed
        var = [_combine(t, x[_A]) for t in self.totals(x)]
        k = self.k_iv
        out: dict[str, tuple[float, float]] = {}
        for axis, ch in enumerate(CHANNELS[1:]):
            if not self.instrumented_axes[axis]:
                continue
            active = self._active_flights(ch)
            w_ax = [float(self.flight_weights[i][ch]) for i in active]
            seconds = sum(self.flights[i].n * float(np.median(np.diff(self.flights[i].t)))
                          for i in active if self.flights[i].n > 1)
            n_eff = 2.0 * FIT_BAND_HZ * seconds
            zz, zx, _ = _iv_sums(var, self.fixed_total, active, axis, k, speed[axis], w_ax)
            m = _axis_sums(var, self.fixed_total, active, axis, w_ax)
            m = _without_velocity(m) if speed[axis] else m
            sxx = np.array([[m["rr"], m["rw"]], [m["rw"], m["ww"]]])
            try:  # (a setpoint that never moves leaves Z'Z singular: no strength at all)
                xx = zx.T @ np.linalg.solve(zz, zx)  # X'P_Z X
                rho2 = float(np.min(np.linalg.eigvals(np.linalg.solve(sxx, xx)).real))
            except np.linalg.LinAlgError:
                rho2 = 0.0
            rho2 = min(max(rho2, 0.0), 1.0 - 1e-12) if math.isfinite(rho2) else 0.0
            out[ch] = (rho2, n_eff)
        return out

    def first_stage(self, x, speed: Sequence[bool] | None = None) -> dict[str, float]:
        """Per rotational channel, the instruments' first-stage F at x: the Cragg-Donald
        statistic (the smallest squared canonical correlation between the two regressors and
        the k instruments, per-flight means out and the body velocity where it is fitted, as
        an F) on the effective sample count
        2 FIT_BAND_HZ times the seconds fitted (the band's independent samples)."""
        k = self.k_iv
        return {
            ch: (n_eff - k - 1.0) / k * rho2 / (1.0 - rho2)
            for ch, (rho2, n_eff) in self._canonical_stats(x, speed).items()
        }

    def first_stage_rho2(self, x, speed: Sequence[bool] | None = None) -> dict[str, float]:
        """Per rotational channel, the smallest squared canonical correlation rho^2 in [0, 1)."""
        return {ch: rho2 for ch, (rho2, _) in self._canonical_stats(x, speed).items()}

    def best_a(self, x) -> float:
        """The thrust curve a minimising the cost at x's (tau_d, tau_m, c)."""
        a_opt, _ = _minimize_a_vec(lambda a_arr: self.cost(self.solve(x, a_arr)))
        return a_opt


def _minimize_a_vec(eval_vec) -> tuple[float, float]:
    """Minimise 1D smooth objective over ``BOUNDS['a']`` in 2 vectorized passes + quad polish."""
    lo, hi = BOUNDS["a"]
    for n_pts in (11, 9):
        grid = np.linspace(lo, hi, n_pts, dtype=np.float64)
        vals = np.asarray(eval_vec(grid), dtype=np.float64)
        safe = np.where(np.isfinite(vals), vals, 1e300)
        k = int(np.argmin(safe))
        lo = float(grid[max(0, k - 1)])
        hi = float(grid[min(n_pts - 1, k + 1)])
    # Quadratic interpolation on final ~0.025 bracket + 1 fine 7-pt polish (< 1e-5 exact)
    g3 = np.array([lo, 0.5 * (lo + hi), hi], dtype=np.float64)
    v3 = np.where(np.isfinite(vals := np.asarray(eval_vec(g3), float)), vals, 1e300)
    best_a = float(g3[int(np.argmin(v3))])
    best_c = float(np.min(v3))
    denom = float(v3[0] - 2.0 * v3[1] + v3[2])
    if denom > 1e-15:
        dx = 0.5 * (hi - lo) * 0.5 * float(v3[0] - v3[2]) / denom
        cand = float(np.clip(g3[1] + dx, lo, hi))
        c_cand = float(eval_vec(np.array([cand], dtype=np.float64))[0])
        if math.isfinite(c_cand) and c_cand < best_c:
            best_a, best_c = cand, c_cand
    return best_a, best_c


# --- the outer search --------------------------------------------------------------------------


def _clip(x: np.ndarray) -> np.ndarray:
    lo = np.array([BOUNDS[k][0] for k in _OUTER])
    hi = np.array([BOUNDS[k][1] for k in _OUTER])
    return np.clip(x, lo, hi)


def _outer_fit(p: _Problem, x0: np.ndarray, free: list[int],
               near: Sequence[np.ndarray] = ()) -> np.ndarray:
    """The outer point minimising the cost over the free dimensions of x0: a profiled out
    exactly, the others by Nelder-Mead from a coarse grid's best, or from the best of `near`
    (optima of nearly the same problem) when that is better. The simplex is as wide from there: the
    cost has kinks in tau_d, and a fifth of it stayed at the one it started from. With the total
    lag held (`p.thrust_lag`) tau_d is what tau_m leaves of it, and not searched."""
    fit_a = _A in free
    total = p.thrust_lag if 0 in free and 1 in free else None
    heavy = [i for i in free if i != _A and not (i == 0 and total is not None)]

    def point(z: np.ndarray) -> np.ndarray:
        x = x0.copy()
        x[heavy] = z * scale
        if total is not None:
            x[1] = min(max(x[1], total - BOUNDS["tau_d"][1]), total)
            x[0] = total - x[1]
        x = _clip(x)
        if fit_a:
            x[_A] = p.best_a(x)
        return x

    def cost(z: np.ndarray) -> float:
        value = float(p.cost(p.solve(point(z))))
        return value if np.isfinite(value) else 1e300

    scale = np.array([_SCALE[_OUTER[i]] for i in heavy])
    if not heavy:
        return point(np.zeros(0))
    lo_z = np.array([BOUNDS[_OUTER[i]][0] for i in heavy]) / scale
    hi_z = np.array([BOUNDS[_OUTER[i]][1] for i in heavy]) / scale
    bounds = list(zip(lo_z, hi_z, strict=True))
    best, best_cost = None, math.inf
    for grid_point in itertools.product(*(_GRID[_OUTER[i]] for i in heavy)):
        z = np.asarray(grid_point) / scale
        value = cost(z)
        if value < best_cost:
            best, best_cost = z, value
    grid_best = best
    steps = np.array([0.5 * (_GRID[_OUTER[i]][1] - _GRID[_OUTER[i]][0]) for i in heavy]) / scale
    from_near = False
    for x in near:
        value = cost(x[heavy] / scale)
        if value < best_cost:
            best, best_cost, from_near = x[heavy] / scale, value, True
    simplex = np.clip(np.vstack([best, best + np.diag(steps)]), lo_z, hi_z)
    res = minimize(cost, best, method="Nelder-Mead", bounds=bounds, options={
        "initial_simplex": simplex, "xatol": _XATOL, "fatol": _FATOL,
        "maxiter": 300 * len(heavy)})
    z_opt, c_opt = np.clip(np.asarray(res.x), lo_z, hi_z), float(res.fun)
    # When a warm start from `near` (e.g. a no-speed fit trapped at tau_m = 0) beat the
    # unoptimized coarse grid, also optimize from the coarse-grid basin if it sits elsewhere
    # and keep the strictly lower-cost minimum so `near` can never trap the search.
    if from_near and grid_best is not None and float(np.linalg.norm(best - grid_best)) > 0.25:
        grid_simplex = np.clip(np.vstack([grid_best, grid_best + np.diag(steps)]), lo_z, hi_z)
        res_g = minimize(cost, grid_best, method="Nelder-Mead", bounds=bounds, options={
            "initial_simplex": grid_simplex, "xatol": _XATOL, "fatol": _FATOL,
            "maxiter": 300 * len(heavy)})
        if float(res_g.fun) < c_opt:
            z_opt, c_opt = np.clip(np.asarray(res_g.x), lo_z, hi_z), float(res_g.fun)
            from_near = False
    # Boundary-escape polish: if Nelder-Mead ended at or inside the flat zone near a bound
    # (e.g. tau_m near 0 where exp(-dt / tau_m) is flat), restart once with an inward simplex.
    # For (tau_d, tau_m), step along the constant-lag diagonal so the new vertex stays in the
    # valley instead of climbing the total-lag wall.
    near_lo = z_opt <= lo_z + 0.05
    near_hi = z_opt >= hi_z - 0.05
    if np.any(near_lo | near_hi) and not from_near:  # its first simplex was one from there
        delta = np.maximum(0.5 * steps, 0.5)
        dirs = np.where(near_hi, -delta, np.where(near_lo, delta, 0.25 * np.maximum(steps, 1.0)))
        polish_simplex = np.vstack([z_opt, z_opt + np.diag(dirs)])
        if 0 in heavy and 1 in heavy:
            j_d, j_m = heavy.index(0), heavy.index(1)
            if near_lo[j_m] and z_opt[j_d] > lo_z[j_d] + 0.05:
                shift_s = min(0.5 * z_opt[j_d] * scale[j_d], 0.01)
                polish_simplex[1 + j_m, j_m] = z_opt[j_m] + shift_s / scale[j_m]
                polish_simplex[1 + j_m, j_d] = z_opt[j_d] - shift_s / scale[j_d]
            elif near_lo[j_d] and z_opt[j_m] > lo_z[j_m] + 0.05:
                shift_s = min(0.5 * z_opt[j_m] * scale[j_m], 0.01)
                polish_simplex[1 + j_d, j_d] = z_opt[j_d] + shift_s / scale[j_d]
                polish_simplex[1 + j_d, j_m] = z_opt[j_m] - shift_s / scale[j_m]
        polish_simplex = np.clip(polish_simplex, lo_z, hi_z)
        res2 = minimize(cost, z_opt, method="Nelder-Mead", bounds=bounds, options={
            "initial_simplex": polish_simplex, "xatol": _XATOL, "fatol": _FATOL,
            "maxiter": 300 * len(heavy)})
        if float(res2.fun) < c_opt:
            z_opt = np.clip(np.asarray(res2.x), lo_z, hi_z)
    out = point(z_opt)
    # Snap any coordinate sitting within solver tolerance of a bound to the exact bound so
    # values[k] always agrees with boundary-clamped intervals and at_bound[k].
    for i in heavy:
        lo_b, hi_b = BOUNDS[_OUTER[i]]
        if out[i] <= lo_b + 1e-9:
            out[i] = lo_b
        elif out[i] >= hi_b - 1e-9:
            out[i] = hi_b
    # Any tau_m inside _lag's _NO_LAG dead zone (dt / tau_m > _NO_LAG) is bit-for-bit identical
    # to tau_m = 0; canonicalize to exact 0 so it matches the lower bound and its interval.
    if 1 in heavy and out[1] > 0.0:
        dt_min = min((float(np.min(np.diff(f.t))) for f in p.flights if f.n > 1), default=0.0)
        if dt_min > 0.0 and dt_min / out[1] > _NO_LAG:
            out[1] = 0.0
    return out


# --- the bootstrap -------------------------------------------------------------------------


def _resample_weights(p: _Problem, count: int, rng: np.random.Generator) -> np.ndarray:
    """(count, n_blocks) block counts: each stretch rebuilt from as many of its own blocks,
    drawn with replacement."""
    w = np.zeros((count, p.n_blocks))
    rows = np.arange(count)[:, None]
    for f in p.flights:
        for blocks in f.groups:
            picks = rng.integers(0, len(blocks), size=(count, len(blocks)))
            np.add.at(w, (np.broadcast_to(rows, picks.shape), blocks[picks]), 1.0)
    return w


def _stencil(center: np.ndarray, step: np.ndarray, free: list[int]
             ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """3-level factorial points about center (shifted inside the bounds): the outer points,
    their coordinates in steps from the center, and each free dimension's lowest level."""
    first = np.empty(len(free))
    for j, i in enumerate(free):
        lo, hi = BOUNDS[_OUTER[i]]
        first[j] = (min(max(center[i] - step[j], lo), hi - 2.0 * step[j]) - center[i]) / step[j]
    s = np.array(list(itertools.product(*(f + np.arange(3.0) for f in first))))
    xs = np.repeat(center[None, :], len(s), axis=0)
    xs[:, free] = center[free] + s * step
    return xs, s, first


def _basis(s: np.ndarray) -> np.ndarray:
    """Quadratic basis [1, s_i, s_i s_j (i <= j)] of (m, d) points."""
    d = s.shape[1]
    cols = [np.ones(len(s))] + [s[:, i] for i in range(d)]
    cols += [s[:, i] * s[:, j] for i in range(d) for j in range(i, d)]
    return np.stack(cols, axis=1)


def _quadratic_minimum(coef: np.ndarray, d: int, lo: np.ndarray, hi: np.ndarray
                       ) -> np.ndarray:
    """The minimum within [lo, hi] of the quadratic with basis coefficients coef."""
    g = coef[1:1 + d]
    h = np.zeros((d, d))
    k = 1 + d
    for i in range(d):
        for j in range(i, d):
            h[i, j] = h[j, i] = coef[k] * (2.0 if i == j else 1.0)
            k += 1
    if np.all(np.linalg.eigvalsh(h) > 0.0):
        s = np.linalg.solve(h, -g)
        if np.all(s >= lo) and np.all(s <= hi):
            return s
    res = minimize(lambda s: float(g @ s + 0.5 * s @ h @ s), np.clip(np.zeros(d), lo, hi),
                   jac=lambda s: g + h @ s, method="L-BFGS-B",
                   bounds=list(zip(lo, hi, strict=True)))
    return np.asarray(res.x)


def _bootstrap(p: _Problem, x_star: np.ndarray, free: list[int], weights: np.ndarray,
               keys: list[str], share: np.ndarray | None = None,
               total: np.ndarray | None = None
               ) -> tuple[dict[str, np.ndarray], dict[str, tuple[bool, bool]]]:
    """(count,) draws of the free outer parameters and the linear coefficients `keys`, one
    per resample; and the outer parameters whose resample optima the search's reach cut short
    (more than _AT_REACH of them on the low side, on the high side). `total`: the total lag
    each resample holds (_thrust_lag_draws)."""
    d = len(free)
    if d == 0:
        parts, fixed = p.weighted(x_star, weights)
        sol = p.shared([_combine(q, x_star[_A]) for q in parts], fixed, share)
        return {k: np.asarray(sol[k]) for k in keys}, {}
    step = np.array([_STEP0[_OUTER[i]] for i in free])
    lower = np.array([BOUNDS[_OUTER[i]][0] for i in free])
    upper = np.array([BOUNDS[_OUTER[i]][1] for i in free])
    floor = np.array([_STEP_MIN[_OUTER[i]] for i in free])
    max_step = (upper - lower) / 2.0
    # Near tau_m = 0, exp(-dt / tau_m) is flat to all orders inside tau_m << dt: keep the
    # stencil step out of that dead zone so the lag's curvature is actually resolved.
    dt_max = max((float(np.median(np.diff(f.t))) for f in p.flights if f.n > 1), default=0.0)
    if 1 in free and dt_max > 0.0 and x_star[1] < dt_max:
        j_m = free.index(1)
        floor[j_m] = max(floor[j_m], 0.25 * dt_max)
    for attempt in range(_STENCIL_PASSES):
        step = np.clip(step, floor, max_step)
        xs, s, first = _stencil(x_star, step, free)
        sols = []
        sums: dict[tuple, tuple] = {}
        for x in xs:
            key = (x[0], x[1], x[3])
            if key not in sums:
                sums[key] = p.weighted(x, weights)
            parts, fixed = sums[key]
            sols.append(p.shared([_combine(q, x[_A]) for q in parts], fixed, share))
        costs = np.stack([p.cost(sol) for sol in sols], axis=1)  # (count, m)
        if total is not None:
            costs = costs + _ANCHOR * (xs[:, 0] + xs[:, 1] - total[:, None]) ** 2
        pinv = np.linalg.pinv(_basis(s))  # (q, m)
        # within the bounds and one step beyond the stencil, in steps from the center
        lo_b, hi_b = (lower - x_star[free]) / step, (upper - x_star[free]) / step
        lo, hi = np.maximum(first - 1.0, lo_b), np.minimum(first + 3.0, hi_b)
        ok = np.isfinite(costs).all(axis=1)  # a degenerate resample draws nothing
        if not ok.any():
            nothing = np.full(len(weights), np.nan)
            return {k: nothing for k in [*(_OUTER[i] for i in free), *keys]}, {}
        opt = np.full((len(weights), d), np.nan)
        opt[ok] = [_quadratic_minimum(c, d, lo, hi) for c in costs[ok] @ pinv.T]
        # When tau_m sits on 0 (stencil [0, step, 2*step]), exp(-dt / tau_m) is flat to all
        # orders near 0 and rises super-quadratically, giving a 3-point parabola a fake interior
        # minimum in (0, 0.5) even when c(0) <= c(1) <= c(2). Snap those back to 0 without
        # touching smooth parameters (tau_d, a, c), whose genuine minima can lie in (0, 0.5).
        if 1 in free and x_star[1] <= lower[free.index(1)] + 1e-9:
            j_m = free.index(1)
            opt_ok = opt[ok]
            cand = (opt_ok[:, j_m] > first[j_m]) & (opt_ok[:, j_m] < first[j_m] + 0.5)
            if np.any(cand):
                grid = costs[ok].reshape(-1, *(3,) * d)
                idx = np.clip(np.rint(opt_ok - first).astype(int), 0, 2)
                rows_idx = np.arange(len(opt_ok))
                levels = np.arange(3)[None, :]
                sel = tuple(levels if k == j_m else idx[cand, k][:, None] for k in range(d))
                c_slice = grid[(rows_idx[cand][:, None], *sel)]  # (n_cand, 3)
                monotone = (c_slice[:, 0] <= c_slice[:, 1]) & (c_slice[:, 1] <= c_slice[:, 2])
                if np.any(monotone):
                    opt_ok[np.flatnonzero(cand)[monotone], j_m] = first[j_m]
                    opt[ok] = opt_ok
        low = np.mean((opt[ok] <= lo + 1e-6) & (lo > lo_b), axis=0) > _AT_REACH
        high = np.mean((opt[ok] >= hi - 1e-6) & (hi < hi_b), axis=0) > _AT_REACH
        at_edge = low | high
        can_grow = at_edge & (step < max_step * (1.0 - 1e-9))
        wanted = np.clip(2.0 * opt[ok].std(axis=0) * step, floor, max_step)
        wanted = np.where(at_edge, np.minimum(np.maximum(wanted, 3.0 * step), max_step), wanted)
        settled = np.all((wanted >= step * (1.0 / 3.0 + 1e-6)) & (wanted <= step * (3.0 - 1e-6)))
        if attempt == _STENCIL_PASSES - 1 or (not np.any(can_grow) and settled):
            break
        step = wanted
    basis = _basis(opt)  # (count, q)
    draws = {_OUTER[i]: x_star[i] + opt[:, j] * step[j] for j, i in enumerate(free)}
    for key in keys:
        exact = np.stack([np.asarray(sol[key]) for sol in sols], axis=1)  # (count, m)
        draws[key] = np.einsum("rq,rq->r", exact @ pinv.T, basis)
    cut = {_OUTER[i]: (bool(low[j]), bool(high[j])) for j, i in enumerate(free)
           if low[j] or high[j]}
    return draws, cut


# --- the fit -------------------------------------------------------------------------------


def fit_model(flights: Sequence[tuple[ModelSamples, RotorGeometry]], *,
              bootstrap: int = BOOTSTRAP, seed: int = 0,
              fit_rate_hz: float = FIT_RATE_HZ,
              use_rpm: bool | None = None) -> ModelFit:
    """The model fitted jointly to the flights' samples, with block-bootstrap intervals.
    `fit_rate_hz` is the floor of the rate the fit runs at (see FIT_RATE_HZ).

    When ``use_rpm`` is None (default), automatically identifies motor dynamics directly from
    ``esc_status`` RPM and switches to RPM-driven (``omega^2``) thrust/torque regressors when
    every flight logs finite ``>= 50 Hz`` per-motor RPM with direct ``u -> omega`` R² >= 0.70.
    Pass ``use_rpm=False`` to force command-driven regressors, or ``use_rpm=True`` to require
    RPM-driven regressors.
    """
    if not flights:
        raise ValueError("no flights to fit")
    esc_motor: EscMotorId | None = None
    if use_rpm is not False and all(s.esc_rpm is not None for s, _ in flights):
        esc_motor = identify_motor_from_rpm(
            [s for s, _ in flights], bootstrap=bootstrap, seed=seed
        )
    rpm_ready = (
        esc_motor is not None
        and esc_motor.r2 >= MIN_ESC_RPM_R2
        and esc_motor.omega_max_rad_s > 0.0
        and (use_rpm is True or esc_motor.lag_total >= MIN_ESC_RPM_LAG_S)
        and all(
            s.esc_rpm is not None
            and s.esc_rate_hz >= MIN_ESC_RPM_RATE_HZ
            and np.isfinite(s.esc_rpm).all()
            and float(np.mean(s.esc_rpm > 0.0)) >= 0.98
            for s, _ in flights
        )
    )
    if use_rpm is True and not rpm_ready:
        raise ValueError(
            "RPM-driven fit requested, but flights lack >= 50 Hz finite esc_status RPM "
            "with a valid u -> omega fit"
        )
    rpm_mode = rpm_ready if use_rpm is None else bool(use_rpm)
    p = _Problem(flights, fit_rate_hz, esc_motor=esc_motor, rpm_mode=rpm_mode)
    thr_mdl_fac = float(flights[0][0].thr_mdl_fac)
    _anchor_lag(p, thr_mdl_fac)
    run = (thr_mdl_fac, bootstrap, seed, fit_rate_hz)
    if bootstrap <= 0 or not any(p.speed):
        return _fit_at(p, *run, None, None)
    weights = _resample_weights(p, bootstrap, np.random.default_rng(seed))
    bare = _without_speed(p, thr_mdl_fac)
    fit = _fit_shares(p, *run, weights, bare)
    for i, key in enumerate(SPEED):
        if key not in fit.held or fit.values[key] == 0.0 or _damping_stands(fit, i):
            continue
        damping, before = f"damp_{'xyz'[i]}", (p.speed, p.speed_held)
        lo, hi = fit.intervals[damping]
        p.hold_speed({key: _COSTLY.format(value=fit.values[key], lo=lo, hi=hi)})
        other = _fit_shares(p, *run, weights, bare)
        if _damping_stands(other, i):
            fit = other
            fit.notes[damping] = "; ".join(filter(None, (fit.notes.get(damping), _ALONE.format(
                lo=lo, hi=hi))))
        else:
            p.speed, p.speed_held = before
    return fit


def _damping_stands(fit: ModelFit, axis: int) -> bool:
    """The axis's damping would be graded: positive, and narrow enough for grade C."""
    key = f"damp_{'xyz'[axis]}"
    lo, hi = fit.intervals[key]
    return lo > 0.0 and (hi - lo) / 2.0 <= SPEED_MAX_HALF_WIDTH * fit.values[key]


def _anchor_lag(p: _Problem, thr_mdl_fac: float) -> None:
    """Set `p.thrust_lag` (with `thrust_x` and `joint_lag`): the total lag of the thrust channel
    alone, when a rotational axis is fitted without instruments, the thrust fixes it within
    THRUST_LAG_MAX_WIDTH_S at an R^2 of THRUST_LAG_MIN_R2 with a motor lag above
    THRUST_LAG_MIN_TAU_M_S, and all the channels together fit a lag below its interval,
    THRUST_LAG_MIN_GAP_S or more short; else None. The fit then holds tau_d + tau_m there, and
    all the channels place only its split, which the thrust says little about.

    Least squares reads those axes' lag short: the rate loop feeds the gyro's noise and what the
    model leaves out back into the commands. The vertical acceleration is in no rate loop. A
    thrust lag below the joint one is no sign of that: a motor slower down than up reads so (46 ms
    for the mean of 30 up and 60 down, with 10 of delay), and the joint fit finds its two lags."""
    p.thrust_lag = p.thrust_x = p.joint_lag = None
    if p.rpm_mode or not p.rotational:
        return
    setup = _set_up(p, thr_mdl_fac)
    if all(p.iv):
        return
    x = _thrust_optimum(p, setup)
    if x[1] <= THRUST_LAG_MIN_TAU_M_S:
        return
    sol = p.solve(x)
    if not float(sol["ssr_z"]) <= (1.0 - THRUST_LAG_MIN_R2) * float(sol["sst_z"]):
        return
    total = _thrust_lag_draws(p, x, setup.free, _resample_weights(
        p, THRUST_LAG_RESAMPLES, np.random.default_rng(0)))
    lo, hi = np.percentile(total, INTERVAL_PERCENTILES)
    if hi - lo > THRUST_LAG_MAX_WIDTH_S:
        return
    joint = _outer_fit(p, setup.x0, setup.free, [x])
    joint_lag = float(joint[0] + joint[1])
    thrust_lag = float(x[0] + x[1])
    if joint_lag < lo and thrust_lag - joint_lag >= THRUST_LAG_MIN_GAP_S:
        p.thrust_lag, p.thrust_x, p.joint_lag = thrust_lag, x, joint_lag


def _thrust_optimum(p: _Problem, setup: _Setup) -> np.ndarray:
    """The outer optimum of the thrust channel alone."""
    channels, p.channels = p.channels, ["z"]
    try:
        return _outer_fit(p, setup.x0, setup.free)
    finally:
        p.channels = channels


def _thrust_lag_draws(p: _Problem, x: np.ndarray, free: list[int], weights: np.ndarray
                      ) -> np.ndarray:
    """The thrust channel's total lag per resample, about its optimum x (x's where a resample
    has none)."""
    anchor, channels = p.thrust_lag, p.channels
    p.thrust_lag, p.channels = None, ["z"]
    try:
        draws, _ = _bootstrap(p, x, free, weights, [])
    finally:
        p.thrust_lag, p.channels = anchor, channels
    total = draws["tau_d"] + draws["tau_m"]
    return np.where(np.isfinite(total), total, x[0] + x[1])


def _fit_shares(p: _Problem, thr_mdl_fac: float, bootstrap: int, seed: int, fit_rate_hz: float,
                weights: np.ndarray, bare: np.ndarray) -> ModelFit:
    """fit_model with the share of the speed stabilities of `p.speed` that the flights support
    (_Evidence); `bare` is the outer optimum without any. Holds in `p` the ones left out."""
    known, evidence = [bare], None
    while any(p.speed):
        # at the optimum without the terms first: it is the one wanted when none shows, as on
        # most vehicles
        evidence = _Evidence(p, known[-1], weights)
        p.hold_speed(evidence.unexplained)
        if not evidence.share.any():
            p.hold_speed(evidence.absent)
        elif len(known) > 1 and not evidence.unexplained:
            break
        if any(p.speed):
            setup = _set_up(p, thr_mdl_fac)
            known.append(_outer_fit(p, setup.x0, setup.free, known))
    if not any(p.speed):
        evidence = None
    return _fit_at(p, thr_mdl_fac, bootstrap, seed, fit_rate_hz, evidence,
                   bare if evidence is None else known[-1])


def _without_speed(p: _Problem, thr_mdl_fac: float) -> np.ndarray:
    """The outer optimum of the fit without any speed stability. Leaves `p.iv` as the axes are
    solved with those of `p.speed`."""
    wanted, p.speed = p.speed, (False, False, False)
    setup = _set_up(p, thr_mdl_fac)
    x = _outer_fit(p, setup.x0, setup.free)
    p.speed = wanted
    _set_up(p, thr_mdl_fac)
    return x


class _Evidence:
    """What the flights say of the speed stabilities at the outer point x, and the share of each
    that the fit keeps.

    In doublets the rate and the speed move together, so a moment and the damping beside it are
    uncertain together: kept whole, a moment that is not there costs the damping's precision, and
    left out, one that is there biases it. The share kept is 1 - 1 / z^2 (0 below z = 1), z the
    moment over its uncertainty: the positive-part James-Stein weight, which has no threshold for
    a moment to fall over. The uncertainty is the spread over the resamples and, as those all
    share what the model leaves out, `speed_floor`, which does not average out over the axes
    either. z is the moment's own or both axes' together, whichever is larger. Both moments come
    from one rotor drag at one height, so over the effectiveness (T_max / I) they are equal and
    opposite, and two weak ones that agree are stronger evidence than either. They are not held
    to it: other drag may act on one axis more.

    Each resample takes its own share, so the damping's interval holds the doubt about the moment.
    """

    def __init__(self, p: _Problem, x: np.ndarray, weights: np.ndarray):
        parts, fixed = p.weighted(x, weights)
        draws, best = p.inner([_combine(q, x[_A]) for q in parts], fixed), p.solve(x)
        axes = [i for i in range(len(SPEED)) if p.speed[i]]
        moment = np.zeros((len(SPEED), len(weights) + 1))  # the fit's, then the resamples'
        ratio = np.zeros_like(moment)
        self.absent: dict[str, str] = {}
        self.unexplained: dict[str, str] = {}
        for i in axes:
            key, eff, ch = SPEED[i], f"eff_{'xyz'[i]}", CHANNELS[1 + i]
            moment[i] = np.concatenate([[float(best[key])], np.broadcast_to(
                np.asarray(draws[key]), len(weights))])
            with np.errstate(divide="ignore", invalid="ignore"):
                ratio[i] = (-1.0, 1.0)[i] * moment[i] / np.concatenate([
                    [float(best[eff])], np.broadcast_to(np.asarray(draws[eff]), len(weights))])
            drawn = moment[i, 1:][np.isfinite(moment[i, 1:])]
            lo, hi = (np.percentile(drawn, INTERVAL_PERCENTILES) if len(drawn)
                      else (math.nan, math.nan))
            shown = {"value": moment[i, 0], "lo": lo, "hi": hi}
            self.absent[key] = (_ABSENT.format(**shown) if not lo * hi > 0.0 else _SMALL.format(
                **shown, rms=p.speed_rms()[i], floor=p.speed_floor()[i]))
            r2 = 1.0 - float(best[f"ssr_{ch}"]) / max(float(best[f"sst_{ch}"]), 1e-300)
            if not r2 >= 0.0 or not math.isfinite(lo):
                self.unexplained[key] = _UNEXPLAINED.format(r2=r2, **shown)
        axes = [i for i in axes if SPEED[i] not in self.unexplained]
        share, floor = np.zeros_like(moment), p.speed_floor()
        for i in axes:
            share[i] = _kept(moment[i], math.hypot(_spread(moment[i]), floor[i]))
        if len(axes) == len(SPEED):
            floor = floor / np.abs([float(best[f"eff_{a}"]) for a in "xy"])
            w = 1.0 / (np.array([_spread(r) for r in ratio]) ** 2 + floor ** 2)
            if np.all(np.isfinite(w)):
                w /= w.sum()
                share = np.maximum(share, _kept(w @ ratio, math.hypot(_spread(w @ ratio),
                                                                      float(w @ floor))))
        self.share, self.shares = share[:, 0], share[:, 1:]  # (shares: one per row of weights)
        self.weights = weights


def _spread(values: np.ndarray) -> float:
    """The standard deviation over the resamples (after the fit's own value, the first)."""
    drawn = values[1:][np.isfinite(values[1:])]
    return float(drawn.std()) if len(drawn) else math.nan


def _kept(value: np.ndarray, spread: float) -> np.ndarray:
    """1 - (spread / value)^2, at least 0 (and 0 where not finite)."""
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.nan_to_num(np.maximum(1.0 - (spread / value) ** 2, 0.0), nan=0.0)


def _weak_speed(values: dict[str, float], intervals: dict[str, tuple[float, float]],
                r2: dict[str, float], evidence: _Evidence) -> dict[str, str]:
    """The speed stabilities that would grade none -> why: the value then stands, ungraded, as
    the damping was fitted beside it."""
    out = {}
    for i, why in ((i, evidence.absent.get(key)) for i, key in enumerate(SPEED)):
        if why is None:
            continue
        value, (lo, hi) = values[SPEED[i]], intervals[SPEED[i]]
        if evidence.share[i] == 0.0:
            out[SPEED[i]] = why
        elif (lo <= 0.0 <= hi or (hi - lo) / 2.0 > SPEED_MAX_HALF_WIDTH * abs(value)
              or not r2[CHANNELS[1 + i]] >= 0.0):
            out[SPEED[i]] = (f"not determined well enough to grade (interval {lo:.2g} to {hi:.2g} "
                             f"rad/s^2 per m/s): {evidence.share[i]:.0%} of the fitted value is "
                             "kept, as the damping was fitted beside it; fly sideways and forward "
                             "and back at several m/s")
    return out


@dataclass
class _Setup:
    """What a fit varies and how it solves each axis."""

    x0: np.ndarray
    free: list[int]
    held: dict[str, str]
    method: dict[str, str]
    first_stage: dict[str, float]
    bias_notes: dict[str, str]


def _set_up(p: _Problem, thr_mdl_fac: float) -> _Setup:
    """The set-up for the speed stabilities of `p.speed`; sets `p.iv`."""
    held: dict[str, str] = {}
    if p.rpm_mode and p.esc_motor is not None:
        em = p.esc_motor
        c_val = 2.0 * em.voltage_exp if em.voltage_fitted else 0.0
        x0 = np.array([em.tau_d, em.tau_m, em.a_rpm, c_val], dtype=np.float64)
        free: list[int] = []
        if p.rotational:
            held.update(p.speed_held)
        else:
            rate = min(f.rate for f in p.flights)
            reason = (f"not determined: logged at {rate:.0f} Hz; log with the high-rate or "
                      "system-identification profile (SDLOG_PROFILE bit 4 or 3)")
            held.update(dict.fromkeys((*ROTATIONAL, *SPEED), reason))
        per_flight_spans = [_span(f.command_sum / f.mix.shape[0]) for f in p.flights]
        pooled_span = _span(np.concatenate([f.command_sum / f.mix.shape[0] for f in p.flights]))
        span = max(pooled_span, *per_flight_spans)
        if span < QUAD_MIN_SPAN or em.r2 < 0.85:
            held["a"] = (
                f"not determined from RPM curve (span {span:.2f}, {QUAD_MIN_SPAN:.2f} needed; "
                f"RPM R² {em.r2:.2f}); fly vertical steps"
            )
        if not em.voltage_fitted:
            ratios = [f.v_ratio for f in p.flights if f.v_ratio is not None]
            if not ratios:
                held["c"] = "not determined: the log has no battery voltage"
            else:
                v_span = max(_span(np.concatenate(ratios)), *(_span(r) for r in ratios))
                held["c"] = (f"not determined: the battery voltage did not change (spans "
                             f"{v_span:.1%}, {V_MIN_SPAN:.0%} needed)")
    else:
        x0 = np.array([0.0, 0.0, thr_mdl_fac, 0.0])
        free = []

        if p.rotational:
            free += [0, 1]
            held.update(p.speed_held)
        else:
            rate = min(f.rate for f in p.flights)
            reason = (f"not determined: logged at {rate:.0f} Hz; log with the high-rate or "
                      "system-identification profile (SDLOG_PROFILE bit 4 or 3)")
            held.update(dict.fromkeys((*ROTATIONAL, *SPEED, "tau_d", "tau_m", "lag_total"), reason))

        per_flight_spans = [_span(f.command_sum / f.mix.shape[0]) for f in p.flights]
        pooled_span = _span(np.concatenate([f.command_sum / f.mix.shape[0] for f in p.flights]))
        span = max(pooled_span, *per_flight_spans)
        if span >= A_MIN_SPAN:
            free.append(_A)
        else:
            held["a"] = (f"not determined, held at the autopilot's value (THR_MDL_FAC "
                         f"{thr_mdl_fac:g}): the summed command spans {span:.2f} of its range per "
                         f"rotor (1st to 99th percentile), {A_MIN_SPAN:.2f} needed; fly vertical "
                         "steps")

        ratios = [f.v_ratio for f in p.flights if f.v_ratio is not None]
        if not ratios:
            held["c"] = "not determined: the log has no battery voltage"
        else:
            v_span = max(_span(np.concatenate(ratios)), *(_span(r) for r in ratios))
            if v_span >= V_MIN_SPAN:
                free.append(3)
            else:
                held["c"] = (f"not determined: the battery voltage did not change (spans "
                             f"{v_span:.1%}, {V_MIN_SPAN:.0%} needed)")
        free.sort()

    # closed-loop bias: each rotational axis by instrumental variables when its instruments
    # are strong enough, else least squares with a note on what it touches
    method: dict[str, str] = {}
    first_stage: dict[str, float] = {}
    bias_notes: dict[str, str] = {}
    if p.rotational:
        nominal = _clip(np.array([_GRID["tau_d"][1], _GRID["tau_m"][1], thr_mdl_fac, 0.0]))
        # strong without the body velocity too: the fit may keep any share of its term
        first_stage = p.first_stage(nominal)
        first_rho2 = p.first_stage_rho2(nominal)
        if any(p.speed):
            plain = p.first_stage(nominal, (False, False, False))
            first_stage = {ch: min(f, plain[ch]) for ch, f in first_stage.items()}
            plain_rho2 = p.first_stage_rho2(nominal, (False, False, False))
            first_rho2 = {ch: min(r, plain_rho2[ch]) for ch, r in first_rho2.items()}
        iv = []
        for axis, ch in enumerate(CHANNELS[1:]):
            name = "xyz"[axis]
            if not INSTRUMENTS:
                why = None
            elif not p.instrumented_axes[axis]:
                why = NO_SETPOINTS
            elif first_stage[ch] < IV_MIN_F:
                why = (f"closed-loop bias possible: the rate setpoints are weak instruments on "
                       f"this axis (first-stage F {first_stage[ch]:.1f}, {IV_MIN_F:g} needed)")
            elif first_rho2.get(ch, 1.0) < IV_MIN_RHO2:
                why = (f"closed-loop bias possible: the rate setpoints are weakly correlated with "
                       f"this axis (canonical R² {first_rho2[ch]:.3f}, {IV_MIN_RHO2:g} needed)")
            else:
                why = None
            iv.append(INSTRUMENTS and why is None)
            method[ch] = "instruments" if iv[-1] else (why or "least squares")
            if why:
                bias_notes[f"eff_{name}"] = bias_notes[f"damp_{name}"] = why
                if p.speed[axis]:
                    bias_notes[f"speed_{name}"] = why
        p.iv = tuple(iv)
        if not all(p.iv) and INSTRUMENTS and not p.rpm_mode:
            lag_why = NO_SETPOINTS if not any(p.instrumented_axes) else (
                "closed-loop bias possible: the lag is shared with an axis fitted without "
                "instruments")
            for key in ("tau_d", "tau_m", "lag_total"):
                bias_notes[key] = lag_why
    return _Setup(x0, free, held, method, first_stage, bias_notes)


def _fit_per_log_delay(p: _Problem, x_star: np.ndarray, free: list[int]
                       ) -> tuple[list[float] | None, np.ndarray, dict[str, object]]:
    """Evaluate G_j(s) = exp(-tau_d_j s) / (tau_m s + 1) with shared tau_m and per-log tau_d_j.

    Adopted over a single shared tau_d only when >=2 dynamic flights participate on rotational
    channels, the objective drops past both PER_LOG_DELAY_MIN_DELTA_COST and a BIC penalty, and
    the fitted delays span at least PER_LOG_DELAY_MIN_SPREAD_S.
    """
    diag: dict[str, object] = {
        "per_log_delay_evaluated": False,
        "per_log_delay_used": False,
        "per_log_delay_delta_cost": 0.0,
    }
    if not (0 in free and 1 in free):
        return None, x_star, diag
    # Only assign per-flight delays to flights active on roll or pitch ("x" or "y").
    # A yaw-only flight (zero weight on roll/pitch) mixes aerodynamic drag torque with unmodeled
    # rotor spin-up inertial lead, biasing apparent yaw delay toward 0 and collapsing shared tau_m.
    active = [
        i for i, f in enumerate(p.flights)
        if f.dynamic and any(p.flight_weights[i][ch] > 0.0 for ch in ("x", "y"))
    ]
    if len(active) < 2:
        return None, x_star, diag

    fit_a = _A in free
    lo_d, hi_d = BOUNDS["tau_d"]
    lo_m, hi_m = BOUNDS["tau_m"]
    c_val = float(x_star[3])
    a_fixed = float(x_star[_A])
    shared_cost = float(p.cost(p.solve(x_star)))

    # Parameterize orthogonally by (tau_m, L_0, ..., L_{k-1}) where L_j = tau_d_j + tau_m,
    # so varying tau_m moves along the constant-total-lag valley instead of climbing its wall.
    def unpack_orth(z: np.ndarray) -> tuple[float, list[float], np.ndarray, float]:
        tm = float(np.clip(z[0], lo_m, hi_m))
        raw_td = z[1:] - tm
        td_active = np.clip(raw_td, lo_d, hi_d)
        # Smooth quadratic barrier outside [lo_d, hi_d] prevents flat clipped plateaus.
        over = np.maximum(0.0, raw_td - hi_d) + np.maximum(0.0, lo_d - raw_td)
        penalty = float(1e4 * np.sum(over * over))
        ref = float(np.median(td_active))
        if p.thrust_lag is not None:
            penalty += _ANCHOR * (ref + tm - p.thrust_lag) ** 2
        tds = [ref] * len(p.flights)
        for j, fi in enumerate(active):
            tds[fi] = float(td_active[j])
        return tm, tds, td_active, penalty

    def eval_pl(z: np.ndarray) -> tuple[float, float]:
        tm, tds, _, penalty = unpack_orth(z)
        if fit_a:
            a_use, val = _minimize_a_vec(
                lambda a_arr: p.cost(p.solve_per_flight_delay(tds, tm, a_arr, c_val))
            )
        else:
            a_use = a_fixed
            val = float(p.cost(p.solve_per_flight_delay(tds, tm, a_use, c_val)))
        return (val + penalty if math.isfinite(val) else 1e300), a_use

    l_init = float(x_star[0] + x_star[1])
    dim = 1 + len(active)
    bounds = [(lo_m, hi_m), *((lo_d, hi_d + hi_m) for _ in active)]
    starts = [np.array([float(x_star[1]), *(l_init for _ in active)])]
    if x_star[1] < 0.01 and l_init >= 0.015:
        starts.append(np.array([min(0.02, 0.5 * l_init), *(l_init for _ in active)]))

    best_z = starts[0]
    best_cost = shared_cost
    for z0 in starts:
        step = np.full(dim, 0.008)
        simplex = np.vstack([z0, z0 + np.diag(step)])
        for j in range(dim):
            simplex[:, j] = np.clip(simplex[:, j], bounds[j][0], bounds[j][1])
        res = minimize(
            lambda z: eval_pl(z)[0], z0, method="Nelder-Mead", bounds=bounds,
            options={"initial_simplex": simplex, "xatol": 2e-4, "fatol": 1e-6,
                     "maxiter": 250 * dim},
        )
        if float(res.fun) < best_cost:
            best_cost = float(res.fun)
            best_z = np.asarray(res.x, dtype=np.float64)

    tm_pl, tds, td_active, _ = unpack_orth(best_z)
    # Re-evaluate true unpenalized cost at clipped (tm_pl, tds)
    if fit_a:
        a_pl, pl_cost = _minimize_a_vec(
            lambda a_arr: p.cost(p.solve_per_flight_delay(tds, tm_pl, a_arr, c_val))
        )
    else:
        a_pl = a_fixed
        pl_cost = float(p.cost(p.solve_per_flight_delay(tds, tm_pl, a_pl, c_val)))
    dt_min = min((float(np.min(np.diff(f.t))) for f in p.flights if f.n > 1), default=0.0)
    if tm_pl > 0.0 and dt_min > 0.0 and dt_min / tm_pl > _NO_LAG:
        tm_pl = 0.0
    delta_cost = shared_cost - pl_cost
    spread = float(np.max(td_active) - np.min(td_active))
    secs = sum(p.flights[i].n * float(np.median(np.diff(p.flights[i].t)))
               for i in active if p.flights[i].n > 1)
    n_eff = max(2.0 * FIT_BAND_HZ * secs, 10.0)
    k_extra = len(active) - 1
    bic_thresh = k_extra * math.log(n_eff) / n_eff
    # Never adopt a per-log delay solution that collapses an interior shared motor lag tau_m
    # into the tau_m = 0 boundary: per-log transport delay should separate distinct tau_d_j
    # while preserving a physical shared motor lag.
    collapsed_tau_m = float(x_star[1]) >= 0.005 and tm_pl <= 0.002
    adopted = (
        not collapsed_tau_m
        and delta_cost > max(PER_LOG_DELAY_MIN_DELTA_COST, bic_thresh)
        and spread >= PER_LOG_DELAY_MIN_SPREAD_S
    )

    diag.update({
        "per_log_delay_evaluated": True,
        "per_log_delay_used": bool(adopted),
        "per_log_delay_delta_cost": float(delta_cost),
        "per_log_delay_bic_threshold": float(bic_thresh),
        "per_log_delay_spread_s": float(spread),
        "per_log_delay_candidates_s": list(tds),
        "per_log_motor_tau_candidate_s": float(tm_pl),
    })
    if not adopted:
        return None, x_star, diag

    td_ref = float(np.median(td_active))
    x_new = x_star.copy()
    x_new[0], x_new[1], x_new[_A] = td_ref, tm_pl, a_pl
    return tds, x_new, diag


def _ridge_separable(p: _Problem, x_star: np.ndarray) -> tuple[bool, float, float]:
    """Check whether moving along the constant-total-lag ridge (tau_d + tau_m = const) raises the
    objective enough to separate transport delay from motor lag."""
    td, tm, a, c = (float(v) for v in x_star)
    lo_d, hi_d = BOUNDS["tau_d"]
    lo_m, hi_m = BOUNDS["tau_m"]
    c0 = float(p.cost(p.solve(x_star)))
    # When per-flight delays are active, ensure no active flight hits tau_d bounds during a
    # constant-sum ridge shift (otherwise clamping one flight changes its total lag).
    if p.tau_d_offsets is not None:
        active_tds = [
            min(max(td + p.tau_d_offsets[i], lo_d), hi_d)
            for i, f in enumerate(p.flights)
            if f.dynamic and any(p.flight_weights[i][ch] > 0.0 for ch in CHANNELS[1:])
        ]
        td_min = min(active_tds) if active_tds else td
        td_max = max(active_tds) if active_tds else td
    else:
        td_min = td_max = td
    deltas: list[float] = []
    min_step = 0.002
    for sgn in (-1.0, 1.0):
        max_shift = min(
            (hi_d - td_max if sgn > 0 else td_min - lo_d),
            (tm - lo_m if sgn > 0 else hi_m - tm),
        )
        shift = min(LAG_SPLIT_RIDGE_SHIFT_S, max_shift)
        if shift < min_step:
            continue
        x_try = np.array([td + sgn * shift, tm - sgn * shift, a, c])
        c_try = float(p.cost(p.solve(x_try)))
        if math.isfinite(c_try):
            # Scale shorter boundary-clamped shifts quadratically to the 5 ms reference shift.
            scale = (LAG_SPLIT_RIDGE_SHIFT_S / shift) ** 2
            deltas.append(max(0.0, (c_try - c0) * scale))
    secs = sum(f.n * float(np.median(np.diff(f.t))) for f in p.flights if f.dynamic and f.n > 1)
    n_eff = 2.0 * FIT_BAND_HZ * secs
    if not deltas:
        # Cannot shift along a constant-sum ridge without clipping a flight's tau_d or tau_m bound.
        if p.tau_d_offsets is not None and tm <= lo_m + min_step:
            return False, 0.0, 0.0
        return True, math.nan, math.nan
    dj = min(deltas)
    info = n_eff * dj
    resolved = dj >= LAG_SPLIT_MIN_RIDGE_COST and info >= LAG_SPLIT_MIN_RIDGE_INFO
    return resolved, float(dj), float(info)


ASYM_MIN_TAU_S = 0.005  # physical 5 ms floor prevents 0 ms noise-rectification artifacts
ASYM_MIN_DIFF_S = 0.005  # require >= 5 ms spin-up vs spin-down difference to adopt asymmetry
ASYM_MIN_RATIO = 1.15  # require >= 15% ratio between tau_m_up and tau_m_down
ASYM_MAX_RATIO = 5.0  # reject extreme peak-detector ratios (> 5x) from motor noise
ASYM_MIN_COST_DROP = 0.02  # dimensionless objective reduction required
ASYM_MIN_SSR_LOG_DROP = 0.03  # >= ~3% summed residual variance reduction across channels


def _fit_asymmetric_motor(
    p: _Problem, x_star: np.ndarray, free: list[int]
) -> tuple[float | None, float | None, np.ndarray]:
    """Test whether asymmetric motor dynamics (tau_m_up != tau_m_down) improve the fit
    significantly over symmetric tau_m.

    Returns (tau_m_up, tau_m_down, updated_x_star) when evidence supports asymmetry, else
    (None, None, x_star). When adopted, sets `p.tau_m_down_offset = tau_m_down - tau_m_up`
    and `updated_x_star[1] = tau_m_up`.
    """
    p.tau_m_down_offset = None
    if 1 not in free or not p.rotational:
        return None, None, x_star
    if p.thrust_lag is not None:
        return None, None, x_star  # the total held is one of a single lag (_anchor_lag)

    sol_sym = p.solve(x_star)
    c_sym = float(p.cost(sol_sym))
    if not math.isfinite(c_sym):
        return None, None, x_star
    ssr_sym = {ch: max(float(sol_sym[f"ssr_{ch}"]), 1e-300) for ch in p.channels}

    lo_d, hi_d = BOUNDS["tau_d"]
    lo_m, hi_m = max(BOUNDS["tau_m"][0], ASYM_MIN_TAU_S), BOUNDS["tau_m"][1]
    td0, tm0, a0, c0 = (float(v) for v in x_star)
    fit_td = 0 in free

    def eval_asym(td_v: float, tu_v: float, tdwn_v: float) -> tuple[float, dict | None]:
        pen = 0.0
        td_c = min(max(td_v, lo_d), hi_d)
        tu_c = min(max(tu_v, lo_m), hi_m)
        tdwn_c = min(max(tdwn_v, lo_m), hi_m)
        for v, vc in ((td_v, td_c), (tu_v, tu_c), (tdwn_v, tdwn_c)):
            if v != vc:
                pen += 1e4 * (v - vc) ** 2
        prev_off = p.tau_m_down_offset
        p.tau_m_down_offset = tdwn_c - tu_c
        try:
            sol = p.solve(np.array([td_c, tu_c, a0, c0]))
            val = float(p.cost(sol))
        finally:
            p.tau_m_down_offset = prev_off
        if not math.isfinite(val):
            return 1e300, None
        return val + pen, sol

    # Fast 2-point mean-preserving directional probe before running Nelder-Mead: keeps
    # (tau_m_up + tau_m_down)/2 == tm0 so fast motors stay in the constant-lag valley
    # instead of climbing the total-lag wall. Symmetric plants still fail in 2 evals (~5 ms).
    delta_p = max(0.004, 0.35 * tm0)
    lo_probe = max(lo_m + 0.001, tm0 - delta_p)
    hi_probe = min(hi_m - 0.005, 2.0 * tm0 - lo_probe)
    probes = [(lo_probe, hi_probe), (hi_probe, lo_probe)]
    probe_scores = [(eval_asym(td0, su, sd)[0], su, sd) for su, sd in probes]
    best_probe_cost, best_su, best_sd = min(probe_scores, key=lambda item: item[0])
    if (c_sym - best_probe_cost) < 0.004:
        return None, None, x_star

    best_cost = best_probe_cost
    best_params = (td0, best_su, best_sd)
    if fit_td:
        z0 = np.array([td0 / 0.01, best_su / 0.02, best_sd / 0.02], dtype=np.float64)
        simp = np.vstack([z0, z0 + [0.4, 0.0, 0.0], z0 + [0.0, 0.5, 0.0],
                          z0 + [0.0, 0.0, 0.5]])

        def obj(z):
            return eval_asym(z[0] * 0.01, z[1] * 0.02, z[2] * 0.02)[0]

        res = minimize(obj, z0, method="Nelder-Mead", options={
            "initial_simplex": simp, "xatol": 5e-3, "fatol": 1e-5, "maxiter": 70})
        cand = (
            min(max(float(res.x[0]) * 0.01, lo_d), hi_d),
            min(max(float(res.x[1]) * 0.02, lo_m), hi_m),
            min(max(float(res.x[2]) * 0.02, lo_m), hi_m),
        )
    else:
        z0 = np.array([best_su / 0.02, best_sd / 0.02], dtype=np.float64)
        simp = np.vstack([z0, z0 + [0.5, 0.0], z0 + [0.0, 0.5]])

        def obj(z):
            return eval_asym(td0, z[0] * 0.02, z[1] * 0.02)[0]

        res = minimize(obj, z0, method="Nelder-Mead", options={
            "initial_simplex": simp, "xatol": 5e-3, "fatol": 1e-5, "maxiter": 60})
        cand = (
            td0,
            min(max(float(res.x[0]) * 0.02, lo_m), hi_m),
            min(max(float(res.x[1]) * 0.02, lo_m), hi_m),
        )
    c_val, _ = eval_asym(*cand)
    if c_val < best_cost:
        best_cost = c_val
        best_params = cand

    td_b, tu_b, tdwn_b = best_params
    diff = abs(tu_b - tdwn_b)
    ratio = max(tu_b, tdwn_b) / max(min(tu_b, tdwn_b), 1e-4)
    if (
        min(tu_b, tdwn_b) < ASYM_MIN_TAU_S
        or diff < ASYM_MIN_DIFF_S
        or ratio < ASYM_MIN_RATIO
        or ratio > ASYM_MAX_RATIO
    ):
        return None, None, x_star

    c_asym, sol_asym = eval_asym(td_b, tu_b, tdwn_b)
    if sol_asym is None:
        return None, None, x_star
    ssr_log_drop = sum(
        math.log(ssr_sym[ch] / max(float(sol_asym[f"ssr_{ch}"]), 1e-300))
        for ch in p.channels
    )
    if (c_sym - c_asym) < ASYM_MIN_COST_DROP or ssr_log_drop < ASYM_MIN_SSR_LOG_DROP:
        return None, None, x_star

    p.tau_m_down_offset = tdwn_b - tu_b
    x_new = np.array([td_b, tu_b, a0, c0], dtype=np.float64)
    return float(tu_b), float(tdwn_b), x_new


SPEED_CROSS_KEYS = ("speed_x_vx", "speed_y_vy")
SPEED_CROSS_MIN_SSR_DROP = 0.10  # >= 10% remaining residual variance reduction required
SPEED_CROSS_MIN_FLOOR_MULT = 1.5


def _solve_axis_with_cross(
    p: _Problem,
    axis: int,
    reg_list: Sequence[np.ndarray],
    w_blocks: np.ndarray | None,
) -> tuple[dict[str, np.ndarray], float]:
    """Solve roll (axis=0) or pitch (axis=1) with cross-axis body velocity (v_x on roll, v_y on
    pitch) alongside the axis's primary speed stability (when active), matching Level-1 OLS/IV
    and per-flight trims. Returns (estimates dict, full-sample SSR)."""
    ch = CHANNELS[1 + axis]
    name = "xy"[axis]
    flights = [i for i, r in enumerate(p.rot) if r]
    w_ax = [float(p.flight_weights[i][ch]) for i in flights]
    if not any(w > 0.0 for w in w_ax):
        w_ax = [1.0] * len(flights)
    use_same = bool(p.speed[axis])
    use_iv = bool(p.iv[axis])
    k_iv = p.k_iv if use_iv else 0

    # Assemble per-flight block-level sufficient statistics of [r, w, y, v_same?, v_cross, z...]
    # Columns: 0=r, 1=w, 2=y, 3..(3+nv-1)=V, (3+nv)..(3+nv+k_iv-1)=Z
    nv = 2 if use_same else 1
    m_cols = 3 + nv + k_iv
    n_res = 0 if w_blocks is None else len(w_blocks)
    n_batch = 1 + n_res  # row 0 = full fit, rows 1.. = bootstrap resamples

    g_tot = np.zeros((n_batch, m_cols, m_cols), dtype=np.float64)
    # Also store per-flight full-fit means (for trims)
    flight_means: list[tuple[int, np.ndarray]] = []
    for idx_f, fi in enumerate(flights):
        wf = w_ax[idx_f]
        f = p.flights[fi]
        r_sig = reg_list[fi]
        w_sig = f.w[axis]
        y_sig = f.wdot[axis]
        v_cross = f.v[1 - axis]
        cols = [r_sig, w_sig, y_sig]
        if use_same:
            cols.append(f.v[axis])
        cols.append(v_cross)
        if use_iv and f.z is not None:
            cols.extend(f.z[axis])
        mat = np.stack(cols, axis=0)  # (m_cols, n)
        flight_means.append((fi, mat.mean(axis=1)))
        if wf == 0.0:
            continue

        if w_blocks is None:
            # Fast single-GEMM full-sample covariance (no per-block outer products needed)
            s_vec = mat.sum(axis=1)
            o_mat = mat @ mat.T
            g_tot[0] += wf * (o_mat - np.outer(s_vec, s_vec) / max(float(f.n), 1.0))
            continue

        # Per-block sums of outer products and vectors
        n_b = len(f.starts)
        ends = np.append(f.starts[1:], f.n)
        b_n = (ends - f.starts).astype(np.float64)
        b_sum = np.add.reduceat(mat, f.starts, axis=1).T  # (n_b, m_cols)
        # Outer products per block
        outer_flat = (mat[:, None, :] * mat[None, :, :]).reshape(m_cols * m_cols, f.n)
        b_outer = np.add.reduceat(outer_flat, f.starts, axis=1).T.reshape(n_b, m_cols, m_cols)

        # Build weight matrix (n_batch, n_b): row 0 is all 1s
        wb = np.ones((n_batch, n_b), dtype=np.float64)
        if w_blocks is not None:
            wb[1:] = w_blocks[:, f.block_ids]

        nf_b = wb @ b_n  # (n_batch,)
        s_b = wb @ b_sum  # (n_batch, m_cols)
        o_b = np.einsum("rb,bij->rij", wb, b_outer)  # (n_batch, m_cols, m_cols)
        safe_nf = np.where(nf_b > 0.0, nf_b, 1.0)
        mean_outer = s_b[:, :, None] * s_b[:, None, :] / safe_nf[:, None, None]
        g_tot += wf * (o_b - mean_outer)

    # Partition G into X=(0,1), y=(2), V=(3..3+nv), Z=(3+nv..)
    idx_v = slice(3, 3 + nv)
    idx_z = slice(3 + nv, 3 + nv + k_iv)
    s_vv = g_tot[:, idx_v, idx_v]  # (B, nv, nv)
    s_vx = g_tot[:, idx_v, :2]  # (B, nv, 2)
    s_vy = g_tot[:, idx_v, 2:3]  # (B, nv, 1)
    v_inv_vx = _solve_m(s_vv, s_vx)  # (B, nv, 2)
    v_inv_vy = _solve_m(s_vv, s_vy)  # (B, nv, 1)

    # Partialled-out moments
    p_xx = g_tot[:, :2, :2] - np.einsum("bvi,bvj->bij", s_vx, v_inv_vx)
    p_xy = g_tot[:, :2, 2] - np.einsum("bvi,bv->bi", s_vx, v_inv_vy[:, :, 0])
    p_yy = g_tot[:, 2, 2] - np.einsum("bv,bv->b", s_vy[:, :, 0], v_inv_vy[:, :, 0])

    if use_iv:
        s_vz = g_tot[:, idx_v, idx_z]  # (B, nv, k)
        v_inv_vz = _solve_m(s_vv, s_vz)  # (B, nv, k)
        p_zz = g_tot[:, idx_z, idx_z] - np.einsum("bvk,bvl->bkl", s_vz, v_inv_vz)
        p_zx = g_tot[:, idx_z, :2] - np.einsum("bvk,bvi->bki", s_vz, v_inv_vx)
        p_zy = g_tot[:, idx_z, 2] - np.einsum("bvk,bv->bk", s_vz, v_inv_vy[:, :, 0])
        beta, _ = _two_stage(p_zz, p_zx, p_zy)  # (B, 2)
    else:
        beta = _solve_m(p_xx, p_xy[:, :, None])[:, :, 0]  # (B, 2)

    gamma = (v_inv_vy[:, :, 0] - np.einsum("bvi,bi->bv", v_inv_vx, beta))  # (B, nv)
    c0, c1 = beta[:, 0], beta[:, 1]
    eff_arr, damp_arr = c0, -c1
    # Full-fit unconstrained SSR (row 0) for apples-to-apples cross-term variance gating
    b0 = beta[0]
    ssr0 = float(p_yy[0] - 2.0 * np.dot(p_xy[0], b0) + b0 @ p_xx[0] @ b0)

    # When unconstrained damping is negative, grade.py rejects it as unphysical and export /
    # validation evaluates the axis with damp = 0. Re-solve (eff, speed, speed_cross, trim)
    # with damp = 0 using the same IV/OLS estimator so they are consistent with the exported
    # model while keeping damp_arr negative for grading diagnostics.
    zero_damp = bool(math.isfinite(float(damp_arr[0])) and float(damp_arr[0]) < 0.0)
    if zero_damp:
        if use_iv:
            z_inv_zx0 = _solve_m(p_zz, p_zx[:, :, 0:1])[:, :, 0]  # (B, k)
            num = np.sum(p_zy * z_inv_zx0, axis=1)
            den = np.sum(p_zx[:, :, 0] * z_inv_zx0, axis=1)
            with np.errstate(divide="ignore", invalid="ignore"):
                c0_z = np.where(np.abs(den) > 1e-18, num / den, c0)
        else:
            den = p_xx[:, 0, 0]
            with np.errstate(divide="ignore", invalid="ignore"):
                c0_z = np.where(np.abs(den) > 1e-18, p_xy[:, 0] / den, c0)
        gamma = v_inv_vy[:, :, 0] - v_inv_vx[:, :, 0] * c0_z[:, None]
        eff_arr = c0_z
        c0_tr, c1_tr = float(c0_z[0]), 0.0
    else:
        c0_tr, c1_tr = float(c0[0]), float(c1[0])

    cross_arr = gamma[:, 1] if use_same else gamma[:, 0]
    same_arr = gamma[:, 0] if use_same else np.zeros(n_batch, dtype=np.float64)

    # Per-flight trims (full fit, row 0)
    trims0: dict[int, float] = {}
    for fi, mu in flight_means:
        tr = mu[2] - c0_tr * mu[0] - c1_tr * mu[1]
        if use_same:
            tr -= same_arr[0] * mu[3] + cross_arr[0] * mu[4]
        else:
            tr -= cross_arr[0] * mu[3]
        trims0[fi] = float(tr)

    out = {
        f"eff_{name}": eff_arr,
        f"damp_{name}": damp_arr,
        f"speed_{name}": same_arr,
        SPEED_CROSS_KEYS[axis]: cross_arr,
        "trims0": trims0,
    }
    return out, max(ssr0, 0.0)


def _fit_speed_cross(
    p: _Problem,
    x_star: np.ndarray,
    values: dict[str, float],
    intervals: dict[str, tuple[float, float]],
    r2: dict[str, float],
    rms: dict[str, float],
    trims: list[np.ndarray],
    saved_draws: dict[str, np.ndarray],
    weights: np.ndarray | None,
    bootstrap: int,
) -> tuple[float | None, float | None, dict[str, tuple[float, float]]]:
    """Optionally identify cross-axis speed stability (speed_x_vx: roll by v_x; speed_y_vy:
    pitch by v_y) when statistically supported and reducing residual variance >= 10%."""
    if not p.rotational:
        return None, None, {}
    dynamic = [f for f in p.flights if f.dynamic]
    if not dynamic or not all(f.has_velocity for f in dynamic):
        return None, None, {}

    # Compute filtered torque regressors at the optimum (respecting per-flight delays & asym lag)
    td0, tm0, a0, c0 = (float(v) for v in x_star)
    lo_d, hi_d = BOUNDS["tau_d"]
    tmd = p._tm_down(tm0)
    reg_by_axis: list[list[np.ndarray]] = [[], []]
    for fi, f in enumerate(p.flights):
        td_i = (
            td0
            if p.tau_d_offsets is None
            else min(max(td0 + p.tau_d_offsets[fi], lo_d), hi_d)
        )
        a_part, b_part = f.filtered(td_i, tm0, c0, tmd)
        reg = (1.0 - a0) * a_part + a0 * b_part
        reg_by_axis[0].append(reg[1])
        reg_by_axis[1].append(reg[2])

    rms_list = p.speed_rms()  # [rms(v_y), rms(v_x)]
    found: list[float | None] = [None, None]
    ci_map: dict[str, tuple[float, float]] = {}

    for axis in (0, 1):
        ch = CHANNELS[1 + axis]
        name = "xy"[axis]
        cross_key = SPEED_CROSS_KEYS[axis]
        # cross velocity for roll (0) is v_x (rms_list[1]); for pitch (1) is v_y (rms_list[0])
        rms_cross = rms_list[1 - axis]
        if rms_cross < SPEED_MIN_M_S:
            continue
        r2_old = r2.get(ch, math.nan)
        rms_old = rms.get(ch, math.nan)
        if not (math.isfinite(r2_old) and math.isfinite(rms_old) and r2_old >= 0.0):
            continue
        # Reconstruct weighted sample count n_ch and ssr_old from rms_old
        flights = [i for i, r in enumerate(p.rot) if r]
        w_ax = [float(p.flight_weights[i][ch]) for i in flights]
        if not any(w > 0.0 for w in w_ax):
            w_ax = [1.0] * len(flights)
        n_ch = sum(w * p.flights[fi].n for w, fi in zip(w_ax, flights, strict=True) if w > 0.0)
        if n_ch <= 10.0:
            continue
        ssr_old = rms_old * rms_old * n_ch
        if ssr_old <= 1e-12:
            continue
        sst_ch = ssr_old / max(1.0 - r2_old, 1e-12) if r2_old < 1.0 else ssr_old

        # Fast full-fit gate first (no bootstrap outer products unless the full sample passes
        # the variance-drop & floor thresholds) so normal flights incur <5 ms overhead.
        res0, ssr_new = _solve_axis_with_cross(p, axis, reg_by_axis[axis], None)
        val = float(res0[cross_key][0])
        if not math.isfinite(val):
            continue
        r2_new = 1.0 - ssr_new / max(sst_ch, 1e-300)
        if not (r2_new > 0.0 and ssr_new <= (1.0 - SPEED_CROSS_MIN_SSR_DROP) * ssr_old):
            continue
        floor = SPEED_UNMODELLED / max(rms_cross, 1e-9)
        if bootstrap > 0 and weights is not None:
            if abs(val) < SPEED_CROSS_MIN_FLOOR_MULT * floor:
                continue
            res, ssr_new = _solve_axis_with_cross(p, axis, reg_by_axis[axis], weights)
            draws = res[cross_key][1:]
            draws = draws[np.isfinite(draws)]
            if len(draws) < 5:
                continue
            lo_c, hi_c = (float(v) for v in np.percentile(draws, INTERVAL_PERCENTILES))
            lo_c, hi_c = min(lo_c, val), max(hi_c, val)
            if not (lo_c * hi_c > 0.0):
                continue
            if (hi_c - lo_c) / 2.0 > SPEED_MAX_HALF_WIDTH * abs(val):
                continue
            ci_map[cross_key] = (lo_c, hi_c)
        else:
            if ssr_new > 0.85 * ssr_old or abs(val) < 2.0 * floor:
                continue
            res = res0
            ci_map[cross_key] = (val, val)

        found[axis] = val
        # Update axis coefficients, trims, R^2, RMS, and bootstrap draws/intervals
        upd_keys = (f"eff_{name}", f"damp_{name}") + (
            (f"speed_{name}",) if p.speed[axis] else ()
        )
        for k_upd in upd_keys:
            v_new = float(res[k_upd][0])
            if math.isfinite(v_new):
                values[k_upd] = v_new
                if bootstrap > 0 and weights is not None:
                    d_col = res[k_upd][1:]
                    saved_draws[k_upd] = np.asarray(d_col, dtype=np.float64)
                    fin = d_col[np.isfinite(d_col)]
                    if len(fin):
                        lo_k, hi_k = (float(x) for x in np.percentile(fin, INTERVAL_PERCENTILES))
                        intervals[k_upd] = (min(lo_k, v_new), max(hi_k, v_new))
        r2[ch] = r2_new
        rms[ch] = math.sqrt(max(ssr_new, 0.0) / n_ch)
        for fi, tr_val in res["trims0"].items():
            if fi < len(trims):
                trims[fi][axis] = tr_val

    return found[0], found[1], ci_map


def _fit_at(p: _Problem, thr_mdl_fac: float, bootstrap: int, seed: int, fit_rate_hz: float,
            evidence: _Evidence | None, x_star: np.ndarray | None) -> ModelFit:
    """fit_model with the shares of `evidence` (None: the speed stabilities of `p.speed` whole)
    at the outer optimum x_star (None: searched)."""
    p.tau_d_offsets = None
    p.tau_m_down_offset = None
    setup = _set_up(p, thr_mdl_fac)
    free, held, bias_notes = setup.free, setup.held, setup.bias_notes
    method, first_stage = setup.method, setup.first_stage

    if p.rpm_mode and p.esc_motor is not None:
        em = p.esc_motor
        x_star = setup.x0.copy()
        tau_d_per_flight = None
        tau_m_up = em.tau_m_up if em.asymmetric else None
        tau_m_down = em.tau_m_down if em.asymmetric else None
        motor_asym = em.asymmetric
        lag_diag = {
            "source": "esc_rpm",
            "esc_r2": em.r2,
            "esc_rms_rpm": em.rms_rpm,
            "omega_max_rad_s": em.omega_max_rad_s,
            "asymmetric": em.asymmetric,
            "split_resolved": em.lag_split,
            "split_reason": (
                None if em.lag_split else "RPM bootstrap intervals wider than split threshold"
            ),
        }
    else:
        if x_star is None:
            x_star = _outer_fit(p, setup.x0, free)
        tau_d_per_flight, x_star, lag_diag = _fit_per_log_delay(p, x_star, free)
        if tau_d_per_flight is not None:
            p.tau_d_offsets = [td_i - float(x_star[0]) for td_i in tau_d_per_flight]
        tau_m_up, tau_m_down, x_star = _fit_asymmetric_motor(p, x_star, free)
        motor_asym = tau_m_up is not None and tau_m_down is not None
    sol = p.shared([_combine(t, x_star[_A]) for t in p.totals(x_star)], p.fixed_total,
                   None if evidence is None else evidence.share)
    linear = ["thrust_per_kg", "mu_z", *((*ROTATIONAL, *SPEED) if p.rotational else ())]
    values = dict.fromkeys(KEYS, math.nan)
    values.update(zip(_OUTER, (float(v) for v in x_star), strict=True))
    if motor_asym and tau_m_up is not None and tau_m_down is not None:
        values["tau_m"] = 0.5 * (tau_m_up + tau_m_down)
    if not p.rotational and not p.rpm_mode:
        values["tau_d"] = values["tau_m"] = math.nan
    values["lag_total"] = values["tau_d"] + values["tau_m"]
    values.update({k: float(sol[k]) for k in linear})

    intervals = {k: (v, v) for k, v in values.items()}
    notes: dict[str, str] = {}
    saved_draws: dict[str, np.ndarray] = {}
    if tau_d_per_flight is not None:
        notes["tau_d"] = PER_LOG_DELAY_NOTE
    weights: np.ndarray | None = None
    if bootstrap > 0:
        weights = (_resample_weights(p, bootstrap, np.random.default_rng(seed))
                   if evidence is None else evidence.weights)  # the ones its shares are of
        total = None
        if p.thrust_lag is not None and p.thrust_x is not None:
            total = _thrust_lag_draws(p, p.thrust_x, free, weights)
        draws, cut = _bootstrap(p, x_star, free, weights, linear,
                                None if evidence is None else evidence.shares, total)
        if motor_asym and tau_m_up is not None and tau_m_down is not None and "tau_m" in draws:
            draws["tau_m"] = np.asarray(draws["tau_m"], dtype=np.float64) + 0.5 * (
                tau_m_down - tau_m_up
            )
        if p.rpm_mode and p.esc_motor is not None:
            em = p.esc_motor
            for k_src, k_dst in (("tau_d", "tau_d"), ("tau_m", "tau_m"),
                                 ("lag_total", "lag_total"), ("a_rpm", "a"), ("c", "c")):
                if k_dst in held:
                    continue
                if k_src in em.bootstrap_draws:
                    draws[k_dst] = np.asarray(em.bootstrap_draws[k_src], dtype=np.float64)
        elif p.rotational:
            draws["lag_total"] = draws["tau_d"] + draws["tau_m"]
        saved_draws = {k: np.asarray(v, dtype=np.float64) for k, v in draws.items()}
        for key, column in draws.items():
            column = column[np.isfinite(column)]
            if len(column):
                lo, hi = np.percentile(column, INTERVAL_PERCENTILES)
                # the resamples' optima are a quadratic's, which a kink in the cost puts
                # beside the fitted value: the interval holds that too
                lo_v, hi_v = min(float(lo), values[key]), max(float(hi), values[key])
                # Short flights with few bootstrap blocks systematically under-cover due to
                # finite-block DOF; apply Student-t / DOF calibration while preserving bounds.
                if p.n_blocks < _FINITE_BLOCK_THRESHOLD and hi_v > lo_v:
                    df = max(p.n_blocks - 3, 2)
                    scale = min(1.25, math.sqrt(p.n_blocks / df) * (1.0 + 0.926 / df))
                    v0 = values[key]
                    lo_v = v0 - scale * (v0 - lo_v)
                    hi_v = v0 + scale * (hi_v - v0)
                    if key in BOUNDS:
                        lo_v = max(lo_v, BOUNDS[key][0])
                        hi_v = min(hi_v, BOUNDS[key][1])
                intervals[key] = (lo_v, hi_v)
            else:
                intervals[key] = (math.nan, math.nan)
        for key, (low, high) in cut.items():  # widened to the bound, not left cut short
            lo, hi = intervals[key]
            intervals[key] = (BOUNDS[key][0] if low else lo, BOUNDS[key][1] if high else hi)
            msg = (f"over {_AT_REACH:.0%} of the resamples' optima reached the bootstrap "
                   "search's edge; the interval is widened to the parameter's bound")
            notes[key] = f"{notes[key]}; {msg}" if key in notes else msg
        if cut and p.rotational and {"tau_d", "tau_m"} & set(cut) and total is None:
            lo_d, hi_d = intervals["tau_d"]
            lo_m, hi_m = intervals["tau_m"]
            lo, hi = intervals["lag_total"]
            intervals["lag_total"] = (min(lo, lo_d + lo_m), max(hi, hi_d + hi_m))
            notes["lag_total"] = notes.get("tau_d") or notes["tau_m"]
        for key in linear if cut else ():
            notes[key] = (f"the bootstrap search's edge cut short {', '.join(sorted(cut))}; "
                          "this interval may be too narrow")
        if p.thrust_lag is not None and p.joint_lag is not None:
            # one of the two is biased, and which is not certain: the interval holds both
            lo, hi = intervals["lag_total"]
            intervals["lag_total"] = (min(lo, p.joint_lag), max(hi, p.joint_lag))
            notes["lag_total"] = THRUST_LAG_NOTE.format(
                thrust=1e3 * values["lag_total"], joint=1e3 * p.joint_lag)
    if p.thrust_lag is not None:
        lag_diag.update({"thrust_lag_s": p.thrust_lag, "joint_lag_s": p.joint_lag})
    at_bound = _at_bound(values, intervals, free, p.rotational) if bootstrap > 0 else {}
    # without resamples there is no evidence for the split; also check constant-sum ridge curvature
    if p.rpm_mode and p.esc_motor is not None:
        split = bool(bootstrap > 0 and p.esc_motor.lag_split)
    else:
        width_split = bootstrap > 0 and p.rotational and all(
            intervals[k][1] - intervals[k][0] < LAG_SPLIT_MS / 1000.0 for k in ("tau_d", "tau_m"))
        if p.rotational:
            ridge_ok, ridge_dj, ridge_info = _ridge_separable(p, x_star)
            split = bool(width_split and ridge_ok)
            lag_diag.update({
                "ridge_delta_cost_5ms": ridge_dj,
                "ridge_info_5ms": ridge_info,
                "ridge_separable": bool(ridge_ok),
                "split_resolved": split,
                "split_reason": (
                    None if split else (
                        "no bootstrap intervals" if bootstrap <= 0 else (
                            "bootstrap intervals wider than split threshold" if not width_split
                            else "flat cost ridge along constant tau_d + tau_m"
                        )
                    )
                ),
            })
        else:
            split = False

    r2 = dict.fromkeys(CHANNELS, math.nan)
    rms = dict.fromkeys(CHANNELS, math.nan)
    for ch in p.channels:
        ssr, sst, n = (float(sol[f"{q}_{ch}"]) for q in ("ssr", "sst", "n"))
        if evidence is not None and ch in ("x", "y") and p.speed["xy".index(ch)]:
            ssr = p.residual(x_star, sol, "xy".index(ch))
        r2[ch] = 1.0 - ssr / sst if sst > 0.0 else math.nan
        rms[ch] = math.sqrt(max(ssr, 0.0) / n)
    if evidence is not None:
        held.update(_weak_speed(values, intervals, r2, evidence))
    for key, why in bias_notes.items():
        if key not in held:
            notes[key] = f"{notes[key]}; {why}" if key in notes else why

    trims, k = [], 0
    for f in p.flights:
        if f.dynamic:
            trims.append(np.array([float(sol[f"trim_{axis}"][k]) for axis in range(3)]))
            k += 1
        else:
            trims.append(np.full(3, math.nan))

    speed_x_vx, speed_y_vy, speed_cross_intervals = _fit_speed_cross(
        p, x_star, values, intervals, r2, rms, trims, saved_draws, weights, bootstrap
    )

    curve_values = dict(values)
    if tau_d_per_flight is not None:
        curve_values["tau_d"] = tau_d_per_flight[0]
    if motor_asym and tau_m_up is not None and tau_m_down is not None:
        curve_values["tau_m_up"] = tau_m_up
        curve_values["tau_m_down"] = tau_m_down
    if speed_x_vx is not None:
        curve_values["speed_x_vx"] = speed_x_vx
    if speed_y_vy is not None:
        curve_values["speed_y_vy"] = speed_y_vy

    return ModelFit(values=values, intervals=intervals, r2=r2, residual_rms=rms, held=held,
                    trims=trims, v_ref=[f.v_ref for f in p.flights], lag_split=bool(split),
                    curves=_curves(_prediction(p.flights[0], curve_values, trims[0], thr_mdl_fac)),
                    notes=notes,
                    fit_rate_hz=fit_rate_hz, method=method, first_stage_f=first_stage,
                    at_bound=at_bound, tau_d_per_flight=tau_d_per_flight,
                    flight_weights=[dict(w) for w in p.flight_weights],
                    lag_diagnostics=lag_diag, bootstrap_draws=saved_draws,
                    tau_m_up=tau_m_up, tau_m_down=tau_m_down, motor_asymmetric=motor_asym,
                    speed_x_vx=speed_x_vx, speed_y_vy=speed_y_vy,
                    speed_cross_intervals=speed_cross_intervals,
                    regressor_source="esc_rpm" if p.rpm_mode else "command",
                    esc_motor=p.esc_motor)


def _at_bound(values: dict[str, float], intervals: dict[str, tuple[float, float]],
              free: list[int], rotational: bool) -> dict[str, str]:
    """AT_BOUND for each free outer parameter whose value and interval are one bound (and the
    lag's sum when both its parts are)."""
    out = {}
    for i in free:
        key = _OUTER[i]
        lo, hi = intervals[key]
        for bound in BOUNDS[key]:
            if values[key] == lo == hi == bound:
                out[key] = AT_BOUND.format(bound=bound)
    if rotational and "tau_d" in out and "tau_m" in out:
        out["lag_total"] = AT_BOUND.format(bound=values["lag_total"])
    return out


def excitation_signals(s: ModelSamples, g: RotorGeometry, values: dict[str, float],
                       fit_rate_hz: float = FIT_RATE_HZ,
                       rpm_omega_max: float | None = None
                       ) -> tuple[np.ndarray, np.ndarray | None]:
    """One flight's kept samples as the fit saw them, at the fitted coefficients: the summed
    command per rotor (n,), and the filtered torque regressors of roll, pitch and yaw
    (3, n) (None when the flight is not dynamic): what grade.excitation measures."""
    f = _Flight(s, g, 0, fit_rate_hz, rpm_omega_max=rpm_omega_max)
    if f.n == 0:
        return np.zeros(0), None
    per_rotor = f.command_sum / f.mix.shape[0]
    if not f.dynamic:
        return per_rotor, None
    finite = {k: (v if math.isfinite(v) else 0.0) for k, v in values.items()}
    a_part, b_part = f.filtered(finite["tau_d"], finite["tau_m"], finite["c"])
    a = finite["a"]
    return per_rotor, ((1.0 - a) * a_part + a * b_part)[1:]


def predict(s: ModelSamples, g: RotorGeometry, values: Mapping[str, float],
            trim: Sequence[float] | None = None, v_ref: float | None = None,
            fit_rate_hz: float = FIT_RATE_HZ,
            rpm_omega_max: float | None = None) -> Prediction:
    """One flight's measured and predicted channels at the coefficients `values` (KEYS), on
    the fit's time base and through its filters (what ModelFit.curves holds for its first
    flight). A nan or missing coefficient of a channel leaves that channel out, but a speed
    stability, which is 0 then (a model file before version 3 has none); tau_d and
    tau_m nan are 0 and lag_total, when finite, the lag (delay and lag as one first-order
    lag); a nan `a` is the samples' THR_MDL_FAC, a nan `c` 0. `trim` None: zeros. `v_ref`
    None: the samples' median voltage over the kept samples, as the fit takes it."""
    f = _Flight(s, g, 0, fit_rate_hz, v_ref=v_ref, rpm_omega_max=rpm_omega_max)
    if f.n == 0:
        raise ValueError(f"no stretch of at least {MIN_STRETCH_S:g} s to predict")
    return _prediction(f, values, trim, float(s.thr_mdl_fac))


def _curves(p: Prediction) -> dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]]:
    return {ch: (p.t, p.measured[ch], p.predicted[ch]) for ch in p.measured}


def _value(values: Mapping[str, float], key: str) -> float:
    return float(values.get(key, math.nan))


def _prediction(f: _Flight, values: Mapping[str, float], trim: Sequence[float] | None,
                thr_mdl_fac: float = math.nan) -> Prediction:
    """predict on a built flight: the one definition of what the model predicts, which
    ModelFit.curves comes from too."""
    tau_d, tau_m = _value(values, "tau_d"), _value(values, "tau_m")
    if not (math.isfinite(tau_d) and math.isfinite(tau_m)):
        lag = _value(values, "lag_total")
        tau_d, tau_m = 0.0, (lag if math.isfinite(lag) else 0.0)
    tau_m_up, tau_m_down_v = _value(values, "tau_m_up"), _value(values, "tau_m_down")
    tau_m_down: float | None = None
    if math.isfinite(tau_m_up) and math.isfinite(tau_m_down_v):
        tau_m, tau_m_down = tau_m_up, tau_m_down_v
    a, c = _value(values, "a"), _value(values, "c")
    a = a if math.isfinite(a) else thr_mdl_fac
    c = c if math.isfinite(c) else 0.0
    trim = np.zeros(3) if trim is None else np.asarray(trim, dtype=np.float64)
    a_part, b_part = f.filtered(tau_d, tau_m, c, tau_m_down)
    reg = (1.0 - a) * a_part + a * b_part
    measured, predicted = {}, {}
    thrust, mu_z = _value(values, "thrust_per_kg"), _value(values, "mu_z")
    if math.isfinite(thrust) and math.isfinite(mu_z):
        measured["z"], predicted["z"] = f.f_z, -thrust * reg[0] - mu_z * f.w_z
    ub, rows = f.commands(tau_d, tau_m, c, tau_m_down)
    drive = rate = yaw_spin = None
    if f.dynamic:
        torque = zero_phase(f.band, (1.0 - a) * rows[2:5] + a * rows[5:8], f.pieces)
        m_spin_raw = ub @ f.mix[:, 3]
        yaw_spin = zero_phase(f.band, m_spin_raw[None, :], f.pieces)[0]
        yaw_inertia = _value(values, "yaw_inertia")
        yaw_spin_dot: np.ndarray | None = None
        if math.isfinite(yaw_inertia) and yaw_inertia != 0.0:
            m_spin_acc = zero_phase(
                f.band, _causal(f.dgyro, m_spin_raw[None, :], f.pieces), f.pieces
            )[0]
            yaw_spin_dot = np.zeros(f.n, dtype=np.float64)
            for i0, i1 in f.pieces:
                if i1 - i0 >= 2:
                    yaw_spin_dot[i0:i1] = np.gradient(m_spin_acc[i0:i1], f.t[i0:i1])
        drive = np.full((3, f.n), math.nan)
        for i, (ch, axis) in enumerate((("x", "x"), ("y", "y"), ("yaw", "z"))):
            eff, damp = _value(values, f"eff_{axis}"), _value(values, f"damp_{axis}")
            speed = _value(values, f"speed_{axis}")
            speed = speed if math.isfinite(speed) else 0.0
            cross_key = SPEED_CROSS_KEYS[i] if i < 2 else ""
            speed_cross = _value(values, cross_key) if cross_key else math.nan
            speed_cross = speed_cross if math.isfinite(speed_cross) else 0.0
            coup = _value(values, f"coupling_{axis}")
            coup = coup if math.isfinite(coup) else 0.0
            if math.isfinite(eff):
                drive[i] = eff * torque[i] + speed * f.v_band[i] + coup * f.w_cross_band[i]
                if i < 2 and speed_cross != 0.0:
                    drive[i] = drive[i] + speed_cross * f.v_band[1 - i]
            if math.isfinite(eff) and math.isfinite(damp):
                measured[ch] = f.wdot[i]
                predicted[ch] = (eff * reg[i + 1] - damp * f.w[i] + speed * f.v[i]
                                 + coup * f.w_cross[i] + trim[i])
                if i < 2 and speed_cross != 0.0:
                    predicted[ch] = predicted[ch] + speed_cross * f.v[1 - i]
                if i == 2 and yaw_spin_dot is not None:
                    predicted[ch] = predicted[ch] + yaw_inertia * yaw_spin_dot
        rate = f.w_band
    return Prediction(t=f.t, stretch=f.stretch, dynamic=f.dynamic, measured=measured,
                      predicted=predicted, drive=drive, rate=rate,
                      command_sum=ub.sum(axis=1) / ub.shape[1], yaw_spin=yaw_spin)
