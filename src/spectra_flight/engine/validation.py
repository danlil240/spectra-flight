"""Validation's scoring: one log against one model file, on data the fit did not see
(docs/design/2026-11-25-validation-export-multicopter.md, "Validation").

What is scored: the log's model samples (model_samples, with the ground velocity for w_z and no
wind, whatever the model's flights had), restricted to the flight's hold-out spans when the log
is in the model file with some, the whole flight when the log is not in it, and the whole
flight marked in-sample (grades capped at C) when it is in it with none. A log that could not
be matched to the model's flights (no SHA-256) is scored as a new flight but capped and marked
in-sample too: it may be one. Every AxisScore says whether it is on data the fit saw
(`in_sample`). The per-flight terms (the rotational trims and V_ref) are the model file's for a
flight it fitted, per axis where the file has a number; otherwise they are taken from the scored
samples: V_ref their median voltage, each trim the mean of measured minus predicted at zero
trim. A missing damping, lag or mu_z is taken as 0 and the axis says so; a missing
effectiveness or thrust per kg leaves its axis not scored.

The prediction (fit.predict) is cut into windows of WINDOW_S stepping WINDOW_STEP_S, each inside
one stretch and starting SETTLE_S after it (the filters' settling). Per window:

- level 1: the RMS of predicted minus measured angular acceleration and body z specific force;
- level 2: per rotational axis, the model integrated from the measured rate at the window's
  start, the drive plus the trim held over each step with the damping on the model's own rate
  (exact for a held drive), against the measured rate: the error's RMS and its value at the
  window's end; for body z, the integral of predicted minus measured specific force (m/s).

Over a set of windows (all, or one regime's): roll, pitch and yaw are graded from the level 2
normalised error (sqrt of the summed squared window errors over that of the measured rate's
RMS about its window-start value), "not excited" when that rate is below EXCITED_RATE_RAD_S;
thrust from the size of its bias, its level 1 error given only when the summed command spans
EXCITED_COMMAND_SPAN. A set of fewer than MIN_WINDOWS windows is not graded.

The drag is scored on the drag job's samples (prepare_samples) inside the scored spans (all of
them for a flight not held out in spans), over the whole flight, not per window or regime: the
wind and the accelerometer bias solved there with the model's coefficients held (held_drag; a
missing bcoef or mcoef taken as 0, and said), then the level 1 normalised error of body x and y
specific force together, over the body axes the drag job would call flown (limits.flown, with
the solved wind): neither is "not excited", ungraded. The drag job fits a whole log, so the
drag of a flight in the model is in-sample (graded C at best) unless the flight was held out
whole (its `fitted` false). A log without model samples still has its drag scored; only a log
with neither raises NotApplicable.

Several logs (validate_logs, `spectra-flight validate`): each scored as above, then their
windows pooled and scored as one set by the code that scores one log's (so a pool of one log is
that log's score), the drag from the logs' summed squares (pooled_drag). In-sample logs stay out
of the pool when another log is not. The report is written as MODEL.validation.json
(validation_file.py, re-exported here).
"""

from __future__ import annotations

import datetime as _dt
import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from spectra_flight import __version__

from .air_velocity import resolve_wind
from .analyzers._common import sig
from .analyzers.base import AnalysisContext, NotApplicable
from .analyzers.drag.fit import held_drag
from .analyzers.drag.limits import FLOWN_MS
from .analyzers.drag.limits import flown as flown_axis
from .analyzers.drag.samples import DragSamples, prepare_samples
from .analyzers.model.fit import KEYS, Prediction, predict
from .analyzers.model.samples import ModelSamples, model_samples, within
from .analyzers.vtol.frames import standard_hover_log, tailsitter_fw_log
from .model_file import ModelFile, file_sha256
from .rotors import GeometryError, hover_rotor_geometry, rotor_geometry
from .validation_file import (  # noqa: F401 (re-exported: the file's I/O lives apart)
    AXES,
    REGIMES,
    SCOPES,
    VALIDATION_FORMAT,
    VALIDATION_MODES,
    VALIDATION_VERSION,
    AxisScore,
    Report,
    ValidationError,
    read_validation,
    validation_path,
    write_validation,
)
from .vehicle_file import VehicleData

WINDOW_S, WINDOW_STEP_S, SETTLE_S, MIN_WINDOWS = 1.0, 0.5, 0.5, 10
HORIZONS_S = (1.0, 2.0, 5.0, 10.0)  # multi-horizon rate prediction curves (reported, not graded)
# The grades (docs/design/2026-11-25-validation-export-multicopter-record.md, R-11, R-12).
# Roll, pitch, yaw: a scale by meaning, not limits fitted between measured values. The level 2
# normalised error is about the relative error of the model's gain (synthetic: 20 % wrong
# 0.185, 60 % wrong 0.50), so A, B, C read "about 10, 20, 30 % off", and none is worse than a
# B-graded coefficient's interval promises. On SIH, per flight over all windows, the model of
# the vehicle that flew scores 0.041 to 0.151 on the stock-gain flights and 0.262 on the
# tripled rate gains; the changed vehicle's model 0.300 to 0.418 (stock-1's roll, 0.2998, on
# the line).
GRADE_ERROR = (("A", 0.1), ("B", 0.2), ("C", 0.3))  # roll, pitch, yaw: level 2
GRADE_BIAS_PCT = (("A", 2.0), ("B", 5.0), ("C", 10.0))  # the spec's values (R-12)
GRADE_DRAG_ERROR = (("A", 0.2), ("B", 0.4), ("C", 0.7))  # the spec's starting values, not set
# from any measured floor (the SIH model runs have no drag)
EXCITED_RATE_RAD_S = 0.05  # pooled RMS of the rate about its window start below this: "not excited"
EXCITED_COMMAND_SPAN = 0.1  # summed command per rotor, 1st to 99th percentile

# the regimes' rules over a window, the first that applies (the spec's starting values)
AGGRESSIVE_TILT_DEG = 25.0  # maximum tilt
AGGRESSIVE_RATE_RAD_S = 1.0  # RMS of the body rate's norm
CLIMB_SPEED_M_S = 1.0  # mean vertical speed, either way
FORWARD_SPEED_M_S = 5.0  # mean horizontal speed
HOVER_SPEED_H_M_S, HOVER_SPEED_V_M_S = 1.0, 0.5

_ROTATIONAL = ("roll", "pitch", "yaw")
_CHANNEL = {"roll": "x", "pitch": "y", "yaw": "yaw", "thrust": "z"}  # Prediction's channels
_AXIS_KEY = {"roll": "x", "pitch": "y", "yaw": "z"}  # eff_* and damp_*
_SPAN_PERCENTILES = (1.0, 99.0)
_NO_DRAG = "not scored: drag scoring"  # score_prediction's; score_log scores the drag
_DRAG_KEYS = ("bcoef_x", "bcoef_y", "mcoef")
_NO_DRAG_MODEL = "not scored: the model has no drag"
_DRAG_IN_SAMPLE = "in-sample: the drag job fits the whole log"
# a log not matched to the model's flights is not known to be one the drag job fitted
_DRAG_MAY_BE_IN_SAMPLE = ("may be in-sample: the log could not be matched to the model's flights "
                          "(its SHA-256 is not known)")
_DRAG_NO_REGIMES = "not scored: drag is scored over the whole flight"
_NO_DAMPING = "damping taken as 0: the model has none"
_NO_LAG = "lag taken as 0: the model has none"
_NO_MU_Z = "body z drag taken as 0: the model has none"
_NO_MEAN_FORCE = "not scored: no mean specific force"
_W_Z = "w_z from the ground velocity (no wind)"
_SOURCE = {
    "model file": "the model file",
    "this flight": "this flight",
    "zero (strict)": "zero (strict mode)",
    "model file (median)": "the model file (median of fitted flights)",
}
_BOTH = "model file and this flight"  # Score.trim_source: some trims from each
_UNMATCHED = ("The log could not be matched to the model's flights (its SHA-256 is not known), "
              "so its score may be in-sample.")


@dataclass(frozen=True)
class Flow:
    """What the regimes are told from, on Prediction.t."""

    tilt_deg: np.ndarray  # (n,)
    rate_rad_s: np.ndarray  # (n,) the norm of the body rate
    speed_h: np.ndarray  # (n,) m/s
    speed_v: np.ndarray  # (n,) m/s, v_z positive down


@dataclass(frozen=True)
class Windows:
    t0: np.ndarray  # (w,) s
    t1: np.ndarray  # (w,) s
    regime: list[str]  # (w,) of REGIMES
    accel_err: dict[str, np.ndarray]  # axis -> (w,) level 1 RMS error (the axes predicted)
    rate_err: dict[str, np.ndarray]  # roll, pitch, yaw -> (w,) level 2 RMS (the axes driven)
    rate_end_err: dict[str, np.ndarray]  # -> (w,) model minus measured at the window's end
    dv_err: np.ndarray  # (w,) m/s, body z, level 2 (nan when thrust is not predicted)
    # what a set of windows is scored from, with the prediction's samples (_set_scores):
    rate_ref: dict[str, np.ndarray] = field(default_factory=dict)  # -> (w,) the measured
    # rate's RMS about its window-start value (the level 2 reference)
    bounds: np.ndarray = field(default_factory=lambda: np.zeros((0, 2), dtype=np.int64))  # (w,
    # 2) [k0, k1) of each window's samples in the prediction
    not_scored: dict[str, str] = field(default_factory=dict)  # axis -> why, for this log


@dataclass(frozen=True)
class Score:
    scope: str  # "holdout" | "new_flight" | "in_sample"
    scope_note: str  # one sentence: what was scored, and the per-flight terms
    scored_s: float  # the seconds the windows cover
    spans: list[tuple[float, float]]  # the hold-out spans, or the scored stretches
    trim: tuple[float | None, float | None, float | None]  # rad/s^2; None: no trim (the axis
    # is not predicted: no effectiveness, or a log too slow for the rotational axes)
    trim_source: str  # "model file" | "this flight" | "model file and this flight" (per axis)
    axes: dict[str, AxisScore]  # AXES, all windows
    regimes: dict[str, dict[str, AxisScore]]  # regime -> axis -> score
    windows: Windows  # empty without model samples
    prediction: Prediction | None  # None: the log has no model samples (only the drag scored)
    # the drag's sums, for pooling it over logs: (squared error, squared reference) summed over
    # the drag samples and both axes; None: the drag not scored
    drag_sums: tuple[float, float] | None = None
    drag_in_sample: bool = False  # the drag job saw this log (a flight in the model)
    drag_flown: str = ""  # the body axes the drag was scored on: "xy", "x", "y"; "": not scored
    # the rotational and thrust scores are on data the fit saw: an in-sample log, or one that
    # could not be matched to the model's flights (it may be one)
    in_sample: bool = False
    # Optional per-phase (Prediction, Windows) pairs (used by VTOL so hover thrust and hover/cruise
    # rotational windows pool cleanly without cross-phase channel contamination)
    extra_parts: tuple[tuple[Prediction, Windows], ...] = ()
    mode: str = "conditional"  # "conditional" | "strict"
    wind_source: str = "ground_velocity"
    wind_ne: tuple[float, float] | None = None
    nuisance: dict[str, dict[str, object]] = field(default_factory=dict)
    horizons: dict[str, dict[str, float | None]] = field(default_factory=dict)

    def score_parts(self) -> list[tuple[Prediction, Windows]]:
        if self.extra_parts:
            return list(self.extra_parts)
        return [(self.prediction, self.windows)] if self.prediction is not None else []


# --- labels and grades ---------------------------------------------------------------------


def regime_of(tilt_deg: float, rate_rms: float, speed_h: float, speed_v: float) -> str:
    """The window's regime, the first rule that applies: its maximum tilt, the RMS of its body
    rate, its mean horizontal and vertical speeds."""
    if tilt_deg > AGGRESSIVE_TILT_DEG or rate_rms > AGGRESSIVE_RATE_RAD_S:
        return "aggressive"
    if abs(speed_v) > CLIMB_SPEED_M_S:
        return "climb_descent"
    if speed_h > FORWARD_SPEED_M_S:
        return "forward"
    if speed_h < HOVER_SPEED_H_M_S and abs(speed_v) < HOVER_SPEED_V_M_S:
        return "hover"
    return "other"


def grade(value: float, table: Sequence[tuple[str, float]], in_sample: bool = False) -> str:
    """The grade of the size of `value` against (grade, limit) rows, best first; "none" above
    the last or for a nan. In-sample, A and B become C."""
    size = abs(value)
    for name, limit in table:
        if size <= limit:
            return "C" if in_sample and name in ("A", "B") else name
    return "none"


# --- windows -------------------------------------------------------------------------------


def _pieces(stretch: np.ndarray) -> list[tuple[int, int]]:
    """[i0, i1) of each run of one stretch id."""
    if len(stretch) == 0:
        return []
    edges = np.flatnonzero(np.diff(stretch) != 0) + 1
    bounds = [0, *edges.tolist(), len(stretch)]
    return list(zip(bounds[:-1], bounds[1:], strict=True))


def _windows(t: np.ndarray, stretch: np.ndarray) -> list[tuple[int, int, float]]:
    """(k0, k1, t0) of each window: samples t0 <= t < t0 + WINDOW_S (to half a step), inside one
    stretch whose samples reach the window's end, starting SETTLE_S after the stretch does and
    every WINDOW_STEP_S after that."""
    out = []
    for i0, i1 in _pieces(stretch):
        ts = t[i0:i1]
        if len(ts) < 2:
            continue
        dt = float(np.median(np.diff(ts)))
        covered = ts[-1] + dt  # the last sample holds until the next would come
        j = 0
        while True:
            t0 = float(ts[0]) + SETTLE_S + j * WINDOW_STEP_S
            if t0 + WINDOW_S > covered + 0.5 * dt:
                break
            k0, k1 = np.searchsorted(ts, [t0 - 0.5 * dt, t0 + WINDOW_S - 0.5 * dt]) + i0
            out.append((int(k0), int(k1), t0))
            j += 1
    return out


def _integrated(rate0: float, drive: np.ndarray, t: np.ndarray, damping: float) -> np.ndarray:
    """The model's rate from rate0, the drive held over each step, damped on its own rate: the
    exact solution w[k+1] = w[k] e^(-d dt) + drive[k] (1 - e^(-d dt)) / d (dt for d = 0)."""
    dt = np.diff(t)
    x = drive[:-1]
    if damping == 0.0:
        return rate0 + np.concatenate([[0.0], np.cumsum(x * dt)])
    big_d = np.concatenate([[0.0], np.cumsum(damping * dt)])
    gain = x * (1.0 - np.exp(-damping * dt)) / damping
    return np.exp(-big_d) * (rate0 + np.concatenate([[0.0], np.cumsum(gain * np.exp(big_d[1:]))]))


def _integrated_with_spin(
    rate0: float,
    drive: np.ndarray,
    t: np.ndarray,
    damping: float,
    yaw_spin: np.ndarray,
    yaw_inertia: float,
) -> np.ndarray:
    """Exact angular-momentum integration of dr/dt + d*r = drive + yaw_inertia * d(yaw_spin)/dt
    via h = r - yaw_inertia * yaw_spin."""
    h0 = rate0 - yaw_inertia * float(yaw_spin[0])
    rhs = drive - damping * yaw_inertia * yaw_spin
    return _integrated(h0, rhs, t, damping) + yaw_inertia * yaw_spin


def _integrated_tv(rate0: float, drive: np.ndarray, t: np.ndarray,
                   damp_rate: np.ndarray) -> np.ndarray:
    """Exact per-step exponential integration for time-varying non-negative damping d[k] (1/s)."""
    n = len(t)
    w = np.empty(n, dtype=np.float64)
    w[0] = rate0
    for k in range(n - 1):
        dt = float(t[k + 1] - t[k])
        d = float(damp_rate[k])
        u = float(drive[k])
        if d > 1e-9:
            e = math.exp(-d * dt)
            w[k + 1] = w[k] * e + (u / d) * (1.0 - e)
        else:
            w[k + 1] = w[k] + u * dt
    return w


def _rms(x: np.ndarray) -> float:
    return float(np.sqrt(np.mean(x * x)))


# --- one prediction's scores ---------------------------------------------------------------


def _value(values: Mapping[str, float], key: str) -> float:
    value = values.get(key)
    return math.nan if value is None else float(value)


def _not_scored(p: Prediction, values: Mapping[str, float], rate_hz: float | None,
                why: str = "") -> dict[str, str]:
    """axis -> why it is not scored, for the axes that are not. An axis the prediction does
    not carry (a rotational axis without the drive or the rate, thrust without "z": nothing was
    predicted, `why`) is one of them, so no score looks for what is not there."""
    out = {"drag": _NO_DRAG}
    nothing = f"not scored: {why}" if why else "not scored: nothing was predicted"
    for axis in _ROTATIONAL:
        if not p.dynamic:
            out[axis] = (f"not scored: logged at {rate_hz:.0f} Hz" if rate_hz
                         else "not scored: logged too slowly for the rotational axes")
        elif not math.isfinite(_value(values, f"eff_{_AXIS_KEY[axis]}")):
            out[axis] = f"not scored: the model has no {axis} effectiveness"
        elif p.drive is None or p.rate is None:
            out[axis] = nothing
    if not math.isfinite(_value(values, "thrust_per_kg")):
        out["thrust"] = "not scored: the model has no thrust per kg"
    elif "z" not in p.measured:
        out["thrust"] = nothing
    return out


def _undamped(values: Mapping[str, float]) -> set[str]:
    """The rotational axes whose effectiveness the model has but not their damping."""
    return {axis for axis in _ROTATIONAL
            if math.isfinite(_value(values, f"eff_{_AXIS_KEY[axis]}"))
            and not math.isfinite(_value(values, f"damp_{_AXIS_KEY[axis]}"))}


def _no_mu_z(values: Mapping[str, float]) -> bool:
    """The model has thrust per kg but not its body z drag: predicted with mu_z taken as 0."""
    return (math.isfinite(_value(values, "thrust_per_kg"))
            and not math.isfinite(_value(values, "mu_z")))


def _lagless(values: Mapping[str, float]) -> bool:
    """The model has neither the delay and lag apart nor their total: fit.predict takes no lag."""
    split = all(math.isfinite(_value(values, key)) for key in ("tau_d", "tau_m"))
    return not split and not math.isfinite(_value(values, "lag_total"))


def _assumed(values: Mapping[str, float]) -> dict[str, str]:
    """axis -> what the prediction took for a coefficient the model does not have, said in the
    axis's note: a missing damping as 0 (that axis), a missing mu_z as 0 (thrust), a missing
    lag as 0 (every axis the commands drive)."""
    out = {axis: _NO_DAMPING for axis in _undamped(values)}
    if _no_mu_z(values):
        out["thrust"] = _NO_MU_Z
    if _lagless(values):
        for axis in (*_ROTATIONAL, "thrust"):
            out[axis] = _with_note(out.get(axis, ""), _NO_LAG)
    return out


def _with_note(note: str, extra: str) -> str:
    return f"{note}; {extra}" if note and extra else note or extra


def score_prediction(p: Prediction, flow: Flow, values: Mapping[str, float],
                     in_sample: bool = False, *, trim: Sequence[float] | None = None,
                     rate_hz: float | None = None, why: str = "") -> tuple[Windows, dict, dict]:
    """The windows of one prediction and their scores: (Windows, axis -> AxisScore over all
    windows, regime -> axis -> AxisScore). `values` are the model's coefficients (fit.KEYS, nan
    where not determined; an axis with an effectiveness and no damping is scored with the
    damping taken as 0, thrust with no mu_z with it as 0, a model with no lag with no lag, and
    each says so); `trim` the rotational trims the prediction was made with (level 2 adds them
    to the drive; None: zeros); `rate_hz` the log's rate, named when it is too slow for the
    rotational axes; `why` why nothing was predicted, for an empty prediction."""
    trim = np.zeros(3) if trim is None else np.asarray(trim, dtype=np.float64)
    bounds = _windows(p.t, p.stretch)
    w = len(bounds)
    t0 = np.array([b[2] for b in bounds], dtype=np.float64)
    skip = _not_scored(p, values, rate_hz, why)
    assumed = _assumed(values)

    regime = [regime_of(float(np.max(flow.tilt_deg[k0:k1])), _rms(flow.rate_rad_s[k0:k1]),
                        float(np.mean(flow.speed_h[k0:k1])), float(np.mean(flow.speed_v[k0:k1])))
              for k0, k1, _ in bounds]

    accel_err = {}
    for axis, ch in _CHANNEL.items():
        if axis not in skip and ch in p.measured:
            error = p.predicted[ch] - p.measured[ch]
            accel_err[axis] = np.array([_rms(error[k0:k1]) for k0, k1, _ in bounds])

    rate_err, rate_end_err, rate_ref = {}, {}, {}
    yaw_inertia = _value(values, "yaw_inertia")
    use_yaw_spin = (
        math.isfinite(yaw_inertia) and yaw_inertia != 0.0 and p.yaw_spin is not None
    )
    for i, axis in enumerate(_ROTATIONAL):
        if axis in skip:  # (an axis not skipped has the drive and the rate: _not_scored)
            continue
        damping = _value(values, f"damp_{_AXIS_KEY[axis]}")
        damping = damping if math.isfinite(damping) else 0.0
        drive = p.drive[i] + trim[i]
        errs, ends, refs = np.empty(w), np.empty(w), np.empty(w)
        for j, (k0, k1, _) in enumerate(bounds):
            rate = p.rate[i, k0:k1]
            if axis == "yaw" and use_yaw_spin and p.yaw_spin is not None:
                pred_r = _integrated_with_spin(
                    float(rate[0]), drive[k0:k1], p.t[k0:k1], damping,
                    p.yaw_spin[k0:k1], yaw_inertia,
                )
            else:
                pred_r = _integrated(float(rate[0]), drive[k0:k1], p.t[k0:k1], damping)
            error = pred_r - rate
            errs[j], ends[j], refs[j] = _rms(error), error[-1], _rms(rate - rate[0])
        rate_err[axis], rate_end_err[axis], rate_ref[axis] = errs, ends, refs

    dv_err = np.full(w, math.nan)
    if "thrust" not in skip:  # (then "z" is predicted: _not_scored)
        error = p.predicted["z"] - p.measured["z"]
        for j, (k0, k1, _) in enumerate(bounds):
            e, ts = error[k0:k1], p.t[k0:k1]
            dv_err[j] = float(np.sum(0.5 * (e[1:] + e[:-1]) * np.diff(ts)))

    windows = Windows(t0=t0, t1=t0 + WINDOW_S, regime=regime, accel_err=accel_err,
                      rate_err=rate_err, rate_end_err=rate_end_err, dv_err=dv_err,
                      rate_ref=rate_ref,
                      bounds=np.array([b[:2] for b in bounds], dtype=np.int64).reshape(-1, 2),
                      not_scored=skip)
    every, per_regime = _all_scores([(p, windows)], assumed, in_sample)
    return windows, every, per_regime


_Part = tuple[Prediction, Windows]  # one log's prediction and its windows


def _all_scores(parts: Sequence[_Part], assumed: Mapping[str, str], in_sample: bool
                ) -> tuple[dict[str, AxisScore], dict[str, dict[str, AxisScore]]]:
    """(axis -> AxisScore over all the parts' windows, regime -> axis -> AxisScore over the
    windows of that regime), the windows of every part scored as one set; `assumed` (_assumed)
    is added to the axes' notes."""
    every = _set_scores([(p, w, np.arange(len(w.t0))) for p, w in parts], assumed, in_sample)
    per_regime = {}
    for r in REGIMES:
        chosen = [(p, w, np.flatnonzero(np.asarray(w.regime, dtype=object) == r))
                  for p, w in parts]
        per_regime[r] = _set_scores(chosen, assumed, in_sample)
    return every, per_regime


def _set_scores(chosen: Sequence[tuple[Prediction, Windows, np.ndarray]],
                assumed: Mapping[str, str], in_sample: bool) -> dict[str, AxisScore]:
    """Each axis over one set of windows: the windows `chosen` (indices) of each prediction. A
    prediction whose log does not score an axis takes no part in it; when none does, the first's
    reason is the axis's note."""
    out = {}
    for axis in AXES:
        live = [(p, w, c) for p, w, c in chosen if axis not in w.not_scored]
        if not live:
            out[axis] = AxisScore(0, None, None, None, "none", chosen[0][1].not_scored[axis],
                                  in_sample)
            continue
        n = sum(len(c) for _, _, c in live)
        samples = [(p, _mask(p, w, c)) for p, w, c in live]
        accel = _level_1(samples, _CHANNEL[axis]) if n else None
        error = bias = None
        refs = np.zeros(0)
        if axis == "thrust":
            accel, bias = _thrust(samples, accel) if n else (None, None)
            size = bias
        elif n:  # (a prediction without windows may have no rates: an empty one)
            refs = np.concatenate([w.rate_ref[axis][c] for _, w, c in live if len(c)])
            errors = np.concatenate([w.rate_err[axis][c] for _, w, c in live if len(c)])
            error = size = _level_2(errors, refs)
        else:
            size = None
        name, note = "none", ""
        if n < MIN_WINDOWS:
            note = f"too few windows ({n})"
        elif axis == "thrust" and bias is None:
            note = _NO_MEAN_FORCE
        elif axis != "thrust" and _rms(refs) < EXCITED_RATE_RAD_S:
            note = "not excited"
        else:
            limits = GRADE_BIAS_PCT if axis == "thrust" else GRADE_ERROR
            name = grade(size, limits, in_sample) if size is not None else "none"
        note = _with_note(note, assumed.get(axis, ""))
        out[axis] = AxisScore(n, accel, error, bias, name, note, in_sample)
    return out


def _mask(p: Prediction, w: Windows, chosen: np.ndarray) -> np.ndarray:
    """The prediction's samples inside the chosen windows."""
    mask = np.zeros(len(p.t), dtype=bool)
    for k0, k1 in w.bounds[chosen]:
        mask[k0:k1] = True
    return mask


def _level_1(samples: Sequence[tuple[Prediction, np.ndarray]], ch: str) -> float | None:
    """RMS of predicted minus measured over the samples (each prediction's masked ones), over
    the RMS of the measured about its mean there."""
    have = [(p, mask) for p, mask in samples if ch in p.measured]
    if not have or not any(mask.any() for _, mask in have):
        return None
    measured = np.concatenate([p.measured[ch][mask] for p, mask in have])
    predicted = np.concatenate([p.predicted[ch][mask] for p, mask in have])
    spread = _rms(measured - measured.mean())
    return _rms(predicted - measured) / spread if spread > 0.0 else None


def _level_2(errors: np.ndarray, refs: np.ndarray) -> float | None:
    ref = float(np.sqrt(np.sum(refs * refs)))
    return float(np.sqrt(np.sum(errors * errors))) / ref if ref > 0.0 else None


def _thrust(samples: Sequence[tuple[Prediction, np.ndarray]], accel: float | None
            ) -> tuple[float | None, float | None]:
    """(level 1 normalised error when the summed command was excited, bias in per cent; None
    when the mean measured specific force is 0), over the samples of the scored windows (each
    prediction's mask; one that does not predict "z" takes no part). The bias is the mean of
    predicted minus measured over the signed mean measured: the body z specific force is
    negative in flight, so a positive bias means the model predicts more thrust than the flight
    shows."""
    samples = [(p, mask) for p, mask in samples if "z" in p.measured and mask.any()]
    if not samples:
        return None, None
    measured = np.concatenate([p.measured["z"][mask] for p, mask in samples])
    predicted = np.concatenate([p.predicted["z"][mask] for p, mask in samples])
    command = np.concatenate([p.command_sum[mask] for p, mask in samples])
    mean = float(measured.mean())
    bias = 100.0 * float(np.mean(predicted - measured)) / mean if mean else None
    lo, hi = np.percentile(command, _SPAN_PERCENTILES)
    return (accel if hi - lo >= EXCITED_COMMAND_SPAN else None), bias


# --- one log -------------------------------------------------------------------------------


def _flow(ctx: AnalysisContext, s: ModelSamples, t: np.ndarray,
          wind_ne: tuple[float, float] | np.ndarray | None = None) -> Flow:
    """Tilt from the attitude, the body rate's norm from the samples, and the horizontal/vertical
    speed (air-relative when wind_ne is given, else ground speed), on the times t."""
    q = [sig(ctx, f"attitude.q{i}") for i in range(4)]
    v = [sig(ctx, f"velocity.{axis}") for axis in "xyz"]
    if any(x is None for x in q) or any(x is None for x in v):
        raise NotApplicable("the log has no attitude or no local position")
    tq = np.asarray(q[0].t, dtype=np.float64)  # the tilt on the attitude's own times first
    qw, qx, qy, qz = (np.interp(tq, np.asarray(c.t, np.float64), np.asarray(c.y, np.float64))
                      for c in q)
    norm2 = qw * qw + qx * qx + qy * qy + qz * qz
    with np.errstate(invalid="ignore", divide="ignore"):  # body z against down: R[2, 2]
        cos_tilt = np.clip(1.0 - 2.0 * (qx * qx + qy * qy) / norm2, -1.0, 1.0)
    ok = np.isfinite(cos_tilt)
    tilt = np.interp(t, tq[ok], np.degrees(np.arccos(cos_tilt[ok])))
    vel = [np.interp(t, np.asarray(c.t, np.float64), np.asarray(c.y, np.float64)) for c in v]
    vx, vy = vel[0], vel[1]
    if wind_ne is not None:
        w_arr = np.asarray(wind_ne, dtype=np.float64)
        if w_arr.ndim == 1:
            vx = vx - w_arr[0]
            vy = vy - w_arr[1]
        else:
            vx = vx - w_arr[:, 0]
            vy = vy - w_arr[:, 1]
    w = np.stack([np.interp(t, s.t, s.w[:, i]) for i in range(3)])
    return Flow(tilt_deg=tilt, rate_rad_s=np.sqrt((w * w).sum(axis=0)),
                speed_h=np.hypot(vx, vy), speed_v=vel[2])


def _horizon_errors(p: Prediction, values: Mapping[str, float],
                    trim: Sequence[float]) -> dict[str, dict[float, float | None]]:
    """Normalized integrated angular-rate prediction error at HORIZONS_S (1, 2, 5, 10 s) per
    rotational axis, for comparing model drift across horizons without changing 1 s grading."""
    out: dict[str, dict[float, float | None]] = {}
    if not p.dynamic or p.drive is None or p.rate is None or len(p.t) < 2:
        return out
    t, stretch = p.t, p.stretch
    pieces = _pieces(stretch)
    yaw_inertia = _value(values, "yaw_inertia")
    use_yaw_spin = (
        math.isfinite(yaw_inertia) and yaw_inertia != 0.0 and p.yaw_spin is not None
    )
    for i, axis in enumerate(_ROTATIONAL):
        drive = p.drive[i]
        if not np.all(np.isfinite(drive)):
            continue
        raw_d = values.get(f"damp_{_AXIS_KEY[axis]}", math.nan)
        damp = 0.0 if not math.isfinite(raw_d) else float(raw_d)
        tr = float(trim[i])
        axis_map: dict[float, float | None] = {}
        for horizon in HORIZONS_S:
            step = max(0.5, 0.5 * horizon)
            sq_err = 0.0
            sq_ref = 0.0
            n_win = 0
            for i0, i1 in pieces:
                ts = t[i0:i1]
                if len(ts) < 2 or ts[-1] - ts[0] < SETTLE_S + horizon:
                    continue
                t_start = ts[0] + SETTLE_S
                while t_start + horizon <= ts[-1] + 1e-9:
                    k0 = i0 + int(np.searchsorted(ts, t_start, side="left"))
                    k1 = i0 + int(np.searchsorted(ts, t_start + horizon, side="right"))
                    if k1 - k0 >= 2:
                        w_meas = p.rate[i, k0:k1]
                        if axis == "yaw" and use_yaw_spin and p.yaw_spin is not None:
                            w_hat = _integrated_with_spin(
                                float(w_meas[0]), drive[k0:k1] + tr, t[k0:k1], damp,
                                p.yaw_spin[k0:k1], yaw_inertia,
                            )
                        else:
                            w_hat = _integrated(float(w_meas[0]), drive[k0:k1] + tr, t[k0:k1], damp)
                        diff = w_hat - w_meas
                        ref = w_meas - w_meas[0]
                        sq_err += float(np.mean(diff * diff))
                        sq_ref += float(np.mean(ref * ref))
                        n_win += 1
                    t_start += step
            if n_win > 0 and sq_ref > 1e-18:
                axis_map[horizon] = float(math.sqrt(sq_err / sq_ref))
            else:
                axis_map[horizon] = None
        out[axis] = axis_map
    return out


def _empty(dynamic: bool) -> Prediction:
    nothing = np.zeros(0)
    return Prediction(t=nothing, stretch=np.zeros(0, dtype=np.int64), dynamic=dynamic,
                      measured={}, predicted={}, drive=None, rate=None, command_sum=nothing)


def _stretch_spans(s: ModelSamples) -> list[tuple[float, float]]:
    return [(float(s.t[i0]), float(s.t[i1 - 1])) for i0, i1 in _pieces(s.stretch)]


def _covered(t0: np.ndarray, t1: np.ndarray) -> float:
    """The seconds the union of [t0, t1) covers."""
    total, end = 0.0, -math.inf
    for a, b in sorted(zip(t0.tolist(), t1.tolist(), strict=True)):
        if b > end:
            total += b - max(a, end)
            end = b
    return total


# --- the drag ------------------------------------------------------------------------------


def _drag_within(s: DragSamples, spans: Sequence[tuple[float, float]]) -> DragSamples:
    """The drag samples inside the spans."""
    keep = np.zeros(len(s.t), dtype=bool)
    for a, b in spans:
        keep |= (s.t >= a) & (s.t <= b)
    return replace(s, t=s.t[keep], v_ned=s.v_ned[keep], r_bn=s.r_bn[keep], yaw=s.yaw[keep],
                   f_xy=s.f_xy[keep], f_z=s.f_z[keep], rho=s.rho[keep], tilt=s.tilt[keep],
                   autopilot_wind=None if s.autopilot_wind is None else s.autopilot_wind[keep])


def _drag_score(drag: Mapping[str, float | None], samples: DragSamples | None, why: str,
                spans: Sequence[tuple[float, float]] | None, in_sample: bool,
                log_in_sample: bool = False, unmatched: bool = False, *,
                mode: str = "conditional",
                wind_ne: tuple[float, float] | None = None
                ) -> tuple[AxisScore, tuple[float, float] | None, str, dict[str, dict]]:
    """The drag over the drag samples inside `spans` (None: all of them), the model's
    coefficients `drag` (bcoef_x, bcoef_y, mcoef; None where not determined) held; and its
    sums (_drag_graded), None when it is not scored or not excited.

    In conditional mode, solves wind (unless autopilot airspeed wind or explicit wind_ne is given)
    and body x/y accel bias on the scored samples. In strict mode, freezes accel bias to 0 and
    uses only independent wind. Returns (score, sums, flown_axes, drag_nuisance)."""
    def none(note: str, n: int = 0) -> tuple[AxisScore, None, str, dict[str, dict]]:
        return AxisScore(n, None, None, None, "none", note, in_sample if n else log_in_sample
                         ), None, "", {}

    if all(drag[key] is None for key in _DRAG_KEYS):
        return none(_NO_DRAG_MODEL)
    for key in ("bcoef_x", "bcoef_y"):  # k is 1 / bcoef: a ballistic coefficient is positive
        value = drag[key]
        if value is not None and not (math.isfinite(float(value)) and float(value) > 0.0):
            return none(f"not scored: {key} must be positive")
    if samples is None:
        return none(f"not scored: {why}")
    scored = _drag_within(samples, spans) if spans is not None else samples
    if len(scored.t) < 2:
        return none("not scored: no drag samples in the scored spans")
    k = np.array([0.0 if drag[key] is None else 1.0 / float(drag[key])
                  for key in ("bcoef_x", "bcoef_y")])
    strict = mode == "strict"
    held = held_drag(scored, k, 0.0 if drag["mcoef"] is None else float(drag["mcoef"]),
                     strict=strict, wind_ne=wind_ne)
    if wind_ne is not None:
        w_src, w_refit = "explicit", False
    elif scored.wind_fusion == "airspeed" and scored.autopilot_wind is not None:
        w_src, w_refit = "autopilot_airspeed", False
    elif strict:
        w_src, w_refit = "zero (strict)", False
    else:
        w_src, w_refit = "this flight (drag)", True
    drag_nuisance: dict[str, dict] = {
        "drag_wind_ne": {
            "value": [float(held.wind_ne[0]), float(held.wind_ne[1])],
            "source": w_src,
            "refitted_on_scored": w_refit,
        },
        "drag_accel_bias": {
            "value": [float(held.bias[0]), float(held.bias[1])],
            "source": "zero (strict)" if strict else "this flight (drag)",
            "refitted_on_scored": not strict,
        },
    }
    flown = [i for i, axis in enumerate("xy") if flown_axis(held, axis)]
    speeds = held.airspeed_p95
    if not flown:
        return (AxisScore(len(scored.t), None, None, None, "none",
                          f"not excited: the air speed reached only {float(np.max(speeds)):.1f} "
                          f"m/s along a body axis (95th percentile; {FLOWN_MS:g} m/s needed)",
                          in_sample), None, "", drag_nuisance)
    one = ""
    if len(flown) == 1:
        axis, other = "xy"[flown[0]], "xy"[1 - flown[0]]
        one = (f"body {axis} only: the air speed along body {other} reached only "
               f"{float(speeds[1 - flown[0]]):.1f} m/s")
    about_mean = (held.measured - held.measured.mean(axis=0))[:, flown]
    error = (held.predicted - held.measured)[:, flown]
    sums = (float(np.sum(error * error)), float(np.sum(about_mean * about_mean)))
    return (_drag_graded(len(scored.t), sums, drag, in_sample, one, unmatched), sums,
            "".join("xy"[i] for i in flown), drag_nuisance)


def _drag_graded(n: int, sums: tuple[float, float], drag: Mapping[str, float | None],
                 in_sample: bool, first: str = "", unmatched: bool = False) -> AxisScore:
    """The drag's score from its sums over n samples: the squared error and the squared
    measured about its mean (each log's own), over the body axes flown. The level 1 normalised
    error is the square root of their ratio. `first` leads the note; `unmatched` says an
    in-sample drag may be (the log could not be matched), not that it is."""
    missing = [key for key in _DRAG_KEYS if drag[key] is None]
    why = _DRAG_MAY_BE_IN_SAMPLE if unmatched else _DRAG_IN_SAMPLE
    note = _with_note(_with_note(first, why if in_sample else ""),
                      f"the model has no {' or '.join(missing)}: taken as 0" if missing else "")
    squared_error, squared_spread = sums
    if not squared_spread > 0.0:
        return AxisScore(n, None, None, None, "none",
                         _with_note("not scored: no spread in the measured drag", note),
                         in_sample)
    error = math.sqrt(squared_error / squared_spread)
    return AxisScore(n, error, error, None, grade(error, GRADE_DRAG_ERROR, in_sample), note,
                     in_sample)


def pooled_drag(scores: Sequence[Score], drag: Mapping[str, float | None]) -> AxisScore:
    """The drag over the logs' drag samples together: their summed squared errors over their
    summed squared references. A log whose drag is in-sample stays out when another log's is
    not; with no log's drag scored, the first log's drag score (its reason). The note says so
    when a pooled log's drag was scored on one body axis only (_drag_axes_note)."""
    have = [s for s in scores if s.drag_sums is not None]
    if not have:
        return scores[0].axes["drag"]
    used = [s for s in have if not s.drag_in_sample] or have
    sums = (sum(s.drag_sums[0] for s in used), sum(s.drag_sums[1] for s in used))
    return _drag_graded(sum(s.axes["drag"].windows for s in used), sums, drag,
                        all(s.drag_in_sample for s in used), _drag_axes_note(used))


def _drag_axes_note(used: Sequence[Score]) -> str:
    """What is true of the pooled logs' drag axes when a log scored one body axis only: "body x
    only" when every log did and on the same axis; else how many logs scored each axis alone
    (the others scored both). "" when every log scored both."""
    alone = {axis: sum(s.drag_flown == axis for s in used) for axis in "xy"}
    if not any(alone.values()):
        return ""
    for axis, other in (("x", "y"), ("y", "x")):
        if alone[axis] == len(used):
            return (f"body {axis} only: the air speed along body {other} did not reach "
                    f"{FLOWN_MS:g} m/s in any pooled log")
    parts = [f"body {axis} only in {n} of {len(used)} pooled logs"
             for axis, n in alone.items() if n]
    return "the pooled logs did not all score both body axes: " + ", ".join(parts)


# --- the score -----------------------------------------------------------------------------


def _metres(x: float, y: float) -> str:
    return "(" + ", ".join(f"{v:.2f}".replace("-", "−") for v in (x, y)) + ") m"


def _same_vehicle(ctx: AnalysisContext, model: ModelFile) -> None:
    """Raises NotApplicable when the model's rotors are not the log's: their count first, then
    each rotor's position (to build.POSITION_TOLERANCE_M) and spin, in order. A log whose rotor
    geometry cannot be made is not checked (model_samples says why it has no samples)."""
    # build imports the pipeline, which imports the analyzers, whose package imports the
    # validation job, which imports this module: imported here, not at the top (an import
    # cycle by design)
    from .analyzers.model.build import POSITION_TOLERANCE_M

    try:
        log = rotor_geometry(ctx.log.params, ctx.vehicle_data)
    except GeometryError:
        return
    rotors = model.geometry["rotors"]
    other = "the model file is of another vehicle"
    if len(rotors) != log.count:
        raise NotApplicable(f"{other}: it has {len(rotors)} rotors, the log {log.count}")
    for i, rotor in enumerate(rotors):
        x, y = float(log.x[i]), float(log.y[i])
        if max(abs(rotor["x"] - x), abs(rotor["y"] - y)) > POSITION_TOLERANCE_M:
            raise NotApplicable(f"{other}: rotor {i} is at {_metres(rotor['x'], rotor['y'])} "
                                f"in the model and {_metres(x, y)} in the log")
        if int(rotor["spin"]) != int(log.spin[i]):
            raise NotApplicable(f"{other}: rotor {i} spins {int(rotor['spin']):+d} in the "
                                f"model and {int(log.spin[i]):+d} in the log")


_FW_ROT_KEYS = (
    "roll_ctrl_eff", "roll_damp", "roll_beta", "roll_yaw_rate", "roll_rudder",
    "pitch_ctrl_eff", "pitch_damp", "pitch_alpha",
    "yaw_ctrl_eff", "yaw_damp", "yaw_beta", "yaw_roll_rate", "yaw_aileron",
)
_FW_AXIS_EFF = {"roll": "roll_ctrl_eff", "pitch": "pitch_ctrl_eff", "yaw": "yaw_ctrl_eff"}
_FW_AXIS_DAMP = {"roll": "roll_damp", "pitch": "pitch_damp", "yaw": "yaw_damp"}
_FW_NO_THRUST = "not scored: fixed-wing model has no propulsion thrust model"


def _fw_assumed(values: Mapping[str, float | None]) -> dict[str, str]:
    out: dict[str, str] = {}
    for axis in _ROTATIONAL:
        eff = values.get(_FW_AXIS_EFF[axis])
        damp = values.get(_FW_AXIS_DAMP[axis])
        if eff is not None and math.isfinite(float(eff)) and (
            damp is None or not math.isfinite(float(damp))
        ):
            out[axis] = _NO_DAMPING
    return out


def _fw_drag_score(
    model: ModelFile,
    ctx: AnalysisContext,
    spans: Sequence[tuple[float, float]] | None,
    in_sample: bool,
    log_in_sample: bool,
    unmatched: bool = False,
) -> tuple[AxisScore, tuple[float, float] | None, str]:
    """Score fixed-wing glide polar sink-rate prediction against unpowered glide samples."""
    from .analyzers.drag import fixed_wing as fw_drag

    def none(note: str, n: int = 0) -> tuple[AxisScore, None, str]:
        return AxisScore(n, None, None, None, "none", note, in_sample if n else log_in_sample
                         ), None, ""

    ld_c = model.coefficients.get("ld_max")
    vbg_c = model.coefficients.get("v_bg")
    if (ld_c is None or ld_c.value is None or vbg_c is None or vbg_c.value is None
            or float(ld_c.value) <= 0.0 or float(vbg_c.value) <= 0.0):
        return none("not scored: the fixed-wing model has no glide polar (ld_max, v_bg)")

    got = fw_drag._extract_glides(ctx)
    if isinstance(got, str):
        return none(f"not scored: {got}")

    if spans is not None:
        keep = np.zeros(len(got.t), dtype=bool)
        for a, b in spans:
            keep |= (got.t >= a) & (got.t <= b)
        ve = got.v_e[keep]
        se = got.sink_e[keep]
    else:
        ve, se = got.v_e, got.sink_e
    if len(ve) < 5:
        return none("not scored: no glide samples in the scored spans")

    ld_max = float(ld_c.value)
    v_bg = float(vbg_c.value)
    a_coef = 1.0 / (2.0 * ld_max * v_bg * v_bg)
    b_coef = (v_bg * v_bg) / (2.0 * ld_max)
    pred = a_coef * (ve ** 3) + b_coef / ve
    err = pred - se
    sums = (float(np.sum(err * err)), float(np.sum(se * se)))
    if not sums[1] > 0.0:
        return none("not scored: no sink-rate reference in glide samples")
    rel_err = math.sqrt(sums[0] / sums[1])
    why = _DRAG_MAY_BE_IN_SAMPLE if unmatched else _DRAG_IN_SAMPLE
    note = why if in_sample else ""
    return AxisScore(len(ve), rel_err, rel_err, None,
                     grade(rel_err, GRADE_DRAG_ERROR, in_sample), note, in_sample), sums, "glide"


def _fw_pooled_drag(scores: Sequence[Score]) -> AxisScore:
    have = [s for s in scores if s.drag_sums is not None]
    if not have:
        return scores[0].axes["drag"]
    used = [s for s in have if not s.drag_in_sample] or have
    se2 = sum(s.drag_sums[0] for s in used)
    ref2 = sum(s.drag_sums[1] for s in used)
    in_s = all(s.drag_in_sample for s in used)
    n = sum(s.axes["drag"].windows for s in used)
    if not ref2 > 0.0:
        return AxisScore(n, None, None, None, "none", "not scored: no glide reference", in_s)
    rel_err = math.sqrt(se2 / ref2)
    note = _DRAG_IN_SAMPLE if in_s else ""
    return AxisScore(n, rel_err, rel_err, None, grade(rel_err, GRADE_DRAG_ERROR, in_s), note, in_s)


def _fw_flow(ctx: AnalysisContext, s, t: np.ndarray) -> Flow:
    q = [sig(ctx, f"attitude.q{i}") for i in range(4)]
    v = [sig(ctx, f"velocity.{axis}") for axis in "xyz"]
    tilt = np.zeros(len(t))
    speed_h = np.interp(t, s.t, s.v_tas) if len(s.t) else np.zeros(len(t))
    speed_v = np.zeros(len(t))
    if all(x is not None and len(x.t) >= 2 for x in q):
        tq = np.asarray(q[0].t, dtype=np.float64)  # type: ignore[union-attr]
        t_ok = np.isfinite(tq)
        if np.any(t_ok):
            tq = tq[t_ok]
            q_cols = []
            for c in q:
                ct = np.asarray(c.t, dtype=np.float64)  # type: ignore[union-attr]
                cy = np.asarray(c.y, dtype=np.float64)  # type: ignore[union-attr]
                ok_c = np.isfinite(ct) & np.isfinite(cy)
                if np.sum(ok_c) < 2:
                    q_cols = []
                    break
                q_cols.append(np.interp(tq, ct[ok_c], cy[ok_c]))
            if len(q_cols) == 4:
                qw, qx, qy, qz = q_cols
                norm2 = qw * qw + qx * qx + qy * qy + qz * qz
                with np.errstate(invalid="ignore", divide="ignore"):
                    cos_tilt = np.clip(1.0 - 2.0 * (qx * qx + qy * qy) / norm2, -1.0, 1.0)
                ok = np.isfinite(cos_tilt) & (norm2 > 1e-12)
                if np.any(ok):
                    tilt = np.interp(t, tq[ok], np.degrees(np.arccos(cos_tilt[ok])))
    if all(x is not None and len(x.t) >= 2 for x in v):
        vel = []
        for c in v:
            ct = np.asarray(c.t, dtype=np.float64)  # type: ignore[union-attr]
            cy = np.asarray(c.y, dtype=np.float64)  # type: ignore[union-attr]
            ok_c = np.isfinite(ct) & np.isfinite(cy)
            if np.sum(ok_c) < 2:
                vel = []
                break
            vel.append(np.interp(t, ct[ok_c], cy[ok_c]))
        if len(vel) == 3:
            speed_h = np.hypot(vel[0], vel[1])
            speed_v = vel[2]
    w = (
        np.stack([np.interp(t, s.t, s.rates[:, i]) for i in range(3)])
        if len(s.t) else np.zeros((3, len(t)))
    )
    return Flow(tilt_deg=tilt, rate_rad_s=np.sqrt((w * w).sum(axis=0)),
                speed_h=speed_h, speed_v=speed_v)


def _trim_source(
    from_file: Sequence[bool],
    strict: bool,
    from_median: Sequence[bool] = (False, False, False),
) -> str:
    """Score.trim_source for per-axis trims taken from the file, model median, or not."""
    if all(from_file):
        return "model file"
    if strict:
        if any(from_median):
            if not any(from_file) and all(from_median):
                return "model file (median)"
            return "model file (median) and zero (strict)" if not any(from_file) else "model file"
        return "zero (strict)" if not any(from_file) else "model file and zero (strict)"
    return "this flight" if not any(from_file) else _BOTH


def _trim_nuisance(
    prefix: str,
    trim: Sequence[float | None],
    from_file: Sequence[bool],
    strict: bool,
    from_median: Sequence[bool] = (False, False, False),
) -> dict[str, dict[str, object]]:
    """The nuisance entries of per-axis trims: from the file, model median, zero, or this flight."""
    out: dict[str, dict[str, object]] = {}
    for axis, value, filed, med in zip(_ROTATIONAL, trim, from_file, from_median, strict=True):
        if filed:
            src, refit = "model file", False
        elif value is None:
            src, refit = "not predicted", False
        elif med:
            src, refit = "model file (median)", False
        elif strict:
            src, refit = "zero (strict)", False
        else:
            src, refit = "this flight", True
        out[f"{prefix}_{axis}"] = {"value": value, "source": src, "refitted_on_scored": refit}
    return out


def _model_fw_trim_median(
    model: ModelFile,
    trim_key: str,
    v_ref_key: str,
    v_ref_target: float,
) -> tuple[float | None, float | None, float | None]:
    """Frozen per-axis median aerodynamic trim (rad/s^2 at ``v_ref_target``) across fitted flights.

    Used by strict fixed-wing / VTOL-cruise validation on unseen flights so an aircraft's
    identified zero-deflection pitching moment (``C_m0`` / rigging trim) is preserved without
    refitting anything on the scored flight.
    """
    per_axis: list[list[float]] = [[], [], []]
    for f in model.flights:
        if not f.get("fitted", True):
            continue
        raw = f.get(trim_key)
        if not isinstance(raw, (list, tuple)) or len(raw) != 3:
            continue
        v_f = f.get(v_ref_key)
        scale = 1.0
        if (
            v_f is not None
            and math.isfinite(float(v_f))
            and float(v_f) > 0.0
            and math.isfinite(v_ref_target)
            and v_ref_target > 0.0
        ):
            scale = (v_ref_target / float(v_f)) ** 2
        for i in range(3):
            if raw[i] is not None and math.isfinite(float(raw[i])):
                per_axis[i].append(float(raw[i]) * scale)
    return (
        float(np.median(per_axis[0])) if per_axis[0] else None,
        float(np.median(per_axis[1])) if per_axis[1] else None,
        float(np.median(per_axis[2])) if per_axis[2] else None,
    )


def _fw_v_ref(entry_v_ref: float | None, model_median: float | None, scored_v_ref: float,
              strict: bool) -> tuple[float, float | None, str, bool]:
    """The fixed-wing reference airspeed: (used, reported value, source, refitted). V_ref
    converts the qbar-scaled trims; in strict mode it uses the model file's value (or median
    across fitted flights) and never fits on the scored flight."""
    if entry_v_ref is not None and entry_v_ref > 0:
        return float(entry_v_ref), float(entry_v_ref), "model file", False
    if strict:
        if model_median is not None and model_median > 0:
            return model_median, model_median, "model file (median)", False
        return float(scored_v_ref), None, "none (strict)", False
    return float(scored_v_ref), float(scored_v_ref), "this flight", True


def _fw_trims(
    p0,
    scored,
    file_trim: Sequence[float | None],
    v_ref: float,
    strict: bool,
    model_median_trim: Sequence[float | None] = (None, None, None),
) -> tuple[list[float | None], list[bool]]:
    """Per-axis fixed-wing trims (rad/s^2 at q_ref(v_ref)): the flight's own when stored;
    in strict mode falls back to the model's frozen median aerodynamic trim across fitted
    flights (or 0 when absent); in conditional mode estimates the qbar-weighted mean residual
    on the scored flight. Returns ``(trims, used_model_median)``."""
    from .analyzers.model import fixed_wing as fw_model

    q_ref = 0.5 * fw_model.RHO_SEA_LEVEL * (v_ref ** 2)
    qbar_at = np.interp(p0.t, scored.t, scored.qbar)
    q_denom = float(np.sum(qbar_at * qbar_at))
    trim: list[float | None] = []
    used_median: list[bool] = []
    for ch, raw_tr, med_tr in zip(("x", "y", "yaw"), file_trim, model_median_trim, strict=True):
        if raw_tr is not None:
            trim.append(float(raw_tr))
            used_median.append(False)
        elif ch not in p0.measured:
            trim.append(None)
            used_median.append(False)
        elif strict:
            if med_tr is not None and math.isfinite(float(med_tr)):
                trim.append(float(med_tr))
                used_median.append(True)
            else:
                trim.append(0.0)
                used_median.append(False)
        elif q_denom > 1e-6:
            tau_pa = float(np.sum(qbar_at * (p0.measured[ch] - p0.predicted[ch])) / q_denom)
            trim.append(tau_pa * q_ref)
            used_median.append(False)
        else:
            trim.append(None)
            used_median.append(False)
    return trim, used_median


def _score_fw_log(
    ctx: AnalysisContext,
    model: ModelFile,
    log_sha256: str | None,
    *,
    mode: str = "conditional",
    wind_ne: tuple[float, float] | None = None,
) -> Score:
    """Score a fixed-wing log against a fixed-wing ModelFile. In strict mode a trim the model
    file does not give is 0 (not estimated on the scored flight) and V_ref is the file's."""
    from .analyzers.model import fixed_wing as fw_model

    strict = mode == "strict"
    wind_est = resolve_wind(ctx, explicit_wind_ne=wind_ne, allow_drag_fit=False)
    try:
        samples, no_model = fw_model.fw_model_samples(ctx, wind_ne=wind_ne), ""
    except NotApplicable as error:
        samples, no_model = None, str(error)

    entry = model.flight(log_sha256) if log_sha256 is not None else None
    unmatched = f" {_UNMATCHED}" if log_sha256 is None else ""
    if entry is None:
        scope, spans = "new_flight", None
    elif entry.get("holdout_s"):
        scope, spans = "holdout", [(float(a), float(b)) for a, b in entry["holdout_s"]]
    else:
        scope, spans = "in_sample", None
    in_sample = scope == "in_sample" or log_sha256 is None
    drag_in_sample = log_sha256 is None or (entry is not None and bool(entry.get("fitted", True)))

    drag_score, drag_sums, drag_flown = _fw_drag_score(
        model, ctx, spans, drag_in_sample, in_sample, unmatched=log_sha256 is None
    )
    if samples is None and drag_sums is None:
        raise NotApplicable(
            f"no fixed-wing model samples ({no_model}) and no glide polar score ({drag_score.note})"
        )

    pooling = {"drag_sums": drag_sums, "drag_in_sample": drag_in_sample, "in_sample": in_sample,
               "drag_flown": drag_flown}
    regime_drag = AxisScore(0, None, None, None, "none", _DRAG_NO_REGIMES, drag_score.in_sample)
    thrust_none = AxisScore(0, None, None, None, "none", _FW_NO_THRUST, in_sample)

    if samples is None:
        lost = AxisScore(0, None, None, None, "none", f"not scored: {no_model}", in_sample)
        axes = {"roll": lost, "pitch": lost, "yaw": lost, "thrust": thrust_none, "drag": drag_score}
        regimes = {
            r: {"roll": lost, "pitch": lost, "yaw": lost, "thrust": thrust_none,
                "drag": regime_drag}
            for r in REGIMES
        }
        use_spans = spans if spans is not None else [(0.0, float(ctx.log.duration_s))]
        nothing = np.zeros(0)
        windows = Windows(t0=nothing, t1=nothing, regime=[], accel_err={}, rate_err={},
                          rate_end_err={}, dv_err=nothing)
        note = (f"Scored {_what(scope, use_spans)}: glide polar only, {drag_score.windows} glide "
                f"samples; rotational model not scored ({no_model}).{unmatched}")
        return Score(scope=scope, scope_note=note, scored_s=0.0, spans=use_spans,
                     trim=(None, None, None), trim_source="this flight", axes=axes,
                     regimes=regimes, windows=windows, prediction=None,
                     wind_source=wind_est.source, wind_ne=wind_est.wind_ne, **pooling)

    scored = fw_model.within_fw(samples, spans) if spans is not None else samples
    values = {k: (None if model.coefficients[k].value is None
                  else float(model.coefficients[k].value)) for k in _FW_ROT_KEYS}
    if "servo_lag" in model.coefficients and model.coefficients["servo_lag"].value is not None:
        values["servo_lag"] = float(model.coefficients["servo_lag"].value)
    file_trim = (entry.get("trim_rad_s2") if entry is not None else None) or (None, None, None)
    v_ref_entry = entry.get("v_ref") if entry is not None else None
    v_ref_used, v_ref_value, v_ref_source, v_ref_refitted = _fw_v_ref(
        v_ref_entry, _model_v_ref_median(model) if strict else None, scored.v_ref, strict)

    # Missing per-flight qbar-scaled trims: estimated on `scored` (conditional) or frozen from
    # the model's fitted flights' median aerodynamic trim (or 0 if absent) in strict mode.
    from_file = [v is not None for v in file_trim]
    from_median = [False, False, False]
    model_med_trim = (
        _model_fw_trim_median(model, "trim_rad_s2", "v_ref", v_ref_used)
        if strict
        else (None, None, None)
    )
    trim: list[float | None] = []
    why = ""
    try:
        p0 = fw_model.predict_fw(scored, values, v_ref=v_ref_used, trim_rad_s2=file_trim)
        trim, from_median = _fw_trims(p0, scored, file_trim, v_ref_used, strict, model_med_trim)
        fwp = fw_model.predict_fw(scored, values, v_ref=v_ref_used, trim_rad_s2=trim)
    except ValueError as error:
        fwp = None
        why = str(error)
        trim = [None, None, None]
    nuisance: dict[str, dict[str, object]] = {
        "wind_ne": {
            "value": None if wind_est.wind_ne is None else list(wind_est.wind_ne),
            "source": wind_est.source,
            "refitted_on_scored": not wind_est.independent,
        },
        **_trim_nuisance("trim", trim, from_file, strict, from_median),
        "v_ref": {"value": v_ref_value, "source": v_ref_source,
                  "refitted_on_scored": v_ref_refitted},
    }
    if fwp is None and drag_sums is None:
        raise NotApplicable(
            f"no scorable fixed-wing rotational windows ({why}) and no glide polar score "
            f"({drag_score.note})"
        )

    trim_source = _trim_source(from_file, strict, from_median)
    skip = {"drag": _NO_DRAG, "thrust": _FW_NO_THRUST}
    for axis in _ROTATIONAL:
        if values[_FW_AXIS_EFF[axis]] is None:
            skip[axis] = f"not scored: the model has no {axis} control effectiveness"
        elif fwp is None or _CHANNEL[axis] not in fwp.measured:
            skip[axis] = f"not scored: {why}" if why else "not scored: nothing was predicted"

    if fwp is not None and len(fwp.t) > 0:
        bounds = _windows(fwp.t, fwp.stretch)
        w = len(bounds)
        t0 = np.array([b[2] for b in bounds], dtype=np.float64)
        flow = _fw_flow(ctx, scored, fwp.t)
        regime = [
            regime_of(
                float(np.max(flow.tilt_deg[k0:k1])), _rms(flow.rate_rad_s[k0:k1]),
                float(np.mean(flow.speed_h[k0:k1])), float(np.mean(flow.speed_v[k0:k1])),
            )
            for k0, k1, _ in bounds
        ]
        accel_err: dict[str, np.ndarray] = {}
        rate_err: dict[str, np.ndarray] = {}
        rate_end_err: dict[str, np.ndarray] = {}
        rate_ref: dict[str, np.ndarray] = {}
        for axis in _ROTATIONAL:
            if axis in skip:
                continue
            ch = _CHANNEL[axis]
            err_acc = fwp.predicted[ch] - fwp.measured[ch]
            accel_err[axis] = np.array([_rms(err_acc[k0:k1]) for k0, k1, _ in bounds])
            errs, ends, refs = np.empty(w), np.empty(w), np.empty(w)
            for j, (k0, k1, _) in enumerate(bounds):
                rate = fwp.rate[ch][k0:k1]
                pred_r = _integrated_tv(
                    float(rate[0]), fwp.drive[ch][k0:k1], fwp.t[k0:k1], fwp.damp_rate[ch][k0:k1]
                )
                r_err = pred_r - rate
                errs[j], ends[j], refs[j] = _rms(r_err), r_err[-1], _rms(rate - rate[0])
            rate_err[axis], rate_end_err[axis], rate_ref[axis] = errs, ends, refs
        pred_compat = Prediction(
            t=fwp.t, stretch=fwp.stretch, dynamic=True,
            measured=fwp.measured, predicted=fwp.predicted,
            drive=None, rate=None, command_sum=np.zeros(len(fwp.t)),
        )
        windows = Windows(
            t0=t0, t1=t0 + WINDOW_S, regime=regime, accel_err=accel_err, rate_err=rate_err,
            rate_end_err=rate_end_err, dv_err=np.full(w, math.nan), rate_ref=rate_ref,
            bounds=np.array([b[:2] for b in bounds], dtype=np.int64).reshape(-1, 2),
            not_scored=skip,
        )
        axes, regimes = _all_scores([(pred_compat, windows)], _fw_assumed(values), in_sample)
    else:
        pred_compat = _empty(True)
        nothing = np.zeros(0)
        windows = Windows(t0=nothing, t1=nothing, regime=[], accel_err={}, rate_err={},
                          rate_end_err={}, dv_err=nothing, not_scored=skip)
        axes, regimes = _all_scores([(pred_compat, windows)], _fw_assumed(values), in_sample)

    axes["drag"] = drag_score
    for scores_r in regimes.values():
        scores_r["drag"] = regime_drag

    if spans is None:
        spans = [(float(scored.t[i0]), float(scored.t[i1 - 1]))
                 for i0, i1 in _pieces(scored.stretch)] if len(scored.t) else []
    scored_s = _covered(windows.t0, windows.t1)
    note = _scope_note(scope, spans, _terms(from_file, v_ref_source, strict=strict),
                       len(windows.t0), why).replace(f"; {_W_Z}", "") + unmatched
    return Score(scope=scope, scope_note=note, scored_s=scored_s, spans=spans,
                 trim=tuple(trim), trim_source=trim_source, axes=axes, regimes=regimes,
                 windows=windows, prediction=pred_compat,
                 wind_source=samples.wind_source, wind_ne=samples.wind_ne,
                 nuisance=nuisance, **pooling)


def _merge_display_parts(
    hover_part: _Part, cruise_part: _Part
) -> tuple[Prediction, Windows]:
    """Concatenate hover and cruise display predictions/windows for single-log plotting."""
    hp, hw = hover_part
    cp, cw = cruise_part
    n_h, n_c = len(hp.t), len(cp.t)
    t = np.concatenate([hp.t, cp.t])
    h_st_max = int(hp.stretch.max()) + 1 if n_h else 0
    stretch = np.concatenate([hp.stretch, cp.stretch + h_st_max])
    measured: dict[str, np.ndarray] = {}
    predicted: dict[str, np.ndarray] = {}
    for ch in ("x", "y", "yaw", "z"):
        if ch in hp.measured or ch in cp.measured:
            mh = hp.measured[ch] if ch in hp.measured else np.full(n_h, np.nan)
            mc = cp.measured[ch] if ch in cp.measured else np.full(n_c, np.nan)
            ph = hp.predicted[ch] if ch in hp.predicted else np.full(n_h, np.nan)
            pc = cp.predicted[ch] if ch in cp.predicted else np.full(n_c, np.nan)
            measured[ch] = np.concatenate([mh, mc])
            predicted[ch] = np.concatenate([ph, pc])
    cmd = np.concatenate([hp.command_sum, cp.command_sum])
    pred = Prediction(
        t=t, stretch=stretch, dynamic=hp.dynamic or cp.dynamic,
        measured=measured, predicted=predicted, drive=None, rate=None, command_sum=cmd,
    )

    n_hw, n_cw = len(hw.t0), len(cw.t0)
    accel_err: dict[str, np.ndarray] = {}
    rate_err: dict[str, np.ndarray] = {}
    rate_end_err: dict[str, np.ndarray] = {}
    rate_ref: dict[str, np.ndarray] = {}
    for axis in ("roll", "pitch", "yaw", "thrust"):
        if axis in hw.accel_err or axis in cw.accel_err:
            ah = hw.accel_err[axis] if axis in hw.accel_err else np.full(n_hw, np.nan)
            ac = cw.accel_err[axis] if axis in cw.accel_err else np.full(n_cw, np.nan)
            accel_err[axis] = np.concatenate([ah, ac])
    for axis in _ROTATIONAL:
        if axis in hw.rate_err or axis in cw.rate_err:
            rh = hw.rate_err[axis] if axis in hw.rate_err else np.full(n_hw, np.nan)
            rc = cw.rate_err[axis] if axis in cw.rate_err else np.full(n_cw, np.nan)
            eh = hw.rate_end_err[axis] if axis in hw.rate_end_err else np.full(n_hw, np.nan)
            ec = cw.rate_end_err[axis] if axis in cw.rate_end_err else np.full(n_cw, np.nan)
            fh = hw.rate_ref[axis] if axis in hw.rate_ref else np.full(n_hw, np.nan)
            fc = cw.rate_ref[axis] if axis in cw.rate_ref else np.full(n_cw, np.nan)
            rate_err[axis] = np.concatenate([rh, rc])
            rate_end_err[axis] = np.concatenate([eh, ec])
            rate_ref[axis] = np.concatenate([fh, fc])
    bounds = (
        np.vstack([hw.bounds, cw.bounds + n_h])
        if len(hw.bounds) and len(cw.bounds)
        else (hw.bounds if len(hw.bounds) else cw.bounds + n_h)
    )
    not_scored = {
        axis: hw.not_scored[axis]
        for axis in AXES
        if axis in hw.not_scored and axis in cw.not_scored
    }
    win = Windows(
        t0=np.concatenate([hw.t0, cw.t0]),
        t1=np.concatenate([hw.t1, cw.t1]),
        regime=[*hw.regime, *cw.regime],
        accel_err=accel_err,
        rate_err=rate_err,
        rate_end_err=rate_end_err,
        dv_err=np.concatenate([hw.dv_err, cw.dv_err]),
        rate_ref=rate_ref,
        bounds=bounds,
        not_scored=not_scored,
    )
    return pred, win


def _same_vtol_rotors(ctx: AnalysisContext, model: ModelFile) -> None:
    """Verify VTOL hover lift rotor count & spin match the model when the model carries them."""
    m_rotors = model.geometry.get("rotors") or []
    if not m_rotors:
        return
    try:
        g, _, _ = hover_rotor_geometry(ctx.log.params, ctx.vehicle_data)
    except GeometryError:
        return  # hover geometry absent: hover phase will report not applicable cleanly
    m_spin = np.array([int(r["spin"]) for r in m_rotors], dtype=np.float64)
    if g.count != len(m_rotors) or not np.array_equal(g.spin, m_spin):
        raise NotApplicable(
            f"the log's hover lift rotors ({g.count}, spins {[int(s) for s in g.spin]}) are not "
            f"the model's ({len(m_rotors)}, spins {[int(s) for s in m_spin]})"
        )


def _vtol_assumed(model: ModelFile) -> dict[str, str]:
    mc_a = _assumed(_coefficient_values(model))
    fw_vals = {k: (None if model.coefficients[k].value is None
                   else float(model.coefficients[k].value)) for k in _FW_ROT_KEYS}
    fw_a = _fw_assumed(fw_vals)
    out = dict(mc_a)
    for axis, note in fw_a.items():
        if note:
            out[axis] = _with_note(out.get(axis, ""), f"cruise: {note}")
    return out


def _score_vtol_log(
    ctx: AnalysisContext,
    model: ModelFile,
    log_sha256: str | None,
    *,
    mode: str = "conditional",
    wind_ne: tuple[float, float] | None = None,
) -> Score:
    """Score a VTOL log against a `type == 'vtol'` ModelFile across hover and cruise phases.
    In strict mode nothing is estimated on the scored flight: a trim the file does not give is
    0, V_ref is the file's, and the hover drag's wind and accelerometer bias are not solved.
    An explicit `wind_ne` is used by the hover samples, the hover drag and the cruise samples."""
    from .analyzers.model import fixed_wing as fw_model

    strict = mode == "strict"
    nuisance: dict[str, dict[str, object]] = {}
    wind_est = resolve_wind(ctx, explicit_wind_ne=wind_ne, allow_drag_fit=False)

    _same_vtol_rotors(ctx, model)
    vtol_type = ctx.vehicle.vtol_type or model.geometry.get("vtol_type") or "unknown"
    hover_spans = list(ctx.segments.phase_spans("hover"))
    cruise_spans = list(ctx.segments.phase_spans("cruise"))

    entry = model.flight(log_sha256) if log_sha256 is not None else None
    unmatched = f" {_UNMATCHED}" if log_sha256 is None else ""
    if entry is None:
        scope, spans = "new_flight", None
    elif entry.get("holdout_s"):
        scope, spans = "holdout", [(float(a), float(b)) for a, b in entry["holdout_s"]]
    else:
        scope, spans = "in_sample", None
    in_sample = scope == "in_sample" or log_sha256 is None
    drag_in_sample = log_sha256 is None or (entry is not None and bool(entry.get("fitted", True)))

    # --- 1. Hover (MC) phase scoring ---
    hover_part: _Part | None = None
    hover_spans_used: list[tuple[float, float]] = []
    hover_trim: list[float | None] = [None, None, None]
    hover_trim_src = "this flight"
    h_drag_score = AxisScore(0, None, None, None, "none", _NO_DRAG_MODEL, in_sample)
    h_drag_sums: tuple[float, float] | None = None
    h_drag_flown = ""
    hover_why = "no hover phase"

    if hover_spans:
        h_log = (
            standard_hover_log(ctx.log, hover_spans, cruise_spans)
            if vtol_type == "standard"
            else ctx.log
        )
        ctx_hover = replace(
            ctx,
            log=h_log,
            vehicle=replace(ctx.vehicle, vehicle_class="multicopter"),
            selection=hover_spans,
        )
        h_drag = {key: model.coefficients[key].value for key in _DRAG_KEYS}
        h_ds, no_h_drag = (
            prepare_samples(ctx_hover)
            if any(v is not None for v in h_drag.values())
            else (None, "")
        )
        h_drag_score, h_drag_sums, h_drag_flown, h_drag_nuisance = _drag_score(
            h_drag, h_ds, no_h_drag, spans, drag_in_sample, in_sample,
            unmatched=log_sha256 is None, mode=mode, wind_ne=wind_ne,
        )
        nuisance.update(h_drag_nuisance)
        try:
            h_samples = model_samples(ctx_hover, wind_est.wind_ne)
            if wind_est.wind_series is not None and wind_est.wind_t is not None:
                h_samples = model_samples(ctx_hover, wind_est.at(h_samples.t))
            h_geom, _, _ = hover_rotor_geometry(ctx.log.params, ctx.vehicle_data)
            h_scored = within(h_samples, spans) if spans is not None else h_samples
            if len(h_scored.t) > 0:
                values = _coefficient_values(model)
                given = {
                    **values,
                    **{f"damp_{_AXIS_KEY[axis]}": 0.0 for axis in _undamped(values)},
                    **({"mu_z": 0.0} if _no_mu_z(values) else {}),
                }
                file_trim = (
                    (entry.get("trim_rad_s2") if entry is not None else None)
                    or (None, None, None)
                )
                v_ref, v_ref_nuisance, given = _mc_v_ref(
                    entry.get("v_ref") if entry is not None else None, model, h_scored,
                    given, strict)
                nuisance["v_ref"] = v_ref_nuisance
                hp = predict(
                    h_scored, h_geom, given, v_ref=v_ref,
                    trim=[0.0 if v is None else float(v) for v in file_trim],
                )
                from_file = [v is not None for v in file_trim]
                hover_trim, pred_map = [], dict(hp.predicted)
                for ch, val in zip(("x", "y", "yaw"), file_trim, strict=True):
                    if val is not None:
                        hover_trim.append(float(val))
                    elif ch not in hp.measured:
                        hover_trim.append(None)
                    elif strict:
                        hover_trim.append(0.0)
                    else:
                        found = float(np.mean(hp.measured[ch] - hp.predicted[ch]))
                        pred_map[ch] = hp.predicted[ch] + found
                        hover_trim.append(found)
                hp = replace(hp, predicted=pred_map)
                hover_trim_src = _trim_source(from_file, strict)
                nuisance.update(_trim_nuisance("trim", hover_trim, from_file, strict))
                flow = _flow(ctx_hover, h_samples, hp.t)
                rate_hz = min(h_samples.rate_hz, h_samples.motor_rate_hz)
                hw, _, _ = score_prediction(
                    hp, flow, values, in_sample=in_sample,
                    trim=[0.0 if v is None else v for v in hover_trim], rate_hz=rate_hz,
                )
                hover_part = (hp, hw)
                hover_spans_used = _stretch_spans(h_scored)
                hover_why = ""
            else:
                hover_why = "no hover samples in scored spans"
        except (NotApplicable, GeometryError, ValueError) as error:
            hover_why = str(error)

    # --- 2. Cruise (FW) phase scoring ---
    cruise_part: _Part | None = None
    cruise_spans_used: list[tuple[float, float]] = []
    c_drag_score = AxisScore(0, None, None, None, "none", _NO_DRAG_MODEL, in_sample)
    c_drag_sums: tuple[float, float] | None = None
    c_drag_flown = ""
    cruise_why = "no cruise phase"

    if cruise_spans:
        c_log = tailsitter_fw_log(ctx.log)[0] if vtol_type == "tailsitter" else ctx.log
        ctx_cruise = replace(
            ctx,
            log=c_log,
            vehicle=replace(ctx.vehicle, vehicle_class="fixed_wing"),
            selection=cruise_spans,
        )
        c_drag_score, c_drag_sums, c_drag_flown = _fw_drag_score(
            model, ctx_cruise, spans, drag_in_sample, in_sample,
            unmatched=log_sha256 is None,
        )
        try:
            c_samples = fw_model.fw_model_samples(ctx_cruise, wind_ne=wind_ne)
            c_scored = fw_model.within_fw(c_samples, spans) if spans is not None else c_samples
            if len(c_scored.t) > 0:
                fw_vals = {
                    k: (None if model.coefficients[k].value is None
                        else float(model.coefficients[k].value))
                    for k in _FW_ROT_KEYS
                }
                if (
                    "servo_lag" in model.coefficients
                    and model.coefficients["servo_lag"].value is not None
                ):
                    fw_vals["servo_lag"] = float(model.coefficients["servo_lag"].value)
                fw_file_trim = (
                    (entry.get("fw_trim_rad_s2") if entry is not None else None)
                    or (None, None, None)
                )
                fw_vref_entry = entry.get("fw_v_ref_m_s") if entry is not None else None
                v_ref_used, c_v_value, c_v_source, c_v_refit = _fw_v_ref(
                    fw_vref_entry, _model_median(model, "fw_v_ref_m_s") if strict else None,
                    c_scored.v_ref, strict)
                p0 = fw_model.predict_fw(
                    c_scored, fw_vals, v_ref=v_ref_used, trim_rad_s2=fw_file_trim
                )
                fw_med_trim = (
                    _model_fw_trim_median(model, "fw_trim_rad_s2", "fw_v_ref_m_s", v_ref_used)
                    if strict
                    else (None, None, None)
                )
                fw_trim, fw_from_median = _fw_trims(
                    p0, c_scored, fw_file_trim, v_ref_used, strict, fw_med_trim
                )
                nuisance.update(_trim_nuisance(
                    "cruise_trim", fw_trim, [v is not None for v in fw_file_trim], strict,
                    fw_from_median,
                ))
                nuisance["cruise_v_ref"] = {"value": c_v_value, "source": c_v_source,
                                            "refitted_on_scored": c_v_refit}
                fwp = fw_model.predict_fw(
                    c_scored, fw_vals, v_ref=v_ref_used, trim_rad_s2=fw_trim
                )
                skip = {"drag": _NO_DRAG, "thrust": _FW_NO_THRUST}
                for axis in _ROTATIONAL:
                    if fw_vals[_FW_AXIS_EFF[axis]] is None:
                        skip[axis] = (
                            f"not scored: the model has no cruise {axis} control effectiveness"
                        )
                    elif _CHANNEL[axis] not in fwp.measured:
                        skip[axis] = "not scored: nothing was predicted in cruise"
                bounds = _windows(fwp.t, fwp.stretch)
                w = len(bounds)
                t0 = np.array([b[2] for b in bounds], dtype=np.float64)
                c_flow = _fw_flow(ctx_cruise, c_scored, fwp.t)
                regime = [
                    regime_of(
                        float(np.max(c_flow.tilt_deg[k0:k1])),
                        _rms(c_flow.rate_rad_s[k0:k1]),
                        float(np.mean(c_flow.speed_h[k0:k1])),
                        float(np.mean(c_flow.speed_v[k0:k1])),
                    )
                    for k0, k1, _ in bounds
                ]
                accel_err: dict[str, np.ndarray] = {}
                rate_err: dict[str, np.ndarray] = {}
                rate_end_err: dict[str, np.ndarray] = {}
                rate_ref: dict[str, np.ndarray] = {}
                for axis in _ROTATIONAL:
                    if axis in skip:
                        continue
                    ch = _CHANNEL[axis]
                    err_acc = fwp.predicted[ch] - fwp.measured[ch]
                    accel_err[axis] = np.array([_rms(err_acc[k0:k1]) for k0, k1, _ in bounds])
                    errs, ends, refs = np.empty(w), np.empty(w), np.empty(w)
                    for j, (k0, k1, _) in enumerate(bounds):
                        rate = fwp.rate[ch][k0:k1]
                        pred_r = _integrated_tv(
                            float(rate[0]), fwp.drive[ch][k0:k1], fwp.t[k0:k1],
                            fwp.damp_rate[ch][k0:k1],
                        )
                        r_err = pred_r - rate
                        errs[j], ends[j], refs[j] = _rms(r_err), r_err[-1], _rms(rate - rate[0])
                    rate_err[axis], rate_end_err[axis], rate_ref[axis] = errs, ends, refs
                cp = Prediction(
                    t=fwp.t, stretch=fwp.stretch, dynamic=True,
                    measured=fwp.measured, predicted=fwp.predicted,
                    drive=None, rate=None, command_sum=np.zeros(len(fwp.t)),
                )
                cw = Windows(
                    t0=t0, t1=t0 + WINDOW_S, regime=regime, accel_err=accel_err,
                    rate_err=rate_err, rate_end_err=rate_end_err,
                    dv_err=np.full(w, math.nan), rate_ref=rate_ref,
                    bounds=np.array([b[:2] for b in bounds], dtype=np.int64).reshape(-1, 2),
                    not_scored=skip,
                )
                cruise_part = (cp, cw)
                cruise_spans_used = [
                    (float(c_scored.t[i0]), float(c_scored.t[i1 - 1]))
                    for i0, i1 in _pieces(c_scored.stretch)
                ]
                cruise_why = ""
            else:
                cruise_why = "no cruise samples in scored spans"
        except (NotApplicable, ValueError) as error:
            cruise_why = str(error)

    # --- 3. Combine drag & rotational/thrust scores ---
    if c_drag_sums is not None:
        drag_score, drag_sums, drag_flown = c_drag_score, c_drag_sums, c_drag_flown
        if h_drag_sums is not None and h_drag_score.error is not None:
            drag_score = replace(
                drag_score,
                note=_with_note(
                    drag_score.note,
                    f"hover body drag error {h_drag_score.error:.3g} (grade {h_drag_score.grade})",
                ),
            )
    elif h_drag_sums is not None:
        drag_score, drag_sums, drag_flown = h_drag_score, h_drag_sums, h_drag_flown
    else:
        drag_score = c_drag_score if cruise_spans else h_drag_score
        drag_sums, drag_flown = None, ""

    parts = [p for p in (hover_part, cruise_part) if p is not None]
    if not parts and drag_sums is None:
        raise NotApplicable(
            f"no scorable VTOL hover ({hover_why}) or cruise ({cruise_why}) windows, "
            f"and no drag score ({drag_score.note})"
        )

    pooling = {
        "drag_sums": drag_sums,
        "drag_in_sample": drag_in_sample,
        "in_sample": in_sample,
        "drag_flown": drag_flown,
    }
    regime_drag = AxisScore(0, None, None, None, "none", _DRAG_NO_REGIMES, drag_score.in_sample)
    assumed = _vtol_assumed(model)

    if parts:
        axes, regimes = _all_scores(parts, assumed, in_sample)
        if hover_part is not None and cruise_part is not None:
            disp_pred, disp_win = _merge_display_parts(hover_part, cruise_part)
            extra_parts: tuple[_Part, ...] = (hover_part, cruise_part)
        else:
            disp_pred, disp_win = parts[0]
            extra_parts = ()
    else:
        lost = AxisScore(
            0, None, None, None, "none",
            f"not scored: hover ({hover_why}); cruise ({cruise_why})", in_sample,
        )
        axes = {axis: lost for axis in AXES if axis != "drag"}
        regimes = {r: {axis: lost for axis in AXES if axis != "drag"} for r in REGIMES}
        nothing = np.zeros(0)
        disp_pred = None
        disp_win = Windows(
            t0=nothing, t1=nothing, regime=[], accel_err={}, rate_err={},
            rate_end_err={}, dv_err=nothing,
        )
        extra_parts = ()

    axes["drag"] = drag_score
    for scores_r in regimes.values():
        scores_r["drag"] = regime_drag

    used_spans = spans if spans is not None else sorted([*hover_spans_used, *cruise_spans_used])
    scored_s = _covered(disp_win.t0, disp_win.t1) if len(disp_win.t0) else 0.0
    n_h_win = len(hover_part[1].t0) if hover_part is not None else 0
    n_c_win = len(cruise_part[1].t0) if cruise_part is not None else 0
    phase_bits = []
    if n_h_win:
        phase_bits.append(f"{n_h_win} hover windows")
    if n_c_win:
        phase_bits.append(f"{n_c_win} cruise windows")
    phase_desc = " + ".join(phase_bits) if phase_bits else "drag only"
    note = f"Scored {_what(scope, used_spans)}: VTOL ({vtol_type}), {phase_desc}.{unmatched}"
    nuisance = {
        "wind_ne": {
            "value": None if wind_est.wind_ne is None else list(wind_est.wind_ne),
            "source": wind_est.source,
            "refitted_on_scored": not wind_est.independent,
        },
        **nuisance,
    }
    return Score(
        scope=scope, scope_note=note, scored_s=scored_s, spans=used_spans,
        trim=tuple(hover_trim), trim_source=hover_trim_src, axes=axes, regimes=regimes,
        windows=disp_win, prediction=disp_pred, extra_parts=extra_parts,
        wind_source=wind_est.source, wind_ne=wind_est.wind_ne, nuisance=nuisance, **pooling,
    )


def _model_median(model: ModelFile, key: str) -> float | None:
    """The median of a per-flight number over the model's fitted flights (None: none has it)."""
    vals = [float(f[key]) for f in model.flights
            if f.get("fitted", True) and f.get(key) is not None
            and math.isfinite(float(f[key]))]
    return float(np.median(vals)) if vals else None


def _model_v_ref_median(model: ModelFile) -> float | None:
    return _model_median(model, "v_ref")


_NO_V_REF_STRICT = "none (strict): voltage compensation off"


def _flight_delay(entry: Mapping[str, object] | None, given: dict[str, float]
                  ) -> tuple[dict[str, float], dict[str, object]]:
    """The coefficients to predict with, the transport delay the flight's own when the model
    file has one for it (the fit took a delay per flight) and the model's delay and lag are both
    given; and the delay's provenance. A model file's value: never refitted on the scored
    flight, in either mode."""
    own = entry.get("tau_d_s") if entry is not None else None
    tau_d, tau_m = _value(given, "tau_d"), _value(given, "tau_m")
    if own is not None and math.isfinite(tau_d) and math.isfinite(tau_m):
        own = float(own)  # type: ignore[arg-type]
        given = {**given, "tau_d": own, "lag_total": own + tau_m}
        return given, {"value": own, "source": "model file (this flight)",
                       "refitted_on_scored": False}
    if not (math.isfinite(tau_d) and math.isfinite(tau_m)) and math.isfinite(
        _value(given, "lag_total")
    ):
        return given, {
            "value": 0.0,
            "source": "split unresolved: lag_total taken as first-order motor lag",
            "refitted_on_scored": False,
        }
    return given, {"value": tau_d if math.isfinite(tau_d) else None, "source": "model",
                   "refitted_on_scored": False}


def _mc_v_ref(entry_v_ref: float | None, model: ModelFile, scored: ModelSamples,
              given: dict[str, float], strict: bool
              ) -> tuple[float | None, dict[str, object], dict[str, float]]:
    """The multicopter (or VTOL hover) V_ref to predict with, its nuisance entry, and `given`
    (changed only when strict mode has no V_ref: then the voltage compensation is switched off,
    since normalising by the scored flight's own median voltage would fit it on scored data)."""
    if entry_v_ref is not None:
        return float(entry_v_ref), {"value": float(entry_v_ref), "source": "model file",
                                    "refitted_on_scored": False}, given
    if strict:
        median = _model_v_ref_median(model)
        if median is not None:
            return median, {"value": median, "source": "model file (median)",
                            "refitted_on_scored": False}, given
        return None, {"value": None, "source": _NO_V_REF_STRICT,
                      "refitted_on_scored": False}, {**given, "c": 0.0}
    own = (float(np.median(scored.voltage))
           if scored.voltage is not None and len(scored.voltage) else None)
    return None, {"value": own, "source": "this flight",
                  "refitted_on_scored": scored.voltage is not None}, given


def score_log(
    ctx: AnalysisContext,
    model: ModelFile,
    log_sha256: str | None,
    *,
    mode: str = "conditional",
    wind_ne: tuple[float, float] | None = None,
) -> Score:
    """The log scored against the model: its model samples' parts and its drag, each when the
    log has what it needs. Supports multicopter, fixed-wing, and VTOL models. Raises NotApplicable
    with the reason when the vehicle class does not match the model, the model file is of another
    vehicle (_same_vehicle), or the log has neither model samples nor drag samples. A log_sha256
    of None is a log that could not be matched to the model's flights: scored as a new flight,
    and the scope note says it may be in-sample.

    ``mode`` is ``"conditional"`` (default, allows missing trims/V_ref/drag wind & bias to be
    estimated on the scored flight and reports every nuisance quantity structurally) or
    ``"strict"`` (frozen model parameters, independent wind inputs only, no refitting on scored
    data).
    """
    if mode not in VALIDATION_MODES:
        raise ValueError(f"mode must be one of {VALIDATION_MODES}, got {mode!r}")
    strict = mode == "strict"
    kind = ctx.vehicle.vehicle_class
    if model.type == "vtol":
        if kind != "vtol":
            raise NotApplicable(f"not a VTOL (the log says {kind}); the model is for VTOL "
                                "vehicles")
        return replace(_score_vtol_log(ctx, model, log_sha256, mode=mode, wind_ne=wind_ne),
                       mode=mode)
    if model.type == "fixed_wing":
        if kind != "fixed_wing":
            raise NotApplicable(f"not a fixed-wing (the log says {kind}); the model is for "
                                "fixed-wing aircraft")
        return replace(_score_fw_log(ctx, model, log_sha256, mode=mode, wind_ne=wind_ne), mode=mode)
    if kind != "multicopter":
        raise NotApplicable(f"not a multicopter (the log says {kind}); the model is for "
                            "multicopters")
    _same_vehicle(ctx, model)
    wind_est = resolve_wind(ctx, explicit_wind_ne=wind_ne, allow_drag_fit=not strict)
    try:
        samples = model_samples(ctx, wind_est.wind_ne)
        if wind_est.wind_series is not None and wind_est.wind_t is not None:
            samples = model_samples(ctx, wind_est.at(samples.t))
        no_model = ""
    except NotApplicable as error:
        samples, no_model = None, str(error)
    drag = {key: model.coefficients[key].value for key in _DRAG_KEYS}
    drag_samples, no_drag = None, ""
    if samples is None or any(v is not None for v in drag.values()):
        drag_samples, no_drag = prepare_samples(ctx)
    if samples is None and drag_samples is None:
        raise NotApplicable(f"no model samples ({no_model}) and no drag samples ({no_drag})")

    entry = model.flight(log_sha256) if log_sha256 is not None else None
    unmatched = f" {_UNMATCHED}" if log_sha256 is None else ""
    if entry is None:
        scope, spans = "new_flight", None
    elif entry.get("holdout_s"):
        scope, spans = "holdout", [(float(a), float(b)) for a, b in entry["holdout_s"]]
    else:
        scope, spans = "in_sample", None
    # on data the fit saw, capped at C: an in-sample log, and one that could not be matched (it
    # may be one; the safe side)
    in_sample = scope == "in_sample" or log_sha256 is None
    # the drag job fits whole logs: in-sample for any flight in the model it fitted (not held
    # out whole: the file's `fitted`), and, unmatched, perhaps
    drag_in_sample = log_sha256 is None or (entry is not None
                                            and bool(entry.get("fitted", True)))
    drag_score, drag_sums, drag_flown, drag_nuisance = _drag_score(
        drag, drag_samples, no_drag, spans, drag_in_sample, in_sample,
        unmatched=log_sha256 is None, mode=mode, wind_ne=wind_ne)
    pooling = {"drag_sums": drag_sums, "drag_in_sample": drag_in_sample, "in_sample": in_sample,
               "drag_flown": drag_flown}
    regime_drag = AxisScore(0, None, None, None, "none", _DRAG_NO_REGIMES,
                            drag_score.in_sample)

    nuisance: dict[str, dict[str, object]] = {
        "wind_ne": {
            "value": None if wind_est.wind_ne is None else list(wind_est.wind_ne),
            "source": wind_est.source,
            "refitted_on_scored": not wind_est.independent,
        },
        **drag_nuisance,
    }

    if samples is None:
        lost = AxisScore(0, None, None, None, "none", f"not scored: {no_model}", in_sample)
        axes = {axis: lost for axis in AXES if axis != "drag"} | {"drag": drag_score}
        regimes = {r: {axis: lost for axis in AXES if axis != "drag"} | {"drag": regime_drag}
                   for r in REGIMES}
        if spans is None:
            spans = list(drag_samples.stretches)
        nothing = np.zeros(0)
        windows = Windows(t0=nothing, t1=nothing, regime=[], accel_err={}, rate_err={},
                          rate_end_err={}, dv_err=nothing)
        note = (f"Scored {_what(scope, spans)}: the drag only, {drag_score.windows} drag "
                f"samples; the model's rotational and thrust parts could not be scored "
                f"({no_model}).{unmatched}")
        return Score(scope=scope, scope_note=note, scored_s=0.0, spans=spans,
                     trim=(None, None, None), trim_source="this flight", axes=axes,
                     regimes=regimes, windows=windows, prediction=None, mode=mode,
                     wind_source=wind_est.source, wind_ne=wind_est.wind_ne,
                     nuisance=nuisance, **pooling)

    geometry = rotor_geometry(ctx.log.params, ctx.vehicle_data)
    scored = within(samples, spans) if spans is not None else samples

    values = _coefficient_values(model)
    # an axis with an effectiveness and no damping: predicted with the damping taken as 0, and
    # thrust per kg without mu_z with mu_z as 0 (the record's R-4 and R-17)
    given = {**values, **{f"damp_{_AXIS_KEY[axis]}": 0.0 for axis in _undamped(values)},
             **({"mu_z": 0.0} if _no_mu_z(values) else {})}
    if strict:
        for key in ("speed_x", "speed_y", "speed_x_vx", "speed_y_vy", "yaw_inertia"):
            coeff = model.coefficients.get(key)
            if coeff is not None and coeff.grade == "none" and "kept" not in (coeff.note or ""):
                given[key] = 0.0
    given, nuisance["tau_d"] = _flight_delay(entry, given)
    # the file's trim, per axis where it is a number; the others estimated in conditional mode
    # or frozen to 0 in strict mode
    file_trim = (entry.get("trim_rad_s2") if entry is not None else None) or (None, None, None)
    v_ref, v_ref_nuisance, given = _mc_v_ref(
        entry.get("v_ref") if entry is not None else None, model, scored, given, strict)
    v_ref_source = str(v_ref_nuisance["source"])

    why = ""
    try:
        p = predict(scored, geometry, given, v_ref=v_ref,
                    trim=[0.0 if v is None else float(v) for v in file_trim])
    except ValueError as error:
        p, why = _empty(samples.dynamic), str(error)

    # a trim the file does not give: mean residual at zero trim in conditional mode, or 0 in strict
    from_file = [v is not None for v in file_trim]
    trim: list[float | None] = []
    predicted = dict(p.predicted)
    for axis_name, ch, value in zip(_ROTATIONAL, ("x", "y", "yaw"), file_trim, strict=True):
        if value is not None:
            val_f = float(value)
            trim.append(val_f)
            nuisance[f"trim_{axis_name}"] = {
                "value": val_f, "source": "model file", "refitted_on_scored": False,
            }
        elif strict:
            val_f = 0.0 if ch in p.measured else None
            trim.append(val_f)
            nuisance[f"trim_{axis_name}"] = {
                "value": val_f, "source": "zero (strict)", "refitted_on_scored": False,
            }
        elif ch in p.measured:
            found = float(np.mean(p.measured[ch] - p.predicted[ch]))
            predicted[ch] = p.predicted[ch] + found
            trim.append(found)
            nuisance[f"trim_{axis_name}"] = {
                "value": found, "source": "this flight", "refitted_on_scored": True,
            }
        else:
            trim.append(None)
            nuisance[f"trim_{axis_name}"] = {
                "value": None, "source": "not predicted", "refitted_on_scored": False,
            }
    p = replace(p, predicted=predicted)
    nuisance["v_ref"] = v_ref_nuisance
    if strict:
        trim_source = ("model file" if all(from_file) else "zero (strict)" if not any(from_file)
                       else "model file and zero (strict)")
    else:
        trim_source = ("model file" if all(from_file) else "this flight" if not any(from_file)
                       else _BOTH)

    flow_wind = wind_est.at(p.t) if len(p.t) else wind_est.wind_ne
    flow = _flow(ctx, samples, p.t, wind_ne=flow_wind)
    rate_hz = min(samples.rate_hz, samples.motor_rate_hz)
    trim_num = [0.0 if v is None else v for v in trim]
    score_values = (
        {**values, "yaw_inertia": given["yaw_inertia"]}
        if "yaw_inertia" in given
        else values
    )
    windows, axes, regimes = score_prediction(
        p, flow, score_values, in_sample=in_sample,
        trim=trim_num, rate_hz=rate_hz, why=why)
    axes["drag"] = drag_score
    for scores in regimes.values():
        scores["drag"] = regime_drag
    horizons = _horizon_errors(p, score_values, trim_num)

    if spans is None:
        spans = _stretch_spans(scored) if len(scored.t) else []
    scored_s = _covered(windows.t0, windows.t1)
    wind_note = (_W_Z if wind_est.wind_ne is None
                 else f"air velocity from {wind_est.source} wind")
    terms = _terms(from_file, v_ref_source, strict=strict)
    note = _scope_note(scope, spans, terms, len(windows.t0), why, wind_note=wind_note) + unmatched
    return Score(scope=scope, scope_note=note, scored_s=scored_s, spans=spans,
                 trim=tuple(trim), trim_source=trim_source, axes=axes, regimes=regimes,
                 windows=windows, prediction=p, mode=mode,
                 wind_source=wind_est.source, wind_ne=wind_est.wind_ne,
                 nuisance=nuisance, horizons=horizons, **pooling)


def _terms(trim_from_file: Sequence[bool], v_ref_source: str, *, strict: bool = False) -> str:
    """Where the per-flight terms came from: "its trims and V_ref from the model file", "its
    trims from the model file (roll, yaw) and this flight (pitch), V_ref from ..."."""
    fallback = "zero (strict)" if strict else "this flight"
    v_label = _SOURCE.get(v_ref_source, v_ref_source)
    if all(trim_from_file) or not any(trim_from_file):
        trim_source = "model file" if all(trim_from_file) else fallback
        if trim_source == v_ref_source:
            return f"its trims and V_ref from {_SOURCE[trim_source]}"
        return f"its trims from {_SOURCE[trim_source]}, V_ref from {v_label}"

    def axes(flag: bool) -> str:
        return ", ".join(a for a, f in zip(_ROTATIONAL, trim_from_file, strict=True) if f == flag)

    return (f"its trims from the model file ({axes(True)}) and {_SOURCE[fallback]} "
            f"({axes(False)}), V_ref from {v_label}")


def _what(scope: str, spans: list[tuple[float, float]]) -> str:
    seconds = sum(b - a for a, b in spans)
    return {
        "holdout": f"the held-out spans ({len(spans)}, {seconds:.0f} s) of a flight in the model",
        "new_flight": "a flight the model never saw, whole",
        "in_sample": "a flight the model was fitted to, whole: in-sample, graded C at best",
    }[scope]


def _scope_note(scope: str, spans: list[tuple[float, float]], terms: str, n_windows: int,
                why: str, *, wind_note: str = _W_Z) -> str:
    what = _what(scope, spans)
    if n_windows == 0:
        where = "the held-out spans" if scope == "holdout" else "the scored samples"
        because = f" ({why})" if why else ""
        return f"Scored {what}, but no window fits {where}{because}; {wind_note}."
    return f"Scored {what}, {n_windows} windows, {terms}; {wind_note}."


# --- several logs ----------------------------------------------------------------------------

def _coefficient_values(model: ModelFile) -> dict[str, float]:
    out = {key: (math.nan if model.coefficients[key].value is None
                 else float(model.coefficients[key].value)) for key in KEYS}
    for opt in ("tau_m_up", "tau_m_down", "coupling_x", "coupling_y", "coupling_z",
                "speed_x_vx", "speed_y_vy", "yaw_inertia"):
        c = model.coefficients.get(opt)
        if c is not None and c.value is not None:
            out[opt] = float(c.value)
    return out


def _named(path: Path, text: str) -> str:
    return text if str(path) in text else f"{path}: {text}"


def _digest(path: Path) -> str:
    """The log's SHA-256. Raises ValidationError naming the log."""
    try:
        return file_sha256(path)
    except OSError as error:
        raise ValidationError(f"{path}: cannot read the log: {error.strerror or error}"
                              ) from error


def _score_file(path: Path, digest: str, model: ModelFile, model_sha256: str, topics: set[str],
                vehicle_data: VehicleData | None, *, mode: str = "conditional",
                wind_ne: tuple[float, float] | None = None) -> Score:
    """The log's score. Raises ValidationError naming the log."""
    # the pipeline imports the analyzers, whose package imports the validation job, which
    # imports this module: imported here, not at the top (an import cycle by design)
    from . import pipeline

    try:
        log = pipeline.load_ulog(path, topics)
    except (OSError, ValueError) as error:
        raise ValidationError(_named(path, f"cannot read the log: {error}")) from error
    ctx = pipeline.build_context(log, vehicle_data, model, model_sha256, digest)
    try:
        return score_log(ctx, model, digest, mode=mode, wind_ne=wind_ne)
    except NotApplicable as error:
        raise ValidationError(f"{path}: cannot be scored against the model: {error}"
                              ) from error


def validate_logs(model: ModelFile, model_sha256: str, paths: Sequence[Path],
                  vehicle_data: VehicleData | None = None,
                  progress: Callable[[str, float], None] | None = None, *,
                  mode: str = "conditional",
                  wind_ne: tuple[float, float] | None = None) -> Report:
    """Every log scored against the model, and their windows pooled: scored as one set (not a
    mean of the logs' scores), the drag over the logs' drag samples together (pooled_drag). A
    log that is in-sample is listed and scored but left out of the pooled scores when another
    log is not; within the pooled logs, the drag's own in-sample rule (pooled_drag). Raises
    ValidationError naming a log that cannot be used, or two paths of the same log (one
    SHA-256), which would be pooled twice."""
    from . import segments as segments_module  # (inside: the import cycle, as _score_file)
    from . import vehicle as vehicle_module
    from .analyzers import WITH_MODEL, required_topics

    if mode not in VALIDATION_MODES:
        raise ValidationError(f"mode must be one of {VALIDATION_MODES}, got {mode!r}")
    paths = [Path(p) for p in paths]
    if not paths:
        raise ValidationError("no logs to score")
    topics = required_topics(WITH_MODEL)
    topics |= vehicle_module.REQUIRED_TOPICS | segments_module.REQUIRED_TOPICS
    digests: dict[str, Path] = {}
    for path in paths:
        digest = _digest(path)
        if digest in digests:
            raise ValidationError(f"{digests[digest]} and {path} are the same log (one SHA-256): "
                                  "it would be pooled twice")
        digests[digest] = path
    scored = []
    for i, (digest, path) in enumerate(digests.items()):
        if progress is not None:
            progress(f"scoring {path.name}", i / len(paths))
        scored.append((path, digest, _score_file(path, digest, model, model_sha256, topics,
                                                 vehicle_data, mode=mode, wind_ne=wind_ne)))

    scores = [score for _, _, score in scored]
    pooled = [s for s in scores if s.scope != "in_sample"] or scores
    scope = "in_sample" if all(s.scope == "in_sample" for s in pooled) else "holdout"
    parts = [part for s in pooled for part in s.score_parts()]
    if parts:
        if model.type == "fixed_wing":
            fw_vals = {k: (None if model.coefficients[k].value is None
                           else float(model.coefficients[k].value)) for k in _FW_ROT_KEYS}
            assumed = _fw_assumed(fw_vals)
        elif model.type == "vtol":
            assumed = _vtol_assumed(model)
        else:
            assumed = _assumed(_coefficient_values(model))
        axes, regimes = _all_scores(parts, assumed, scope == "in_sample")
    else:  # no log has model samples: the first one's reason
        axes = dict(pooled[0].axes)
        regimes = {r: dict(v) for r, v in pooled[0].regimes.items()}
    if model.type == "fixed_wing":
        axes["drag"] = _fw_pooled_drag(pooled)
    elif model.type == "vtol":
        glide_scored = [s for s in pooled if s.drag_flown == "glide" and s.drag_sums is not None]
        if glide_scored:
            axes["drag"] = _fw_pooled_drag(glide_scored)
        else:
            axes["drag"] = pooled_drag(pooled, {key: model.coefficients[key].value
                                                for key in _DRAG_KEYS})
    else:
        axes["drag"] = pooled_drag(pooled, {key: model.coefficients[key].value
                                            for key in _DRAG_KEYS})
    for r in REGIMES:
        regimes[r]["drag"] = AxisScore(0, None, None, None, "none", _DRAG_NO_REGIMES,
                                       axes["drag"].in_sample)
    if progress is not None:
        progress("done", 1.0)
    log_entries = []
    for path, digest, s in scored:
        item: dict = {
            "log": path.as_posix(), "sha256": digest, "scope": s.scope,
            "scope_note": s.scope_note, "scored_s": float(s.scored_s),
            "axes": dict(s.axes), "regimes": {r: dict(v) for r, v in s.regimes.items()},
            "mode": s.mode, "wind_source": s.wind_source,
            "wind_ne": None if s.wind_ne is None else list(s.wind_ne),
            "nuisance": dict(s.nuisance),
            "horizons": {ax: {str(h): v for h, v in hm.items()}
                         for ax, hm in s.horizons.items()},
        }
        log_entries.append(item)
    return Report(
        model_sha256=model_sha256,
        created=_dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        engine_version=__version__,
        logs=log_entries,
        axes=axes, regimes=regimes, scope=scope, mode=mode)
