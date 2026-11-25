"""Validation's scoring: one log against one model file, on data the fit did not see
(docs/design/2026-11-25-validation-export-multicopter.md, "Validation").

What is scored: the log's model samples (model_samples, with the ground velocity for w_z and no
wind, whatever the model's flights had), restricted to the flight's hold-out spans when the log
is in the model file with some, the whole flight when the log is not in it, and the whole
flight marked in-sample (grades capped at C) when it is in it with none. The per-flight terms
(the rotational trims and V_ref) are the model file's for a flight it fitted; otherwise they are
taken from the scored samples: V_ref their median voltage, each trim the mean of measured minus
predicted at zero trim.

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
specific force together. The drag job fits a whole log, so the drag of a flight in the model is
in-sample (graded C at best) unless the flight was held out whole. A log without model samples
still has its drag scored; only a log with neither raises NotApplicable.

Several logs (validate_logs, `spectra-flight validate`): each scored as above, then their
windows pooled and scored as one set by the code that scores one log's (so a pool of one log is
that log's score), the drag from the logs' summed squares (pooled_drag). In-sample logs stay out
of the pool when another log is not. The report is written as MODEL.validation.json.
"""

from __future__ import annotations

import datetime as _dt
import json
import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from spectra_flight import __version__

from .analyzers._common import sig
from .analyzers.base import AnalysisContext, NotApplicable
from .analyzers.drag.fit import held_drag
from .analyzers.drag.limits import FLOWN_MS
from .analyzers.drag.limits import flown as flown_axis
from .analyzers.drag.samples import DragSamples, prepare_samples
from .analyzers.model.fit import KEYS, Prediction, predict
from .analyzers.model.samples import ModelSamples, model_samples, within
from .model_file import ModelFile, file_sha256, write_text_atomic
from .rotors import GeometryError, rotor_geometry
from .vehicle_file import VehicleData

WINDOW_S, WINDOW_STEP_S, SETTLE_S, MIN_WINDOWS = 1.0, 0.5, 0.5, 10
REGIMES = ("aggressive", "climb_descent", "forward", "hover", "other")
AXES = ("roll", "pitch", "yaw", "thrust", "drag")  # channels x, y, yaw, z, and Task 5's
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
_DRAG_NO_REGIMES = "not scored: drag is scored over the whole flight"
_HELD_OUT_WHOLE_S = 1e-6  # in-air seconds outside a flight's hold-out spans: held out whole
_NO_DAMPING = "damping taken as 0: the model has none"
_NO_LAG = "lag taken as 0: the model has none"
_NO_MU_Z = "body z drag taken as 0: the model has none"
_NO_MEAN_FORCE = "not scored: no mean specific force"
_W_Z = "w_z from the ground velocity (no wind)"
_SOURCE = {"model file": "the model file", "this flight": "this flight"}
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
class AxisScore:
    windows: int
    accel_error: float | None  # level 1 normalised
    # what the grade is taken from (level 2 normalised for roll, pitch, yaw; level 1 for drag;
    # None for thrust)
    error: float | None
    bias_pct: float | None  # thrust only; positive: the model predicts more thrust than flown
    grade: str  # "A" | "B" | "C" | "none"
    note: str  # "", "not excited", "too few windows (n)", "not scored: ..."
    # the score is on data the fit saw: every axis of an in-sample log (or of one that could
    # not be matched to the model's flights), the drag of a flight the drag job fitted
    in_sample: bool = False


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
    # the rotational and thrust scores are on data the fit saw: an in-sample log, or one that
    # could not be matched to the model's flights (it may be one)
    in_sample: bool = False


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
    for i, axis in enumerate(_ROTATIONAL):
        if axis in skip:  # (an axis not skipped has the drive and the rate: _not_scored)
            continue
        damping = _value(values, f"damp_{_AXIS_KEY[axis]}")
        damping = damping if math.isfinite(damping) else 0.0
        drive = p.drive[i] + trim[i]
        errs, ends, refs = np.empty(w), np.empty(w), np.empty(w)
        for j, (k0, k1, _) in enumerate(bounds):
            rate = p.rate[i, k0:k1]
            error = _integrated(float(rate[0]), drive[k0:k1], p.t[k0:k1], damping) - rate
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


def _flow(ctx: AnalysisContext, s: ModelSamples, t: np.ndarray) -> Flow:
    """Tilt from the attitude, the body rate's norm from the samples, and the ground speed, on
    the times t."""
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
    w = np.stack([np.interp(t, s.t, s.w[:, i]) for i in range(3)])
    return Flow(tilt_deg=tilt, rate_rad_s=np.sqrt((w * w).sum(axis=0)),
                speed_h=np.hypot(vel[0], vel[1]), speed_v=vel[2])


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


def _merged(spans: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    out: list[tuple[float, float]] = []
    for a, b in sorted(spans):
        if out and a <= out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def _held_out_whole(spans: Sequence[tuple[float, float]], ctx: AnalysisContext) -> bool:
    """Whether the hold-out spans cover the log's in-air time (to _HELD_OUT_WHOLE_S): a log
    held out whole, which took no part in the drag coefficients."""
    held = _merged(spans)
    outside = 0.0
    for segment in ctx.segments.in_air:
        a, b = float(segment.t0), float(segment.t1)
        outside += (b - a) - sum(max(0.0, min(b, y) - max(a, x)) for x, y in held)
    return outside <= _HELD_OUT_WHOLE_S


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
                log_in_sample: bool = False) -> tuple[AxisScore, tuple[float, float] | None]:
    """The drag over the drag samples inside `spans` (None: all of them), the model's
    coefficients `drag` (bcoef_x, bcoef_y, mcoef; None where not determined) held; and its
    sums (_drag_graded), None when it is not scored or not excited.

    Excited is the drag job's rule for a body axis that was flown (limits.flown: the air speed
    along it reached FLOWN_MS, 95th percentile), the air speed taken with the wind held_drag
    solved. Neither axis flown: "not excited", ungraded; one: that axis alone is scored, and
    the note says so. `in_sample`: the drag job fitted this log; a drag with no samples scored
    takes the log's `log_in_sample` instead."""
    def none(note: str, n: int = 0) -> tuple[AxisScore, None]:
        return AxisScore(n, None, None, None, "none", note, in_sample if n else log_in_sample
                         ), None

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
    held = held_drag(scored, k, 0.0 if drag["mcoef"] is None else float(drag["mcoef"]))
    flown = [i for i, axis in enumerate("xy") if flown_axis(held, axis)]
    speeds = held.airspeed_p95
    if not flown:
        return none(f"not excited: the air speed reached only {float(np.max(speeds)):.1f} m/s "
                    f"along a body axis (95th percentile; {FLOWN_MS:g} m/s needed)",
                    len(scored.t))
    one = ""
    if len(flown) == 1:
        axis, other = "xy"[flown[0]], "xy"[1 - flown[0]]
        one = (f"body {axis} only: the air speed along body {other} reached only "
               f"{float(speeds[1 - flown[0]]):.1f} m/s")
    about_mean = (held.measured - held.measured.mean(axis=0))[:, flown]
    error = (held.predicted - held.measured)[:, flown]
    sums = (float(np.sum(error * error)), float(np.sum(about_mean * about_mean)))
    return _drag_graded(len(scored.t), sums, drag, in_sample, one), sums


def _drag_graded(n: int, sums: tuple[float, float], drag: Mapping[str, float | None],
                 in_sample: bool, first: str = "") -> AxisScore:
    """The drag's score from its sums over n samples: the squared error and the squared
    measured about its mean (each log's own), over the body axes flown. The level 1 normalised
    error is the square root of their ratio. `first` leads the note."""
    missing = [key for key in _DRAG_KEYS if drag[key] is None]
    note = _with_note(_with_note(first, _DRAG_IN_SAMPLE if in_sample else ""),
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
    not; with no log's drag scored, the first log's drag score (its reason)."""
    have = [s for s in scores if s.drag_sums is not None]
    if not have:
        return scores[0].axes["drag"]
    used = [s for s in have if not s.drag_in_sample] or have
    sums = (sum(s.drag_sums[0] for s in used), sum(s.drag_sums[1] for s in used))
    return _drag_graded(sum(s.axes["drag"].windows for s in used), sums, drag,
                        all(s.drag_in_sample for s in used))


# --- the score -----------------------------------------------------------------------------


def _metres(x: float, y: float) -> str:
    return "(" + ", ".join(f"{v:.2f}".replace("-", "−") for v in (x, y)) + ") m"


def _same_vehicle(ctx: AnalysisContext, model: ModelFile) -> None:
    """Raises NotApplicable when the model's rotors are not the log's: their count first, then
    each rotor's position (to build.POSITION_TOLERANCE_M) and spin, in order. A log whose rotor
    geometry cannot be made is not checked (model_samples says why it has no samples)."""
    # build imports the pipeline, which imports the analyzers, whose package imports the
    # validation job, which imports this module: imported here, not at the top (ruling R-1)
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


def score_log(ctx: AnalysisContext, model: ModelFile, log_sha256: str | None) -> Score:
    """The log scored against the model: its model samples' parts and its drag, each when the
    log has what it needs. Raises NotApplicable with the reason when the vehicle is not a
    multicopter, the model file is of another vehicle (_same_vehicle), or the log has neither
    model samples nor drag samples. A log_sha256 of None is a log that could not be matched to
    the model's flights: scored as a new flight, and the scope note says it may be in-sample."""
    kind = ctx.vehicle.vehicle_class
    if kind != "multicopter":
        raise NotApplicable(f"not a multicopter (the log says {kind}); the model is for "
                            "multicopters")
    _same_vehicle(ctx, model)
    try:
        samples, no_model = model_samples(ctx), ""  # ground velocity for w_z, no wind (R-5)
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
    # the drag job fits whole logs: in-sample for any flight in the model not held out whole
    # (and, unmatched, perhaps)
    drag_in_sample = log_sha256 is None or (
        entry is not None and not (spans and _held_out_whole(spans, ctx)))
    drag_score, drag_sums = _drag_score(drag, drag_samples, no_drag, spans, drag_in_sample,
                                        in_sample)
    pooling = {"drag_sums": drag_sums, "drag_in_sample": drag_in_sample, "in_sample": in_sample}
    regime_drag = AxisScore(0, None, None, None, "none", _DRAG_NO_REGIMES,
                            drag_score.in_sample)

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
                     regimes=regimes, windows=windows, prediction=None, **pooling)

    geometry = rotor_geometry(ctx.log.params, ctx.vehicle_data)
    scored = within(samples, spans) if spans is not None else samples

    values = _coefficient_values(model)
    # an axis with an effectiveness and no damping: predicted with the damping taken as 0, and
    # thrust per kg without mu_z with mu_z as 0 (the record's R-4 and R-17)
    given = {**values, **{f"damp_{_AXIS_KEY[axis]}": 0.0 for axis in _undamped(values)},
             **({"mu_z": 0.0} if _no_mu_z(values) else {})}
    # the file's trim, per axis where it is a number; the others estimated below
    file_trim = (entry.get("trim_rad_s2") if entry is not None else None) or (None, None, None)
    v_ref = entry.get("v_ref") if entry is not None else None
    why = ""
    try:
        p = predict(scored, geometry, given, v_ref=v_ref,
                    trim=[0.0 if v is None else float(v) for v in file_trim])
    except ValueError as error:
        p, why = _empty(samples.dynamic), str(error)

    # a trim the file does not give: that channel's mean residual at zero trim (None: a channel
    # not predicted)
    from_file = [v is not None for v in file_trim]
    trim, predicted = [], dict(p.predicted)
    for ch, value in zip(("x", "y", "yaw"), file_trim, strict=True):
        if value is not None:
            trim.append(float(value))
        elif ch in p.measured:
            found = float(np.mean(p.measured[ch] - p.predicted[ch]))
            predicted[ch] = p.predicted[ch] + found
            trim.append(found)
        else:
            trim.append(None)
    p = replace(p, predicted=predicted)
    trim_source = ("model file" if all(from_file) else "this flight" if not any(from_file)
                   else _BOTH)

    flow = _flow(ctx, samples, p.t)
    rate_hz = min(samples.rate_hz, samples.motor_rate_hz)
    windows, axes, regimes = score_prediction(
        p, flow, values, in_sample=in_sample,
        trim=[0.0 if v is None else v for v in trim], rate_hz=rate_hz, why=why)
    axes["drag"] = drag_score
    for scores in regimes.values():
        scores["drag"] = regime_drag

    if spans is None:
        spans = _stretch_spans(scored) if len(scored.t) else []
    scored_s = _covered(windows.t0, windows.t1)
    v_ref_source = "model file" if v_ref is not None else "this flight"
    note = _scope_note(scope, spans, _terms(from_file, v_ref_source), len(windows.t0),
                       why) + unmatched
    return Score(scope=scope, scope_note=note, scored_s=scored_s, spans=spans,
                 trim=tuple(trim), trim_source=trim_source, axes=axes, regimes=regimes,
                 windows=windows, prediction=p, **pooling)


def _terms(trim_from_file: Sequence[bool], v_ref_source: str) -> str:
    """Where the per-flight terms came from: "its trims and V_ref from the model file", "its
    trims from the model file (roll, yaw) and this flight (pitch), V_ref from ..."."""
    if all(trim_from_file) or not any(trim_from_file):
        trim_source = "model file" if all(trim_from_file) else "this flight"
        if trim_source == v_ref_source:
            return f"its trims and V_ref from {_SOURCE[trim_source]}"
        return f"its trims from {_SOURCE[trim_source]}, V_ref from {_SOURCE[v_ref_source]}"

    def axes(flag: bool) -> str:
        return ", ".join(a for a, f in zip(_ROTATIONAL, trim_from_file, strict=True) if f == flag)

    return (f"its trims from the model file ({axes(True)}) and this flight ({axes(False)}), "
            f"V_ref from {_SOURCE[v_ref_source]}")


def _what(scope: str, spans: list[tuple[float, float]]) -> str:
    seconds = sum(b - a for a, b in spans)
    return {
        "holdout": f"the held-out spans ({len(spans)}, {seconds:.0f} s) of a flight in the model",
        "new_flight": "a flight the model never saw, whole",
        "in_sample": "a flight the model was fitted to, whole: in-sample, graded C at best",
    }[scope]


def _scope_note(scope: str, spans: list[tuple[float, float]], terms: str, n_windows: int,
                why: str) -> str:
    what = _what(scope, spans)
    if n_windows == 0:
        where = "the held-out spans" if scope == "holdout" else "the scored samples"
        because = f" ({why})" if why else ""
        return f"Scored {what}, but no window fits {where}{because}; {_W_Z}."
    return f"Scored {what}, {n_windows} windows, {terms}; {_W_Z}."


# --- several logs: the validation file -------------------------------------------------------

VALIDATION_FORMAT, VALIDATION_VERSION = "spectra-flight-validation", 1
SCOPES = ("holdout", "new_flight", "in_sample")
_GRADES = ("A", "B", "C", "none")
_LOG_KEYS = ("log", "sha256", "scope", "scope_note", "scored_s", "axes", "regimes")


class ValidationError(ValueError):
    """A log, or a validation file, that cannot be used; the message names it (and the key)."""


@dataclass(frozen=True)
class Report:
    model_sha256: str
    created: str  # ISO 8601 UTC, "2026-11-25T10:00:00Z"
    engine_version: str
    logs: list[dict]  # per log, _LOG_KEYS: its POSIX path, sha256, scope and own scores
    axes: dict[str, AxisScore]  # pooled over the logs' windows
    regimes: dict[str, dict[str, AxisScore]]
    scope: str  # "holdout" when every pooled log is holdout or new_flight, else "in_sample"


def _coefficient_values(model: ModelFile) -> dict[str, float]:
    return {key: (math.nan if model.coefficients[key].value is None
                  else float(model.coefficients[key].value)) for key in KEYS}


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
                vehicle_data: VehicleData | None) -> Score:
    """The log's score. Raises ValidationError naming the log."""
    # the pipeline imports the analyzers, whose package imports the validation job, which
    # imports this module: imported here, not at the top (ruling R-1)
    from . import pipeline

    try:
        log = pipeline.load_ulog(path, topics)
    except (OSError, ValueError) as error:
        raise ValidationError(_named(path, f"cannot read the log: {error}")) from error
    ctx = pipeline.build_context(log, vehicle_data, model, model_sha256, digest)
    try:
        return score_log(ctx, model, digest)
    except NotApplicable as error:
        raise ValidationError(f"{path}: cannot be scored against the model: {error}"
                              ) from error


def validate_logs(model: ModelFile, model_sha256: str, paths: Sequence[Path],
                  vehicle_data: VehicleData | None = None,
                  progress: Callable[[str, float], None] | None = None) -> Report:
    """Every log scored against the model, and their windows pooled: scored as one set (not a
    mean of the logs' scores), the drag over the logs' drag samples together (pooled_drag). A
    log that is in-sample is listed and scored but left out of the pooled scores when another
    log is not; within the pooled logs, the drag's own in-sample rule (pooled_drag). Raises
    ValidationError naming a log that cannot be used, or two paths of the same log (one
    SHA-256), which would be pooled twice."""
    from . import segments as segments_module  # (ruling R-1, as _score_file)
    from . import vehicle as vehicle_module
    from .analyzers import WITH_MODEL, required_topics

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
                                                 vehicle_data)))

    scores = [score for _, _, score in scored]
    pooled = [s for s in scores if s.scope != "in_sample"] or scores
    scope = "in_sample" if all(s.scope == "in_sample" for s in pooled) else "holdout"
    parts = [(s.prediction, s.windows) for s in pooled if s.prediction is not None]
    if parts:
        axes, regimes = _all_scores(parts, _assumed(_coefficient_values(model)),
                                    scope == "in_sample")
    else:  # no log has model samples: the first one's reason
        axes = dict(pooled[0].axes)
        regimes = {r: dict(v) for r, v in pooled[0].regimes.items()}
    axes["drag"] = pooled_drag(pooled, {key: model.coefficients[key].value
                                        for key in _DRAG_KEYS})
    for r in REGIMES:
        regimes[r]["drag"] = AxisScore(0, None, None, None, "none", _DRAG_NO_REGIMES,
                                       axes["drag"].in_sample)
    if progress is not None:
        progress("done", 1.0)
    return Report(
        model_sha256=model_sha256,
        created=_dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        engine_version=__version__,
        logs=[{"log": path.as_posix(), "sha256": digest, "scope": s.scope,
               "scope_note": s.scope_note, "scored_s": float(s.scored_s),
               "axes": dict(s.axes), "regimes": {r: dict(v) for r, v in s.regimes.items()}}
              for path, digest, s in scored],
        axes=axes, regimes=regimes, scope=scope)


def validation_path(model_path: Path) -> Path:
    """Where the validation file of a model file goes: M.yaml -> M.validation.json, beside it."""
    model_path = Path(model_path)
    return model_path.with_name(f"{model_path.stem}.validation.json")


def _finite(value: float | None) -> float | None:
    return None if value is None or not math.isfinite(value) else float(value)


def _axis_dict(s: AxisScore) -> dict:
    return {"windows": int(s.windows), "accel_error": _finite(s.accel_error),
            "error": _finite(s.error), "bias_pct": _finite(s.bias_pct), "grade": s.grade,
            "note": s.note, "in_sample": bool(s.in_sample)}


def _scores_dict(axes: Mapping[str, AxisScore], regimes: Mapping[str, Mapping[str, AxisScore]]
                 ) -> dict:
    return {"axes": {axis: _axis_dict(s) for axis, s in axes.items()},
            "regimes": {r: {axis: _axis_dict(s) for axis, s in v.items()}
                        for r, v in regimes.items()}}


def write_validation(report: Report, path: Path) -> None:
    """Write the report as JSON in the fixed key order, atomically. Raises OSError when the
    file cannot be written."""
    path = Path(path)
    data = {"format": VALIDATION_FORMAT, "version": VALIDATION_VERSION,
            "model_sha256": report.model_sha256, "created": report.created,
            "engine_version": report.engine_version, "scope": report.scope,
            **_scores_dict(report.axes, report.regimes),
            "logs": [{**{key: entry[key] for key in _LOG_KEYS[:5]},
                      **_scores_dict(entry["axes"], entry["regimes"])}
                     for entry in report.logs]}
    write_text_atomic(path, json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)
                      + "\n")


class _Reader:
    """Typed reads from a validation file's JSON; a ValidationError names the file and key."""

    def __init__(self, path: Path):
        self.path = path

    def fail(self, key: str, text: str) -> ValidationError:
        return ValidationError(f"{self.path}: {key}: {text}")

    def get(self, obj: Mapping, key: str, where: str, kinds: tuple, optional: bool = False):
        name = f"{where}.{key}" if where else key
        if key not in obj:
            raise self.fail(name, "missing")
        value = obj[key]
        if value is None and optional:
            return None
        if isinstance(value, bool) or not isinstance(value, kinds):
            raise self.fail(name, f"{value!r} is not a {' or '.join(k.__name__ for k in kinds)}")
        return value

    def flag(self, obj: Mapping, key: str, where: str) -> bool:
        name = f"{where}.{key}" if where else key
        if key not in obj:
            raise self.fail(name, "missing")
        if not isinstance(obj[key], bool):
            raise self.fail(name, f"{obj[key]!r} is not true or false")
        return obj[key]

    def number(self, obj: Mapping, key: str, where: str) -> float | None:
        value = self.get(obj, key, where, (int, float), optional=True)
        return None if value is None else float(value)

    def choice(self, obj: Mapping, key: str, where: str, allowed: Sequence[str]) -> str:
        value = self.get(obj, key, where, (str,))
        if value not in allowed:
            name = f"{where}.{key}" if where else key
            raise self.fail(name, f"{value!r} is not one of {', '.join(allowed)}")
        return value

    def axis(self, obj: Mapping, where: str) -> AxisScore:
        return AxisScore(windows=self.get(obj, "windows", where, (int,)),
                         accel_error=self.number(obj, "accel_error", where),
                         error=self.number(obj, "error", where),
                         bias_pct=self.number(obj, "bias_pct", where),
                         grade=self.choice(obj, "grade", where, _GRADES),
                         note=self.get(obj, "note", where, (str,)),
                         in_sample=self.flag(obj, "in_sample", where))

    def scores(self, obj: Mapping, where: str) -> tuple[dict, dict]:
        """(axis -> AxisScore, regime -> axis -> AxisScore) from obj's axes and regimes."""
        def block(parent: Mapping, parent_path: str, key: str) -> dict:
            path = f"{parent_path}.{key}" if parent_path else key
            inner = self.get(parent, key, parent_path, (dict,))
            return {axis: self.axis(self.get(inner, axis, path, (dict,)), f"{path}.{axis}")
                    for axis in AXES}

        axes = block(obj, where, "axes")
        regimes_ = self.get(obj, "regimes", where, (dict,))
        regimes_path = f"{where}.regimes" if where else "regimes"
        regimes = {r: block(regimes_, regimes_path, r) for r in REGIMES}
        return axes, regimes


def read_validation(path: Path) -> Report:
    """Read a validation file. Raises ValidationError naming the file and the key (also for a
    file that cannot be read)."""
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, ValueError) as error:
        raise ValidationError(f"{path}: cannot read the validation file: {error}") from error
    if not isinstance(data, dict):
        raise ValidationError(f"{path}: not a validation file (no JSON object)")
    read = _Reader(path)
    kind = data.get("format")
    if kind != VALIDATION_FORMAT:
        raise read.fail("format", f"{kind!r}, not {VALIDATION_FORMAT!r}")
    version = data.get("version")
    if isinstance(version, bool) or version != VALIDATION_VERSION:
        raise read.fail("version", f"{version!r} is not supported (this engine reads version "
                                   f"{VALIDATION_VERSION})")
    axes, regimes = read.scores(data, "")
    logs = []
    for i, entry in enumerate(read.get(data, "logs", "", (list,))):
        where = f"logs[{i}]"
        if not isinstance(entry, dict):
            raise read.fail(where, "not an object")
        own_axes, own_regimes = read.scores(entry, where)
        logs.append({"log": read.get(entry, "log", where, (str,)),
                     "sha256": read.get(entry, "sha256", where, (str,)),
                     "scope": read.choice(entry, "scope", where, SCOPES),
                     "scope_note": read.get(entry, "scope_note", where, (str,)),
                     "scored_s": float(read.get(entry, "scored_s", where, (int, float))),
                     "axes": own_axes, "regimes": own_regimes})
    return Report(model_sha256=read.get(data, "model_sha256", "", (str,)),
                  created=read.get(data, "created", "", (str,)),
                  engine_version=read.get(data, "engine_version", "", (str,)),
                  logs=logs, axes=axes, regimes=regimes,
                  scope=read.choice(data, "scope", "", ("holdout", "in_sample")))
