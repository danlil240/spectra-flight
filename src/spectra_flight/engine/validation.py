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
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace

import numpy as np

from .analyzers._common import sig
from .analyzers.base import AnalysisContext, NotApplicable
from .analyzers.drag.fit import held_drag
from .analyzers.drag.samples import DragSamples, prepare_samples
from .analyzers.model.fit import KEYS, Prediction, predict
from .analyzers.model.samples import ModelSamples, model_samples, within
from .model_file import ModelFile
from .rotors import GeometryError, rotor_geometry

WINDOW_S, WINDOW_STEP_S, SETTLE_S, MIN_WINDOWS = 1.0, 0.5, 0.5, 10
REGIMES = ("aggressive", "climb_descent", "forward", "hover", "other")
AXES = ("roll", "pitch", "yaw", "thrust", "drag")  # channels x, y, yaw, z, and Task 5's
GRADE_ERROR = (("A", 0.2), ("B", 0.4), ("C", 0.7))
GRADE_BIAS_PCT = (("A", 2.0), ("B", 5.0), ("C", 10.0))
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
_NO_MEAN_FORCE = "not scored: no mean specific force"
_W_Z = "w_z from the ground velocity (no wind)"
_SOURCE = {"model file": "the model file", "this flight": "this flight"}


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


@dataclass(frozen=True)
class Score:
    scope: str  # "holdout" | "new_flight" | "in_sample"
    scope_note: str  # one sentence: what was scored, and the per-flight terms
    scored_s: float  # the seconds the windows cover
    spans: list[tuple[float, float]]  # the hold-out spans, or the scored stretches
    trim: tuple[float | None, float | None, float | None]  # rad/s^2; None: no trim (the axis
    # is not predicted: no effectiveness, or a log too slow for the rotational axes)
    trim_source: str  # "model file" | "this flight"
    axes: dict[str, AxisScore]  # AXES, all windows
    regimes: dict[str, dict[str, AxisScore]]  # regime -> axis -> score
    windows: Windows  # empty without model samples
    prediction: Prediction | None  # None: the log has no model samples (only the drag scored)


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


def _not_scored(p: Prediction, values: Mapping[str, float], rate_hz: float | None
                ) -> dict[str, str]:
    """axis -> why it is not scored, for the axes that are not."""
    out = {"drag": _NO_DRAG}
    for axis in _ROTATIONAL:
        if not p.dynamic:
            out[axis] = (f"not scored: logged at {rate_hz:.0f} Hz" if rate_hz
                         else "not scored: logged too slowly for the rotational axes")
        elif not math.isfinite(_value(values, f"eff_{_AXIS_KEY[axis]}")):
            out[axis] = f"not scored: the model has no {axis} effectiveness"
    if not math.isfinite(_value(values, "thrust_per_kg")):
        out["thrust"] = "not scored: the model has no thrust per kg"
    elif not math.isfinite(_value(values, "mu_z")):
        out["thrust"] = "not scored: the model has no body z drag (mu_z)"
    return out


def _undamped(values: Mapping[str, float]) -> set[str]:
    """The rotational axes whose effectiveness the model has but not their damping."""
    return {axis for axis in _ROTATIONAL
            if math.isfinite(_value(values, f"eff_{_AXIS_KEY[axis]}"))
            and not math.isfinite(_value(values, f"damp_{_AXIS_KEY[axis]}"))}


def _with_note(note: str, extra: str) -> str:
    return f"{note}; {extra}" if note and extra else note or extra


def score_prediction(p: Prediction, flow: Flow, values: Mapping[str, float],
                     in_sample: bool = False, *, trim: Sequence[float] | None = None,
                     rate_hz: float | None = None) -> tuple[Windows, dict, dict]:
    """The windows of one prediction and their scores: (Windows, axis -> AxisScore over all
    windows, regime -> axis -> AxisScore). `values` are the model's coefficients (fit.KEYS, nan
    where not determined; an axis with an effectiveness and no damping is scored with the
    damping taken as 0, and says so); `trim` the rotational trims the prediction was made with
    (level 2 adds them to the drive; None: zeros); `rate_hz` the log's rate, named when it is
    too slow for the rotational axes."""
    trim = np.zeros(3) if trim is None else np.asarray(trim, dtype=np.float64)
    bounds = _windows(p.t, p.stretch)
    w = len(bounds)
    t0 = np.array([b[2] for b in bounds], dtype=np.float64)
    skip = _not_scored(p, values, rate_hz)
    undamped = _undamped(values)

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
        if axis in skip or p.drive is None or p.rate is None:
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
    if "thrust" not in skip and "z" in p.measured:
        error = p.predicted["z"] - p.measured["z"]
        for j, (k0, k1, _) in enumerate(bounds):
            e, ts = error[k0:k1], p.t[k0:k1]
            dv_err[j] = float(np.sum(0.5 * (e[1:] + e[:-1]) * np.diff(ts)))

    windows = Windows(t0=t0, t1=t0 + WINDOW_S, regime=regime, accel_err=accel_err,
                      rate_err=rate_err, rate_end_err=rate_end_err, dv_err=dv_err)

    def scores(chosen: np.ndarray) -> dict[str, AxisScore]:
        n = len(chosen)
        mask = np.zeros(len(p.t), dtype=bool)
        for j in chosen:
            mask[bounds[j][0]:bounds[j][1]] = True
        out = {}
        for axis in AXES:
            if axis in skip:
                out[axis] = AxisScore(0, None, None, None, "none", skip[axis])
                continue
            accel = _level_1(p, _CHANNEL[axis], mask) if n else None
            error = bias = None
            if axis == "thrust":
                accel, bias = _thrust(p, mask, accel) if n else (None, None)
                size = bias
            else:
                error = _level_2(rate_err[axis][chosen], rate_ref[axis][chosen]) if n else None
                size = error
            name, note = "none", ""
            if n < MIN_WINDOWS:
                note = f"too few windows ({n})"
            elif axis == "thrust" and bias is None:
                note = _NO_MEAN_FORCE
            elif axis != "thrust" and _rms(rate_ref[axis][chosen]) < EXCITED_RATE_RAD_S:
                note = "not excited"
            else:
                limits = GRADE_BIAS_PCT if axis == "thrust" else GRADE_ERROR
                name = grade(size, limits, in_sample) if size is not None else "none"
            note = _with_note(note, _NO_DAMPING if axis in undamped else "")
            out[axis] = AxisScore(n, accel, error, bias, name, note)
        return out

    labels = np.asarray(regime, dtype=object)
    every = scores(np.arange(w))
    per_regime = {r: scores(np.flatnonzero(labels == r)) for r in REGIMES}
    return windows, every, per_regime


def _level_1(p: Prediction, ch: str, mask: np.ndarray) -> float | None:
    """RMS of predicted minus measured over the samples, over the RMS of the measured about
    its mean there."""
    if ch not in p.measured or not mask.any():
        return None
    measured = p.measured[ch][mask]
    spread = _rms(measured - measured.mean())
    return _rms(p.predicted[ch][mask] - measured) / spread if spread > 0.0 else None


def _level_2(errors: np.ndarray, refs: np.ndarray) -> float | None:
    ref = float(np.sqrt(np.sum(refs * refs)))
    return float(np.sqrt(np.sum(errors * errors))) / ref if ref > 0.0 else None


def _thrust(p: Prediction, mask: np.ndarray, accel: float | None
            ) -> tuple[float | None, float | None]:
    """(level 1 normalised error when the summed command was excited, bias in per cent; None
    when the mean measured specific force is 0), over the samples of the scored windows (mask).
    The bias is the mean of predicted minus
    measured over the signed mean measured: the body z specific force is negative in flight, so
    a positive bias means the model predicts more thrust than the flight shows."""
    measured = p.measured["z"][mask]
    mean = float(measured.mean())
    bias = 100.0 * float(np.mean(p.predicted["z"][mask] - measured)) / mean if mean else None
    lo, hi = np.percentile(p.command_sum[mask], _SPAN_PERCENTILES)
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
                spans: Sequence[tuple[float, float]] | None, in_sample: bool) -> AxisScore:
    """The drag over the drag samples inside `spans` (None: all of them), the model's
    coefficients `drag` (bcoef_x, bcoef_y, mcoef; None where not determined) held."""
    def none(note: str) -> AxisScore:
        return AxisScore(0, None, None, None, "none", note)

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
    spread = _rms(held.measured - held.measured.mean(axis=0))
    error = _rms(held.predicted - held.measured) / spread if spread > 0.0 else None
    missing = [key for key in _DRAG_KEYS if drag[key] is None]
    note = _with_note(_DRAG_IN_SAMPLE if in_sample else "",
                      f"the model has no {' or '.join(missing)}: taken as 0" if missing else "")
    if error is None:
        return AxisScore(len(scored.t), None, None, None, "none",
                         _with_note("not scored: no spread in the measured drag", note))
    return AxisScore(len(scored.t), error, error, None, grade(error, GRADE_ERROR, in_sample),
                     note)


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
    model samples nor drag samples."""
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
    if entry is None:
        scope, spans = "new_flight", None
    elif entry.get("holdout_s"):
        scope, spans = "holdout", [(float(a), float(b)) for a, b in entry["holdout_s"]]
    else:
        scope, spans = "in_sample", None
    # the drag job fits whole logs: in-sample for any flight in the model not held out whole
    drag_in_sample = entry is not None and not (spans and _held_out_whole(spans, ctx))
    drag_score = _drag_score(drag, drag_samples, no_drag, spans, drag_in_sample)
    regime_drag = AxisScore(0, None, None, None, "none", _DRAG_NO_REGIMES)

    if samples is None:
        lost = AxisScore(0, None, None, None, "none", f"not scored: {no_model}")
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
                f"({no_model}).")
        return Score(scope=scope, scope_note=note, scored_s=0.0, spans=spans,
                     trim=(None, None, None), trim_source="this flight", axes=axes,
                     regimes=regimes, windows=windows, prediction=None)

    geometry = rotor_geometry(ctx.log.params, ctx.vehicle_data)
    scored = within(samples, spans) if spans is not None else samples

    values = {key: (math.nan if model.coefficients[key].value is None
                    else float(model.coefficients[key].value)) for key in KEYS}
    # an axis with an effectiveness and no damping: predicted with the damping taken as 0 (R-7)
    given = {**values, **{f"damp_{_AXIS_KEY[axis]}": 0.0 for axis in _undamped(values)}}
    file_trim = entry.get("trim_rad_s2") if entry is not None else None
    if file_trim is not None and any(v is None for v in file_trim):
        file_trim = None
    v_ref = entry.get("v_ref") if entry is not None else None
    why = ""
    try:
        p = predict(scored, geometry, given, trim=file_trim, v_ref=v_ref)
    except ValueError as error:
        p, why = _empty(samples.dynamic), str(error)

    if file_trim is not None:
        trim, trim_source = tuple(float(v) for v in file_trim), "model file"
    else:  # each rotational channel's mean residual at zero trim (nan: a channel not predicted)
        trim_source = "this flight"
        found = {ch: float(np.mean(p.measured[ch] - p.predicted[ch])) if ch in p.measured
                 else None for ch in ("x", "y", "yaw")}
        trim = tuple(found.values())
        p = replace(p, predicted={ch: y + (found.get(ch) or 0.0)
                                  for ch, y in p.predicted.items()})

    flow = _flow(ctx, samples, p.t)
    rate_hz = min(samples.rate_hz, samples.motor_rate_hz)
    windows, axes, regimes = score_prediction(
        p, flow, values, in_sample=scope == "in_sample",
        trim=[0.0 if v is None else v for v in trim], rate_hz=rate_hz)
    axes["drag"] = drag_score
    for scores in regimes.values():
        scores["drag"] = regime_drag

    if spans is None:
        spans = _stretch_spans(scored) if len(scored.t) else []
    scored_s = _covered(windows.t0, windows.t1)
    v_ref_source = "model file" if v_ref is not None else "this flight"
    note = _scope_note(scope, spans, trim_source, v_ref_source, len(windows.t0), why)
    return Score(scope=scope, scope_note=note, scored_s=scored_s, spans=spans, trim=trim,
                 trim_source=trim_source, axes=axes, regimes=regimes, windows=windows,
                 prediction=p)


def _what(scope: str, spans: list[tuple[float, float]]) -> str:
    seconds = sum(b - a for a, b in spans)
    return {
        "holdout": f"the held-out spans ({len(spans)}, {seconds:.0f} s) of a flight in the model",
        "new_flight": "a flight the model never saw, whole",
        "in_sample": "a flight the model was fitted to, whole: in-sample, graded C at best",
    }[scope]


def _scope_note(scope: str, spans: list[tuple[float, float]], trim_source: str,
                v_ref_source: str, n_windows: int, why: str) -> str:
    what = _what(scope, spans)
    if trim_source == v_ref_source:
        terms = f"its trims and V_ref from {_SOURCE[trim_source]}"
    else:
        terms = (f"its trims from {_SOURCE[trim_source]}, V_ref from "
                 f"{_SOURCE[v_ref_source]}")
    if n_windows == 0:
        where = "the held-out spans" if scope == "holdout" else "the scored samples"
        because = f" ({why})" if why else ""
        return f"Scored {what}, but no window fits {where}{because}; {_W_Z}."
    return f"Scored {what}, {n_windows} windows, {terms}; {_W_Z}."
