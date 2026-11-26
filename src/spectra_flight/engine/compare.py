"""Compare (docs/design/2026-11-25-validation-export-multicopter.md, "Compare"): a real log
against its simulated replay, the same attitude and thrust setpoints flown by real PX4 in a
simulator, segment by segment.

Each plan segment is found in the simulated log by its own attitude setpoints within an Offboard
span. Over each placed segment, from SKIP_S after its start (the simulated vehicle starts from a
hover, the real one did not) to its end: the difference in attitude and body rates against the
real signal's own motion, a verdict per signal, the vertical speed difference and the thrust
error it corresponds to (the closed-loop measure of the thrust model: no height controller hides
it), and the tuning job's measures of both logs side by side. A segment that was not found or
was cut short is reported, and the rest compared.

This module writes files; it never starts a simulator.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
from scipy.optimize import minimize_scalar

from spectra_flight import __version__

from . import topic_map
from .analyzers import tuning
from .analyzers.base import AnalysisContext, run_analyzers
from .filters import lowpass, zero_phase
from .formatting import sig6
from .model_file import write_text_atomic
from .replay import Plan, euler_deg, held, setpoints

COMPARISON_FORMAT, COMPARISON_VERSION = "spectra-flight-comparison", 2
SKIP_S, AGREE, MIN_COMPARED_S = 2.0, 0.3, 3.0
# a real signal's RMS about its mean (about each contiguous run's mean, where samples are left
# out) under this: "not compared" (too little motion to judge)
QUIET = {"angle_deg": 1.0, "rate_rad_s": 0.05}
SIGNALS = ("roll", "pitch", "yaw", "roll_rate", "pitch_rate", "yaw_rate")
# The body rates of both logs go through this zero-phase low-pass (2nd-order Butterworth,
# forward and backward, at each log's own sample rate) before they are differenced: the gyro's
# noise is the sensor's, not the vehicle's motion, the two logs' noise is independent, and
# unfiltered it makes two flights of one vehicle differ (normalised 0.47 and 0.51 on the
# synthetic pair, 0.59, 0.36 and 0.36 on an SIH pair). A starting value, like AGREE
RATE_LOWPASS_HZ = 5.0
# The filtered stretch starts this far before the compared span, so the filter's edge lies
# outside it; it reaches as far past the span's end on the real side only (the simulated log
# is in Hold after what was flown, and its levelling must not leak into the span)
_RATE_PAD_S = 1.0
# Where the real flight's attitude setpoint carried a yaw feed-forward
# (vehicle_attitude_setpoint.yaw_sp_move_rate: missions' and manual flight's turns), the replay
# cannot follow it: an Offboard attitude setpoint sent with MAVSDK's set_attitude carries none,
# and PX4's yaw attitude loop alone lags a ramp by its rate over MC_YAW_P (45 deg/s at 2.8: 16
# deg; 17 to 18 deg measured on SIH). Those samples, and YAW_FF_SETTLE_S after, are left out of
# yaw and yaw rate. Over YAW_FF_MIN_RAD_S: a feed-forward that small leaves a lag of 0.2 deg at
# MC_YAW_P 2.8, under QUIET's 1 deg. The lag decays with about 1 / MC_YAW_P (0.36 s at 2.8):
# 2 s leaves under 1 % of it
YAW_FF_MIN_RAD_S = 0.01
YAW_FF_SETTLE_S = 2.0
FEED_FORWARD_NOTE = ("the real flight's yaw feed-forward, which an Offboard attitude replay "
                     "does not carry")
# A plan of format version 2 carries the yaw rate, and a replay that sends it as
# SET_ATTITUDE_TARGET's body yaw rate has it in the simulated log's yaw_sp_move_rate: the replay
# carried the feed-forward when, read at the plan's sample times, the RMS of their difference is
# at most this share of the plan's RMS (feed_forward_replayed); then nothing is left out
FF_CARRIED = 0.5
FEED_FORWARD_NOT_HELD = "the simulated log does not hold the plan's yaw feed-forward"
# The thrust fit starts this long after each segment's start: only the first half second, while
# the simulated vehicle tilts from its hover to the setpoint, is left out
VERTICAL_SKIP_S = 0.5
MAX_DRAG_1_S = 5.0  # the fitted vertical drag's bound
MATCH_SHIFT_S = 1.0  # a segment is looked for this far either side of its span's start
MATCH_MIN = 0.9  # the least correlation of the roll and pitch setpoints that places a segment
CUT_TOL_S = 0.5  # a span shorter than its segment by more than this: "cut short"
_SHIFT_STEP_S = 0.002
_MIN_MATCH_S = 1.0  # a span leaves at least this much to correlate, or nothing is placed in it
GRAVITY = 9.80665
NOT_FOUND = "not found in the simulated log"
STILL = " (its roll and pitch setpoints do not move: nothing to place it by)"
# The tuning measures compared, in this order, each for roll, pitch and yaw
MEASURES = ("rate.*.tracking_error_rms", "attitude.*.tracking_error_rms", "rate.*.rise_time_s",
            "rate.*.overshoot", "rate.*.delay_s")
_UNITS = {"roll": "deg", "pitch": "deg", "yaw": "deg", "roll_rate": "rad/s",
          "pitch_rate": "rad/s", "yaw_rate": "rad/s"}
_QUIET_OF = {name: QUIET["angle_deg" if _UNITS[name] == "deg" else "rate_rad_s"]
             for name in SIGNALS}
# What compare reads of each log, besides the flight's segmentation and the tuning job's topics
REQUIRED_TOPICS: set[str] = topic_map.topics_for([
    *(f"attitude_setpoint.q{i}" for i in range(4)), "attitude_setpoint.thrust_z",
    "attitude_setpoint.yaw_sp_move_rate",
    *(f"attitude.q{i}" for i in range(4)), *(f"rate.{a}.measured" for a in topic_map.AXES),
    "velocity.z", "hover_thrust", "hover_thrust.valid",
])

Series = tuple[np.ndarray, np.ndarray]  # (times, values)


class CompareError(ValueError):
    """The logs and the plan cannot be compared: the plan is of another log, or no segment of
    it was found in the simulated log."""


@dataclass(frozen=True)
class Placed:
    index: int  # the segment's index in the plan
    t0_real: float  # s, the segment's start in the real log
    t0_sim: float | None  # s, when its first sample was commanded in the simulated log
    flown_s: float  # 0 when not placed
    note: str  # "", "cut short at 9.4 s", "not found in the simulated log" (and why, if known)


@dataclass(frozen=True)
class SignalComparison:
    rms_diff: float | None  # deg or rad/s, simulated minus real
    normalised: float | None  # rms_diff over the real signal's RMS about its mean (_Sums)
    verdict: str  # "agrees" | "differs" | "not compared"
    note: str


@dataclass(frozen=True)
class Comparison:
    real: dict  # {"log", "sha256"}
    sim: dict
    plan_sha256: str
    segments: list[Placed]
    compared_s: float
    signals: dict[str, SignalComparison]  # SIGNALS, pooled over the segments
    per_segment: list[dict[str, SignalComparison]]  # one per entry of segments
    # {"dv_diff_m_s": the mean over the segments, "thrust_pct", "drag_1_s": one fit over all
    # of them but those left out (None when none is left), "hover_thrust_pct" (None when a log
    # has no estimate), "left_out": [{"index", "reason"}] the segments kept out of the fit,
    # "per_segment": [{"index", "dv_diff_m_s", "thrust_pct" (None when left out)}]}
    vertical: dict
    measures: list[dict]  # {"name", "real", "sim", "difference", "spread"}
    feed_forward_replayed: bool  # feed_forward_replayed's answer
    plan_notes: list[str]  # the plan's notes, then its controller notes
    fit_min_height_m: float  # the plan's: a segment that went under it is not in the thrust fit
    engine_version: str  # the spectra-flight that compared


# --- placing the segments ------------------------------------------------------------------


def _match(roll_plan: np.ndarray, pitch_plan: np.ndarray, sample_hz: float,
           span: tuple[float, float], t_sp: np.ndarray, roll: np.ndarray,
           pitch: np.ndarray) -> float | None:
    """The time the plan's first sample was commanded in the span (the plan's samples at
    sample_hz), by the highest correlation of the roll and pitch setpoints within MATCH_SHIFT_S
    of the span's start; None when it is under MATCH_MIN or the span is too short to tell."""
    n = min(len(roll_plan), int(math.floor((span[1] - span[0] - MATCH_SHIFT_S) * sample_hz)))
    if n < _MIN_MATCH_S * sample_hz or len(t_sp) == 0:
        return None
    a_roll = roll_plan[:n] - roll_plan[:n].mean()
    a_pitch = pitch_plan[:n] - pitch_plan[:n].mean()
    a_ss = float(np.sum(a_roll ** 2) + np.sum(a_pitch ** 2))
    if a_ss <= 0.0:
        return None
    shifts = np.arange(-MATCH_SHIFT_S, MATCH_SHIFT_S + 0.5 * _SHIFT_STEP_S, _SHIFT_STEP_S)
    # each sample at the middle of the time it is held: a held setpoint then matches over a
    # plateau one sample wide, centred on the true start
    times = span[0] + shifts[:, None] + (np.arange(n) + 0.5) / sample_hz
    i = held(t_sp, times)
    b_roll = roll[i] - roll[i].mean(axis=1, keepdims=True)
    b_pitch = pitch[i] - pitch[i].mean(axis=1, keepdims=True)
    b_ss = np.sum(b_roll ** 2, axis=1) + np.sum(b_pitch ** 2, axis=1)
    num = b_roll @ a_roll + b_pitch @ a_pitch
    with np.errstate(divide="ignore", invalid="ignore"):
        corr = np.where(b_ss > 0.0, num / np.sqrt(a_ss * b_ss), 0.0)
    best = int(np.argmax(corr))
    if corr[best] < MATCH_MIN:
        return None
    tol = 1e-9 * max(1.0, abs(float(corr[best])))
    lo = hi = best
    while lo > 0 and corr[lo - 1] >= corr[best] - tol:
        lo -= 1
    while hi < len(corr) - 1 and corr[hi + 1] >= corr[best] - tol:
        hi += 1
    return float(span[0] + 0.5 * (shifts[lo] + shifts[hi]))


def place(plan: Plan, sim: AnalysisContext) -> list[Placed]:
    """Each plan segment in the simulated log, in order: matched to the first of the remaining
    OFFBOARD spans whose roll and pitch attitude setpoints correlate with the segment's at
    MATCH_MIN or more (the shift within MATCH_SHIFT_S of the span's start with the highest
    correlation); a span skipped over is left out. flown_s is the span from that start to its
    end, at most the segment's length: "cut short at ..." when it is shorter by more than
    CUT_TOL_S; a segment no span matches is "not found"."""
    spans = sorted((m.t0, m.t1) for m in sim.segments.in_mode("OFFBOARD"))
    t_sp, q_d, _ = setpoints(sim)
    roll, pitch = euler_deg(q_d)[:2] if len(t_sp) else (np.empty(0), np.empty(0))
    placed: list[Placed] = []
    j = 0
    for index, segment in enumerate(plan.segments):
        roll_plan = np.asarray(segment.roll_deg, dtype=np.float64)
        pitch_plan = np.asarray(segment.pitch_deg, dtype=np.float64)
        found = None
        for m in range(j, len(spans)):
            t0 = _match(roll_plan, pitch_plan, plan.sample_hz, spans[m], t_sp, roll, pitch)
            if t0 is not None:
                found = (m, t0)
                break
        if found is None:
            still = np.ptp(roll_plan) == 0.0 and np.ptp(pitch_plan) == 0.0
            placed.append(Placed(index, segment.t0, None, 0.0,
                                 NOT_FOUND + (STILL if still else "")))
            continue
        m, t0 = found
        j = m + 1
        length = len(segment.roll_deg) / plan.sample_hz
        flown = min(length, spans[m][1] - t0)
        note = f"cut short at {flown:.1f} s" if flown < length - CUT_TOL_S else ""
        placed.append(Placed(index, segment.t0, t0, flown, note))
    return placed


# --- the signals ---------------------------------------------------------------------------


def _attitude(ctx: AnalysisContext) -> dict[str, Series] | None:
    """Roll, pitch and yaw (ZYX Euler angles, deg; yaw unwrapped, so that it interpolates
    across the wrap) of the log's attitude."""
    signals = [topic_map.get(ctx.log, f"attitude.q{i}") for i in range(4)]
    if any(s is None for s in signals):
        return None
    t = np.asarray(signals[0].t, dtype=np.float64)
    q = np.stack([np.asarray(s.y, dtype=np.float64) for s in signals])
    ok = np.isfinite(q).all(axis=0) & (np.linalg.norm(q, axis=0) > 0.0)
    if ok.sum() < 2:
        return None
    roll, pitch, yaw = euler_deg(q[:, ok])
    yaw = np.degrees(np.unwrap(np.radians(yaw)))
    return {"roll": (t[ok], roll), "pitch": (t[ok], pitch), "yaw": (t[ok], yaw)}


def _series(ctx: AnalysisContext, canonical: str) -> Series | None:
    signal = topic_map.get(ctx.log, canonical)
    if signal is None:
        return None
    t = np.asarray(signal.t, dtype=np.float64)
    y = np.asarray(signal.y, dtype=np.float64)
    ok = np.isfinite(t) & np.isfinite(y)
    return (t[ok], y[ok]) if ok.sum() >= 2 else None


def _signals(ctx: AnalysisContext) -> dict[str, Series | None]:
    out: dict[str, Series | None] = dict.fromkeys(SIGNALS)
    out.update(_attitude(ctx) or {})
    for axis in topic_map.AXES:
        out[f"{axis}_rate"] = _series(ctx, f"rate.{axis}.measured")
    return out


@dataclass
class _Sums:
    """A signal's sums over compared samples: of the squared difference, of the real signal's
    squares about the mean of each contiguous run of kept samples (the segment's mean when
    nothing is left out), and the sample count; and the samples left out for the real flight's
    yaw feed-forward."""

    diff: float = 0.0
    spread: float = 0.0
    n: int = 0
    left_out: int = 0
    slow_hz: float | None = None  # a rate topic's rate when it is too slow to low-pass: the least

    def add(self, other: _Sums) -> None:
        self.diff += other.diff
        self.spread += other.spread
        self.n += other.n
        self.left_out += other.left_out
        if other.slow_hz is not None:
            self.slow_hz = other.slow_hz if self.slow_hz is None else min(self.slow_hz,
                                                                          other.slow_hz)


FreeOf = Callable[[np.ndarray], np.ndarray]  # times -> True where no feed-forward was at work


def _feed_forward_free(ctx: AnalysisContext) -> FreeOf | None:
    """Of the real log: True at the times more than YAW_FF_SETTLE_S after the end of every
    stretch where its yaw feed-forward was over YAW_FF_MIN_RAD_S (each sample held until the
    next; NaN, PX4's "none", read as 0); None when the log has no feed-forward field, or it
    never was over the limit."""
    signal = topic_map.get(ctx.log, "attitude_setpoint.yaw_sp_move_rate")
    if signal is None:
        return None
    t = np.asarray(signal.t, dtype=np.float64)
    ff = np.nan_to_num(np.asarray(signal.y, dtype=np.float64))
    active = np.flatnonzero(np.abs(ff) > YAW_FF_MIN_RAD_S)
    if len(active) == 0:
        return None
    starts = t[active]
    ends = t[np.minimum(active + 1, len(t) - 1)]

    def free(times: np.ndarray) -> np.ndarray:
        j = np.searchsorted(starts, times, side="right") - 1
        last_end = np.where(j >= 0, ends[np.clip(j, 0, None)], -np.inf)
        return times > last_end + YAW_FF_SETTLE_S

    return free


def _planned_yaw_rates(plan: Plan, placed: list[Placed]) -> list[tuple[Placed, np.ndarray]]:
    """Each placed segment with the plan's yaw rate (rad/s) over the samples flown."""
    out = []
    for p in placed:
        if p.t0_sim is None:
            continue
        rate = np.radians(np.asarray(plan.segments[p.index].yaw_rate_deg_s, dtype=np.float64))
        out.append((p, rate[:int(math.ceil(p.flown_s * plan.sample_hz - 1e-9))]))
    return out


def _plan_feeds_forward(plan: Plan, placed: list[Placed]) -> bool:
    """The plan's yaw rate is over YAW_FF_MIN_RAD_S somewhere in the placed segments."""
    return any(np.any(np.abs(rate) > YAW_FF_MIN_RAD_S)
               for _, rate in _planned_yaw_rates(plan, placed))


def feed_forward_replayed(plan: Plan, sim: AnalysisContext, placed: list[Placed]) -> bool:
    """Whether the simulated flight carried the plan's yaw feed-forward: the plan's yaw rate is
    over YAW_FF_MIN_RAD_S somewhere in the placed segments, and the simulated log's
    yaw_sp_move_rate (NaN, PX4's "none", read as 0), read at the middle of each plan sample's
    time in the placed segments, differs from it by an RMS of at most FF_CARRIED of the plan's
    RMS. False when the log has no yaw_sp_move_rate."""
    if not _plan_feeds_forward(plan, placed):
        return False
    signal = topic_map.get(sim.log, "attitude_setpoint.yaw_sp_move_rate")
    if signal is None:
        return False
    t = np.asarray(signal.t, dtype=np.float64)
    ok = np.isfinite(t)
    if not ok.any():
        return False
    t = t[ok]
    flown = np.nan_to_num(np.asarray(signal.y, dtype=np.float64)[ok], posinf=0.0, neginf=0.0)
    planned, held_by_sim = [], []
    for p, rate in _planned_yaw_rates(plan, placed):
        times = p.t0_sim + (np.arange(len(rate)) + 0.5) / plan.sample_hz
        planned.append(rate)
        held_by_sim.append(flown[held(t, times)])
    a, b = np.concatenate(planned), np.concatenate(held_by_sim)
    return bool(np.sqrt(np.mean((b - a) ** 2)) <= FF_CARRIED * np.sqrt(np.mean(a ** 2)))


def _lowpassed(series: Series, t0: float, t1: float) -> Series:
    """The series over [t0, t1] through the RATE_LOWPASS_HZ zero-phase low-pass, at its own
    sample rate (unfiltered when the stretch is too short to filter, or the cutoff is at or
    above its Nyquist frequency)."""
    t, y = series
    inside = (t >= t0) & (t <= t1)
    t, y = t[inside], y[inside]
    if len(t) < 2:
        return t, y
    sos = lowpass(RATE_LOWPASS_HZ, 1.0 / float(np.median(np.diff(t))))
    if sos is None or len(t) <= 3 * (2 * len(sos) + 1):  # sosfiltfilt's padding
        return t, y
    return t, zero_phase(sos, y[None, :], [(0, len(t))])[0]


def _slow_hz(series: Series) -> float | None:
    """The series' sample rate when RATE_LOWPASS_HZ is too high to filter at it (the cutoff at
    or above its Nyquist frequency: 10 Hz or less), else None."""
    t, _ = series
    if len(t) < 2:
        return None
    fs = 1.0 / float(np.median(np.diff(t)))
    return fs if lowpass(RATE_LOWPASS_HZ, fs) is None else None


def _segment_sums(name: str, real: Series, sim: Series, p: Placed,
                  free: FreeOf | None = None) -> _Sums | None:
    """The sums of one signal over one segment's compared span; for yaw and yaw rate, without
    the samples free marks as fed forward (None: none is)."""
    offset = p.t0_sim - p.t0_real
    slow_hz = None
    if name.endswith("_rate"):  # filtered over a stretch wider than the compared span
        slow = [hz for hz in (_slow_hz(real), _slow_hz(sim)) if hz is not None]
        slow_hz = min(slow) if slow else None
        lo = SKIP_S - _RATE_PAD_S
        real = _lowpassed(real, p.t0_real + lo, p.t0_real + p.flown_s + _RATE_PAD_S)
        sim = _lowpassed(sim, p.t0_sim + lo, p.t0_sim + p.flown_s)
        if len(real[0]) < 2 or len(sim[0]) < 2:
            return None
    t_r, y_r = real
    t_s, y_s = sim
    inside = (t_r >= p.t0_real + SKIP_S) & (t_r <= p.t0_real + p.flown_s)
    inside &= (t_r + offset >= t_s[0]) & (t_r + offset <= t_s[-1])
    left_out = 0
    if free is not None and name in ("yaw", "yaw_rate"):
        kept = inside & free(t_r)
        left_out = int(inside.sum() - kept.sum())
        inside = kept
    if inside.sum() < 2:
        return _Sums(left_out=left_out, slow_hz=slow_hz) if left_out else None
    x_r = y_r[inside]
    x_s = np.interp(t_r[inside] + offset, t_s, y_s)
    diff = x_s - x_r
    if name == "yaw":  # absolute: both PX4s track the same yaw setpoint, each in its estimate
        diff = (diff + 180.0) % 360.0 - 180.0
    # The real signal's motion about the mean of each contiguous run of kept samples: a turn
    # inside the samples left out moves the level between runs, which is not motion compared
    # (stock-1's segment 8: 344 deg before its turn, 358 after, gave 94 % of yaw's pooled
    # spread). With nothing left out the span is one run, about the segment's mean
    kept = np.flatnonzero(inside)
    runs = np.split(np.arange(len(kept)), np.flatnonzero(np.diff(kept) > 1) + 1)
    spread = sum(float(np.sum((x_r[r] - x_r[r].mean()) ** 2)) for r in runs)
    return _Sums(float(np.sum(diff ** 2)), spread, int(inside.sum()), left_out, slow_hz)


def _judged(name: str, sums: _Sums | None, why_not: str,
            not_held: bool = False) -> SignalComparison:
    """The verdict of a signal's sums; not_held: the plan carried the yaw feed-forward the
    simulated log does not hold, said where samples are left out."""
    left = ""
    if sums is not None and sums.left_out:
        share = 100.0 * sums.left_out / (sums.left_out + sums.n)
        left = f"{share:.0f} % of the samples left out: {FEED_FORWARD_NOTE}"
        if not_held:
            left += f"; {FEED_FORWARD_NOT_HELD}"
    if sums is not None and sums.slow_hz is not None:
        left = "; ".join(filter(None, (left, f"at {sums.slow_hz:.3g} Hz: not low-passed")))
    if sums is None or sums.n == 0:
        return SignalComparison(None, None, "not compared", left or why_not)
    rms_diff = math.sqrt(sums.diff / sums.n)
    rms_real = math.sqrt(sums.spread / sums.n)
    quiet = _QUIET_OF[name]
    unit = _UNITS[name]
    if rms_real < quiet:
        note = f"too little motion: {rms_real:.3g} {unit} RMS, under {quiet:g} {unit}"
        return SignalComparison(rms_diff, None, "not compared",
                                "; ".join(filter(None, (note, left))))
    normalised = rms_diff / rms_real
    return SignalComparison(rms_diff, normalised, "agrees" if normalised <= AGREE else "differs",
                            left)


# --- the vertical --------------------------------------------------------------------------


@dataclass(frozen=True)
class _VerticalSpan:
    """One segment's vertical samples from VERTICAL_SKIP_S to its end, at the real log's times
    t (s, from the first): d, the simulated minus the real vertical speed (m/s, down positive),
    v, the real vertical speed, and inc, g dt - dv_real over each sample step (the real
    vehicle's vertical thrust acceleration integrated over it, but for its drag, which depends
    on the drag fitted); and the change of vertical speed from SKIP_S to the end, simulated
    minus real."""

    index: int
    t: np.ndarray
    d: np.ndarray
    v: np.ndarray
    inc: np.ndarray
    dv_diff_m_s: float

    def response(self, mu: float) -> tuple[np.ndarray, np.ndarray]:
        """(x, y) at the drag mu: x the thrust acceleration a_T = g - v_real' - mu v_real
        through the first-order lag of the drag, integral_t0^t e^(-mu (t - s)) a_T(s) ds (each
        step's increment, inc - mu v_real dt with v_real at the step's middle, at its middle), y
        the start's speed difference decaying, d(t0) e^(-mu (t - t0)); the model's d is
        y - eps x. x by the recursion x_k+1 = x_k e^(-mu dt) + inc_k e^(-mu dt / 2), whose
        factors are at most 1: the closed form e^(-mu t) sum inc e^(mu s) overflows past about
        142 s at the drag's bound."""
        dt = np.diff(self.t)
        decay = np.exp(-mu * dt).tolist()
        inc = self.inc - mu * 0.5 * (self.v[:-1] + self.v[1:]) * dt
        step = (inc * np.exp(-0.5 * mu * dt)).tolist()
        x = [0.0]
        for a, b in zip(decay, step, strict=True):
            x.append(x[-1] * a + b)
        return np.asarray(x), self.d[0] * np.exp(-mu * self.t)


def _eps_at(spans: list[_VerticalSpan], mu: float) -> tuple[float, float]:
    """(eps, the residual sum of squares) of the spans at the drag mu: eps by linear least
    squares on d - y = -eps x."""
    pairs = [s.response(mu) for s in spans]
    x = np.concatenate([x for x, _ in pairs])
    rest = np.concatenate([s.d - y for s, (_, y) in zip(spans, pairs, strict=True)])
    xx = float(np.sum(x * x))
    eps = -float(np.sum(x * rest)) / xx if xx > 0.0 else 0.0
    return eps, float(np.sum((rest + eps * x) ** 2))


def thrust_fit(spans: list[_VerticalSpan]) -> tuple[float, float]:
    """(eps, mu): the simulated vehicle's relative thrust error and the vertical drag, one of
    each over every span, 0 <= mu <= MAX_DRAG_1_S, by least squares on the speed difference
    itself: d(t) = d(t0) e^(-mu (t - t0)) - eps integral_t0^t e^(-mu (t - s)) a_T(s) ds (eps
    linear at each mu, mu by a bounded search).

    Both vehicles obey v_z' = g - a_T - mu v_z (NED), the simulated one with (1 + eps) a_T, so
    d' = -eps a_T - mu d whatever speed each started with. a_T, the real vehicle's vertical
    thrust acceleration, is taken as g - v_z,real' - mu v_z,real at the mu searched (C-5: its
    own drag, which a fit without it read +40 % as +35.5 % at +-1.5 m/s; Task 4 of plan 3
    decides whether it stays): a thrust error scales the thrust that was commanded, which
    varies through a flight. It assumes the two have the same vertical drag. One fit over all
    segments, because within one segment the speed difference settles at -eps a_T / mu after
    about 1 / mu, and only its first second tells eps from mu.
    The model's own d is compared, not the equation's integral form (d(t) - d(t0) = -eps
    integral a_T - mu integral d): there any small mismatch of eps / mu (a slower motor, a drag
    a few per cent off) builds up over the segment, the late samples outweigh the rest and the
    fit lowers mu to cut it; it read SIH's +40 % as +11 %."""
    res = minimize_scalar(lambda mu: _eps_at(spans, mu)[1], bounds=(0.0, MAX_DRAG_1_S),
                          method="bounded", options={"xatol": 1e-4})
    mu = float(res.x)
    return _eps_at(spans, mu)[0], mu


def _vertical_span(real: Series | None, sim: Series | None, p: Placed) -> _VerticalSpan | None:
    """The segment's vertical samples; None without the speeds."""
    if real is None or sim is None:
        return None
    t_r, v_r = real
    t_s, v_s = sim
    offset = p.t0_sim - p.t0_real
    end = p.t0_real + p.flown_s
    inside = (t_r >= p.t0_real + VERTICAL_SKIP_S) & (t_r <= end)
    inside &= (t_r + offset >= t_s[0]) & (t_r + offset <= t_s[-1])
    if inside.sum() < 3:
        return None
    t, v = t_r[inside], v_r[inside]
    d = np.interp(t + offset, t_s, v_s) - v
    inc = GRAVITY * np.diff(t) - np.diff(v)

    def change(ts: np.ndarray, vs: np.ndarray, start: float) -> float:
        return float(np.interp(start + p.flown_s, ts, vs) - np.interp(start + SKIP_S, ts, vs))

    dv = change(t_s, v_s, p.t0_sim) - change(t_r, v_r, p.t0_real)
    return _VerticalSpan(p.index, t - t[0], d, v, inc, dv)


def _low_reason(fit_min_height_m: float) -> str:
    """Why a segment is left out of the thrust fit (C-1)."""
    return f"under {fit_min_height_m:g} m: ground effect in its thrust"


def _vertical(spans: list[_VerticalSpan], left_out: list[dict],
              hover_thrust_pct: float | None) -> dict:
    """The vertical block: the mean change of vertical speed over every span, the thrust error
    (per cent) and drag of one fit over the spans not left out (None when none is left), the
    hover thrust, the segments left out, and per segment its change of speed and its thrust
    error at that drag (None when left out)."""
    out = {"dv_diff_m_s": None, "thrust_pct": None, "drag_1_s": None,
           "hover_thrust_pct": hover_thrust_pct, "left_out": left_out, "per_segment": []}
    if not spans:
        return out
    out["dv_diff_m_s"] = float(np.mean([s.dv_diff_m_s for s in spans]))
    out_of_fit = {e["index"] for e in left_out}
    fitted = [s for s in spans if s.index not in out_of_fit]
    mu = None
    if fitted:
        eps, mu = thrust_fit(fitted)
        out.update(thrust_pct=100.0 * eps, drag_1_s=mu)
    out["per_segment"] = [
        {"index": s.index, "dv_diff_m_s": s.dv_diff_m_s,
         "thrust_pct": None if s.index in out_of_fit else 100.0 * _eps_at([s], mu)[0]}
        for s in spans]
    return out


def _hover_thrust(ctx: AnalysisContext) -> float | None:
    """The median of the log's hover thrust estimate over the samples where it is valid (all,
    when the log has no valid flag) and the vehicle in the air; None without an estimate, or
    without a positive one."""
    estimate = _series(ctx, "hover_thrust")
    if estimate is None:
        return None
    t, h = estimate
    keep = np.zeros(len(t), dtype=bool)
    for span in ctx.segments.in_air:
        keep |= (t >= span.t0) & (t <= span.t1)
    valid = _series(ctx, "hover_thrust.valid")
    if valid is not None:
        keep &= valid[1][held(valid[0], t)] > 0.5
    if not keep.any():
        return None
    median = float(np.median(h[keep]))
    return median if median > 0.0 else None


def _hover_thrust_pct(real: AnalysisContext, sim: AnalysisContext) -> float | None:
    """100 (h_real / h_sim - 1): positive when the simulated vehicle hovers on less thrust;
    None when either log has no hover thrust estimate (C-6)."""
    h_real, h_sim = _hover_thrust(real), _hover_thrust(sim)
    if h_real is None or h_sim is None:
        return None
    return 100.0 * (h_real / h_sim - 1.0)


# --- the measures --------------------------------------------------------------------------


def _measures(ctx: AnalysisContext, spans: list[tuple[float, float]]) -> dict[str, float]:
    from .checks import CheckSet

    output, _ = run_analyzers(replace(ctx, selection=spans), tuning.ANALYZERS,
                              checks=CheckSet(()))
    return {k: float(v) for k, v in output.measures.items()
            if v is not None and math.isfinite(v)}


def _side_by_side(real: dict[str, float], sim: dict[str, float]) -> list[dict]:
    rows = []
    for pattern in MEASURES:
        for axis in topic_map.AXES:
            name = pattern.replace("*", axis)
            if name not in real or name not in sim:
                continue
            spreads = [m[f"{name}_std"] for m in (real, sim) if f"{name}_std" in m]
            rows.append({"name": name, "real": real[name], "sim": sim[name],
                         "difference": sim[name] - real[name],
                         "spread": max(spreads) if spreads else None})
    return rows


# --- the comparison ------------------------------------------------------------------------


def _log_name(ctx: AnalysisContext, fallback: str) -> str:
    return Path(ctx.log.path).name if ctx.log.path is not None else fallback


def compare_logs(real: AnalysisContext, real_sha256: str, sim: AnalysisContext,
                 sim_sha256: str, plan: Plan) -> Comparison:
    """The comparison of the real log with its simulated replay of the plan. Raises
    CompareError when the plan is of another log (naming both sha256 values) or when no segment
    of it was found in the simulated log."""
    if plan.sha256 != real_sha256:
        raise CompareError(f"the plan is of another log: its sha256 is {plan.sha256} ({plan.log})"
                           f", the real log's is {real_sha256}")
    segments = place(plan, sim)
    if all(p.t0_sim is None for p in segments):
        raise CompareError(f"no segment of the plan was found in the simulated log (its "
                           f"{len(sim.segments.in_mode('OFFBOARD'))} Offboard spans hold none of "
                           f"the plan's {len(plan.segments)} segments)")

    real_signals, sim_signals = _signals(real), _signals(sim)
    real_vz, sim_vz = _series(real, "velocity.z"), _series(sim, "velocity.z")
    # the replay carried the feed-forward: nothing left out; else R-34's rule, and when the
    # plan carried a yaw rate the simulated log did not hold, the notes say so
    replayed = feed_forward_replayed(plan, sim, segments)
    free = None if replayed else _feed_forward_free(real)
    not_held = not replayed and _plan_feeds_forward(plan, segments)
    pooled = {name: _Sums() for name in SIGNALS}
    per_segment: list[dict[str, SignalComparison]] = []
    vertical: list[_VerticalSpan] = []
    left_out: list[dict] = []
    real_spans: list[tuple[float, float]] = []
    sim_spans: list[tuple[float, float]] = []
    compared_s = 0.0
    for p in segments:
        if p.t0_sim is None:
            per_segment.append({n: _judged(n, None, "not placed") for n in SIGNALS})
            continue
        if p.flown_s - SKIP_S < MIN_COMPARED_S:
            why = f"less than {MIN_COMPARED_S:g} s compared"
            per_segment.append({n: _judged(n, None, why) for n in SIGNALS})
            continue
        compared_s += p.flown_s - SKIP_S
        real_spans.append((p.t0_real + SKIP_S, p.t0_real + p.flown_s))
        sim_spans.append((p.t0_sim + SKIP_S, p.t0_sim + p.flown_s))
        row = {}
        for name in SIGNALS:
            r, s = real_signals[name], sim_signals[name]
            sums = None if r is None or s is None else _segment_sums(name, r, s, p, free)
            if sums is not None:
                pooled[name].add(sums)
            row[name] = _judged(name, sums, "not in both logs", not_held)
        per_segment.append(row)
        span = _vertical_span(real_vz, sim_vz, p)
        if span is not None:
            vertical.append(span)
            lowest = plan.segments[p.index].min_height_m
            if lowest is not None and lowest < plan.fit_min_height_m:  # C-1
                left_out.append({"index": p.index,
                                 "reason": _low_reason(plan.fit_min_height_m)})

    why_not = "not in both logs" if compared_s > 0.0 else (
        f"no segment has {MIN_COMPARED_S:g} s or more to compare")
    signals = {name: _judged(name, pooled[name], why_not, not_held) for name in SIGNALS}
    vertical_block = _vertical(vertical, left_out, _hover_thrust_pct(real, sim))
    measures = _side_by_side(_measures(real, real_spans), _measures(sim, sim_spans)) \
        if real_spans else []
    return Comparison(
        real={"log": _log_name(real, plan.log), "sha256": real_sha256},
        sim={"log": _log_name(sim, "simulated log"), "sha256": sim_sha256},
        plan_sha256=plan.sha256, segments=segments, compared_s=compared_s, signals=signals,
        per_segment=per_segment, vertical=vertical_block, measures=measures,
        feed_forward_replayed=replayed, plan_notes=[*plan.notes, *plan.controller_notes],
        fit_min_height_m=plan.fit_min_height_m, engine_version=__version__)


# --- the file and the report ---------------------------------------------------------------


def _sig(value: float | None) -> float | None:
    """A number at 6 significant figures, never -0; None stays None."""
    if value is None:
        return None
    try:
        return sig6(value)
    except ValueError:
        raise CompareError(f"{value} cannot be written to the comparison: not a finite number"
                           ) from None


def _signal_json(s: SignalComparison) -> dict:
    return {"rms_diff": _sig(s.rms_diff), "normalised": _sig(s.normalised),
            "verdict": s.verdict, "note": s.note}


def _comparison_json(c: Comparison) -> str:
    data = {
        "format": COMPARISON_FORMAT, "version": COMPARISON_VERSION,
        "engine_version": c.engine_version,
        "real": {"log": c.real["log"], "sha256": c.real["sha256"]},
        "sim": {"log": c.sim["log"], "sha256": c.sim["sha256"]},
        "plan_sha256": c.plan_sha256,
        "plan_notes": list(c.plan_notes),
        "agree": AGREE, "skip_s": SKIP_S, "vertical_skip_s": VERTICAL_SKIP_S,
        "max_drag_1_s": MAX_DRAG_1_S, "min_compared_s": MIN_COMPARED_S,
        "quiet": {"angle_deg": QUIET["angle_deg"], "rate_rad_s": QUIET["rate_rad_s"]},
        "rate_lowpass_hz": RATE_LOWPASS_HZ,
        "yaw_feed_forward": {"min_rad_s": YAW_FF_MIN_RAD_S, "settle_s": YAW_FF_SETTLE_S,
                             "replayed": c.feed_forward_replayed},
        "compared_s": _sig(c.compared_s),
        "segments": [
            {"index": p.index, "t0_real": _sig(p.t0_real), "t0_sim": _sig(p.t0_sim),
             "flown_s": _sig(p.flown_s), "note": p.note,
             "signals": {n: _signal_json(row[n]) for n in SIGNALS}}
            for p, row in zip(c.segments, c.per_segment, strict=True)],
        "signals": {n: _signal_json(c.signals[n]) for n in SIGNALS},
        "vertical": {
            "dv_diff_m_s": _sig(c.vertical["dv_diff_m_s"]),
            "thrust_pct": _sig(c.vertical["thrust_pct"]),
            "drag_1_s": _sig(c.vertical["drag_1_s"]),
            "hover_thrust_pct": _sig(c.vertical["hover_thrust_pct"]),
            "left_out": [{"index": e["index"], "reason": e["reason"]}
                         for e in c.vertical["left_out"]],
            "per_segment": [{"index": v["index"], "dv_diff_m_s": _sig(v["dv_diff_m_s"]),
                             "thrust_pct": _sig(v["thrust_pct"])}
                            for v in c.vertical["per_segment"]]},
        "measures": [{"name": m["name"], "real": _sig(m["real"]), "sim": _sig(m["sim"]),
                      "difference": _sig(m["difference"]), "spread": _sig(m["spread"])}
                     for m in c.measures],
    }
    return json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n"


def write_comparison(c: Comparison, path: Path) -> None:
    """Write the comparison as JSON (fixed key order, 6 significant figures, LF), atomically.
    OSError when it cannot be written."""
    write_text_atomic(Path(path), _comparison_json(c))


def _pct(value: float) -> str:
    """A per cent to 0.1, signed, never -0.0."""
    return f"{round(value, 1) + 0.0:+.1f}"


def _cell(value: float | None, unit: str = "") -> str:
    if value is None:
        return "-"
    return f"{value:.3g}" + (f" {unit}" if unit else "")


def _table(rows: list[tuple[str, ...]]) -> list[str]:
    widths = [max(len(r[i]) for r in rows) for i in range(len(rows[0]))]
    return ["  " + "  ".join(cell.ljust(w) for cell, w in zip(r, widths, strict=True)).rstrip()
            for r in rows]


def format_comparison(c: Comparison, real_path: Path | str | None = None,
                      sim_path: Path | str | None = None) -> list[str]:
    """The plain-text report: the logs (by the paths given, else their names: a replay's log
    and often the real one are both flight.ulg), the segments, the signal table, the vertical
    line and the measures table."""
    real = c.real["log"] if real_path is None else str(real_path)
    sim = c.sim["log"] if sim_path is None else str(sim_path)
    lines = [f"Real: {real} (sha256 {c.real['sha256']})",
             f"Simulated: {sim} (sha256 {c.sim['sha256']})", "", "Segments"]
    rows = [("segment", "real start", "simulated start", "flown", "note")]
    rows += [(str(p.index), f"{p.t0_real:.1f} s",
              "-" if p.t0_sim is None else f"{p.t0_sim:.1f} s", f"{p.flown_s:.1f} s", p.note)
             for p in c.segments]
    lines += _table(rows)
    lines += ["", f"Signals over {c.compared_s:.1f} s compared, from {SKIP_S:g} s into each "
              f"segment, the body rates low-passed at {RATE_LOWPASS_HZ:g} Hz (agrees at a "
              f"normalised difference of {AGREE:g} or less)"]
    rows = [("signal", "RMS difference", "normalised", "verdict", "note")]
    rows += [(name, _cell(s.rms_diff, _UNITS[name]), _cell(s.normalised), s.verdict, s.note)
             for name, s in c.signals.items()]
    lines += _table(rows)
    v = c.vertical
    lines.append("")
    if v["dv_diff_m_s"] is None:
        why = "no vertical speed in both logs" if c.compared_s > 0.0 else (
            f"no segment has {MIN_COMPARED_S:g} s or more to compare")
        line = f"Vertical: not compared ({why})"
    else:
        line = (f"Vertical: change of vertical speed, simulated minus real, "
                f"{v['dv_diff_m_s']:+.3g} m/s (down positive); ")
        if v["thrust_pct"] is None:  # every segment left out of the fit (C-1)
            line += (f"thrust: not judged, no segment stayed above "
                     f"{c.fit_min_height_m:g} m")
        else:
            per = [e["thrust_pct"] for e in v["per_segment"] if e["thrust_pct"] is not None]
            low = len(v["left_out"])
            left = f"; {low} under {c.fit_min_height_m:g} m left out" if low else ""
            line += (f"thrust {_pct(v['thrust_pct'])} % (positive: the simulated vehicle has "
                     f"more thrust; per segment {_pct(min(per))} to {_pct(max(per))} % at that "
                     f"drag{left}); vertical drag {v['drag_1_s']:.3g} 1/s")
    if v["hover_thrust_pct"] is not None:  # C-6: beside the thrust, not judged
        line += (f"; hover thrust {_pct(v['hover_thrust_pct'])} % (positive: the simulated "
                 f"vehicle hovers on less)")
    lines.append(line)
    lines += ["", "Measures (the tuning job on the compared spans; difference: simulated minus "
              "real; spread: the larger _std)"]
    if c.measures:
        rows = [("measure", "real", "simulated", "difference", "spread")]
        rows += [(m["name"], _cell(m["real"]), _cell(m["sim"]), _cell(m["difference"]),
                  _cell(m["spread"])) for m in c.measures]
        lines += _table(rows)
    else:
        lines.append("  none that both logs give")
    return lines
