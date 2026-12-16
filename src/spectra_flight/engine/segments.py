"""Flight segmentation: armed spans, in-air spans, flight modes and an abnormal end.

A log with neither the arming state nor the land detector (custom logging profiles leave them
out) has its flights inferred from the motor commands and the height
(_inferred_flight): FlightSegments.inferred says so. Its armed spans and modes stay empty, and
it has no abnormal end: without the land detector, a log that stops in the air only stops.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import topic_map
from .results import Segment
from .signals import FlightLog, Signal, parse_ref

REQUIRED_TOPICS: set[str] = topic_map.topics_for([
    "status.nav_state", "status.arming_state", "status.failure_detector", "land.landed",
    "vtol.state", "status.is_vtol", "status.vehicle_type",
    "status.in_transition_mode", "status.in_transition_to_fw",
    "position.z", "motors.output0",  # _inferred_flight
])

ABNORMAL_END_WINDOW_S = 10.0
END_TOLERANCE_S = 0.5  # in-air span ending this close to EOF still counts as ending in air
MIN_SEGMENT_S = 0.2  # shorter state changes are noise and merge into the previous segment
# a flight inferred without the state topics: the mean motor command stays over RUNNING, but for
# cuts of up to MOTOR_CUT_S, and the height rises FLOWN_M above where that began. The motors give
# its ends, not the height: hard vertical moves let the height estimate drift by metres
RUNNING = 0.2  # above a multicopter's idle (about 0.1), below its hover
MOTOR_CUT_S = 2.0
FLOWN_M = 0.5
MAX_MOTORS = 12
_ARMED = 2  # vehicle_status.arming_state ARMING_STATE_ARMED
_FAILURE_ATTITUDE_MASK = 0b11  # failure_detector_status FAILURE_ROLL (1) | FAILURE_PITCH (2)

_Run = tuple[float, float, int]  # (t0, t1, state value)
_Span = tuple[float, float]


@dataclass
class FlightSegments:
    armed: list[Segment] = field(default_factory=list)
    in_air: list[Segment] = field(default_factory=list)
    modes: list[Segment] = field(default_factory=list)  # kind "mode", clipped to armed time
    phases: list[Segment] = field(default_factory=list)  # kind "phase" (VTOL), clipped to in_air
    takeoff_t: float | None = None
    landing_t: float | None = None  # None when the log ends in the air
    abnormal_end: Segment | None = None  # the last seconds before an abnormal end
    inferred: bool = False  # in_air is from motor commands and height, not the land detector

    def all(self) -> list[Segment]:
        """Every segment in one list, sorted by start time."""
        flat = [*self.armed, *self.in_air, *self.modes, *self.phases]
        if self.abnormal_end is not None:
            flat.append(self.abnormal_end)
        return sorted(flat, key=lambda s: s.t0)

    def in_mode(self, name: str) -> list[Segment]:
        return [m for m in self.modes if m.name == name]

    def in_phase(self, *names: str) -> list[Segment]:
        """VTOL phase segments matching any of `names` (all phases when `names` is empty)."""
        if not names:
            return list(self.phases)
        wanted = set(names)
        return [p for p in self.phases if p.name in wanted]

    def phase_spans(self, *names: str) -> list[_Span]:
        return [(p.t0, p.t1) for p in self.in_phase(*names)]


def _runs(sig: Signal, states: np.ndarray, end: float) -> list[_Run]:
    """Constant-state runs of a step-hold signal; the last run holds until `end`."""
    if len(sig.t) == 0:
        return []
    change = np.flatnonzero(np.diff(states) != 0) + 1
    starts = np.concatenate([[0], change])
    stops = np.append(sig.t[starts[1:]], max(end, float(sig.t[-1])))
    return [
        (float(sig.t[i]), float(t1), int(states[i])) for i, t1 in zip(starts, stops, strict=True)
    ]


def _merge_short(runs: list[_Run]) -> list[_Run]:
    """Merge runs shorter than MIN_SEGMENT_S into the previous run (the next, for the first)."""
    runs = list(runs)
    while len(runs) > 1:
        i = next((k for k, r in enumerate(runs) if r[1] - r[0] < MIN_SEGMENT_S), None)
        if i is None:
            break
        if i > 0:
            runs[i - 1] = (runs[i - 1][0], runs[i][1], runs[i - 1][2])
            del runs[i]
        else:
            runs[1] = (runs[0][0], runs[1][1], runs[1][2])
            del runs[0]
        coalesced: list[_Run] = []
        for run in runs:
            if coalesced and coalesced[-1][2] == run[2]:
                coalesced[-1] = (coalesced[-1][0], run[1], run[2])
            else:
                coalesced.append(run)
        runs = coalesced
    return runs


def _true_spans(sig: Signal | None, truth: np.ndarray | None, end: float) -> list[_Span]:
    """Spans where the boolean `truth` (sampled at sig.t) holds, short blips merged away."""
    if sig is None or truth is None:
        return []
    runs = _merge_short(_runs(sig, truth.astype(np.int64), end))
    return [(t0, t1) for t0, t1, value in runs if value]


def _intersect(a: list[_Span], b: list[_Span]) -> list[_Span]:
    out: list[_Span] = []
    i = j = 0
    while i < len(a) and j < len(b):
        t0, t1 = max(a[i][0], b[j][0]), min(a[i][1], b[j][1])
        if t1 > t0:
            out.append((t0, t1))
        if a[i][1] < b[j][1]:
            i += 1
        else:
            j += 1
    return out


def _segments(kind: str, spans: list[_Span]) -> list[Segment]:
    return [Segment(kind, kind, t0, t1) for t0, t1 in spans]


def _first_in_air(flag: Signal | None, in_air: list[_Span], end: float) -> float | None:
    """Start of the first span in which a roll/pitch failure bit is set while in the air."""
    if flag is None:
        return None
    failed = (flag.y.astype(np.int64) & _FAILURE_ATTITUDE_MASK) != 0
    hits = _intersect(_true_spans(flag, failed, end), in_air)
    return hits[0][0] if hits else None


def _step_hold(sig: Signal, t: np.ndarray) -> np.ndarray:
    idx = np.clip(np.searchsorted(sig.t, t, side="right") - 1, 0, len(sig.t) - 1)
    return sig.y[idx]


def _is_vtol_log(log: FlightLog) -> bool:
    vtol_flag = topic_map.get(log, "status.is_vtol")
    if vtol_flag is not None and np.any(vtol_flag.y != 0):
        return True
    if "CA_AIRFRAME" in log.params and int(log.params["CA_AIRFRAME"]) in (2, 3, 4):
        return True
    if "VT_TYPE" in log.params and int(log.params["VT_TYPE"]) in (0, 1, 2):
        return True
    return False


def _vtol_phases(log: FlightLog, in_air: list[_Span], end: float) -> list[Segment]:
    """VTOL flight phases (hover, transition_to_fw, cruise, transition_to_mc), clipped to in_air."""
    if not in_air:
        return []
    runs: list[_Run] = []
    vtol_state = topic_map.get(log, "vtol.state")
    if vtol_state is not None and len(vtol_state.t) > 0:
        vals = vtol_state.y.astype(np.int64)
        if np.any((vals >= 1) & (vals <= 4)):
            runs = _merge_short(_runs(vtol_state, vals, end))

    if not runs and _is_vtol_log(log):
        vtype = topic_map.get(log, "status.vehicle_type")
        if vtype is not None and len(vtype.t) > 0:
            vt = vtype.y.astype(np.int64)
            states = np.where(vt == 1, 3, np.where(vt == 2, 4, 0)).astype(np.int64)
            in_tr = topic_map.get(log, "status.in_transition_mode")
            to_fw = topic_map.get(log, "status.in_transition_to_fw")
            if in_tr is not None and len(in_tr.t) > 0:
                tr_mask = _step_hold(in_tr, vtype.t).astype(np.int64) != 0
                if to_fw is not None and len(to_fw.t) > 0:
                    fw_mask = _step_hold(to_fw, vtype.t).astype(np.int64) != 0
                    states = np.where(tr_mask, np.where(fw_mask, 1, 2), states)
                else:
                    last_steady = 3
                    for i in range(len(states)):
                        if tr_mask[i]:
                            states[i] = 1 if last_steady == 3 else 2
                        elif states[i] in (3, 4):
                            last_steady = int(states[i])
            if np.any((states >= 1) & (states <= 4)):
                runs = _merge_short(_runs(vtype, states, end))

    if not runs:
        return []

    phases: list[Segment] = []
    for a0, a1 in in_air:
        for p0, p1, state in runs:
            name = topic_map.vtol_state_name(state)
            if name == "undefined":
                continue
            t0, t1 = max(a0, p0), min(a1, p1)
            if t1 > t0:
                phases.append(Segment("phase", name, t0, t1))
    return phases


def _inferred_flight(log: FlightLog) -> FlightSegments:
    """The flights of a log without the state topics, from motor commands and height; none when
    it lacks either, or when its motors already run at its start (it may start in the air, so
    where it took off from is not known)."""
    z = topic_map.get(log, "position.z")
    ref = topic_map.resolve(log, "motors.output0")
    if z is None or ref is None or parse_ref(ref)[1] != "actuator_motors":
        return FlightSegments()
    # every output from actuator_motors: never one of the PWM outputs, on another clock
    motors = [m for m in topic_map.motor_signals(log, range(MAX_MOTORS)) if m is not None]
    commands = np.stack([np.asarray(m.y, dtype=np.float64) for m in motors])
    used = np.isfinite(commands)  # unused outputs are NaN, and all of them while disarmed
    mean = np.where(used, commands, 0.0).sum(axis=0) / np.maximum(used.sum(axis=0), 1)
    running = mean > RUNNING
    finite = np.isfinite(z.y)
    if not finite.any() or not len(running) or running[0]:
        return FlightSegments()
    t_motor = np.asarray(motors[0].t, dtype=np.float64)
    t = np.asarray(z.t, dtype=np.float64)[finite]
    height = -np.asarray(z.y, dtype=np.float64)[finite]

    end = float(log.duration_s)
    on = t_motor[running]
    if not len(on):
        return FlightSegments()
    cuts = np.flatnonzero(np.diff(on) > MOTOR_CUT_S)
    spans: list[_Span] = []
    for t0, t1 in zip(on[np.r_[0, cuts + 1]], on[np.r_[cuts, len(on) - 1]], strict=True):
        flown = height[(t >= t0) & (t <= t1)]
        if len(flown) and flown.max() - flown[0] > FLOWN_M:
            # to the end of the log when the motors still run there
            spans.append((float(t0), end if end - t1 < END_TOLERANCE_S else float(t1)))
    if not spans:
        return FlightSegments()
    ends_in_air = spans[-1][1] >= end - END_TOLERANCE_S
    return FlightSegments(in_air=_segments("in_air", spans), takeoff_t=spans[0][0],
                          landing_t=None if ends_in_air else spans[-1][1], inferred=True)


def segment_flight(log: FlightLog) -> FlightSegments:
    """Split a flight into armed, in-air, mode and VTOL phase segments and find an abnormal end."""
    arming = topic_map.get(log, "status.arming_state")
    if arming is None:
        if topic_map.get(log, "land.landed") is None:
            return _inferred_flight(log)
        return FlightSegments()
    end = float(log.duration_s)
    armed = _true_spans(arming, arming.y == _ARMED, end)
    if not armed:
        return FlightSegments()

    landed = topic_map.get(log, "land.landed")
    if landed is None:
        in_air = list(armed)
    else:
        in_air = _intersect(_true_spans(landed, landed.y == 0, end), armed)

    modes: list[Segment] = []
    nav = topic_map.get(log, "status.nav_state")
    if nav is not None:
        mode_runs = _merge_short(_runs(nav, nav.y.astype(np.int64), end))
        for a0, a1 in armed:
            for m0, m1, state in mode_runs:
                t0, t1 = max(a0, m0), min(a1, m1)
                if t1 > t0:
                    modes.append(Segment("mode", topic_map.nav_state_name(state), t0, t1))

    phases = _vtol_phases(log, in_air, end)

    ends_in_air = bool(in_air) and in_air[-1][1] >= end - END_TOLERANCE_S
    result = FlightSegments(
        armed=_segments("armed", armed),
        in_air=_segments("in_air", in_air),
        modes=modes,
        phases=phases,
        takeoff_t=in_air[0][0] if in_air else None,
        landing_t=in_air[-1][1] if in_air and not ends_in_air else None,
    )

    # Attitude failure (failure detector roll/pitch) takes precedence over the log ending in air.
    moment = _first_in_air(topic_map.get(log, "status.failure_detector"), in_air, end)
    cause = "attitude_failure"
    if moment is None and ends_in_air:
        moment, cause = in_air[-1][1], "log_ends_in_air"
    if moment is not None:
        result.abnormal_end = Segment(
            "abnormal_end", cause, max(0.0, moment - ABNORMAL_END_WINDOW_S), moment
        )
    return result
