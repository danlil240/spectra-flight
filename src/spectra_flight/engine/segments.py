"""Flight segmentation: armed spans, in-air spans, flight modes and an abnormal end."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import topic_map
from .results import Segment
from .signals import FlightLog, Signal

REQUIRED_TOPICS: set[str] = topic_map.topics_for([
    "status.nav_state", "status.arming_state", "status.failure_detector", "land.landed",
])

ABNORMAL_END_WINDOW_S = 10.0
END_TOLERANCE_S = 0.5  # in-air span ending this close to EOF still counts as ending in air
MIN_SEGMENT_S = 0.2  # shorter state changes are noise and merge into the previous segment
_ARMED = 2  # vehicle_status.arming_state ARMING_STATE_ARMED
_FAILURE_ATTITUDE_MASK = 0b11  # failure_detector_status FAILURE_ROLL (1) | FAILURE_PITCH (2)

_Run = tuple[float, float, int]  # (t0, t1, state value)
_Span = tuple[float, float]


@dataclass
class FlightSegments:
    armed: list[Segment] = field(default_factory=list)
    in_air: list[Segment] = field(default_factory=list)
    modes: list[Segment] = field(default_factory=list)  # kind "mode", clipped to armed time
    takeoff_t: float | None = None
    landing_t: float | None = None  # None when the log ends in the air
    abnormal_end: Segment | None = None  # the last seconds before an abnormal end

    def all(self) -> list[Segment]:
        """Every segment in one list, sorted by start time."""
        flat = [*self.armed, *self.in_air, *self.modes]
        if self.abnormal_end is not None:
            flat.append(self.abnormal_end)
        return sorted(flat, key=lambda s: s.t0)

    def in_mode(self, name: str) -> list[Segment]:
        return [m for m in self.modes if m.name == name]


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


def segment_flight(log: FlightLog) -> FlightSegments:
    """Split a flight into armed, in-air and mode segments and find an abnormal end."""
    arming = topic_map.get(log, "status.arming_state")
    if arming is None:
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

    ends_in_air = bool(in_air) and in_air[-1][1] >= end - END_TOLERANCE_S
    result = FlightSegments(
        armed=_segments("armed", armed),
        in_air=_segments("in_air", in_air),
        modes=modes,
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
