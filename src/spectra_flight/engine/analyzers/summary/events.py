"""Timeline events: arming, flight phases, modes, failsafes and bad log messages."""

from __future__ import annotations

import numpy as np

from .._common import labels as _labels
from .._common import sig as _sig
from ..base import AnalysisContext

# Repeated identical messages closer together than this are one timeline event with a count.
MESSAGE_MERGE_GAP_S = 60.0

_BAD_MESSAGE_LEVELS = ("warning", "error", "critical", "alert", "emergency")
_PHASE_LABELS = {
    "hover": "VTOL: Hover",
    "transition_to_fw": "VTOL: Transition to FW",
    "cruise": "VTOL: Cruise",
    "transition_to_mc": "VTOL: Transition to MC",
}


# --- timeline --------------------------------------------------------------------------------
def _events(ctx: AnalysisContext) -> list[dict]:
    seg, end = ctx.segments, float(ctx.log.duration_s)

    def event(t: float, kind: str, text: str, **extra: str) -> dict:
        return {"t": float(t), "kind": kind, "text": text, **extra}

    out: list[dict] = []
    for s in seg.armed:
        out.append(event(s.t0, "event", "Armed"))
        if s.t1 < end - 1e-6:  # a span that runs to the log's end never disarmed
            out.append(event(s.t1, "event", "Disarmed"))
    for s in seg.in_air:
        out.append(event(s.t0, "event", "Takeoff"))
        if s.t1 < end - 1e-6:
            out.append(event(s.t1, "event", "Landing"))
    out.extend(event(m.t0, "mode", m.name) for m in seg.modes)
    for idx, phase in enumerate(seg.phases):
        at_takeoff = (
            idx == 0 and phase.name == "hover"
            and seg.takeoff_t is not None and abs(phase.t0 - seg.takeoff_t) < 0.25
        )
        if at_takeoff:
            continue  # initial hover coincides with Takeoff
        out.append(event(phase.t0, "event", _PHASE_LABELS.get(phase.name, f"VTOL: {phase.name}")))
    failsafe = _sig(ctx, "status.failsafe")
    if failsafe is not None:
        armed = [(s.t0, s.t1) for s in seg.armed]
        rising = np.flatnonzero(np.diff(failsafe.y.astype(np.int64)) > 0) + 1
        out.extend(
            event(failsafe.t[i], "event", "Failsafe activated")
            for i in rising if _labels(failsafe.t[i:i + 1], armed)[0] >= 0
        )
    out.extend(_message_events(ctx))
    return sorted(out, key=lambda e: e["t"])


def _message_events(ctx: AnalysisContext) -> list[dict]:
    """Warning-or-worse log messages as events; runs of the same message become one event.

    A run is consecutive occurrences of one (text, level) pair less than MESSAGE_MERGE_GAP_S
    apart (other messages in between do not break it). The event sits at the first occurrence
    and a run of two or more carries `count` and `t_last`; a single message carries neither.
    """
    runs: list[dict] = []
    open_run: dict[tuple[str, str], dict] = {}
    for m in sorted(ctx.log.messages, key=lambda m: m.t):
        if m.level not in _BAD_MESSAGE_LEVELS:
            continue
        run = open_run.get((m.text, m.level))
        if run is not None and m.t - run["t_last"] < MESSAGE_MERGE_GAP_S:
            run["count"] += 1
            run["t_last"] = float(m.t)
        else:
            run = {"t": float(m.t), "kind": "message", "text": m.text, "level": m.level,
                   "count": 1, "t_last": float(m.t)}
            open_run[(m.text, m.level)] = run
            runs.append(run)
    for run in runs:
        if run["count"] == 1:
            del run["count"], run["t_last"]
    return runs

