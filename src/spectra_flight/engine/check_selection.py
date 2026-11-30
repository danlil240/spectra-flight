"""The `when` clause of a check: which part of a flight a measure is held over.

A clause is `name op value`, clauses are joined by `and`:

    mode == POSITION and speed_setpoint < 0.2
    mode in [MISSION, HOLD]
    in_air == false

`mode` and `in_air` select stretches of the flight (span names); `speed_setpoint`, `speed`,
`height_m` and `climb_setpoint` select the samples where a condition on the signal holds.

`speed_setpoint` (horizontal) and `climb_setpoint` (up positive) are the demand:
`trajectory_setpoint.velocity`, what the sticks, the mission or the offboard stream ask of the
position controller. They are not `vehicle_local_position_setpoint`'s velocity, which adds
the controller's correction of the position error (`MPC_XY_P` times it, `MPC_Z_P` up and
down): a condition on that one would keep only the samples with a small error and cut off the
very error a hover check measures. PX4 leaves the demand's velocity NaN where the setpoint is
a position only (Hold, a position-only offboard stream). NaN is never selected, so such
stretches are not measured by a setpoint condition (`missing_signal` and `unset_signal` say
why); select them with `mode ==` alone.

`selection_spans` turns a `when` into the time spans the analyzers rerun on.
"""

from __future__ import annotations

import operator
import re
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from . import topic_map
from .segments import _intersect, _merge_short, _runs
from .topic_map import NAV_STATES

if TYPE_CHECKING:
    from .analyzers.base import AnalysisContext

Span = tuple[float, float]

OPERATORS = ("==", "!=", "<=", ">=", "<", ">", "in")
SPAN_NAMES = frozenset({"mode", "in_air", "phase"})
SAMPLE_NAMES = frozenset({"speed_setpoint", "speed", "height_m", "climb_setpoint"})
PHASE_NAMES = frozenset({"hover", "cruise", "transition_to_fw", "transition_to_mc"})
PHASE_ALIASES: dict[str, tuple[str, ...]] = {
    "HOVER": ("hover",),
    "MC": ("hover",),
    "MULTICOPTER": ("hover",),
    "CRUISE": ("cruise",),
    "FW": ("cruise",),
    "FIXED_WING": ("cruise",),
    "TRANSITION": ("transition_to_fw", "transition_to_mc"),
    "TRANSITION_TO_FW": ("transition_to_fw",),
    "TRANSITION_TO_MC": ("transition_to_mc",),
    "FRONT_TRANSITION": ("transition_to_fw",),
    "BACK_TRANSITION": ("transition_to_mc",),
}
MODE_ALIASES: dict[str, str] = {
    "POSITION": "POSCTL",
    "ALTITUDE": "ALTCTL",
    "STABILIZED": "STAB",
    "MISSION": "AUTO_MISSION",
    "HOLD": "AUTO_LOITER",
    "LOITER": "AUTO_LOITER",
    "RTL": "AUTO_RTL",
    "LAND": "AUTO_LAND",
    "TAKEOFF": "AUTO_TAKEOFF",
}
_MODES = frozenset(NAV_STATES.values())
# The signals a sample name is computed from (canonical names).
SAMPLE_SIGNALS: dict[str, tuple[str, ...]] = {
    "speed_setpoint": ("trajectory_setpoint.vx", "trajectory_setpoint.vy"),
    "speed": ("velocity.x", "velocity.y"),
    "height_m": ("position.z",),
    "climb_setpoint": ("trajectory_setpoint.vz",),
}
# Why a sample name has no value where its signal is logged but NaN.
_UNSET = {
    name: "trajectory_setpoint velocity is not set there (position-only setpoints)"
    for name in ("speed_setpoint", "climb_setpoint")
}
_COMPARE = {"==": operator.eq, "!=": operator.ne, "<": operator.lt, "<=": operator.le,
            ">": operator.gt, ">=": operator.ge}
_CLAUSE = re.compile(r"^(\w+)\s*(==|!=|<=|>=|<|>|\bin\b)\s*(.*)$", re.DOTALL)


@dataclass(frozen=True)
class Clause:
    """One condition of a `when`. `value` is a mode name (a tuple of them for `in`), a bool for
    `in_air`, or a number for a sample name."""

    name: str
    op: str
    value: float | bool | str | tuple[str, ...]


def _mode(token: str) -> str:
    word = token.strip().upper()
    mode = MODE_ALIASES.get(word, word)
    if mode not in _MODES:
        known = sorted(_MODES | MODE_ALIASES.keys())
        raise ValueError(f"{token.strip()!r} is not a flight mode (known: {', '.join(known)})")
    return mode


def _phase(token: str) -> tuple[str, ...]:
    word = token.strip().upper()
    resolved = PHASE_ALIASES.get(word)
    if resolved is None:
        known = sorted(PHASE_NAMES | {"mc", "fw", "transition"})
        raise ValueError(f"{token.strip()!r} is not a VTOL phase (known: {', '.join(known)})")
    return resolved


def _clause(text: str) -> Clause:
    match = _CLAUSE.match(text.strip())
    if match is None:
        raise ValueError(f"cannot read {text.strip()!r}: a condition is `name op value`")
    name, op, raw = match.group(1), match.group(2), match.group(3).strip()
    if name not in SPAN_NAMES | SAMPLE_NAMES:
        known = sorted(SPAN_NAMES | SAMPLE_NAMES)
        raise ValueError(f"{name!r} is not a name a when can use (known: {', '.join(known)})")
    if not raw:
        raise ValueError(f"{name} {op} needs a value")
    if name == "mode":
        if op == "in":
            if not (raw.startswith("[") and raw.endswith("]")):
                raise ValueError("mode in needs a list, like mode in [MISSION, HOLD]")
            items = [part for part in raw[1:-1].split(",") if part.strip()]
            if not items:
                raise ValueError("mode in [] names no mode")
            return Clause(name, op, tuple(_mode(part) for part in items))
        if op not in ("==", "!="):
            raise ValueError(f"mode takes ==, != or in, not {op}")
        return Clause(name, op, _mode(raw))
    if name == "phase":
        if op == "in":
            if not (raw.startswith("[") and raw.endswith("]")):
                raise ValueError("phase in needs a list, like phase in [hover, cruise]")
            items = [part for part in raw[1:-1].split(",") if part.strip()]
            if not items:
                raise ValueError("phase in [] names no phase")
            flat = tuple(dict.fromkeys(p for part in items for p in _phase(part)))
            return Clause(name, op, flat)
        if op not in ("==", "!="):
            raise ValueError(f"phase takes ==, != or in, not {op}")
        resolved = _phase(raw)
        if len(resolved) > 1:
            return Clause(name, "in" if op == "==" else "!=", resolved)
        return Clause(name, op, resolved[0])
    if op == "in":
        raise ValueError(f"{name} does not take in; use a comparison")
    if name == "in_air":
        if op not in ("==", "!=") or raw.lower() not in ("true", "false"):
            raise ValueError("in_air is compared with == or != to true or false")
        return Clause(name, op, raw.lower() == "true")
    try:
        number = float(raw)
    except ValueError:
        raise ValueError(f"{name} {op} needs a number, not {raw!r}") from None
    return Clause(name, op, number)


def parse_when(text: str) -> tuple[Clause, ...]:
    """Parse a `when` text. Raises ValueError naming the token that cannot be used."""
    if not text.strip():
        raise ValueError("a when needs at least one condition")
    for word in ("or", "not"):
        if re.search(rf"\b{word}\b", text):
            raise ValueError(f"{word!r} is not supported: conditions are joined by `and` only")
    if "(" in text or ")" in text:
        raise ValueError("parentheses are not supported: conditions are joined by `and` only")
    return tuple(_clause(part) for part in re.split(r"\s+and\s+", text.strip()))


def _union(spans: list[Span]) -> list[Span]:
    """Sorted, with overlapping and touching spans joined."""
    out: list[Span] = []
    for t0, t1 in sorted(spans):
        if out and t0 <= out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], t1))
        else:
            out.append((t0, t1))
    return out


def _subtract(spans: list[Span], cut: list[Span]) -> list[Span]:
    """`spans` without the time in `cut` (both sorted and disjoint)."""
    out: list[Span] = []
    for t0, t1 in spans:
        start = t0
        for c0, c1 in cut:
            if c1 <= start or c0 >= t1:
                continue
            if c0 > start:
                out.append((start, c0))
            start = max(start, c1)
        if start < t1:
            out.append((start, t1))
    return out


def missing_signal(clauses: tuple[Clause, ...], ctx: AnalysisContext) -> str | None:
    """Why the sample clauses cannot be evaluated ("the log has no <canonical>", or for a
    setpoint logged NaN throughout, that it is not set), or None."""
    from .analyzers._common import sig

    for clause in clauses:
        for canonical in SAMPLE_SIGNALS.get(clause.name, ()):
            if sig(ctx, canonical) is None:
                if clause.name in _UNSET and topic_map.get(ctx.log, canonical) is not None:
                    return _UNSET[clause.name]
                return f"the log has no {canonical}"
    return None


def unset_signal(clauses: tuple[Clause, ...], ctx: AnalysisContext, kind: str) -> str | None:
    """Why a `when` selected nothing when a sample clause's signal has no finite value in the
    time its span clauses select (a setpoint condition over Hold, say), or None."""
    where = selection_spans(tuple(c for c in clauses if c.name in SPAN_NAMES), ctx, kind)
    if not where:
        return None
    for clause in clauses:
        found = _sample_values(clause.name, ctx) if clause.name in SAMPLE_NAMES else None
        if found is None:
            continue
        t, values = found
        inside = np.zeros(len(t), dtype=bool)
        for t0, t1 in where:
            inside |= (t >= t0) & (t < t1)
        if not np.isfinite(values[inside]).any():
            return _UNSET.get(clause.name, f"{clause.name} has no value there")
    return None


def _sample_values(name: str, ctx: AnalysisContext) -> tuple[np.ndarray, np.ndarray] | None:
    """The times and values of a sample name on its signal's own samples; None when a signal
    is missing or the flight never took off (`height_m`)."""
    from .analyzers._common import sig

    found = [sig(ctx, canonical) for canonical in SAMPLE_SIGNALS[name]]
    if any(s is None for s in found):
        return None
    t = np.asarray(found[0].t, dtype=np.float64)
    ys = [np.asarray(s.y, dtype=np.float64) for s in found]
    if len(ys) == 2:   # x and y of one topic share the timestamps
        return t, np.hypot(ys[0], ys[1])
    if name == "climb_setpoint":
        return t, -ys[0]
    takeoff = ctx.segments.takeoff_t   # height_m: up from the takeoff point
    if takeoff is None:
        return None
    finite = np.isfinite(ys[0])
    return t, -(ys[0] - np.interp(takeoff, t[finite], ys[0][finite]))


def _sample_runs(t: np.ndarray, keep: np.ndarray) -> list[Span]:
    """Runs of kept samples as spans from a run's first sample to its last plus one median
    sample period; a gap longer than 1.5 periods ends a run."""
    idx = np.flatnonzero(keep)
    if len(t) < 2 or not len(idx):
        return []
    period = float(np.median(np.diff(t)))
    breaks = (np.diff(idx) > 1) | (np.diff(t[idx]) > 1.5 * period)
    starts = np.concatenate([idx[:1], idx[1:][breaks]])
    ends = np.concatenate([idx[:-1][breaks], idx[-1:]])
    return _union([(float(t[a]), float(t[b]) + period) for a, b in zip(starts, ends, strict=True)])


def _sample_spans(clause: Clause, ctx: AnalysisContext) -> list[Span]:
    """Where a sample clause holds, on its signal's own samples; NaN is never selected."""
    found = _sample_values(clause.name, ctx)
    if found is None:
        return []
    t, values = found
    with np.errstate(invalid="ignore"):
        keep = np.isfinite(values) & _COMPARE[clause.op](values, float(clause.value))
    return _sample_runs(t, keep)


def selection_spans(
    clauses: tuple[Clause, ...], ctx: AnalysisContext, kind: str
) -> list[Span]:
    """The time a `when` selects, as sorted disjoint spans; the clauses intersect.

    For a mode or sample measure (`kind`) the selection lies in the air: the mode spans are
    the flight's mode segments within the in-air spans. For an event measure it covers the
    whole log, so a command on the ground counts: the modes come from `status.nav_state` over
    the whole log, `in_air == true` keeps the in-air spans and `in_air == false` removes them.
    A sample clause keeps the runs of its signal's samples where the condition holds (see
    `_sample_runs`; NaN is not selected), and selects nothing when a signal is missing
    (`missing_signal` gives the reason). Spans shorter than one `nav_state` sample period are
    dropped.
    """
    end = float(ctx.log.duration_s)
    air = [(s.t0, s.t1) for s in ctx.segments.in_air]
    nav = topic_map.get(ctx.log, "status.nav_state")
    period = float(np.median(np.diff(nav.t))) if nav is not None and len(nav.t) > 1 else 0.0
    if kind == "event":
        spans = [(0.0, end)]
        runs = [] if nav is None else _merge_short(_runs(nav, nav.y.astype(np.int64), end))
        modes = [(topic_map.nav_state_name(state), t0, t1) for t0, t1, state in runs]
    else:
        spans = air
        modes = [(m.name, m.t0, m.t1) for m in ctx.segments.modes]
    phases = [(p.name, p.t0, p.t1) for p in ctx.segments.phases]
    for clause in clauses:
        if clause.name == "mode":
            names = clause.value if clause.op == "in" else (clause.value,)
            keep = [(t0, t1) for name, t0, t1 in modes if (name in names) != (clause.op == "!=")]
            spans = _intersect(spans, _union(keep))
        elif clause.name == "phase":
            names = clause.value if isinstance(clause.value, tuple) else (clause.value,)
            keep = [(t0, t1) for name, t0, t1 in phases if (name in names) != (clause.op == "!=")]
            spans = _intersect(spans, _union(keep))
        elif clause.name == "in_air":
            flying = clause.value if clause.op == "==" else not clause.value
            spans = _intersect(spans, air) if flying else _subtract(spans, air)
        else:
            spans = _intersect(spans, _sample_spans(clause, ctx))
    return [(t0, t1) for t0, t1 in spans if t1 - t0 >= period]
