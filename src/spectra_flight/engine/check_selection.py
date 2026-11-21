"""The `when` clause of a check: which part of a flight a measure is held over.

A clause is `name op value`, clauses are joined by `and`:

    mode == POSITION and speed_setpoint < 0.2
    mode in [MISSION, HOLD]
    in_air == false

`mode` and `in_air` select stretches of the flight (span names); `speed_setpoint`, `speed`,
`height_m` and `climb_setpoint` select the samples where a condition on the signal holds.

`selection_spans` turns a `when` into the time spans the analyzers rerun on.
"""

from __future__ import annotations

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
SPAN_NAMES = frozenset({"mode", "in_air"})
SAMPLE_NAMES = frozenset({"speed_setpoint", "speed", "height_m", "climb_setpoint"})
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


def selection_spans(
    clauses: tuple[Clause, ...], ctx: AnalysisContext, kind: str
) -> list[Span]:
    """The time a `when` selects, as sorted disjoint spans; the clauses intersect.

    For a mode or sample measure (`kind`) the selection lies in the air: the mode spans are
    the flight's mode segments within the in-air spans. For an event measure it covers the
    whole log, so a command on the ground counts: the modes come from `status.nav_state` over
    the whole log, `in_air == true` keeps the in-air spans and `in_air == false` removes them.
    Spans shorter than one `nav_state` sample period are dropped. Sample clauses are not
    evaluated yet (NotImplementedError).
    """
    if any(clause.name in SAMPLE_NAMES for clause in clauses):
        raise NotImplementedError("conditions on samples are not evaluated yet")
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
    for clause in clauses:
        if clause.name == "mode":
            names = clause.value if clause.op == "in" else (clause.value,)
            keep = [(t0, t1) for name, t0, t1 in modes if (name in names) != (clause.op == "!=")]
            spans = _intersect(spans, _union(keep))
        else:  # in_air
            flying = clause.value if clause.op == "==" else not clause.value
            spans = _intersect(spans, air) if flying else _subtract(spans, air)
    return [(t0, t1) for t0, t1 in spans if t1 - t0 >= period]
