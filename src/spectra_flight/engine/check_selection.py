"""The `when` clause of a check: which part of a flight a measure is held over.

A clause is `name op value`, clauses are joined by `and`:

    mode == POSITION and speed_setpoint < 0.2
    mode in [MISSION, HOLD]
    in_air == false

`mode` and `in_air` select stretches of the flight (span names); `speed_setpoint`, `speed`,
`height_m` and `climb_setpoint` select the samples where a condition on the signal holds.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

from .topic_map import NAV_STATES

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
