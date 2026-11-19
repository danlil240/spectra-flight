"""Signals, log messages and the in-memory flight log."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Signal:
    name: str  # signal reference, see parse_ref
    t: np.ndarray  # seconds from log start, float64, strictly increasing
    y: np.ndarray  # same length as t
    unit: str = ""

    def window(self, t0: float, t1: float) -> Signal:
        """Samples with t0 <= t <= t1."""
        mask = (self.t >= t0) & (self.t <= t1)
        return Signal(self.name, self.t[mask], self.y[mask], self.unit)

    def at(self, t: np.ndarray) -> np.ndarray:
        """Linear interpolation at times t; NaN outside the signal's span."""
        t = np.asarray(t, dtype=np.float64)
        if len(self.t) == 0:
            return np.full(t.shape, np.nan)
        out = np.interp(t, self.t, self.y)
        out[(t < self.t[0]) | (t > self.t[-1])] = np.nan
        return out


@dataclass(frozen=True)
class LogMessage:
    t: float
    level: str  # "emergency","alert","critical","error","warning","notice","info","debug"
    text: str


def parse_ref(ref: str) -> tuple[str, str, int, str]:
    """Split a signal reference into (kind, topic, multi_id, field).

    Forms: "<topic>.<field>" (instance 0), "<topic>#<multi_id>.<field>", and
    "derived:<name>". kind is "topic" or "derived"; for "derived" topic is "" and
    multi_id is 0. Raises ValueError on malformed input.
    """
    if ref.startswith("derived:"):
        name = ref[len("derived:") :]
        if not name:
            raise ValueError(f"malformed signal reference {ref!r}: empty derived name")
        return ("derived", "", 0, name)
    head, sep, field_name = ref.partition(".")
    if not sep or not head or not field_name:
        raise ValueError(f"malformed signal reference {ref!r}: expected '<topic>.<field>'")
    topic, hash_sep, id_text = head.partition("#")
    if not topic:
        raise ValueError(f"malformed signal reference {ref!r}: empty topic")
    multi_id = 0
    if hash_sep:
        if not id_text.isdigit():
            raise ValueError(f"malformed signal reference {ref!r}: bad instance {id_text!r}")
        multi_id = int(id_text)
    return ("topic", topic, multi_id, field_name)


@dataclass
class FlightLog:
    path: Path | None
    duration_s: float
    start_time_utc: str | None  # ISO 8601 from GPS time if the log has it
    # (topic, multi_id) -> field -> array; includes "timestamp" in seconds from log start
    topics: dict[tuple[str, int], dict[str, np.ndarray]]
    logged_topics: list[tuple[str, int]]  # every topic the log contains, loaded or not
    params: dict[str, float]  # initial parameter values
    default_params: dict[str, float]  # firmware defaults when the log carries them, else {}
    changed_params: list[tuple[float, str, float]]  # (t, name, new value) changed during the log
    messages: list[LogMessage]
    info: dict[str, str]  # ULog info messages (ver_sw, sys_name, ver_hw, ...)
    dropouts: list[tuple[float, float]]  # (t, duration_s)

    def has(self, topic: str, multi_id: int = 0) -> bool:
        """True when the topic is loaded and has at least one sample."""
        data = self.topics.get((topic, multi_id))
        if not data:
            return False
        stamps = data.get("timestamp")
        return stamps is not None and len(stamps) > 0

    def fields(self, topic: str, multi_id: int = 0) -> list[str]:
        return list(self.topics.get((topic, multi_id), {}))

    def signal(self, ref: str) -> Signal:
        """Resolve a "<topic>.<field>" or "<topic>#<id>.<field>" reference.

        Raises KeyError with the reference in the message when it is absent.
        """
        kind, topic, multi_id, field_name = parse_ref(ref)
        data = self.topics.get((topic, multi_id)) if kind == "topic" else None
        if data is None or field_name not in data or "timestamp" not in data:
            raise KeyError(ref)
        return Signal(ref, data["timestamp"], data[field_name])
