"""Helpers shared by the analyzers: in-air spans and canonical signals."""

from __future__ import annotations

import numpy as np

from .. import topic_map
from ..signals import Signal
from .base import AnalysisContext

Span = tuple[float, float]


def sig(ctx: AnalysisContext, canonical: str) -> Signal | None:
    """The canonical signal, None when absent or all-NaN (unused motor outputs look like that)."""
    found = topic_map.get(ctx.log, canonical)
    if found is None or not np.isfinite(found.y.astype(np.float64)).any():
        return None
    return found


def air(ctx: AnalysisContext) -> list[Span]:
    """The in-air spans, in time order."""
    return [(s.t0, s.t1) for s in ctx.segments.in_air]


def labels(t: np.ndarray, spans: list[Span]) -> np.ndarray:
    """Index of the span each time lies in, -1 outside every span."""
    out = np.full(len(t), -1, dtype=np.int64)
    for i, (t0, t1) in enumerate(spans):
        out[(t >= t0) & (t <= t1)] = i
    return out
