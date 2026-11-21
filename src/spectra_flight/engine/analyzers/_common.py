"""Helpers shared by the analyzers: in-air spans, the selection of a check's `when`, and
canonical signals."""

from __future__ import annotations

import numpy as np

from .. import topic_map
from ..segments import _intersect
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
    """The in-air spans, in time order; the selected spans instead while the analyzers rerun
    for a check's `when` (`ctx.selection`)."""
    if ctx.selection is not None:
        return list(ctx.selection)
    return [(s.t0, s.t1) for s in ctx.segments.in_air]


def in_selection(ctx: AnalysisContext, t: np.ndarray) -> np.ndarray:
    """Whether each time lies in the selection; all True when there is none."""
    t = np.asarray(t, dtype=np.float64)
    if ctx.selection is None:
        return np.ones(len(t), dtype=bool)
    return labels(t, ctx.selection) >= 0


def selected(ctx: AnalysisContext, spans: list[Span]) -> list[Span]:
    """`spans` (sorted, disjoint) cut to the selection; unchanged when there is none."""
    return spans if ctx.selection is None else _intersect(spans, ctx.selection)


def labels(t: np.ndarray, spans: list[Span]) -> np.ndarray:
    """Index of the span each time lies in, -1 outside every span."""
    out = np.full(len(t), -1, dtype=np.int64)
    for i, (t0, t1) in enumerate(spans):
        out[(t >= t0) & (t <= t1)] = i
    return out
