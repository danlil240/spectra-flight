"""The analyzer registry: an explicit list, no plugin discovery."""

from __future__ import annotations

from collections.abc import Iterable

from .. import topic_map
from . import rate_tracking, summary
from .base import Analyzer

ALL: list[Analyzer] = [summary.ANALYZER, rate_tracking.ANALYZER]


def required_topics(analyzers: Iterable[Analyzer]) -> set[str]:
    """Every topic the given analyzers may read, for a filtered load of the log."""
    return topic_map.topics_for(name for a in analyzers for name in a.canonicals)
