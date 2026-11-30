"""The analyzer registry: an explicit list, no plugin discovery."""

from __future__ import annotations

from collections.abc import Iterable

from .. import topic_map
from . import commands, crash, drag, model, summary, tuning, validation, vtol
from .base import Analyzer, MeasureInfo

ALL: list[Analyzer] = [
    summary.ANALYZER, *tuning.ANALYZERS, *vtol.ANALYZERS, crash.ANALYZER, *commands.ANALYZERS,
    *drag.ANALYZERS, *model.ANALYZERS,
]
# ALL and the validation job, which runs only when a model file is given (analyze --model).
WITH_MODEL: list[Analyzer] = [*ALL, validation.ANALYZER]


def required_topics(analyzers: Iterable[Analyzer]) -> set[str]:
    """Every topic the given analyzers may read, for a filtered load of the log."""
    return topic_map.topics_for(name for a in analyzers for name in a.canonicals)


def catalogue(analyzers: Iterable[Analyzer] = WITH_MODEL
              ) -> dict[str, tuple[MeasureInfo, str]]:
    """The measure catalogue: name -> (its entry, the job of the analyzer that publishes it),
    in the analyzers' order; by default every analyzer's, the validation job's too (a check file
    may limit its measures), plus VTOL hover.*/cruise.* phase measures. A name declared twice
    raises ValueError."""
    items = list(analyzers)
    out: dict[str, tuple[MeasureInfo, str]] = {}
    for analyzer in items:
        for info in analyzer.measures:
            if info.name in out:
                raise ValueError(f"measure {info.name!r} is declared twice")
            out[info.name] = (info, analyzer.job)
    for info, job in vtol.vtol_phase_measures(items):
        if info.name in out:
            raise ValueError(f"measure {info.name!r} is declared twice")
        out[info.name] = (info, job)
    return out
