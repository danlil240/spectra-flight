"""The tuning job: how well each control loop follows its setpoint."""

from __future__ import annotations

from ..base import Analyzer
from . import limits, noise, oscillation, step, tecs, tracking

ANALYZERS: list[Analyzer] = [
    tracking.ANALYZER, step.ANALYZER, oscillation.ANALYZER, limits.ANALYZER, noise.ANALYZER,
    tecs.ANALYZER,
]
