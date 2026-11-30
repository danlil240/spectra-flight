"""VTOL phase orchestration, coordinate-frame adapters, and transition quality analysis."""

from __future__ import annotations

from ..base import Analyzer
from . import transition
from .frames import quat_mc_to_fw, standard_hover_log, tailsitter_fw_log, vec_mc_to_fw
from .runner import (
    CRUISE_ANALYZERS,
    HOVER_ANALYZERS,
    prefix_output,
    run_vtol_analyzers,
    vtol_phase_measures,
)

ANALYZERS: list[Analyzer] = [transition.ANALYZER]

__all__ = [
    "ANALYZERS",
    "CRUISE_ANALYZERS",
    "HOVER_ANALYZERS",
    "prefix_output",
    "quat_mc_to_fw",
    "run_vtol_analyzers",
    "standard_hover_log",
    "tailsitter_fw_log",
    "vec_mc_to_fw",
    "vtol_phase_measures",
]
