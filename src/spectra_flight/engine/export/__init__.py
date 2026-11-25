"""Exporting a model file to a simulator (docs/design/2026-11-25-validation-export-multicopter.md,
"Export").

This module holds the dataclasses the exporters share and the error they raise. It imports none
of the exporters (`physical`, and later `curve` and `sih`): they import these classes from here.
"""

from __future__ import annotations

from dataclasses import dataclass


class ExportError(ValueError):
    """The model cannot be exported; the message names the coefficient (or the reason)."""


@dataclass(frozen=True)
class Exported:
    """One number that went out, and where it came from."""

    name: str
    value: float
    unit: str
    source: str  # the coefficient(s) it came from, e.g. "thrust_per_kg, mass"
    grade: str  # the worst grade among them (A, B, C, none); "n/a" for given values


@dataclass(frozen=True)
class Note:
    """A value that was assumed, or a quality the reader should know of."""

    what: str  # "mass", "per-axis damping", ...
    text: str  # one sentence: what was taken or lost, with its size
