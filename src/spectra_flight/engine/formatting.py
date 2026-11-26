"""Number and value text shared by the command line and the app (pure Python, no Qt).

Both front ends show the same numbers the same way: about four significant digits and never an
exponent for magnitudes below 1e9.
"""

from __future__ import annotations

import math

from .results import Finding

_SIGNIFICANT = 4
_EXPONENT_ABOVE = 1e9  # at or above this, and below _TINY, the compact exponent form is used
_TINY = 1e-6


def format_number(value: float | None) -> str:
    """Text for a number; "" for None, NaN and infinity (the results file stores them as null)."""
    if value is None or not math.isfinite(value):
        return ""
    value = float(value)
    if value == 0.0:
        return "0"
    magnitude = abs(value)
    if magnitude >= _EXPONENT_ABOVE or magnitude < _TINY:
        return f"{value:.{_SIGNIFICANT}g}"
    decimals = max(0, _SIGNIFICANT - 1 - math.floor(math.log10(magnitude)))
    text = f"{value:.{decimals}f}"
    if "." in text:
        text = text.rstrip("0").rstrip(".")
    return "0" if text == "-0" else text


def text6(value: float) -> str:
    """A number at 6 significant figures as text, for the files the engine writes; never "-0".
    Raises ValueError for a number that is not finite."""
    if not math.isfinite(value):
        raise ValueError(f"{value} is not a finite number")
    text = f"{value:.6g}"
    return "0" if float(text) == 0.0 else text


def sig6(value: float) -> float:
    """A number at 6 significant figures; never -0. Raises ValueError for a number that is not
    finite."""
    return float(text6(value))


def format_scalar(value: float | str) -> str:
    """A summary value: strings as they are, numbers through format_number."""
    return value if isinstance(value, str) else format_number(value)


def entry_text(entry: dict) -> str:
    """A summary entry ({"label", "value", "unit"}) as "value unit"."""
    return f"{format_scalar(entry['value'])} {entry.get('unit', '')}".strip()


def value_text(finding: Finding) -> str:
    """The measured value with its unit; "" when the finding has none."""
    if finding.value is None:
        return ""
    return f"{format_number(finding.value)} {finding.unit}".strip()


def limit_text(finding: Finding) -> str:
    """The limit with its direction ("<= " for a maximum, ">= " for a minimum) and unit."""
    if finding.limit is None:
        return ""
    sign = {"max": "<= ", "min": ">= "}.get(finding.limit_kind or "", "")
    return f"{sign}{format_number(finding.limit)} {finding.unit}".strip()
