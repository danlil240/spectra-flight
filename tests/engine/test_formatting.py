import math

import pytest

from spectra_flight.engine.formatting import (
    entry_text,
    format_number,
    format_scalar,
    limit_text,
    value_text,
)
from spectra_flight.engine.results import Finding


@pytest.mark.parametrize(
    ("value", "text"),
    [
        (10675.4, "10675"),
        (0.043421, "0.04342"),
        (34.049, "34.05"),
        (1286.0, "1286"),
        (0, "0"),
        (0.0, "0"),
        (-0.0, "0"),
        (7, "7"),
        (30.0, "30"),
        (0.5, "0.5"),
        (-2.3456, "-2.346"),
        (9.9996, "10"),
        (123456.7, "123457"),
        (999999999.0, "999999999"),
        (5e9, "5e+09"),
        (None, ""),
        (math.nan, ""),
        (math.inf, ""),
    ],
)
def test_format_number(value, text):
    assert format_number(value) == text


def test_no_exponent_below_a_billion():
    for value in (1.068e4, 1e-5, 12345678.9, 0.000123456):
        assert "e" not in format_number(value)


def test_scalars_values_and_limits():
    assert format_scalar("multicopter") == "multicopter"
    assert format_scalar(4001) == "4001"
    assert entry_text({"label": "x", "value": 10675.4, "unit": "mAh"}) == "10675 mAh"
    assert entry_text({"label": "x", "value": "v1.16"}) == "v1.16"
    f = Finding(
        "a", "summary", "info", "t", value=34.049, unit="m/s^2", limit=30.0, limit_kind="max"
    )
    assert value_text(f) == "34.05 m/s^2"
    assert limit_text(f) == "<= 30 m/s^2"
    assert limit_text(Finding("a", "summary", "info", "t", limit=3.0, limit_kind="min")) == ">= 3"
    assert value_text(Finding("a", "summary", "info", "t")) == ""
    assert limit_text(Finding("a", "summary", "info", "t")) == ""


def test_six_figures():
    from spectra_flight.engine.formatting import sig6, text6

    assert text6(-0.0000001e-3) == "-1e-10"
    assert text6(-0.0) == "0"
    assert text6(1234567.0) == "1.23457e+06"
    assert text6(0.1 + 0.2) == "0.3"
    assert sig6(1234567.0) == 1234570.0
    assert sig6(-0.0) == 0.0 and str(sig6(-0.0)) == "0.0"
    assert str(sig6(-1e-9 * 0.0)) == "0.0"
    for bad in (float("nan"), float("inf"), -float("inf")):
        with pytest.raises(ValueError):
            text6(bad)
        with pytest.raises(ValueError):
            sig6(bad)
