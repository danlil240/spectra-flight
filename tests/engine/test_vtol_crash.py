"""VTOL crash investigation tests: tailsitter tilt guard, transition failure, cruise stall."""

from __future__ import annotations

import pytest

from spectra_flight.engine.analyzers import crash
from spectra_flight.engine.pipeline import analyze_log
from tests.synth_vtol import vtol_flight_log


@pytest.mark.parametrize("vtol_type", ["standard", "tiltrotor", "tailsitter"])
def test_healthy_vtol_flights_have_no_crash(vtol_type):
    results, _ = analyze_log(vtol_flight_log(vtol_type=vtol_type), analyzers=[crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["detected"] is False
    assert results.measures["crash.incident"] == 0.0


def test_vtol_transition_failure_ranks_transition_suspect():
    log = vtol_flight_log(vtol_type="standard", transition_crash=True, end_in_air=True)
    results, _ = analyze_log(log, analyzers=[crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["detected"] is True
    suspects = {s["key"]: s for s in results.crash["suspects"]}
    assert suspects["vtol_transition_failure"]["status"] == "strong"
    assert suspects["vtol_transition_failure"]["rank"] <= 2
    assert any(
        "VTOL phase changed" in e["text"] or "VTOL fixed-wing" in e["text"]
        for e in results.crash["timeline"]
    )


def test_vtol_cruise_stall_ranks_stall_airspeed():
    log = vtol_flight_log(vtol_type="tailsitter", cruise_stall_at_s=62.0)
    results, _ = analyze_log(log, analyzers=[crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["detected"] is True
    suspects = {s["key"]: s for s in results.crash["suspects"]}
    assert suspects["stall_airspeed"]["status"] == "strong"
    assert suspects["stall_airspeed"]["rank"] == 1


def test_vtol_hover_motor_failure_does_not_blame_stall():
    log = vtol_flight_log(vtol_type="standard", hover_motor_fail_at_s=25.0)
    results, _ = analyze_log(log, analyzers=[crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["detected"] is True
    suspects = {s["key"]: s for s in results.crash["suspects"]}
    assert suspects["motor_failure"]["status"] == "strong"
    assert suspects["stall_airspeed"]["status"] == "ruled_out"
