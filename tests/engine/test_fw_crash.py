"""Tests for fixed-wing crash investigation: stall, pitot failure, causality, clean flights."""

from __future__ import annotations

import numpy as np
import pytest

from spectra_flight.engine.analyzers import crash
from spectra_flight.engine.pipeline import analyze_log
from tests.synth_fw import fixed_wing_flight_log


def test_clean_fixed_wing_flight_has_no_crash():
    results, _ = analyze_log(fixed_wing_flight_log(), [crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["detected"] is False
    assert results.measures["crash.incident"] == 0.0


def test_fixed_wing_stall_ranks_stall_airspeed_first_and_backtracks():
    # Stall starts at 60.0 s (airspeed falls from 18 m/s at -4 m/s^2 -> < 10 m/s by 62.0 s),
    # while attitude failure detector trips at 61.5 s (or later if pitch/roll diverges).
    log = fixed_wing_flight_log(stall_at_s=60.0, include_glides=False, end_in_air=True)
    # Trigger attitude failure slightly after airspeed passes below FW_AIRSPD_STALL (62.0 s)
    t10 = log.topics[("vehicle_status", 0)]["timestamp"]
    log.topics[("vehicle_status", 0)]["failure_detector_status"] = (
        np.where(t10 >= 63.0, 1, 0).astype(np.uint16)
    )
    results, _ = analyze_log(log, [crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["detected"] is True
    assert results.crash["severity"] == "crash"
    assert results.crash["t_onset"] == pytest.approx(62.0, abs=0.4)
    assert results.crash["suspects"][0]["key"] == "stall_airspeed"
    assert results.crash["suspects"][0]["status"] == "strong"


def test_fixed_wing_pitot_failure_ranks_stall_airspeed_first():
    log = fixed_wing_flight_log(pitot_fail_s=55.0, include_glides=False, end_in_air=True)
    results, _ = analyze_log(log, [crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["detected"] is True
    top = results.crash["suspects"][0]
    assert top["key"] == "stall_airspeed"
    assert top["status"] == "strong"
    assert "sensor" in top["summary"].lower() or "pitot" in top["summary"].lower()


def test_post_impact_airspeed_drop_downgrades_to_secondary():
    """If a fixed-wing crashes from battery failure at 60 s and airspeed only drops below stall
    after impact at 62 s, stall_airspeed must downgrade to secondary (after_onset)."""
    log = fixed_wing_flight_log(include_glides=False, end_in_air=True)
    t10 = log.topics[("vehicle_status", 0)]["timestamp"]
    log.topics[("vehicle_status", 0)]["failure_detector_status"] = (
        np.where(t10 >= 60.0, 1, 0).astype(np.uint16)
    )
    t_b = log.topics[("battery_status", 0)]["timestamp"]
    v = log.topics[("battery_status", 0)]["voltage_v"].copy()
    v[t_b >= 58.0] = 10.5
    log.topics[("battery_status", 0)]["voltage_v"] = v
    log.topics[("battery_status", 0)]["warning"] = np.where(t_b >= 58.5, 2, 0).astype(np.uint8)

    # Airspeed drops only at 61.5 s (+1.5 s after onset)
    t_a = log.topics[("airspeed_validated", 0)]["timestamp"]
    tas = log.topics[("airspeed_validated", 0)]["true_airspeed_m_s"].copy()
    tas[t_a >= 61.5] = 4.0
    log.topics[("airspeed_validated", 0)]["true_airspeed_m_s"] = tas

    results, _ = analyze_log(log, [crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["suspects"][0]["key"] == "battery_sag"
    by_key = {s["key"]: s for s in results.crash["suspects"]}
    assert by_key["stall_airspeed"]["status"] == "secondary"
    assert by_key["stall_airspeed"]["timing"] == "after_onset"
