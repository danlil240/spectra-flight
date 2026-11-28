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
    for field in ("true_airspeed_m_s", "indicated_airspeed_m_s", "calibrated_airspeed_m_s"):
        arr = log.topics[("airspeed_validated", 0)][field].copy()
        arr[t_a >= 61.5] = 4.0
        log.topics[("airspeed_validated", 0)][field] = arr

    results, _ = analyze_log(log, [crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["suspects"][0]["key"] == "battery_sag"
    by_key = {s["key"]: s for s in results.crash["suspects"]}
    assert by_key["stall_airspeed"]["status"] == "secondary"
    assert by_key["stall_airspeed"]["timing"] == "after_onset"


def test_px4_v114_selected_airspeed_index_pitot_failure_does_not_claim_stall():
    """PX4 v1.14 logs selected_airspeed_index; pitot failure with NaN/0 airspeed must rank
    stall_airspeed #1 as a pitot/sensor fault without appending a false aerodynamic stall."""
    log = fixed_wing_flight_log(
        pitot_fail_s=55.0, v114_airspeed_idx=True, include_glides=False, end_in_air=True,
    )
    # Inject NaNs after failure (as real PX4 airspeed_validated does when invalid)
    ta = log.topics[("airspeed_validated", 0)]["timestamp"]
    for f in ("true_airspeed_m_s", "indicated_airspeed_m_s", "calibrated_airspeed_m_s"):
        arr = log.topics[("airspeed_validated", 0)][f].copy()
        arr[ta >= 55.5] = np.nan
        log.topics[("airspeed_validated", 0)][f] = arr

    results, _ = analyze_log(log, [crash.ANALYZER])
    assert results.crash is not None
    top = results.crash["suspects"][0]
    assert top["key"] == "stall_airspeed"
    assert top["status"] == "strong"
    assert "stall threshold" not in top["summary"].lower()
    assert "nan" not in top["summary"].lower()


def test_high_altitude_stall_detected_using_cas_not_tas():
    """At rho = 0.80 kg/m^3, TAS = 11.2 m/s (> FW_AIRSPD_STALL = 10.0) is CAS = 9.0 m/s (< 10.0);
    crash investigation must catch the stall via CAS."""
    log = fixed_wing_flight_log(rho=0.80, include_glides=False, end_in_air=True)
    ta = log.topics[("airspeed_validated", 0)]["timestamp"]
    # Hold TAS at 11.2 m/s (CAS ~9.05 m/s) starting at 60 s, then failure detector at 61.5 s
    v_tas = log.topics[("airspeed_validated", 0)]["true_airspeed_m_s"].copy()
    v_cas = log.topics[("airspeed_validated", 0)]["calibrated_airspeed_m_s"].copy()
    v_ias = log.topics[("airspeed_validated", 0)]["indicated_airspeed_m_s"].copy()
    v_tas[ta >= 60.0] = 11.2
    v_cas[ta >= 60.0] = 11.2 * np.sqrt(0.80 / 1.225)
    v_ias[ta >= 60.0] = 11.2 * np.sqrt(0.80 / 1.225)
    log.topics[("airspeed_validated", 0)]["true_airspeed_m_s"] = v_tas
    log.topics[("airspeed_validated", 0)]["calibrated_airspeed_m_s"] = v_cas
    log.topics[("airspeed_validated", 0)]["indicated_airspeed_m_s"] = v_ias
    t10 = log.topics[("vehicle_status", 0)]["timestamp"]
    log.topics[("vehicle_status", 0)]["failure_detector_status"] = (
        np.where(t10 >= 61.5, 1, 0).astype(np.uint16)
    )

    results, _ = analyze_log(log, [crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["suspects"][0]["key"] == "stall_airspeed"
    assert results.crash["suspects"][0]["status"] == "strong"
    assert results.crash["t_onset"] == pytest.approx(60.0, abs=0.4)
