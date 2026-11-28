"""End-to-end crash investigation tests: pipeline integration, public logs, and SITL logs."""

from __future__ import annotations

import os
from pathlib import Path

import pytest

from spectra_flight.engine.analyzers import ALL, crash
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import read_results, write_results
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEG_TOPICS
from spectra_flight.engine.topic_map import topics_for
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEH_TOPICS
from tests.conftest import REPO_ROOT
from tests.engine.test_crash_model_gap import (
    _make_model_file,
    _quad_geom,
    _synth_motor_fault_log,
)
from tests.synth import quad_hover_log

_CRASH_TOPICS = topics_for(crash.CANONICALS) | SEG_TOPICS | VEH_TOPICS
_PUBLIC_DIR = Path(os.environ.get("SPECTRA_FLIGHT_TEST_LOGS", REPO_ROOT / "spike" / "logs"))
_SITL_DIR = Path(os.environ.get("SPECTRA_FLIGHT_SITL_LOGS", REPO_ROOT / "spike" / "sitl-logs"))


def test_crash_analyzer_registered_in_all():
    assert crash.ANALYZER in ALL


def test_clean_flight_through_full_pipeline_produces_pass_only():
    results, _ = analyze_log(quad_hover_log(), [crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["detected"] is False
    assert results.measures["crash.incident"] == 0.0
    crash_findings = [f for f in results.findings if f.job == "crash"]
    assert len(crash_findings) == 1
    assert crash_findings[0].id == "crash.status"
    assert crash_findings[0].level == "pass"


def test_motor_failure_end_to_end_with_model_and_round_trip(tmp_path):
    geom = _quad_geom()
    model = _make_model_file(geom)
    log = _synth_motor_fault_log(geom, fault_rotor_0based=1, fault_factor=0.0, t_fail=25.0)
    results, derived = analyze_log(log, [crash.ANALYZER], model=model)

    assert results.crash is not None and results.crash["detected"] is True
    assert results.crash["severity"] == "crash"
    assert results.measures["crash.incident"] == 2.0
    assert results.crash["suspects"][0]["key"] == "motor_failure"
    assert results.crash["suspects"][0]["status"] == "strong"
    assert results.crash["model_gap"]["best_rotor"] == 2
    assert "crash.model.x.counterfactual" in derived

    out_path = tmp_path / "crash.results.json"
    write_results(results, out_path, derived)
    back = read_results(out_path)
    assert back.crash == results.crash


@pytest.mark.reallog
@pytest.mark.parametrize("prefix", [
    "0e913883", "34d336ff", "47d788e6", "5bb11f24", "bf15f2d3", "e8a25ffb", "fe53b4ce",
])
def test_normal_public_logs_produce_no_false_crash_alarm(prefix):
    """All 7 public PX4 logs are non-crashing flights (several use kill-switch to disarm on
    touchdown, and 47d788e6 had a real RTL failsafe that landed safely)."""
    matches = sorted(_PUBLIC_DIR.glob(f"{prefix}*.ulg"))
    if not matches:
        pytest.skip(f"public log {prefix} not present")
    log = load_ulog(matches[0], _CRASH_TOPICS)
    results, _ = analyze_log(log, [crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["severity"] != "crash", (
        prefix, results.crash["triggers"], results.crash["suspects"][:3]
    )


@pytest.mark.reallog
def test_public_47d788e6_detects_real_rtl_failsafe_as_incident():
    matches = sorted(_PUBLIC_DIR.glob("47d788e6*.ulg"))
    if not matches:
        pytest.skip("public log 47d788e6 not present")
    log = load_ulog(matches[0], _CRASH_TOPICS)
    results, _ = analyze_log(log, [crash.ANALYZER])
    assert results.crash is not None and results.crash["detected"] is True
    assert results.crash["severity"] == "incident"
    assert [tr["kind"] for tr in results.crash["triggers"]] == ["failsafe"]


@pytest.mark.sitllog
@pytest.mark.parametrize("run_name", ["stock-1", "bad_rate_gain", "gz-stock-1", "gz-model-step"])
def test_healthy_sitl_logs_produce_no_false_crash_alarm(run_name):
    path = _SITL_DIR / run_name / "flight.ulg"
    if not path.is_file():
        pytest.skip(f"SITL log {run_name} not present")
    log = load_ulog(path, _CRASH_TOPICS)
    results, _ = analyze_log(log, [crash.ANALYZER])
    assert results.crash is not None
    assert results.crash["detected"] is False, (
        run_name, results.crash["triggers"], results.crash["suspects"][:3]
    )
