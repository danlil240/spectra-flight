"""analyze_log and analyze: the whole engine on the synthetic log and on the public quad log."""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

from spectra_flight import __version__
from spectra_flight.engine import pipeline, segments, vehicle
from spectra_flight.engine.analyzers import ALL, required_topics
from spectra_flight.engine.analyzers.base import AnalysisContext, Analyzer, AnalyzerOutput
from spectra_flight.engine.pipeline import analyze, analyze_log
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import JOBS, LEVELS, Finding, read_derived, read_results
from spectra_flight.engine.signals import Signal
from tests.synth import quad_hover_log


@pytest.fixture(scope="module")
def synth_run():
    return analyze_log(quad_hover_log())


def test_results_carry_every_schema_field(synth_run):
    results, derived = synth_run
    assert results.engine_version == __version__
    assert results.vehicle["vehicle_class"] == "multicopter"
    assert results.log["duration_s"] == pytest.approx(120.0, abs=1.0)
    assert {"path", "duration_s", "start_time_utc"} <= set(results.log)
    assert results.findings and results.plots and results.measures and results.summary
    assert results.events
    assert all(isinstance(derived[k], Signal) for k in derived)
    starts = [s.t0 for s in results.segments]
    assert starts == sorted(starts)
    assert {"armed", "in_air", "mode"} <= {s.kind for s in results.segments}
    json.dumps(results.vehicle)  # plain Python


def test_ordering(synth_run):
    results, _ = synth_run
    times = [e["t"] for e in results.events]
    assert times == sorted(times)
    keys = [(JOBS.index(f.job), LEVELS.index(f.level), f.id) for f in results.findings]
    assert keys == sorted(keys)


def test_old_firmware_gets_a_warning():
    log = quad_hover_log()
    log.info = {**log.info, "ver_sw_release": str((1 << 24) | (13 << 16) | (5 << 8) | 255)}
    results, _ = analyze_log(log)
    found = {f.id: f for f in results.findings}["engine.firmware.unsupported"]
    assert found.level == "warning"
    assert "v1.13.5" in found.detail


def test_current_firmware_has_no_warning(synth_run):
    results, _ = synth_run
    assert "engine.firmware.unsupported" not in {f.id for f in results.findings}


def test_unparseable_firmware_has_no_warning():
    log = quad_hover_log()
    log.info = {**log.info, "ver_sw_release": "0", "ver_sw": "abcdef0123"}
    results, _ = analyze_log(log)
    assert "engine.firmware.unsupported" not in {f.id for f in results.findings}


def test_unknown_vehicle_gets_an_info_finding():
    log = quad_hover_log()
    for key in [k for k in log.topics if k[0] == "vehicle_status"]:
        del log.topics[key]
    log.params.pop("CA_AIRFRAME", None)
    log.params.pop("MAV_TYPE", None)
    results, _ = analyze_log(log)
    assert results.vehicle["vehicle_class"] == "unknown"
    found = {f.id: f for f in results.findings}["engine.vehicle.unknown"]
    assert found.level == "info"


def test_analyzer_subset(tmp_path, monkeypatch):
    kept = [a for a in ALL if a.job == "summary"]
    dropped = [a for a in ALL if a.job != "summary"]
    assert kept and dropped
    results, _ = analyze_log(quad_hover_log(), kept)
    assert not any(f.job in {a.job for a in dropped} for f in results.findings)
    assert not any(n["analyzer"] in {a.name for a in dropped} for n in results.not_applicable)

    src = tmp_path / "s.ulg"
    src.write_bytes(b"")
    monkeypatch.setattr(pipeline, "load_ulog", lambda p, topics=None: quad_hover_log())
    stages: list[str] = []
    analyze(src, analyzers=kept, progress=lambda s, f: stages.append(s))
    assert not set(stages) & {a.name for a in dropped}


def test_failing_stub_analyzer_is_reported():
    def run(ctx: AnalysisContext) -> AnalyzerOutput:
        return AnalyzerOutput(findings=[Finding("stub.f", "summary", "fail", "Stub failed")])

    stub = Analyzer("stub", "summary", ("*",), (), run)
    results, _ = analyze_log(quad_hover_log(), [stub])
    assert results.worst_level() == "fail"


def test_analyze_writes_files_and_reports_progress(tmp_path, monkeypatch):
    src = tmp_path / "flight.ulg"
    src.write_bytes(b"")
    seen_topics = []

    def fake_load(path, topics=None):
        seen_topics.append(set(topics))
        return replace(quad_hover_log(), path=Path(path))

    monkeypatch.setattr(pipeline, "load_ulog", fake_load)
    calls: list[tuple[str, float]] = []
    out = tmp_path / "out"
    out.mkdir()
    path = analyze(src, out, progress=lambda s, f: calls.append((s, f)))
    assert path == out / "flight.results.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    assert data["log"]["path"] == src.as_posix()
    assert data["derived_file"] and (out / data["derived_file"]).is_file()
    stages = [s for s, _ in calls]
    assert stages[:2] == ["load", "segment"] and stages[-1] == "write"
    assert {a.name for a in ALL} <= set(stages)
    fractions = [f for _, f in calls]
    assert fractions == sorted(fractions) and 0.0 <= fractions[0] and fractions[-1] <= 1.0
    assert seen_topics[0] == (
        required_topics(ALL) | vehicle.REQUIRED_TOPICS | segments.REQUIRED_TOPICS
    )


def test_analyze_defaults_to_the_log_folder(tmp_path, monkeypatch):
    src = tmp_path / "a.ulg"
    src.write_bytes(b"")
    monkeypatch.setattr(pipeline, "load_ulog", lambda p, topics=None: quad_hover_log())
    assert analyze(src) == tmp_path / "a.results.json"


@pytest.mark.reallog
def test_quad_log_end_to_end(quad_log_path, tmp_path):
    path = analyze(quad_log_path, tmp_path)
    results = read_results(path)
    derived = read_derived(path)
    assert (tmp_path / results.derived_file).is_file()
    assert results.vehicle["vehicle_class"] == "multicopter"
    assert all(math.isfinite(s.t0) and math.isfinite(s.t1) for s in results.segments)

    topics = required_topics(ALL) | vehicle.REQUIRED_TOPICS | segments.REQUIRED_TOPICS
    log = load_ulog(quad_log_path, topics)

    def resolves(ref: str) -> bool:
        if ref.startswith("derived:"):
            return ref in derived
        try:
            log.signal(ref)
        except KeyError:
            return False
        return True

    plots = {p.id: p for p in results.plots}
    for finding in results.findings:
        assert all(resolves(r) for r in finding.signals), finding.id
        assert finding.plot is None or finding.plot in plots
    for plot in plots.values():
        for panel in plot.panels:
            assert all(resolves(r) for r in panel.signals), plot.id
