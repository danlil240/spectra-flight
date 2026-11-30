"""Tests for the standalone offline HTML report generator (engine/report.py & CLI `report`)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from spectra_flight import cli
from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers import ALL, summary
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.report import (
    ReportError,
    _decimate,
    default_report_path,
    render_html,
    write_html_report,
)
from spectra_flight.engine.results import (
    Finding,
    PlotPanel,
    PlotSpec,
    Results,
    Segment,
    write_results,
)
from spectra_flight.engine.signals import Signal
from tests.synth import quad_hover_log


def test_default_report_path():
    assert default_report_path("a/b/flight.results.json") == Path("a/b/flight.html")
    assert default_report_path("a/b/custom.json") == Path("a/b/custom.html")


def test_decimate_preserves_peaks_and_troughs():
    n = 5000
    x = np.linspace(0.0, 50.0, n)
    y = np.zeros(n)
    y[1234] = 99.5
    y[3456] = -77.25
    dx, dy = _decimate(x, y, max_points=200)
    assert len(dx) <= 200
    assert float(np.max(dy)) == pytest.approx(99.5)
    assert float(np.min(dy)) == pytest.approx(-77.25)
    # Preserves ascending time order
    assert np.all(np.diff(dx) >= 0.0)


def test_render_html_from_synthetic_flight_with_raw_and_derived_plots():
    log = quad_hover_log()
    results, derived = analyze_log(log, [summary.ANALYZER])
    # Add a synthetic plot covering all 4 PANEL_X types + derived & raw signals
    t = np.linspace(0.0, 10.0, 50)
    derived_extra = {
        **derived,
        "derived:test.lag": Signal("derived:test.lag", np.linspace(0.0, 1.0, 20), np.sin(t[:20])),
        "derived:test.freq": Signal("derived:test.freq", np.linspace(1.0, 50.0, 20), np.ones(20)),
        "derived:test.air": Signal("derived:test.air", np.linspace(0.0, 12.0, 20), t[:20] ** 2),
    }
    results.plots.append(
        PlotSpec(
            id="test.multi",
            job="drag",
            title="Multi-axis check",
            panels=[
                PlotPanel(
                    "roll rate [rad/s]", ["vehicle_angular_velocity.xyz[0]"], ["rate"], "time"
                ),
                PlotPanel("step", ["derived:test.lag"], ["resp"], "lag"),
                PlotPanel("psd", ["derived:test.freq"], ["gyro"], "frequency"),
                PlotPanel("power [W]", ["derived:test.air"], ["power"], "airspeed"),
            ],
            window=(2.0, 8.0),
        )
    )
    results.proposals = {"EKF2_MCOEF": 0.15, "EKF2_DRAG_CTRL": 1.0}
    results.proposal_notes = ["From synthetic drag test."]
    results.crash = {
        "detected": True,
        "severity": "crash",
        "t_onset": 42.1,
        "t_event": 43.0,
        "suspects": [{"id": "motor", "title": "Motor failure", "status": "likely", "score": 0.85,
                      "summary": "Motor 1 pinned while roll diverged"}],
    }
    results.model = {
        "thrust_per_kg": {"value": 10.2, "interval": [9.8, 10.6], "grade": "A",
                          "source": "identified", "unit": "m/s^2", "note": ""},
    }
    results.validation = {
        "scope": "held-out",
        "scope_note": "every 5th block",
        "axes": {"roll": {"grade": "A", "error": 0.42, "bias_pct": 1.2, "windows": 12, "note": ""}},
    }

    html_doc = render_html(results, derived_extra, log=log)
    assert html_doc.startswith("<!DOCTYPE html>")
    # Zero external CDN links
    assert "http://" not in html_doc and "https://" not in html_doc
    # Key sections present
    assert "Flight summary" in html_doc
    assert "Flight timeline" in html_doc
    assert "Proposed PX4 parameters" in html_doc
    assert "param set EKF2_MCOEF 0.15" in html_doc
    assert "Crash investigation" in html_doc and "Motor failure" in html_doc
    assert "Identified vehicle model" in html_doc and "thrust_per_kg" in html_doc
    assert "Hold-out validation" in html_doc
    # All 4 PANEL_X captions rendered in SVG
    for caption in ("time (s)", "lag (s)", "frequency (Hz)", "airspeed (m/s)"):
        assert caption in html_doc
    assert "<polyline" in html_doc


def test_render_html_escapes_untrusted_text_against_xss():
    evil = '<script>alert("xss")</script>'
    res = Results(
        log={"path": f"/tmp/{evil}.ulg", "duration_s": 10.0, "start_time_utc": None},
        vehicle={"vehicle_class": "multicopter"},
        segments=[Segment("mode", evil, 0.0, 10.0)],
        findings=[Finding("f.1", "summary", "fail", evil, evil)],
        plots=[],
        measures={},
        summary={"k": {"label": evil, "value": evil, "unit": ""}},
        not_applicable=[{"analyzer": evil, "reason": evil}],
        events=[{"t": 1.0, "kind": "message", "text": evil}],
    )
    html_doc = render_html(res)
    assert '<script>alert("xss")</script>' not in html_doc
    assert "&lt;script&gt;alert(&quot;xss&quot;)&lt;/script&gt;" in html_doc


def test_write_html_report_derived_only_without_ulg_on_disk(tmp_path: Path):
    log = quad_hover_log()
    results, derived = analyze_log(log, [summary.ANALYZER])
    results.log["path"] = str(tmp_path / "missing_log.ulg")
    results.plots.append(
        PlotSpec(
            id="raw.only",
            job="summary",
            title="Raw signal panel",
            panels=[PlotPanel("rate", ["vehicle_angular_velocity.xyz[0]"], ["p"], "time")],
        )
    )
    rpath = tmp_path / "flight.results.json"
    write_results(results, rpath, derived)
    out_html = write_html_report(rpath)
    assert out_html == tmp_path / "flight.html"
    assert out_html.exists()
    content = out_html.read_text(encoding="utf-8")
    assert "re-run with --log FILE.ulg" in content


def test_report_errors_on_missing_or_corrupt_files(tmp_path: Path):
    with pytest.raises(ReportError, match="not found"):
        write_html_report(tmp_path / "nope.results.json")
    bad = tmp_path / "bad.results.json"
    bad.write_text("{not valid json", encoding="utf-8")
    with pytest.raises(ReportError, match="cannot read results file"):
        write_html_report(bad)


def test_cli_report_and_analyze_html(monkeypatch, tmp_path: Path, capsys):
    log = quad_hover_log()
    ulg = tmp_path / "hover.ulg"
    ulg.write_bytes(b"fake-ulog")
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)
    monkeypatch.setattr(cli, "ALL", [summary.ANALYZER])
    monkeypatch.setattr("spectra_flight.engine.report.load_ulog", lambda path, topics=None: log)

    # 1. analyze --html creates both .results.json and .html in one pass
    code = cli.main(["analyze", str(ulg), "--out", str(tmp_path), "--html"])
    assert code == 0
    out_text = capsys.readouterr().out
    assert (tmp_path / "hover.results.json").exists()
    assert (tmp_path / "hover.html").exists()
    assert "HTML report:" in out_text

    # 2. standalone `report` with custom --out, --no-plots, --quiet
    custom = tmp_path / "summary_only.html"
    code = cli.main([
        "report", str(tmp_path / "hover.results.json"),
        "--out", str(custom), "--no-plots", "--quiet",
    ])
    assert code == 0
    assert capsys.readouterr().out.strip() == str(custom)
    text = custom.read_text(encoding="utf-8")
    assert "Evidence plots" not in text

    # 3. missing file returns exit code 2
    assert cli.main(["report", str(tmp_path / "missing.results.json")]) == 2
    assert ALL  # keep import clean
