"""Tests for general two-log comparison (engine/diff.py & CLI `diff`)."""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

from spectra_flight import cli
from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers import summary
from spectra_flight.engine.checks import load_checks
from spectra_flight.engine.diff import (
    DIFF_FORMAT,
    DIFF_VERSION,
    DiffError,
    diff_files,
    diff_params,
    diff_results,
    format_diff,
    render_diff_html,
    write_diff_html,
    write_diff_json,
)
from spectra_flight.engine.results import Finding, Results, write_results
from tests.synth import quad_hover_log


def _results(
    path: str,
    measures: dict[str, float],
    check_rows: list[dict],
    findings: list[Finding] | None = None,
) -> Results:
    return Results(
        log={"path": path, "duration_s": 60.0, "start_time_utc": None},
        vehicle={"vehicle_class": "multicopter"},
        segments=[],
        findings=findings or [],
        plots=[],
        measures=measures,
        summary={},
        not_applicable=[],
        checks={"file": "checks.yaml", "vehicle": "quad", "results": check_rows},
    )


def test_diff_params_handles_changed_added_removed_and_float32_noise():
    base = {"MC_ROLLRATE_P": 0.15, "MC_PITCHRATE_P": 0.15, "OLD_PARAM": 1.0}
    cand = {"MC_ROLLRATE_P": 0.18, "MC_PITCHRATE_P": 0.15 + 1e-8, "NEW_PARAM": 2.5}
    out = diff_params(base, cand)
    by_name = {p.name: p for p in out}
    assert set(by_name) == {"MC_ROLLRATE_P", "OLD_PARAM", "NEW_PARAM"}
    assert by_name["MC_ROLLRATE_P"].delta == pytest.approx(0.03)
    assert by_name["OLD_PARAM"].candidate is None and by_name["OLD_PARAM"].delta is None
    assert by_name["NEW_PARAM"].baseline is None and by_name["NEW_PARAM"].candidate == 2.5


def test_diff_results_classifies_regressions_improvements_and_measures():
    base = _results(
        "flight_a.ulg",
        measures={"rate.roll.overshoot": 0.10, "drag.mcoef": 0.15, "zero.metric": 0.0},
        check_rows=[
            {"name": "Roll overshoot", "measure": "rate.roll.overshoot", "value": 0.10,
             "outcome": "pass"},
            {"name": "Pitch overshoot", "measure": "rate.pitch.overshoot", "value": 0.35,
             "outcome": "fail"},
            {"name": "Steady check", "measure": "drag.mcoef", "value": 0.15, "outcome": "pass"},
            {"name": "New check", "measure": "x", "value": None, "outcome": "not_measured"},
        ],
        findings=[
            Finding("f.roll", "tuning", "pass", "Roll", value=10.0, unit="%"),
            Finding("f.pitch", "tuning", "fail", "Pitch", value=35.0, unit="%"),
        ],
    )
    cand = _results(
        "flight_b.ulg",
        measures={"rate.roll.overshoot": 0.25, "drag.mcoef": 0.15, "zero.metric": 5.0},
        check_rows=[
            {"name": "Roll overshoot", "measure": "rate.roll.overshoot", "value": 0.25,
             "outcome": "fail"},
            {"name": "Pitch overshoot", "measure": "rate.pitch.overshoot", "value": 0.12,
             "outcome": "pass"},
            {"name": "Steady check", "measure": "drag.mcoef", "value": 0.15, "outcome": "pass"},
            {"name": "New check", "measure": "x", "value": 1.0, "outcome": "pass"},
        ],
        findings=[
            Finding("f.roll", "tuning", "fail", "Roll", value=25.0, unit="%"),
            Finding("f.pitch", "tuning", "pass", "Pitch", value=12.0, unit="%"),
        ],
    )
    d = diff_results(base, cand, baseline_params={"P": 1.0}, candidate_params={"P": 2.0})
    assert d.verdict == "regressed"
    assert d.regressed_count == 1
    assert d.improved_count == 1

    c_by = {c.name: c for c in d.checks}
    assert c_by["Roll overshoot"].status == "regressed"
    assert c_by["Roll overshoot"].delta == pytest.approx(0.15)
    assert c_by["Pitch overshoot"].status == "improved"
    assert c_by["Steady check"].status == "unchanged"
    assert c_by["New check"].status == "changed"

    m_by = {m.name: m for m in d.measures}
    assert m_by["rate.roll.overshoot"].pct_change == pytest.approx(150.0)
    assert m_by["zero.metric"].delta == pytest.approx(5.0)
    assert m_by["zero.metric"].pct_change is None  # zero baseline avoids division by zero

    f_by = {f.id: f for f in d.findings}
    assert f_by["f.roll"].status == "regressed"
    assert f_by["f.pitch"].status == "improved"

    text = "\n".join(format_diff(d, changed_only=True))
    assert "regressed" in text and "MC_ROLLRATE_P" not in text and "P" in text
    assert "Steady check" not in text


def test_diff_files_results_json_and_when_check_guard(tmp_path: Path):
    r1 = _results("a.ulg", {"rate.roll.overshoot": 0.10}, [])
    r2 = _results("b.ulg", {"rate.roll.overshoot": 0.30}, [])
    p1, p2 = tmp_path / "a.results.json", tmp_path / "b.results.json"
    write_results(r1, p1)
    write_results(r2, p2)

    c_file = tmp_path / "c.yaml"
    c_file.write_text(
        "defaults: replace\nchecks:\n"
        "  - name: Roll overshoot\n    measure: rate.roll.overshoot\n    max: 0.20\n",
        encoding="utf-8",
    )
    checks = load_checks(c_file)
    d = diff_files(p1, p2, checks=checks)
    assert d.verdict == "regressed" and d.regressed_count == 1

    w_file = tmp_path / "w.yaml"
    w_file.write_text(
        "defaults: replace\nchecks:\n"
        "  - name: Hover\n    measure: rate.roll.tracking_error_rms\n"
        "    when: mode == POSITION\n    max: 0.2\n",
        encoding="utf-8",
    )
    when_checks = load_checks(w_file)
    with pytest.raises(DiffError, match="when"):
        diff_files(p1, p2, checks=when_checks)


def test_diff_files_ulogs_captures_px4_param_changes(monkeypatch, tmp_path: Path):
    log_a = quad_hover_log()
    log_b = replace(log_a, params={**log_a.params, "MC_ROLLRATE_P": 0.22})
    a_path, b_path = tmp_path / "a.ulg", tmp_path / "b.ulg"
    a_path.write_bytes(b"a")
    b_path.write_bytes(b"b")
    monkeypatch.setattr(
        pipeline, "load_ulog", lambda path, topics=None: log_a if Path(path) == a_path else log_b
    )

    d = diff_files(a_path, b_path, analyzers=[summary.ANALYZER])
    assert len(d.params) == 1
    assert d.params[0].name == "MC_ROLLRATE_P"
    assert d.params[0].baseline == pytest.approx(0.15)
    assert d.params[0].candidate == pytest.approx(0.22)
    assert d.verdict == "unchanged"


def test_json_and_html_diff_outputs_and_xss_escaping(tmp_path: Path):
    evil = '<script>alert("x")</script>'
    base = _results(evil, {"rate.roll.overshoot": 0.1},
                    [{"name": evil, "measure": "rate.roll.overshoot", "value": 0.1,
                      "outcome": "pass"}])
    cand = _results("good.ulg", {"rate.roll.overshoot": 0.3},
                    [{"name": evil, "measure": "rate.roll.overshoot", "value": 0.3,
                      "outcome": "fail"}])
    d = diff_results(base, cand)

    jpath = write_diff_json(d, tmp_path / "diff.json")
    data = json.loads(jpath.read_text(encoding="utf-8"))
    assert data["format"] == DIFF_FORMAT and data["version"] == DIFF_VERSION
    assert data["verdict"] == "regressed" and data["regressed_count"] == 1

    hpath = write_diff_html(d, tmp_path / "diff.html")
    html_text = hpath.read_text(encoding="utf-8")
    assert html_text == render_diff_html(d)
    assert "http://" not in html_text and "https://" not in html_text
    assert evil not in html_text
    assert "&lt;script&gt;alert(&quot;x&quot;)&lt;/script&gt;" in html_text


def test_cli_diff_exit_codes_and_outputs(tmp_path: Path, capsys):
    r1 = _results("a.ulg", {"rate.roll.overshoot": 0.10},
                  [{"name": "Roll", "measure": "rate.roll.overshoot", "value": 0.10,
                    "outcome": "pass"}])
    r2 = _results("b.ulg", {"rate.roll.overshoot": 0.30},
                  [{"name": "Roll", "measure": "rate.roll.overshoot", "value": 0.30,
                    "outcome": "fail"}])
    p1, p2 = tmp_path / "a.results.json", tmp_path / "b.results.json"
    write_results(r1, p1)
    write_results(r2, p2)

    out_json = tmp_path / "d.json"
    out_html = tmp_path / "d.html"
    # Without --fail-on-regression -> exit 0
    code = cli.main(["diff", str(p1), str(p2), "--out", str(out_json), "--html", str(out_html)])
    assert code == 0
    stdout = capsys.readouterr().out
    assert "Verdict: regressed" in stdout
    assert out_json.exists() and out_html.exists()

    # With --fail-on-regression -> exit 1 on regression, exit 0 on improvement (p2 -> p1)
    assert cli.main(["diff", str(p1), str(p2), "--fail-on-regression", "--quiet"]) == 1
    assert capsys.readouterr().out.strip() == "regressed"
    assert cli.main(["diff", str(p2), str(p1), "--fail-on-regression", "--quiet"]) == 0
    assert capsys.readouterr().out.strip() == "improved"

    # Missing file -> exit 2
    assert cli.main(["diff", str(tmp_path / "missing.json"), str(p2)]) == 2
