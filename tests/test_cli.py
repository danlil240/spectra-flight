"""The spectra-flight command through main(argv)."""

from __future__ import annotations

import io
import json
from dataclasses import replace
from pathlib import Path

import pytest

from spectra_flight import __version__, cli
from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers.base import Analyzer, AnalyzerOutput
from spectra_flight.engine.results import Finding
from tests.synth import quad_hover_log


@pytest.fixture
def log_file(tmp_path, monkeypatch):
    src = tmp_path / "flight.ulg"
    src.write_bytes(b"")
    monkeypatch.setattr(
        pipeline, "load_ulog", lambda p, topics=None: replace(quad_hover_log(), path=Path(p))
    )
    return src


def _stub(level: str, title: str) -> Analyzer:
    def run(ctx):
        return AnalyzerOutput(findings=[Finding("stub.f", "summary", level, title)])

    return Analyzer("stub", "summary", ("*",), (), run)


def test_analyze_prints_a_table_and_exits_0(log_file, tmp_path, capsys):
    out = tmp_path / "out"
    out.mkdir()
    assert cli.main(["analyze", str(log_file), "--out", str(out)]) == 0
    text = capsys.readouterr().out
    assert text.isascii()
    assert "summary" in text.lower() and "flight.results.json" in text
    assert (out / "flight.results.json").is_file()


def test_numbers_in_the_table_never_use_an_exponent(log_file, monkeypatch, capsys):
    def run(ctx):
        return AnalyzerOutput(
            findings=[Finding("stub.f", "summary", "info", "Charge", value=10675.4, unit="mAh")],
            summary={"c": {"label": "Charge", "value": 10675.4, "unit": "mAh"}},
        )

    monkeypatch.setattr(cli, "ALL", [Analyzer("stub", "summary", ("*",), (), run)])
    assert cli.main(["analyze", str(log_file)]) == 0
    text = capsys.readouterr().out
    assert text.count("10675 mAh") == 2 and "e+04" not in text


def test_quiet_prints_only_the_path(log_file, tmp_path, capsys):
    assert cli.main(["analyze", str(log_file), "--quiet"]) == 0
    lines = capsys.readouterr().out.strip().splitlines()
    assert lines == [str(tmp_path / "flight.results.json")]


def test_a_failing_finding_exits_1(log_file, monkeypatch, capsys):
    monkeypatch.setattr(cli, "ALL", [_stub("fail", "Stub failed")])
    assert cli.main(["analyze", str(log_file)]) == 1
    assert "Stub failed" in capsys.readouterr().out


@pytest.mark.parametrize("encoding", ["ascii", "cp1252"])
def test_write_replaces_characters_the_stream_cannot_encode(encoding):
    stream = io.TextIOWrapper(io.BytesIO(), encoding=encoding)
    cli._write("Gyro " + chr(0x2014) + chr(0x5E9) + " ok", stream)
    stream.flush()
    out = stream.buffer.getvalue().decode(encoding)
    assert "Gyro" in out and "?" in out and out.endswith(chr(10))


def _explode(*args, **kwargs):
    raise RuntimeError("boom")


def test_internal_error_exits_3(log_file, monkeypatch, capsys):
    monkeypatch.setattr(pipeline, "run_analyzers", _explode)
    assert cli.main(["analyze", str(log_file)]) == 3
    assert "internal error: RuntimeError: boom" in capsys.readouterr().err


def test_internal_error_in_progress_mode_has_no_done_line(log_file, monkeypatch, capsys):
    monkeypatch.setattr(pipeline, "run_analyzers", _explode)
    assert cli.main(["analyze", str(log_file), "--progress-json"]) == 3
    captured = capsys.readouterr()
    objs = [json.loads(line) for line in captured.out.splitlines()]
    assert objs and all("stage" in o for o in objs)
    assert "internal error: RuntimeError: boom" in captured.err


def test_missing_file_exits_2(tmp_path, capsys):
    assert cli.main(["analyze", str(tmp_path / "nope.ulg")]) == 2
    captured = capsys.readouterr()
    assert captured.out == "" and "nope.ulg" in captured.err


def test_unreadable_log_exits_2(tmp_path, capsys):
    bad = tmp_path / "bad.ulg"
    bad.write_bytes(b"this is not a ulog")
    assert cli.main(["analyze", str(bad)]) == 2
    assert capsys.readouterr().err


def test_progress_json_is_only_json_lines(log_file, tmp_path, capsys):
    assert cli.main(["analyze", str(log_file), "--progress-json"]) == 0
    objs = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert all("stage" in o and "fraction" in o for o in objs[:-1])
    assert objs[-1] == {"done": str(tmp_path / "flight.results.json")}
    assert any(o.get("stage") == "write" for o in objs)


def test_version(capsys):
    with pytest.raises(SystemExit) as exc:
        cli.main(["--version"])
    assert exc.value.code == 0
    assert __version__ in capsys.readouterr().out


def test_no_arguments_is_a_usage_error(capsys):
    with pytest.raises(SystemExit) as exc:
        cli.main([])
    assert exc.value.code == 2
