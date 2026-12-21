"""The spectra-flight command through main(argv)."""

from __future__ import annotations

import functools
import io
import json
from dataclasses import replace
from pathlib import Path

import pytest

from spectra_flight import __version__, cli
from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers.base import Analyzer, AnalyzerOutput
from spectra_flight.engine.analyzers.model import build as model_build
from spectra_flight.engine.model_file import (
    Coefficient,
    ModelFile,
    file_sha256,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.results import Finding, read_results
from spectra_flight.engine.validation import read_validation
from tests.synth import model_flight_log, quad_hover_log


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


@pytest.mark.parametrize(("given", "fit"), [([], "accurate"), (["--fit", "accurate"], "accurate"),
                                            (["--fit", "fast"], "fast")])
def test_the_fit_choice_reaches_the_analyzers(log_file, monkeypatch, capsys, given, fit):
    seen = []

    def run(ctx):
        seen.append(ctx.fit)
        return AnalyzerOutput()

    monkeypatch.setattr(cli, "ALL", [Analyzer("stub", "summary", ("*",), (), run)])
    assert cli.main(["analyze", str(log_file), *given]) == 0
    assert seen == [fit]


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


# --- check files ------------------------------------------------------------------------------
EXAMPLE = Path(__file__).resolve().parent.parent / "examples" / "pipeline"


def _log_file(tmp_path, monkeypatch, **overrides):
    src = tmp_path / "flight.ulg"
    src.write_bytes(b"")
    monkeypatch.setattr(
        pipeline,
        "load_ulog",
        lambda p, topics=None: replace(quad_hover_log(**overrides), path=Path(p)),
    )
    return src


def _checks(tmp_path, text):
    path = tmp_path / "checks.yaml"
    path.write_text(text, encoding="utf-8")
    return path


def test_a_broken_check_of_level_fail_exits_1(log_file, tmp_path, capsys):
    checks = _checks(tmp_path, "checks:\n  - name: Tight overshoot\n"
                               "    measure: rate.roll.overshoot\n    max: 0.05\n")
    assert cli.main(["analyze", str(log_file), "--checks", str(checks)]) == 1
    text = capsys.readouterr().out
    row = next(line for line in text.splitlines() if "Roll rate step response" in line)
    assert row.split()[0] == "fail" and "<= 5 %" in row
    assert f"Checks ({checks})" in text and "1 failed" in text


def test_a_broken_check_of_level_warning_exits_0(log_file, tmp_path, capsys):
    checks = _checks(tmp_path, "checks:\n  - name: Tight overshoot\n"
                               "    measure: rate.roll.overshoot\n    max: 0.05\n"
                               "    level: warning\n")
    assert cli.main(["analyze", str(log_file), "--checks", str(checks)]) == 0
    assert "1 warnings, 0 failed" in capsys.readouterr().out


def test_without_a_check_file_the_built_in_checks_run(log_file, tmp_path, capsys):
    assert cli.main(["analyze", str(log_file)]) == 0
    text = capsys.readouterr().out
    assert "Checks (default)" in text and "0 failed" in text
    results = json.loads((tmp_path / "flight.results.json").read_text())
    assert results["checks"]["file"] == "default"
    assert len(results["checks"]["results"]) == 29


def test_a_check_no_finding_carries_is_listed_when_its_measure_is_missing(
    log_file, tmp_path, capsys
):
    checks = _checks(tmp_path, "vehicle: quad_x500\nchecks:\n  - name: North step\n"
                               "    measure: position.north.overshoot\n    max: 0.1\n")
    assert cli.main(["analyze", str(log_file), "--checks", str(checks)]) == 0
    text = capsys.readouterr().out
    assert "vehicle quad_x500" in text
    assert any(
        line.split()[:3] == ["not", "measured", "North"] for line in text.splitlines()
    )


def test_report_shows_the_selection(log_file, tmp_path, capsys):
    checks = _checks(tmp_path, "checks:\n  - name: Hover overshoot\n"
                               "    measure: rate.roll.overshoot\n    max: 0.05\n"
                               "    when: mode == POSITION\n"
                               "  - name: Offboard overshoot\n"
                               "    measure: rate.roll.overshoot\n    max: 1\n"
                               "    when: mode == OFFBOARD\n")
    assert cli.main(["analyze", str(log_file), "--checks", str(checks)]) == 1
    lines = capsys.readouterr().out.splitlines()
    hover = next(line for line in lines if "Hover overshoot" in line and " over " in line)
    assert hover.split()[0] == "fail"
    assert "rate.roll.overshoot" in hover
    assert hover.rstrip().endswith("over mode == POSITION (52 s)")
    offboard = next(line for line in lines if "Offboard overshoot" in line and " over " in line)
    assert offboard.split()[:2] == ["not", "measured"]
    assert offboard.rstrip().endswith("over mode == OFFBOARD (0 s)")
    table = next(line for line in lines if line.split()[1:3] == ["Hover", "overshoot"])
    assert table.split()[0] == "fail" and "<= 5 %" in table


@pytest.mark.parametrize("text", [
    "checks:\n  - name: A\n    measure: rate.roll.overshot\n    max: 1\n",
    "checks: [\n",
])
def test_an_invalid_check_file_exits_2_before_any_analysis(log_file, tmp_path, capsys, text):
    checks = _checks(tmp_path, text)
    assert cli.main(["analyze", str(log_file), "--checks", str(checks)]) == 2
    captured = capsys.readouterr()
    assert captured.out == "" and str(checks) in captured.err
    assert not (tmp_path / "flight.results.json").exists()


def test_a_missing_check_file_exits_2(log_file, tmp_path, capsys):
    assert cli.main(["analyze", str(log_file), "--checks", str(tmp_path / "no.yaml")]) == 2
    assert "cannot read the check file" in capsys.readouterr().err


def test_measures_lists_the_catalogue(capsys):
    assert cli.main(["measures"]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert lines[0].split() == ["measure", "unit", "job", "selection", "description"]
    row = next(line for line in lines if line.startswith("rate.roll.overshoot "))
    assert row.split()[1:3] == ["fraction", "tuning"]
    assert len(lines) == 1 + len(cli.catalogue())


def test_measures_lists_the_selection_kind(log_file, capsys):
    assert cli.main(["measures"]) == 0
    rows = {line.split()[0]: line.split() for line in capsys.readouterr().out.splitlines()}
    assert rows["rate.roll.overshoot"][3] == "mode"
    assert rows["commands.sent_count"][3] == "event"
    assert rows["summary.flight_time_s"][3] == "flight"
    assert rows["commands.position.horizontal_error_rms_m"][3] == "sample"
    assert cli.main(["measures", str(log_file)]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert lines[0].split()[:5] == ["measure", "unit", "job", "value", "selection"]
    row = next(line for line in lines if line.startswith("rate.roll.overshoot "))
    assert row.split()[4] == "mode"


def test_measures_on_a_log_adds_the_values(log_file, capsys):
    assert cli.main(["measures", str(log_file)]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert "value" in lines[0].split()
    row = next(line for line in lines if line.startswith("rate.roll.overshoot "))
    assert float(row.split()[3]) == pytest.approx(0.094, abs=0.01)
    missing = next(line for line in lines if line.startswith("position.north.overshoot "))
    assert "not measured" in missing


def test_measures_on_a_missing_log_exits_2(tmp_path, capsys):
    assert cli.main(["measures", str(tmp_path / "nope.ulg")]) == 2
    assert "nope.ulg" in capsys.readouterr().err


# --- the pipeline example ---------------------------------------------------------------------
def test_the_example_passes_a_flight_that_meets_its_limits(tmp_path, monkeypatch, capsys):
    log = _log_file(tmp_path, monkeypatch)
    assert cli.main(["analyze", str(log), "--checks", str(EXAMPLE / "checks.yaml")]) == 0
    assert "0 failed" in capsys.readouterr().out


def test_the_example_stops_a_flight_that_overshoots(tmp_path, monkeypatch, capsys):
    log = _log_file(tmp_path, monkeypatch, damping=0.2)
    assert cli.main(["analyze", str(log), "--checks", str(EXAMPLE / "checks.yaml")]) == 1
    text = capsys.readouterr().out
    assert "2 failed" in text
    row = next(line for line in text.splitlines() if "Roll rate step response" in line)
    assert row.split()[0] == "fail" and "<= 20 %" in row


def test_the_example_stops_a_flight_with_no_steps_on_a_checked_axis(tmp_path, monkeypatch):
    """`required: true`: a step response that was not measured must not pass."""
    log = _log_file(tmp_path, monkeypatch, flat_setpoint=True)
    assert cli.main(["analyze", str(log), "--checks", str(EXAMPLE / "checks.yaml")]) == 1


def test_the_example_script_passes_the_commands_exit_code_on():
    script = (EXAMPLE / "check_log.sh").read_text()
    assert script.rstrip().endswith('--checks "$here/checks.yaml" --out "$out"')
    assert "exit 0" not in script and "|| true" not in script


# --- vehicle data file ------------------------------------------------------------------------
def test_vehicle_file_errors_exit_2(log_file, tmp_path, capsys):
    bad = tmp_path / "vehicle.yaml"
    bad.write_text("mas_kg: 2\n", encoding="utf-8")
    assert cli.main(["analyze", str(log_file), "--vehicle", str(bad)]) == 2
    assert "mas_kg" in capsys.readouterr().err


def test_vehicle_block_in_results(log_file, tmp_path):
    vehicle = tmp_path / "vehicle.yaml"
    vehicle.write_text("vehicle: x\nmass_kg: 2.1\n", encoding="utf-8")
    assert cli.main(["analyze", str(log_file), "--quiet", "--vehicle", str(vehicle),
                     "--mass-kg", "1.7"]) == 0
    block = read_results(tmp_path / "flight.results.json").vehicle_file
    assert block["mass_kg"] == 1.7 and block["mass_source"] == "override"


def test_mass_alone_makes_a_vehicle_block(log_file, tmp_path):
    assert cli.main(["analyze", str(log_file), "--quiet", "--mass-kg", "1.2"]) == 0
    block = read_results(tmp_path / "flight.results.json").vehicle_file
    assert block["mass_kg"] == 1.2 and block["vehicle"] == ""


# --- proposed parameters ----------------------------------------------------------------------
def test_report_prints_param_set_lines(tmp_path, monkeypatch, capsys):
    from spectra_flight.engine.analyzers import drag
    from tests.synth import drag_flight_log

    src = tmp_path / "flight.ulg"
    src.write_bytes(b"")
    monkeypatch.setattr(
        pipeline, "load_ulog", lambda p, topics=None: replace(drag_flight_log(), path=Path(p))
    )
    monkeypatch.setattr(cli, "ALL", drag.ANALYZERS)
    assert cli.main(["analyze", str(src)]) == 0
    lines = capsys.readouterr().out.splitlines()
    # the grade and each note as a comment line, then the lines to paste as they are
    block = lines[lines.index("Proposed parameters") + 1:][:5]
    assert block == ["# From the drag fit, grade A.", "param set EKF2_BCOEF_X 40",
                     "param set EKF2_BCOEF_Y 50.1", "param set EKF2_MCOEF 0.15",
                     "param set EKF2_DRAG_CTRL 1"]
    results = read_results(tmp_path / "flight.results.json")
    assert results.proposals == {"EKF2_BCOEF_X": 40.0, "EKF2_BCOEF_Y": 50.1,
                                 "EKF2_MCOEF": 0.15, "EKF2_DRAG_CTRL": 1}
    assert results.proposal_notes == ["From the drag fit, grade A."]
    # no drag number without its grade: the fit's row shows the grade, every other value is
    # followed by it; the measures stay numbers
    table = lines[lines.index("Drag findings") + 2:]
    table = table[:table.index("")]
    fit_row = next(row for row in table if "Drag fit" in row)
    assert fit_row.split()[1:5] == ["Drag", "fit", "grade", "A"]
    assert all("(grade A)" in row for row in table
               if "kg/m²" in row or "1/s" in row or "%" in row)
    assert results.measures["drag.grade"] == 3


def test_proposal_notes_print_as_comments(tmp_path, monkeypatch, capsys):
    """An unresolved body drag is proposed at its upper limit: the note says so above the
    `param set` lines."""
    from spectra_flight.engine.analyzers import drag
    from tests.synth import drag_flight_log

    src = tmp_path / "flight.ulg"
    src.write_bytes(b"")
    log = drag_flight_log(bcoef=(1e9, 1e9))
    monkeypatch.setattr(pipeline, "load_ulog", lambda p, topics=None: replace(log, path=Path(p)))
    monkeypatch.setattr(cli, "ALL", drag.ANALYZERS)
    assert cli.main(["analyze", str(src)]) == 0
    lines = capsys.readouterr().out.splitlines()
    block = lines[lines.index("Proposed parameters") + 1:]
    comments = [line for line in block[:3] if line.startswith("# ")]
    assert comments[0].startswith("# From the drag fit, grade ")
    assert comments[1].startswith("# EKF2_BCOEF_X is its upper limit, 200: the body x drag was "
                                  "not resolved")
    assert comments[2].startswith("# EKF2_BCOEF_Y is its upper limit, 200")
    assert block[3:5] == ["param set EKF2_BCOEF_X 200", "param set EKF2_BCOEF_Y 200"]


def test_a_results_file_without_proposal_notes_reads(tmp_path, monkeypatch):
    from spectra_flight.engine.analyzers import drag
    from tests.synth import drag_flight_log

    src = tmp_path / "flight.ulg"
    src.write_bytes(b"")
    monkeypatch.setattr(
        pipeline, "load_ulog", lambda p, topics=None: replace(drag_flight_log(), path=Path(p))
    )
    monkeypatch.setattr(cli, "ALL", drag.ANALYZERS)
    assert cli.main(["analyze", str(src), "--quiet"]) == 0
    path = tmp_path / "flight.results.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    del data["proposal_notes"]
    path.write_text(json.dumps(data), encoding="utf-8")
    results = read_results(path)
    assert results.proposal_notes is None
    lines = cli.format_results(results, path)
    assert lines[lines.index("Proposed parameters") + 1] == "param set EKF2_BCOEF_X 40"


def test_no_proposals_no_block(log_file, tmp_path, capsys):
    assert cli.main(["analyze", str(log_file)]) == 0
    assert "Proposed parameters" not in capsys.readouterr().out
    assert read_results(tmp_path / "flight.results.json").proposals == {}


def test_a_results_file_without_proposals_reads(log_file, tmp_path):
    assert cli.main(["analyze", str(log_file), "--quiet"]) == 0
    path = tmp_path / "flight.results.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    del data["proposals"]
    path.write_text(json.dumps(data), encoding="utf-8")
    results = read_results(path)
    assert results.proposals is None
    assert not any("Proposed" in line for line in cli.format_results(results, path))


# --- spectra-flight model ---------------------------------------------------------------------
@functools.cache
def _model_log(name: str):
    if name == "fixed_wing":
        return quad_hover_log(vehicle_type=2)
    knobs = {"a": {}, "b": {"seed": 2}, "heavy": {"seed": 3, "t_max_n": 6.0}}[name]
    return model_flight_log(duration_s=150.0, **knobs)


@pytest.fixture
def model_logs(tmp_path, monkeypatch):
    """Placeholder files whose stem names the synthetic flight pipeline.load_ulog returns."""
    monkeypatch.setattr(pipeline, "load_ulog", lambda p, topics=None: replace(
        _model_log(Path(p).stem), path=Path(p)))

    def make(*names: str) -> list[str]:
        paths = []
        for name in names:
            path = tmp_path / f"{name}.ulg"
            path.write_bytes(name.encode())
            paths.append(str(path))
        return paths

    return make


def test_model_writes_the_file_and_exits_0(model_logs, tmp_path, capsys):
    out = tmp_path / "models" / "quad.model.yaml"
    assert cli.main(["model", *model_logs("a", "b"), "--out", str(out), "--mass-kg", "1"]) == 0
    assert read_model_file(out).coefficients["thrust_per_kg"].source == "identified"
    captured = capsys.readouterr()
    assert str(out) in captured.out and "thrust_per_kg" in captured.out
    # progress only on stderr: what is loaded and fitted, no warning
    assert captured.err.splitlines() == [
        "spectra-flight: loading a.ulg", "spectra-flight: loading b.ulg",
        "spectra-flight: fitting a.ulg alone", "spectra-flight: fitting b.ulg alone",
        "spectra-flight: fitting the 2 logs together"]


def test_model_quiet_prints_only_the_path(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    assert cli.main(["model", *model_logs("a"), "--out", str(out), "--quiet"]) == 0
    assert capsys.readouterr() == (f"{out}\n", "")  # and no progress


def test_model_refuses_to_write_over_an_input_log(model_logs, tmp_path, capsys):
    first, second = model_logs("a", "b")
    before = Path(second).read_bytes()
    (Path(second).parent / "sub").mkdir()
    for out in (second, str(Path(second).parent / "sub" / ".." / Path(second).name)):
        assert cli.main(["model", first, second, "--out", out]) == 2
        err = capsys.readouterr().err
        assert "--out" in err and "is one of the logs" in err and out in err
        assert Path(second).read_bytes() == before


def test_model_missing_log_exits_2_and_writes_nothing(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    missing = tmp_path / "nope.ulg"
    assert cli.main(["model", *model_logs("a"), str(missing), "--out", str(out)]) == 2
    captured = capsys.readouterr()
    assert captured.out == "" and str(missing) in captured.err
    assert not out.exists()


def test_model_of_a_fixed_wing_exits_2_naming_it(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    (plane,) = model_logs("fixed_wing")
    assert cli.main(["model", plane, "--out", str(out)]) == 2
    err = capsys.readouterr().err
    assert plane in err and "fixed-wing model" in err
    assert not out.exists()


def test_model_mass_without_a_vehicle_file_gives_newtons(model_logs, tmp_path):
    out = tmp_path / "model.yaml"
    assert cli.main(["model", *model_logs("a"), "--out", str(out), "--mass-kg", "2",
                     "--quiet"]) == 0
    model = read_model_file(out)
    thrust = model.coefficients["thrust_max"]
    assert thrust.unit == "N" and thrust.source == "identified"
    # the file keeps 6 significant figures
    assert thrust.value == pytest.approx(2.0 * model.coefficients["thrust_per_kg"].value,
                                         rel=1e-5)
    assert model.coefficients["mass"].source == "override"


def test_model_vehicle_file_errors_exit_2(model_logs, tmp_path, capsys):
    bad = tmp_path / "vehicle.yaml"
    bad.write_text("mas_kg: 2\n", encoding="utf-8")
    out = tmp_path / "model.yaml"
    assert cli.main(["model", *model_logs("a"), "--out", str(out), "--vehicle", str(bad)]) == 2
    assert "mas_kg" in capsys.readouterr().err and not out.exists()


def test_model_out_is_required(capsys):
    with pytest.raises(SystemExit) as exc:
        cli.main(["model", "a.ulg"])
    assert exc.value.code == 2


def test_model_warnings_go_to_stderr(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    first, heavy = model_logs("a", "heavy")
    assert cli.main(["model", first, heavy, "--out", str(out), "--quiet"]) == 0
    captured = capsys.readouterr()
    assert captured.out == f"{out}\n"
    assert "warning" in captured.err and heavy in captured.err
    assert "its own fit disagrees with the joint one" in captured.err


def test_model_with_nothing_determined_is_written_and_says_so(model_logs, tmp_path, monkeypatch,
                                                              capsys):
    none = model_build.CoefficientGrade("none", "not determined: synthetic")
    monkeypatch.setattr(model_build, "grade_fit", lambda fit: dict.fromkeys(model_build.KEYS, none))
    out = tmp_path / "model.yaml"
    assert cli.main(["model", *model_logs("a"), "--out", str(out)]) == 0
    assert out.exists()
    assert "no coefficient" in capsys.readouterr().out.lower()


def test_model_internal_error_exits_3(model_logs, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(model_build, "fit_model", _explode)
    out = tmp_path / "model.yaml"
    assert cli.main(["model", *model_logs("a"), "--out", str(out)]) == 3
    assert "internal error" in capsys.readouterr().err and not out.exists()


def test_model_an_invalid_model_from_the_engine_exits_3(model_logs, tmp_path, monkeypatch,
                                                         capsys):
    """A ModelFileError on writing means the engine built a model that would not read back: a
    bug, not the user's input."""
    bad = ModelFile("v", "multicopter", "0", "2026-11-22T10:00:00Z", [], {}, {
        "x": Coefficient(None, "kg", "A", "identified")}, [])
    monkeypatch.setattr(cli, "build_model", lambda paths, data, progress=None, **kw: (bad, []))
    out = tmp_path / "model.yaml"
    assert cli.main(["model", *model_logs("a"), "--out", str(out)]) == 3
    err = capsys.readouterr().err
    assert "internal error: ModelFileError" in err and not out.exists()


def test_model_holdout_every_below_2_is_a_usage_error(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    for value in ("1", "0", "-3", "x"):
        with pytest.raises(SystemExit) as stop:
            cli.main(["model", *model_logs("a"), "--out", str(out), "--holdout-every", value])
        assert stop.value.code == 2
    assert not out.exists()


def test_model_holdout_every_records_the_spans(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    assert cli.main(["model", *model_logs("a"), "--out", str(out), "--holdout-every", "4"]) == 0
    (flight,) = read_model_file(out).flights
    assert flight["holdout_s"]
    seconds = sum(t1 - t0 for t0, t1 in flight["holdout_s"])
    said = f"held out: {seconds:.0f} s in {len(flight['holdout_s'])} span"
    assert said in capsys.readouterr().out


def test_model_holdout_log_is_held_out(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    first, second = model_logs("a", "b")
    assert cli.main(["model", first, "--out", str(out), "--holdout-log", second]) == 0
    flights = read_model_file(out).flights
    assert [f["holdout_s"] != [] for f in flights] == [False, True]
    assert flights[1]["trim_rad_s2"] is None
    assert "held out:" in capsys.readouterr().out


def test_model_holdout_log_that_does_not_exist_exits_2_naming_it(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    missing = tmp_path / "nowhere.ulg"
    assert cli.main(["model", *model_logs("a"), "--out", str(out),
                     "--holdout-log", str(missing)]) == 2
    assert str(missing) in capsys.readouterr().err
    assert not out.exists()


def test_model_the_same_log_fitted_and_held_out_exits_2(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    (first,) = model_logs("a")
    (tmp_path / "copy").mkdir()
    copy = tmp_path / "copy" / "a.ulg"
    copy.write_bytes(Path(first).read_bytes())
    assert cli.main(["model", str(copy), first, "--out", str(out),
                     "--holdout-log", str(copy)]) == 2
    err = capsys.readouterr().err
    assert "the same log" in err and first in err and str(copy) in err
    assert not out.exists()


def test_model_every_log_held_out_exits_2(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    (first,) = model_logs("a")
    assert cli.main(["model", first, "--out", str(out), "--holdout-log", first]) == 2
    assert "no log is left to fit" in capsys.readouterr().err


# --- analyze --model --------------------------------------------------------------------------
def test_analyze_with_a_model_prints_a_validation_section(model_logs, tmp_path, capsys):
    from tests.engine.test_validation import true_model

    model = tmp_path / "M.yaml"
    write_model_file(true_model(duration_s=150.0), model)
    (log,) = model_logs("a")
    assert cli.main(["analyze", log, "--model", str(model), "--out", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "Validation findings" in out and "What was scored" in out
    results = read_results(tmp_path / "a.results.json")
    assert results.validation["model_sha256"] == file_sha256(model)
    assert results.validation["scope"] == "new_flight"


def test_analyze_with_a_missing_model_exits_2(log_file, tmp_path, capsys):
    missing = tmp_path / "missing.yaml"
    assert cli.main(["analyze", str(log_file), "--model", str(missing)]) == 2
    assert str(missing) in capsys.readouterr().err
    assert not (tmp_path / "flight.results.json").exists()


def test_analyze_with_a_file_that_is_not_a_model_exits_2(log_file, tmp_path, capsys):
    bad = tmp_path / "not-a-model.yaml"
    bad.write_text("checks: []\n", encoding="utf-8")
    assert cli.main(["analyze", str(log_file), "--model", str(bad)]) == 2
    assert str(bad) in capsys.readouterr().err


# --- spectra-flight validate ------------------------------------------------------------------
@pytest.fixture
def validate_files(model_logs, tmp_path):
    """The model file M.yaml (the synthetic vehicle's true model) and placeholder logs."""
    from tests.engine.test_validation import true_model

    model = tmp_path / "M.yaml"
    write_model_file(true_model(duration_s=150.0), model)
    return model, model_logs


def test_validate_writes_the_file_and_prints_the_table(validate_files, tmp_path, capsys):
    model, model_logs = validate_files
    first, second = model_logs("a", "b")
    assert cli.main(["validate", str(model), first, second]) == 0
    written = tmp_path / "M.validation.json"
    report = read_validation(written)
    assert report.model_sha256 == file_sha256(model) and len(report.logs) == 2
    captured = capsys.readouterr()
    assert str(written) in captured.out
    for axis in ("roll", "pitch", "yaw", "thrust", "drag"):
        assert any(line.split()[:1] == [axis] for line in captured.out.splitlines()), axis
    assert "hover" in captured.out
    for log in (first, second):
        assert any(Path(log).as_posix() in line and "new_flight" in line
                   for line in captured.out.splitlines()), log
    assert captured.err.splitlines() == ["spectra-flight: scoring a.ulg",
                                         "spectra-flight: scoring b.ulg"]


def test_validate_has_no_mass_option(validate_files, capsys):
    """The spec's command has no --mass-kg (it had no effect): a usage error."""
    model, model_logs = validate_files
    with pytest.raises(SystemExit) as stop:
        cli.main(["validate", str(model), *model_logs("a"), "--mass-kg", "2"])
    assert stop.value.code == 2 and "--mass-kg" in capsys.readouterr().err


def test_model_holdout_every_that_holds_nothing_out_warns(model_logs, tmp_path, capsys):
    out = tmp_path / "model.yaml"
    (log,) = model_logs("a")
    assert cli.main(["model", log, "--out", str(out), "--holdout-every", "40"]) == 0
    err = capsys.readouterr().err
    assert (f"spectra-flight: warning: {log}: too short for --holdout-every 40: nothing is held "
            "out") in err
    assert read_model_file(out).flights[0]["holdout_s"] == []


def test_validate_quiet_and_out(validate_files, tmp_path, capsys):
    model, model_logs = validate_files
    out = tmp_path / "elsewhere" / "v.json"
    assert cli.main(["validate", str(model), *model_logs("a"), "--out", str(out),
                     "--quiet"]) == 0
    assert capsys.readouterr() == (f"{out}\n", "")
    assert read_validation(out).logs[0]["scope"] == "new_flight"
    assert not (tmp_path / "M.validation.json").exists()


def test_validate_refuses_to_write_over_the_model_or_a_log(validate_files, capsys):
    model, model_logs = validate_files
    (log,) = model_logs("a")
    before = model.read_bytes()
    for out in (str(model), log):
        assert cli.main(["validate", str(model), log, "--out", out]) == 2
        err = capsys.readouterr().err
        assert "--out" in err and out in err
    assert model.read_bytes() == before


def test_validate_missing_log_exits_2_naming_it(validate_files, tmp_path, capsys):
    model, model_logs = validate_files
    missing = tmp_path / "nope.ulg"
    assert cli.main(["validate", str(model), *model_logs("a"), str(missing)]) == 2
    captured = capsys.readouterr()
    assert captured.out == "" and str(missing) in captured.err
    assert not (tmp_path / "M.validation.json").exists()


def test_validate_another_vehicles_log_exits_2(validate_files, tmp_path, monkeypatch, capsys):
    """Review Focus 1."""
    model, model_logs = validate_files
    eight = tmp_path / "eight.ulg"
    eight.write_bytes(b"eight")
    log = model_flight_log(duration_s=150.0, spins=(1, -1) * 4,
                           positions=[(0.25, 0.0), (0.0, 0.25), (-0.25, 0.0), (0.0, -0.25),
                                      (0.18, 0.18), (-0.18, 0.18), (-0.18, -0.18), (0.18, -0.18)])
    monkeypatch.setattr(pipeline, "load_ulog", lambda p, topics=None: replace(log, path=Path(p)))
    assert cli.main(["validate", str(model), str(eight)]) == 2
    err = capsys.readouterr().err
    assert str(eight) in err and "another vehicle" in err
    assert not (tmp_path / "M.validation.json").exists()


def test_validate_a_log_with_nothing_to_score(validate_files, tmp_path, capsys):
    """Review Focus 3: written, exit 0, the log with 0 windows and the reason."""
    model, model_logs = validate_files
    (log,) = model_logs("a")
    fitted = read_model_file(model)
    write_model_file(replace(fitted, flights=[{**fitted.flights[0], "sha256": file_sha256(log),
                                               "holdout_s": [(60.0, 61.0)]}]), model)
    assert cli.main(["validate", str(model), log, "--quiet"]) == 0
    (entry,) = read_validation(tmp_path / "M.validation.json").logs
    assert entry["scope"] == "holdout" and entry["axes"]["roll"].windows == 0
    assert "no window fits" in entry["scope_note"]


def test_validate_an_empty_log_pooled_with_one_that_scores(validate_files, tmp_path, capsys):
    """A log whose hold-out spans fit no window, pooled with a new flight: exit 0, the empty log
    listed with its reason, the pooled scores the new flight's."""
    model, model_logs = validate_files
    first, second = model_logs("a", "b")
    fitted = read_model_file(model)
    write_model_file(replace(fitted, flights=[{**fitted.flights[0], "sha256": file_sha256(first),
                                               "holdout_s": [(60.0, 61.0)]}]), model)
    assert cli.main(["validate", str(model), first, second, "--quiet"]) == 0
    report = read_validation(tmp_path / "M.validation.json")
    empty, scored = report.logs
    assert empty["axes"]["roll"].windows == 0 and "no window fits" in empty["scope_note"]
    assert report.axes["roll"] == scored["axes"]["roll"]


def test_validate_the_same_log_twice_exits_2(validate_files, tmp_path, capsys):
    model, model_logs = validate_files
    (log,) = model_logs("a")
    copy = tmp_path / "copy.ulg"
    copy.write_bytes(Path(log).read_bytes())
    assert cli.main(["validate", str(model), log, str(copy)]) == 2
    err = capsys.readouterr().err
    assert "are the same log" in err and log in err and str(copy) in err
    assert not (tmp_path / "M.validation.json").exists()


def _validation_report(drag_notes):
    """A pooled report (one drag that is not in-sample, from a log that is not listed here) and
    one fitted flight per drag note: scope holdout, its drag in-sample with that note."""
    from spectra_flight.engine.validation import REGIMES, AxisScore, Report

    def scores(drag):
        axes = {axis: AxisScore(10, 0.1, 0.1, None, "A", "", False)
                for axis in ("roll", "pitch", "yaw", "thrust")}
        return axes | {"drag": drag}

    pooled = scores(AxisScore(50, 0.1, 0.1, None, "A", "", False))
    logs = [{"log": f"{i}.ulg", "sha256": "ab" * 32, "scope": "holdout", "scope_note": "",
             "scored_s": 1.0, "regimes": {},
             "axes": scores(AxisScore(5, None, None, None, "none", note, True))}
            for i, note in enumerate(drag_notes)]
    return Report("ef" * 32, "2026-11-25T10:00:00Z", __version__, logs, pooled,
                  {r: pooled for r in REGIMES}, "holdout")


def test_validate_says_why_a_drag_is_left_out_of_the_pooled_drag():
    """A fitted flight's drag that was not excited is left out because it was not excited, one
    that was scored because it is in-sample."""
    report = _validation_report(["not excited: the air speed reached only 0.3 m/s",
                                 "in-sample: the drag job fits the whole log"])
    lines = [line for line in cli.format_validation(report, Path("M.validation.json"))
             if line.strip().startswith(("0.ulg", "1.ulg"))]
    assert "its drag left out of the pooled drag (not excited)" in lines[0], lines[0]
    assert "(in-sample)" not in lines[0], lines[0]
    assert "its drag left out of the pooled drag (in-sample)" in lines[1], lines[1]


def test_validate_header_names_an_in_sample_pooled_drag(validate_files, tmp_path, capsys):
    """The model flight held out in spans: a hold-out score, its drag in-sample (the drag job
    fits whole logs); the Scope line says the drag is not on unseen data."""
    from spectra_flight.engine.analyzers.model.samples import holdout_spans
    from spectra_flight.engine.segments import segment_flight
    from tests.engine.test_validation import DRAG_TRUTH

    model, model_logs = validate_files
    (log,) = model_logs("a")
    in_air = [(s.t0, s.t1) for s in segment_flight(_model_log("a")).in_air]
    fitted = read_model_file(model)
    units = {"bcoef_x": "kg/m^2", "bcoef_y": "kg/m^2", "mcoef": "1/s"}
    fitted = replace(fitted, coefficients={**fitted.coefficients, **{
        key: Coefficient(value, units[key], "A", "identified")
        for key, value in DRAG_TRUTH.items()}})
    write_model_file(replace(fitted, flights=[{
        **fitted.flights[0], "sha256": file_sha256(log),
        "holdout_s": holdout_spans(in_air, 2)}]), model)
    assert cli.main(["validate", str(model), log]) == 0
    scope = next(line for line in capsys.readouterr().out.splitlines()
                 if line.startswith("Scope:"))
    assert scope.startswith("Scope: holdout") and "the drag: in-sample" in scope, scope


def test_validate_a_bad_model_file_exits_2(model_logs, tmp_path, capsys):
    bad = tmp_path / "M.yaml"
    bad.write_text("checks: []\n", encoding="utf-8")
    assert cli.main(["validate", str(bad), *model_logs("a")]) == 2
    assert str(bad) in capsys.readouterr().err


def test_validate_internal_error_exits_3(validate_files, tmp_path, monkeypatch, capsys):
    model, model_logs = validate_files
    monkeypatch.setattr(cli, "validate_logs", _explode)
    assert cli.main(["validate", str(model), *model_logs("a")]) == 3
    assert "internal error" in capsys.readouterr().err
    assert not (tmp_path / "M.validation.json").exists()


def test_measures_lists_the_validation_measures(capsys):
    assert cli.main(["measures"]) == 0
    rows = {line.split()[0]: line.split() for line in capsys.readouterr().out.splitlines()}
    assert rows["validation.roll_error"][1:3] == ["validation", "flight"]  # no unit


# --- export ---------------------------------------------------------------------------------


@pytest.fixture
def export_files(tmp_path, monkeypatch):
    """A model file and a fake export target that records the options it was given."""
    from spectra_flight.engine import export as export_module
    from spectra_flight.engine.export import Export, Exported, Note
    from tests.engine.test_export_physical import _model

    model = tmp_path / "M.yaml"
    write_model_file(_model(), model)
    seen = []

    def fake(model_file, options):
        seen.append(options)
        return Export("PX4 v1.15.4 FAKE", {"vehicle.params": "SIH_MASS 1\n"},
                      [Exported("mass", 1.0, "kg", "mass", "n/a")],
                      [Note("mass", "no mass given: 1 kg taken as nominal")],
                      [Note("transport delay", "folded into the lag")])

    monkeypatch.setattr(export_module, "exporters", lambda: {"fake": fake})
    return model, seen


def test_export_list_prints_the_targets(capsys):
    assert cli.main(["export", "--list"]) == 0
    assert "sih" in capsys.readouterr().out.split()


def test_export_writes_and_prints_the_lists(export_files, tmp_path, capsys):
    model, seen = export_files
    out = tmp_path / "out"
    assert cli.main(["export", str(model), "--to", "fake", "--out", str(out), "--mass-kg", "2.5",
                     "--thr-mdl-fac", "0.3", "--name", "mine"]) == 0
    text = capsys.readouterr().out
    assert text.isascii()
    assert "vehicle.params" in text and "manifest.json" in text and "MANIFEST.md" in text
    assert "Assumed" in text and "no mass given" in text
    assert "Dropped" in text and "transport delay" in text
    assert "not validated: no hold-out score for this model" in text
    assert text.index("Assumed") < text.index("Dropped") < text.index("not validated")
    assert (out / "vehicle.params").is_file() and (out / "manifest.json").is_file()
    assert (seen[0].mass_kg, seen[0].thr_mdl_fac, seen[0].name) == (2.5, 0.3, "mine")


def test_export_quiet_prints_only_the_folder(export_files, tmp_path, capsys):
    model, _ = export_files
    out = tmp_path / "out"
    assert cli.main(["export", str(model), "--to", "fake", "--out", str(out), "--quiet"]) == 0
    assert capsys.readouterr().out.strip() == str(out)


def test_export_unknown_target_exits_2_listing_the_targets(export_files, tmp_path, capsys):
    model, _ = export_files
    out = tmp_path / "out"
    assert cli.main(["export", str(model), "--to", "nope", "--out", str(out)]) == 2
    err = capsys.readouterr().err
    assert "nope" in err and "fake" in err
    assert not out.exists()


def test_export_into_a_folder_that_is_not_its_own_exits_2(export_files, tmp_path, capsys):
    model, _ = export_files
    out = tmp_path / "busy"
    out.mkdir()
    (out / "notes.txt").write_text("mine", encoding="utf-8")
    assert cli.main(["export", str(model), "--to", "fake", "--out", str(out)]) == 2
    assert str(out) in capsys.readouterr().err
    assert [p.name for p in out.iterdir()] == ["notes.txt"]


def test_an_exporter_that_cannot_load_exits_2(export_files, tmp_path, monkeypatch,
                                                  capsys):
    from types import SimpleNamespace

    from spectra_flight.engine import export as export_module

    model, _ = export_files
    monkeypatch.undo()  # the real registry, with one entry point whose module is missing

    def load():
        import importlib

        return importlib.import_module("sphera_exporter_that_is_not_installed").export

    monkeypatch.setattr(export_module, "entry_points", lambda group: [
        SimpleNamespace(name="sphera", load=load)])
    out = tmp_path / "out"
    assert cli.main(["export", str(model), "--to", "sphera", "--out", str(out)]) == 2
    err = capsys.readouterr().err
    assert "the exporter 'sphera' could not be loaded" in err
    assert "sphera_exporter_that_is_not_installed" in err
    assert not out.exists()


def test_a_built_in_exporter_that_cannot_load_exits_3(export_files, tmp_path, monkeypatch,
                                                      capsys):
    """A built-in exporter's module failing to load is spectra-flight's bug: the internal
    error's exit 3, naming the exporter, not exit 2 (that is for a plug-in's entry point)."""
    from spectra_flight.engine import export as export_module

    model, _ = export_files
    monkeypatch.undo()  # the real registry, with the built-in sih pointing at a missing module
    monkeypatch.setattr(export_module, "entry_points", lambda group: [])
    monkeypatch.setitem(export_module._BUILTIN, "sih",
                        "spectra_flight.engine.export.no_such_module_here:export")
    out = tmp_path / "out"
    assert cli.main(["export", str(model), "--to", "sih", "--out", str(out)]) == 3
    err = capsys.readouterr().err
    assert "internal error" in err and "the built-in exporter 'sih' could not be loaded" in err
    assert "no_such_module_here" in err
    assert not out.exists()


def test_export_error_exits_2_with_its_text_and_leaves_the_folder(export_files, tmp_path,
                                                                    monkeypatch, capsys):
    from spectra_flight.engine import export as export_module
    from spectra_flight.engine.export import ExportError

    model, _ = export_files

    def failing(model_file, options):
        raise ExportError("eff_x is not determined, and the export needs it: fly more")

    monkeypatch.setattr(export_module, "exporters", lambda: {"fake": failing})
    out = tmp_path / "out"
    assert cli.main(["export", str(model), "--to", "fake", "--out", str(out)]) == 2
    assert "eff_x is not determined" in capsys.readouterr().err
    assert not out.exists()


def test_export_needs_a_model_a_target_and_a_folder(export_files, tmp_path, capsys):
    model, _ = export_files
    assert cli.main(["export", "--to", "fake", "--out", str(tmp_path / "o")]) == 2
    assert cli.main(["export", str(model), "--out", str(tmp_path / "o")]) == 2
    assert cli.main(["export", str(model), "--to", "fake"]) == 2
    assert cli.main(["export", str(tmp_path / "missing.yaml"), "--to", "fake",
                     "--out", str(tmp_path / "o")]) == 2
    assert not (tmp_path / "o").exists()


def _sih_model(tmp_path, rotors):
    import dataclasses

    from tests.engine.test_export_physical import _model

    model = _model()
    geometry = dict(model.geometry)
    geometry["rotors"] = [{"x": x, "y": y, "spin": s} for x, y, s in rotors]
    path = tmp_path / "S.yaml"
    write_model_file(dataclasses.replace(model, geometry=geometry), path)
    return path


def test_export_to_sih_writes_the_parameters_and_the_manifest(tmp_path, capsys):
    model = _sih_model(tmp_path, [(0.2, 0.2, 1), (-0.2, -0.2, 1), (0.2, -0.2, -1),
                                  (-0.2, 0.2, -1)])
    out = tmp_path / "out"
    assert cli.main(["export", str(model), "--to", "sih", "--out", str(out)]) == 0
    assert sorted(p.name for p in out.iterdir()) == ["MANIFEST.md", "manifest.json",
                                                    "vehicle.params"]
    assert "SIH_T_MAX 5" in (out / "vehicle.params").read_text(encoding="utf-8")
    assert "vehicle.params" in capsys.readouterr().out


def test_export_to_sih_refuses_a_plus_layout_and_writes_nothing(tmp_path, capsys):
    model = _sih_model(tmp_path, [(0.2, 0, 1), (-0.2, 0, 1), (0, 0.2, -1), (0, -0.2, -1)])
    out = tmp_path / "out"
    assert cli.main(["export", str(model), "--to", "sih", "--out", str(out)]) == 2
    assert "SIH needs one rotor in each quadrant" in capsys.readouterr().err
    assert not out.exists()


@pytest.mark.parametrize("option, value", [("--mass-kg", "-1"), ("--mass-kg", "0"),
                                           ("--thr-mdl-fac", "2")])
def test_export_options_that_cannot_be_used_exit_2(tmp_path, capsys, option, value):
    """A mass that is not positive (-1 wrote SIH_MASS -1, 0 divided by zero: exit 3) and a
    THR_MDL_FAC outside 0 to 1 (read as 1, the note printing 2): exit 2 naming the value."""
    model = _sih_model(tmp_path, [(0.2, 0.2, 1), (-0.2, -0.2, 1), (0.2, -0.2, -1),
                                  (-0.2, 0.2, -1)])
    out = tmp_path / "out"
    assert cli.main(["export", str(model), "--to", "sih", "--out", str(out), option, value]) == 2
    err = capsys.readouterr().err
    assert f"{option} {float(value):g}" in err, err
    assert not out.exists()


# --- replay-plan ----------------------------------------------------------------------------


def _plus_layout_log():
    log = quad_hover_log()
    params = dict(log.params)
    for i, (x, y) in enumerate(((0.2, 0.0), (-0.2, 0.0), (0.0, 0.2), (0.0, -0.2))):
        params[f"CA_ROTOR{i}_PX"], params[f"CA_ROTOR{i}_PY"] = x, y
    return replace(log, params=params)


@functools.cache
def _replay_log(name: str):
    return {"hover": quad_hover_log, "acro": lambda: quad_hover_log(acro=True),
            "plus": _plus_layout_log}[name]()


@pytest.fixture
def replay_logs(tmp_path, monkeypatch):
    """Placeholder files whose stem names the synthetic flight pipeline.load_ulog returns."""
    monkeypatch.setattr(pipeline, "load_ulog", lambda p, topics=None: replace(
        _replay_log(Path(p).stem), path=Path(p)))

    def make(name: str) -> str:
        path = tmp_path / f"{name}.ulg"
        path.write_bytes(name.encode())
        return str(path)

    return make


def test_replay_plan_writes_the_plan_and_the_parameters(replay_logs, tmp_path, capsys):
    from spectra_flight.engine.model_file import file_sha256
    from spectra_flight.engine.replay import read_plan

    log = replay_logs("hover")
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", log, "--to", "sih", "--out", str(out)]) == 0
    assert sorted(p.name for p in out.iterdir()) == ["controller.params", "plan.json"]
    plan = read_plan(out / "plan.json")
    assert (plan.log, plan.sha256, plan.target) == ("hover.ulg", file_sha256(Path(log)), "sih")
    assert len(plan.segments) == 7
    params = (out / "controller.params").read_text(encoding="utf-8").splitlines()
    assert "MC_ROLLRATE_P 0.15" in params and "CA_ROTOR0_PX 0.15" in params
    text = capsys.readouterr().out
    assert text.isascii()
    assert "plan.json" in text and "controller.params" in text
    assert "9.2 s" in text and "15.0 s" in text  # the first segment: its start and length
    assert "below 1 m: taking off or landing" in text
    assert "2 of 7 segments go under 3 m: their thrust is not judged" in text
    assert text.count("segments go under") == 1
    assert "lowest" in text and "1.0 m" in text
    assert "on the ground" in text  # a skipped stretch
    assert "CA_ROTOR" in text  # the notes


def test_replay_plan_options(replay_logs, tmp_path, capsys):
    log = replay_logs("hover")
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", log, "--to", "sih", "--out", str(out), "--segment-s", "10",
                     "--max-s", "30", "--quiet"]) == 0
    assert capsys.readouterr().out.strip() == str(out)
    from spectra_flight.engine.replay import read_plan

    assert [len(s.roll_deg) for s in read_plan(out / "plan.json").segments] == [500] * 3


def test_replay_plan_of_an_acro_flight_exits_2_and_writes_nothing(replay_logs, tmp_path, capsys):
    """Review Focus 3."""
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", replay_logs("acro"), "--to", "sih", "--out", str(out)]) == 2
    err = capsys.readouterr().err
    assert "ACRO" in err and "on the ground" in err
    assert not out.exists()


def test_replay_plan_to_sih_refuses_a_plus_layout(replay_logs, tmp_path, capsys):
    """Review Focus 2."""
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", replay_logs("plus"), "--to", "sih", "--out", str(out)]) == 2
    assert "SIH needs one rotor in each quadrant" in capsys.readouterr().err
    assert not out.exists()


def test_replay_plan_unknown_target_exits_2_listing_the_targets(replay_logs, tmp_path, capsys):
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", replay_logs("hover"), "--to", "nope", "--out", str(out)]) == 2
    err = capsys.readouterr().err
    assert "nope" in err and "sih" in err
    assert not out.exists()


def test_replay_plan_into_a_folder_that_is_not_its_own_exits_2(replay_logs, tmp_path, capsys):
    out = tmp_path / "busy"
    out.mkdir()
    (out / "notes.txt").write_text("mine", encoding="utf-8")
    assert cli.main(["replay-plan", replay_logs("hover"), "--to", "sih", "--out", str(out)]) == 2
    assert str(out) in capsys.readouterr().err
    assert [p.name for p in out.iterdir()] == ["notes.txt"]


def test_replay_plan_missing_log_exits_2(tmp_path, capsys):
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", str(tmp_path / "missing.ulg"), "--to", "sih",
                     "--out", str(out)]) == 2
    assert "missing.ulg" in capsys.readouterr().err
    assert not out.exists()


def test_replay_plan_internal_error_exits_3(replay_logs, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(cli, "plan_replay", _explode)
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", replay_logs("hover"), "--to", "sih", "--out", str(out)]) == 3
    assert "internal error" in capsys.readouterr().err
    assert not out.exists()


def test_replay_plan_has_no_vehicle_option(replay_logs, tmp_path, capsys):
    """The spec's command has no --vehicle: the allocation geometry written is the log's own,
    so a vehicle file has nothing to drive. A usage error."""
    vehicle = tmp_path / "v.yaml"
    vehicle.write_text("mass_kg: 1.0\n", encoding="utf-8")
    out = tmp_path / "plan"
    with pytest.raises(SystemExit) as stop:
        cli.main(["replay-plan", replay_logs("hover"), "--to", "sih", "--out", str(out),
                  "--vehicle", str(vehicle)])
    assert stop.value.code == 2 and "--vehicle" in capsys.readouterr().err
    assert not out.exists()


# --- compare --------------------------------------------------------------------------------


@functools.cache
def _compare_pair(cut_short: int | None = None):
    from tests.synth import replay_pair

    return replay_pair(None, cut_short)


@pytest.fixture
def compare_files(tmp_path, monkeypatch):
    """A real flight, its simulated replay (cut_short: one segment cut) and the plan, as files:
    placeholder logs whose stem names the synthetic flight pipeline.load_ulog returns, and the
    plan written with the real file's sha256 (another_log: a hash of other bytes)."""
    from spectra_flight.engine.replay import write_plan

    flights = {}

    def load(p, topics=None):
        if not Path(p).exists():  # as pyulog's reader does
            raise FileNotFoundError(f"No such file: {p}")
        return replace(flights[Path(p).name], path=Path(p))

    monkeypatch.setattr(pipeline, "load_ulog", load)

    def make(cut_short: int | None = None, another_log: bool = False, sim=None,
             min_height_m: float | None = None):
        real, simulated, plan = _compare_pair(cut_short)
        real_path, sim_path = tmp_path / "real.ulg", tmp_path / "flight.ulg"
        real_path.write_bytes(b"real")
        sim_path.write_bytes(b"sim")
        flights.update({"real.ulg": real, "flight.ulg": simulated if sim is None else sim})
        sha = file_sha256(real_path) if not another_log else "ef" * 32
        if min_height_m is not None:  # every segment's lowest height
            plan = replace(plan, segments=[replace(s, min_height_m=min_height_m)
                                           for s in plan.segments])
        write_plan(replace(plan, sha256=sha), {}, tmp_path / "plan")
        return str(real_path), str(sim_path), str(tmp_path / "plan" / "plan.json")

    return make


def test_compare_writes_the_comparison_beside_the_simulated_log(compare_files, tmp_path, capsys):
    real, sim, plan = compare_files()
    assert cli.main(["compare", real, sim, "--plan", plan]) == 0
    out = tmp_path / "flight.comparison.json"
    data = json.loads(out.read_text(encoding="utf-8"))
    assert data["format"] == "spectra-flight-comparison"
    assert data["real"]["sha256"] == file_sha256(Path(real))
    assert data["sim"]["sha256"] == file_sha256(Path(sim))
    text = capsys.readouterr().out
    assert text.isascii()
    assert str(out) in text
    # both logs by the paths given (a replay's log is flight.ulg, as often the real one's)
    assert f"Real: {real} (sha256" in text and f"Simulated: {sim} (sha256" in text
    assert "roll_rate" in text and "agrees" in text  # the signal table
    assert "thrust" in text  # the vertical line
    assert "rate.roll.tracking_error_rms" in text  # the measures table


def test_compare_out_and_quiet(compare_files, tmp_path, capsys):
    real, sim, plan = compare_files()
    out = tmp_path / "mine.json"
    assert cli.main(["compare", real, sim, "--plan", plan, "--out", str(out), "--quiet"]) == 0
    assert capsys.readouterr().out.strip() == str(out)
    assert out.exists() and not (tmp_path / "flight.comparison.json").exists()


def test_compare_reports_a_cut_segment_and_exits_0(compare_files, capsys):
    """Review Focus 4."""
    real, sim, plan = compare_files(cut_short=1)
    assert cli.main(["compare", real, sim, "--plan", plan]) == 0
    assert "cut short at 6" in capsys.readouterr().out


def test_compare_with_every_segment_low_judges_no_thrust_and_exits_0(compare_files, tmp_path,
                                                                     capsys):
    """Review Focus 3: a flight that never went above 3 m: attitude and rates are compared, the
    thrust line says no segment was high enough, and the file holds no thrust."""
    real, sim, plan = compare_files(min_height_m=2.0)
    assert cli.main(["compare", real, sim, "--plan", plan]) == 0
    text = capsys.readouterr().out
    assert "thrust: not judged, no segment stayed above 3 m" in text, text
    assert "agrees" in text
    data = json.loads((tmp_path / "flight.comparison.json").read_text(encoding="utf-8"))
    vertical = data["vertical"]
    assert vertical["thrust_pct"] is None and vertical["drag_1_s"] is None
    assert len(vertical["left_out"]) == len(data["segments"])
    assert {e["reason"] for e in vertical["left_out"]} == {
        "under 3 m: ground effect in its thrust"}


def test_compare_reads_the_hover_thrust(compare_files, monkeypatch, capsys):
    """C-6: the hover thrust estimates are loaded and printed beside the thrust line."""
    real, sim, plan = compare_files()
    loaded = []
    load = pipeline.load_ulog
    monkeypatch.setattr(pipeline, "load_ulog",
                        lambda p, topics=None: loaded.append(topics) or load(p, topics))
    assert cli.main(["compare", real, sim, "--plan", plan]) == 0
    assert "; hover thrust +0.0 %" in capsys.readouterr().out
    assert len(loaded) == 2 and all("hover_thrust_estimate" in t for t in loaded)


def test_compare_with_no_offboard_span_exits_2(compare_files, tmp_path, capsys):
    """Review Focus 4: no segment placed."""
    real, sim, plan = compare_files(sim=quad_hover_log())
    assert cli.main(["compare", real, sim, "--plan", plan]) == 2
    assert "no segment" in capsys.readouterr().err
    assert not (tmp_path / "flight.comparison.json").exists()


def test_compare_a_plan_of_another_log_exits_2(compare_files, tmp_path, capsys):
    """Review Focus 5: exit 2 naming both sha256 values."""
    real, sim, plan = compare_files(another_log=True)
    assert cli.main(["compare", real, sim, "--plan", plan]) == 2
    err = capsys.readouterr().err
    assert "ef" * 32 in err and file_sha256(Path(real)) in err
    assert not (tmp_path / "flight.comparison.json").exists()


def test_compare_unreadable_plan_or_log_exits_2(compare_files, tmp_path, capsys):
    real, sim, plan = compare_files()
    assert cli.main(["compare", real, sim, "--plan", str(tmp_path / "none.json")]) == 2
    assert "none.json" in capsys.readouterr().err
    assert cli.main(["compare", str(tmp_path / "missing.ulg"), sim, "--plan", plan]) == 2
    assert "missing.ulg" in capsys.readouterr().err


def test_compare_out_onto_a_log_exits_2(compare_files, capsys):
    real, sim, plan = compare_files()
    assert cli.main(["compare", real, sim, "--plan", plan, "--out", sim]) == 2
    assert "--out" in capsys.readouterr().err
    assert Path(sim).read_bytes() == b"sim"


def test_compare_internal_error_exits_3(compare_files, monkeypatch, capsys):
    real, sim, plan = compare_files()
    monkeypatch.setattr(cli, "compare_logs", _explode)
    assert cli.main(["compare", real, sim, "--plan", plan]) == 3
    assert "internal error" in capsys.readouterr().err


def test_the_exit_codes_name_every_command():
    epilog = cli._build_parser().epilog
    for command in ("crash", "model", "validate", "export", "replay-plan", "compare"):
        assert command in epilog, command
    assert "a model that cannot be exported" in epilog


# --- crash ----------------------------------------------------------------------------------


def test_crash_cli_clean_flight_and_incident_with_model(tmp_path, monkeypatch, capsys):
    from tests.engine.test_crash_model_gap import (
        _make_model_file,
        _quad_geom,
        _synth_motor_fault_log,
    )

    clean_path = tmp_path / "clean.ulg"
    clean_path.write_bytes(b"clean")
    crash_path = tmp_path / "fault.ulg"
    crash_path.write_bytes(b"fault")
    geom = _quad_geom()
    model_path = tmp_path / "quad.model.yaml"
    write_model_file(_make_model_file(geom), model_path)
    fault_log = _synth_motor_fault_log(geom, fault_rotor_0based=1, fault_factor=0.0, t_fail=25.0)
    clean_log = quad_hover_log()

    monkeypatch.setattr(
        pipeline, "load_ulog",
        lambda p, topics=None: clean_log if Path(p) == clean_path else fault_log,
    )

    assert cli.main(["crash", str(clean_path)]) == 0
    assert "no crash or loss of control detected" in capsys.readouterr().out.lower()

    out_dir = tmp_path / "crash_out"
    assert cli.main(["crash", str(crash_path), "--model", str(model_path),
                     "--out", str(out_dir)]) == 0
    out = capsys.readouterr().out
    assert "Incident (CRASH)" in out
    assert "Ranked candidate causes" in out
    assert "Motor / ESC / propulsion failure" in out
    assert "rotor 2" in out
    assert "Pre-incident timeline" in out
    assert (out_dir / "fault.results.json").is_file()


def test_crash_cli_missing_log_exits_2(tmp_path, capsys):
    assert cli.main(["crash", str(tmp_path / "nope.ulg")]) == 2
    assert "nope.ulg" in capsys.readouterr().err
