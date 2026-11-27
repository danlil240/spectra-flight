"""The exporter interface, the registry, the thrust curve rule and the manifest
(engine/export/__init__.py, engine/export/curve.py)."""

from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from spectra_flight import __version__
from spectra_flight.engine import export as export_module
from spectra_flight.engine.export import (
    EXPORT_FORMAT,
    EXPORT_VERSION,
    Export,
    Exported,
    ExportError,
    ExportOptions,
    Note,
    exporters,
    write_export,
)
from spectra_flight.engine.export.curve import flown_factor, sim_thr_mdl_fac
from spectra_flight.engine.export.physical import physical
from spectra_flight.engine.model_file import file_sha256, write_model_file
from spectra_flight.engine.validation_file import (
    AXES,
    REGIMES,
    AxisScore,
    Report,
    validation_path,
    write_validation,
)
from tests.engine.test_export_physical import _model

MANIFEST_KEYS = ["format", "version", "created", "engine_version", "model", "model_sha256",
                 "target", "target_version", "values", "assumed", "dropped", "validation", "files"]


def _linear(u):
    return u


def _quadratic(u):
    return u * u


def test_curve_rule():
    # SIH: a rotor linear in the command
    assert sim_thr_mdl_fac(0.0, 0.0, _linear) == pytest.approx((0.0, 0.0), abs=1e-9)
    s, worst = sim_thr_mdl_fac(0.3, 0.3, _linear)
    assert s == pytest.approx(0.0, abs=1e-6) and worst < 1e-6
    s, worst = sim_thr_mdl_fac(0.3, 0.0, _linear)
    assert s == pytest.approx(0.0, abs=1e-6) and worst == pytest.approx(0.075, abs=0.002)
    # a quadratic rotor
    assert sim_thr_mdl_fac(1.0, 0.0, _quadratic) == pytest.approx((0.0, 0.0), abs=1e-9)
    s, worst = sim_thr_mdl_fac(0.0, 0.0, _quadratic)
    assert s == pytest.approx(1.0, abs=0.01) and worst < 0.005


@pytest.mark.parametrize("fac", [-0.1, 2.0, float("nan")])
def test_a_thr_mdl_fac_outside_0_to_1_is_refused(fac):
    phys, _, _ = physical(_model())
    with pytest.raises(ExportError, match="--thr-mdl-fac") as err:
        flown_factor(phys, fac)
    assert f"{fac:g}" in str(err.value)


def test_flown_factor_order():
    phys, _, _ = physical(_model(flights=[{"log": "x", "sha256": "ab" * 32, "thr_mdl_fac": 0.25,
                                           "fitted": True}]))
    assert flown_factor(phys, 0.4) == 0.4  # the option
    assert flown_factor(phys, None) == 0.25  # else the fitted flights'
    phys, _, _ = physical(_model(flights=[{"log": "x", "sha256": "ab" * 32, "thr_mdl_fac": None,
                                           "fitted": True}]))
    assert flown_factor(phys, None) == phys.a  # else the model's a


def test_registry(monkeypatch):
    assert "sih" in exporters()  # listing a target does not import it (sih.py comes later)

    def other(model, options):
        raise AssertionError("not called")

    monkeypatch.setattr(export_module, "entry_points", lambda group: [
        SimpleNamespace(name="sphera", load=lambda: other)])
    found = exporters()
    assert "sphera" in found and "sih" in found

    marker = []

    def impostor(model, options):
        marker.append("called")

    monkeypatch.setattr(export_module, "entry_points", lambda group: [
        SimpleNamespace(name="sih", load=lambda: impostor)])
    assert exporters()["sih"] is not impostor
    assert exporters()["sih"].__module__ == export_module.__name__  # the lazy built-in one
    assert not marker


def test_registry_asks_for_its_group(monkeypatch):
    asked = []
    monkeypatch.setattr(export_module, "entry_points",
                        lambda group: asked.append(group) or [])
    exporters()
    assert asked == ["spectra_flight.exporters"]


def _fake(model, options):
    mass = options.mass_kg if options.mass_kg is not None else 1.0
    return Export(
        "PX4 v1.15.4 FAKE",
        {"vehicle.params": "SIH_MASS 1\n", "sub/readme.txt": "hello\n"},
        [Exported("mass", mass, "kg", "mass", "n/a"), Exported("t_max", 5.123456789, "N",
                                                              "thrust_per_kg, mass", "A")],
        [Note("mass", "no mass given: 1 kg taken as nominal")],
        [Note("transport delay", "folded into the lag")])


@pytest.fixture
def fake_target(monkeypatch):
    monkeypatch.setattr(export_module, "exporters", lambda: {"fake": _fake})


@pytest.fixture
def model_path(tmp_path):
    path = tmp_path / "M.yaml"
    write_model_file(_model(), path)
    return path


def _read_manifest(out: Path) -> dict:
    return json.loads((out / "manifest.json").read_text(encoding="utf-8"))


def test_manifest(fake_target, model_path, tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    out = tmp_path / "out"
    result = write_export(read_model_file(model_path), model_path, "fake", ExportOptions(), out)
    assert result.target_version == "PX4 v1.15.4 FAKE"
    assert (out / "vehicle.params").read_text(encoding="utf-8") == "SIH_MASS 1\n"
    assert (out / "sub" / "readme.txt").read_text(encoding="utf-8") == "hello\n"
    manifest = _read_manifest(out)
    assert list(manifest) == MANIFEST_KEYS
    assert manifest["format"] == EXPORT_FORMAT and manifest["version"] == EXPORT_VERSION
    assert manifest["model"] == "M.yaml" and manifest["model_sha256"] == file_sha256(model_path)
    assert manifest["engine_version"] == __version__
    assert manifest["created"].endswith("Z") and len(manifest["created"]) == 20
    assert manifest["target"] == "fake" and manifest["target_version"] == "PX4 v1.15.4 FAKE"
    assert manifest["values"][1] == {"name": "t_max", "value": 5.12346, "unit": "N",
                                     "source": "thrust_per_kg, mass", "grade": "A"}
    assert manifest["assumed"] == [{"what": "mass", "text": "no mass given: 1 kg taken as "
                                                            "nominal"}]
    assert manifest["dropped"][0]["what"] == "transport delay"
    assert manifest["validation"] is None
    assert manifest["files"] == ["sub/readme.txt", "vehicle.params"]  # sorted, relative
    text = (out / "MANIFEST.md").read_text(encoding="utf-8")
    for note in (*result.assumed, *result.dropped):
        assert note.what in text and note.text in text
    assert "not validated: no hold-out score for this model" in text
    for name in ("MANIFEST.md", "manifest.json", "vehicle.params"):  # bytes: text mode hides \r
        assert b"\r" not in (out / name).read_bytes(), name


def _scores(**override):
    axes = {axis: AxisScore(10, 0.2, 0.1, None, "A", "", False) for axis in AXES}
    axes["thrust"] = AxisScore(10, None, None, -2.5, "B", "", False)
    axes.update(override)
    return axes


def _write_validation(model_path: Path, sha: str, **override) -> None:
    pooled = _scores(**override)
    report = Report(sha, "2026-11-25T10:00:00Z", __version__, [], pooled,
                    {r: pooled for r in REGIMES}, "holdout")
    write_validation(report, validation_path(model_path))


def test_manifest_validation(fake_target, model_path, tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    model = read_model_file(model_path)
    sha = file_sha256(model_path)
    capped = AxisScore(4, 0.3, 0.4, None, "C", "capped at C: too few windows (4)", True)
    _write_validation(model_path, sha, drag=capped)
    out = tmp_path / "ok"
    write_export(model, model_path, "fake", ExportOptions(), out)
    validation = _read_manifest(out)["validation"]
    assert list(validation) == ["scope", "axes"] and validation["scope"] == "holdout"
    assert list(validation["axes"]) == list(AXES)
    assert list(validation["axes"]["roll"]) == ["grade", "error", "bias_pct", "windows", "note",
                                                "in_sample"]
    assert validation["axes"]["roll"]["grade"] == "A"
    assert validation["axes"]["thrust"]["bias_pct"] == -2.5
    assert validation["axes"]["drag"] == {"grade": "C", "error": 0.4, "bias_pct": None,
                                          "windows": 4, "note": "capped at C: too few windows "
                                          "(4)", "in_sample": True}
    text = (out / "MANIFEST.md").read_text(encoding="utf-8")
    assert "not validated" not in text
    drag_line = next(line for line in text.splitlines() if "drag" in line.lower()
                     and "in-sample" in line)
    assert "capped at C" in drag_line
    assert "in-sample" not in next(line for line in text.splitlines() if "roll" in line.lower()
                                   and "grade" in line.lower())
    # a value that is not there is left out, not printed as "-"
    roll = next(line for line in text.splitlines() if line.startswith("- roll:"))
    thrust = next(line for line in text.splitlines() if line.startswith("- thrust:"))
    assert roll == "- roll: grade A, error 0.1, 10 windows", roll
    assert thrust == "- thrust: grade B, bias -2.5 %, 10 windows", thrust

    # another model's file
    _write_validation(model_path, "00" * 32)
    other = tmp_path / "other"
    write_export(model, model_path, "fake", ExportOptions(), other)
    assert _read_manifest(other)["validation"] is None
    other_text = (other / "MANIFEST.md").read_text(encoding="utf-8")
    assert "not validated: no hold-out score for this model" in other_text
    assert "the validation file is of another model" in other_text

    # a file that cannot be read never stops the export
    validation_path(model_path).write_text("not json", encoding="utf-8")
    broken = tmp_path / "broken"
    write_export(model, model_path, "fake", ExportOptions(), broken)
    assert _read_manifest(broken)["validation"] is None
    assert "could not be read" in (broken / "MANIFEST.md").read_text(encoding="utf-8")

    # none at all
    validation_path(model_path).unlink()
    none = tmp_path / "none"
    write_export(model, model_path, "fake", ExportOptions(), none)
    assert _read_manifest(none)["validation"] is None


def test_validation_note_is_a_function_of_the_file(model_path):
    from spectra_flight.engine.export import validation_block

    sha = file_sha256(model_path)
    assert validation_block(model_path, sha) == (
        None, "not validated: no hold-out score for this model")
    _write_validation(model_path, "00" * 32)
    block, line = validation_block(model_path, sha)
    assert block is None and "is of another model" in line
    _write_validation(model_path, sha)
    block, line = validation_block(model_path, sha)
    assert block is not None and line is None


def test_out_folder_rules(fake_target, model_path, tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    model = read_model_file(model_path)
    busy = tmp_path / "busy"
    busy.mkdir()
    (busy / "notes.txt").write_text("mine", encoding="utf-8")
    with pytest.raises(ExportError, match="is not empty and holds no earlier export"):
        write_export(model, model_path, "fake", ExportOptions(), busy)
    assert [p.name for p in busy.iterdir()] == ["notes.txt"]
    empty = tmp_path / "empty"
    empty.mkdir()
    write_export(model, model_path, "fake", ExportOptions(), empty)
    write_export(model, model_path, "fake", ExportOptions(), empty)  # a previous export's
    (empty / "manifest.json").write_text('{"format": "something else"}', encoding="utf-8")
    with pytest.raises(ExportError):
        write_export(model, model_path, "fake", ExportOptions(), empty)
    file_out = tmp_path / "afile"
    file_out.write_text("x", encoding="utf-8")
    with pytest.raises(ExportError):
        write_export(model, model_path, "fake", ExportOptions(), file_out)


def test_a_failing_exporter_writes_nothing(monkeypatch, model_path, tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    def failing(model, options):
        raise ExportError("thrust_per_kg is not determined")

    monkeypatch.setattr(export_module, "exporters", lambda: {"fake": failing})
    out = tmp_path / "out"
    with pytest.raises(ExportError, match="thrust_per_kg"):
        write_export(read_model_file(model_path), model_path, "fake", ExportOptions(), out)
    assert not out.exists()


def test_an_unknown_target_lists_the_known(fake_target, model_path, tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    with pytest.raises(ExportError, match="fake"):
        write_export(read_model_file(model_path), model_path, "nope", ExportOptions(),
                     tmp_path / "out")


def test_a_file_that_would_leave_the_folder_is_refused(monkeypatch, model_path, tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    def sneaky(model, options):
        return Export("v", {"../outside.txt": "x"}, [], [], [])

    monkeypatch.setattr(export_module, "exporters", lambda: {"fake": sneaky})
    with pytest.raises(ExportError, match="outside.txt"):
        write_export(read_model_file(model_path), model_path, "fake", ExportOptions(),
                     tmp_path / "out")
    assert not (tmp_path / "outside.txt").exists()
    # a drive-qualified name is relative to that drive's current folder on Windows
    for name in ("C:x.txt", "sub/c:y.txt"):
        def drive(model, options, name=name):
            return Export("v", {name: "x"}, [], [], [])

        monkeypatch.setattr(export_module, "exporters", lambda drive=drive: {"fake": drive})
        with pytest.raises(ExportError, match="cannot be written"):
            write_export(read_model_file(model_path), model_path, "fake", ExportOptions(),
                         tmp_path / "out")
        assert not (tmp_path / "out").exists()


def _writing(files: dict[str, str]):
    def exporter(model, options):
        return Export("PX4 v1.15.4 FAKE", dict(files), [], [], [])

    return exporter


def test_a_reused_folder_keeps_no_stale_file(monkeypatch, model_path, tmp_path):
    """Review Focus 5: the files a previous export listed and this one does not write are
    removed (and the folder that leaves empty); a file the user put there is not touched."""
    from spectra_flight.engine.model_file import read_model_file

    model = read_model_file(model_path)
    out = tmp_path / "out"
    monkeypatch.setattr(export_module, "exporters", lambda: {
        "fake": _writing({"a.txt": "a\n", "sub/b.txt": "b\n"})})
    write_export(model, model_path, "fake", ExportOptions(), out)
    (out / "notes.txt").write_text("mine", encoding="utf-8")
    assert _read_manifest(out)["files"] == ["a.txt", "sub/b.txt"]
    monkeypatch.setattr(export_module, "exporters", lambda: {"fake": _writing({"a.txt": "a2\n"})})
    write_export(model, model_path, "fake", ExportOptions(), out)
    assert not (out / "sub" / "b.txt").exists() and not (out / "sub").exists()
    assert (out / "a.txt").read_text(encoding="utf-8") == "a2\n"
    assert (out / "notes.txt").read_text(encoding="utf-8") == "mine"
    assert _read_manifest(out)["files"] == ["a.txt"]


def test_a_stale_file_in_a_folder_the_user_also_used_leaves_the_folder(monkeypatch, model_path,
                                                                      tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    model = read_model_file(model_path)
    out = tmp_path / "out"
    monkeypatch.setattr(export_module, "exporters", lambda: {
        "fake": _writing({"a.txt": "a\n", "sub/b.txt": "b\n"})})
    write_export(model, model_path, "fake", ExportOptions(), out)
    (out / "sub" / "mine.txt").write_text("mine", encoding="utf-8")
    monkeypatch.setattr(export_module, "exporters", lambda: {"fake": _writing({"a.txt": "a\n"})})
    write_export(model, model_path, "fake", ExportOptions(), out)
    assert not (out / "sub" / "b.txt").exists()
    assert (out / "sub" / "mine.txt").read_text(encoding="utf-8") == "mine"


def test_a_version_1_manifest_lists_no_files_and_its_params_goes(monkeypatch, model_path,
                                                                 tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    out = tmp_path / "old"
    out.mkdir()
    (out / "vehicle.params").write_text("SIH_MASS 1\n", encoding="utf-8")
    (out / "notes.txt").write_text("mine", encoding="utf-8")
    (out / "manifest.json").write_text(
        json.dumps({"format": EXPORT_FORMAT, "version": 1}), encoding="utf-8")
    monkeypatch.setattr(export_module, "exporters", lambda: {"fake": _writing({"a.txt": "a\n"})})
    write_export(read_model_file(model_path), model_path, "fake", ExportOptions(), out)
    assert not (out / "vehicle.params").exists()
    assert (out / "notes.txt").exists() and (out / "a.txt").exists()
    assert _read_manifest(out)["version"] == 2
    # a version 1 manifest's vehicle.params stays when the new export writes one
    (out / "manifest.json").write_text(
        json.dumps({"format": EXPORT_FORMAT, "version": 1}), encoding="utf-8")
    monkeypatch.setattr(export_module, "exporters", lambda: {
        "fake": _writing({"vehicle.params": "new\n"})})
    write_export(read_model_file(model_path), model_path, "fake", ExportOptions(), out)
    assert (out / "vehicle.params").read_text(encoding="utf-8") == "new\n"


def test_a_manifest_cannot_make_the_export_delete_outside_its_folder(monkeypatch, model_path,
                                                                     tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    out = tmp_path / "out"
    out.mkdir()
    outside = tmp_path / "precious.txt"
    outside.write_text("keep", encoding="utf-8")
    (out / "manifest.json").write_text(json.dumps({
        "format": EXPORT_FORMAT, "version": 2, "files": ["../precious.txt"]}), encoding="utf-8")
    monkeypatch.setattr(export_module, "exporters", lambda: {"fake": _writing({"a.txt": "a\n"})})
    write_export(read_model_file(model_path), model_path, "fake", ExportOptions(), out)
    assert outside.read_text(encoding="utf-8") == "keep"


def test_an_exporter_that_cannot_load_is_an_export_error(monkeypatch, model_path, tmp_path):
    from spectra_flight.engine.model_file import read_model_file

    def broken():
        raise ImportError("No module named 'sphera_missing'")

    monkeypatch.setattr(export_module, "entry_points", lambda group: [
        SimpleNamespace(name="sphera", load=broken)])
    out = tmp_path / "out"
    with pytest.raises(ExportError, match="the exporter 'sphera' could not be loaded: .*"
                                          "sphera_missing"):
        write_export(read_model_file(model_path), model_path, "sphera", ExportOptions(), out)
    assert not out.exists()


def test_a_built_in_exporter_that_cannot_load_is_a_bug(monkeypatch, model_path, tmp_path):
    """A built-in exporter (sih, gazebo) is spectra-flight's own module: one that fails to load
    is a bug, not an ExportError (which the CLI reports as an unusable file, exit 2)."""
    from spectra_flight.engine.model_file import read_model_file

    monkeypatch.setattr(export_module, "entry_points", lambda group: [])
    monkeypatch.setitem(export_module._BUILTIN, "sih",
                        "spectra_flight.engine.export.no_such_module_here:export")
    out = tmp_path / "out"
    with pytest.raises(Exception, match="the built-in exporter 'sih' could not be loaded: "
                                        "ModuleNotFoundError") as raised:
        write_export(read_model_file(model_path), model_path, "sih", ExportOptions(), out)
    assert not isinstance(raised.value, ExportError)
