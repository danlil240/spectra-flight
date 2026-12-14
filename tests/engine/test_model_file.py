"""The model file (format spectra-flight-model, version 3) and build_model, which fits several
logs together into it (docs/design/2026-11-22-vehicle-model-multicopter.md, "The model file")."""

from __future__ import annotations

import dataclasses
import functools
import hashlib
import math
import os
import re
import types
from pathlib import Path

import numpy as np
import pytest
import yaml

from spectra_flight.engine import model_file, pipeline
from spectra_flight.engine.analyzers import drag
from spectra_flight.engine.analyzers.base import AnalyzerOutput
from spectra_flight.engine.analyzers.model import build, grade
from spectra_flight.engine.analyzers.model.build import NOT_MODELLED, ModelBuildError, build_model
from spectra_flight.engine.analyzers.model.fit import KEYS, NO_SETPOINTS
from spectra_flight.engine.analyzers.model.samples import HOLDOUT_GUARD_S, holdout_spans
from spectra_flight.engine.model_file import (
    COEFFICIENTS,
    GRADES_BY_SOURCE,
    MODEL_FORMAT,
    MODEL_VERSION,
    MODEL_VERSIONS,
    Coefficient,
    ModelFile,
    ModelFileError,
    file_sha256,
    read_model_file,
    write_model_file,
    write_text_atomic,
)
from spectra_flight.engine.vehicle_file import VehicleData, with_mass
from tests.synth import MODEL_KNOBS, model_flight_log, quad_hover_log

SPEC_ORDER = ("format", "version", "vehicle", "type", "engine_version", "created", "flights",
              "geometry", "coefficients", "not_modelled")
DURATION_S = 150.0  # long enough for every coefficient, short enough to keep the tests quick


def _coefficients(**kw) -> dict[str, Coefficient]:
    """One of every coefficient the v1 contract names; a few of each source."""
    out = {name: Coefficient(None, "", "none", "not_determined", None, "not determined: why")
           for name in COEFFICIENTS}
    out.update(
        thrust_per_kg=Coefficient(4.96, "m/s^2", "A", "identified", (4.88, 5.03)),
        a=Coefficient(0.3, "", "none", "log_parameter", None,
                      "not determined, held at the autopilot's value"),
        c=Coefficient(0.0, "", "none", "default", None, "not determined: no voltage"),
        inertia_xx=Coefficient(0.025, "kg m^2", "n/a", "measured", None, "measured"),
        inertia_zz=Coefficient(None, "kg m^2", "none", "not_determined", None,
                               "needs torque_to_thrust_m (thrust stand)"),
        mass=Coefficient(2.1, "kg", "n/a", "vehicle_file"),
        bcoef_x=Coefficient(41.0, "kg/m^2", "B", "identified", None, "from the drag fit"),
    )
    out.update(kw)
    return out


def _model(**kw) -> ModelFile:
    base = dict(
        vehicle="quad_x500",
        type="multicopter",
        engine_version="0.1.0.dev0",
        created="2026-11-22T10:00:00Z",
        flights=[{"log": "flights/a.ulg", "sha256": "ab" * 32, "duration_s": 612.4,
                  "mass_kg": 2.1, "mass_source": "file", "trim_rad_s2": [0.12, -0.05, 0.01],
                  "v_ref": 15.8, "w_z_source": "ground velocity", "thr_mdl_fac": None,
                  "holdout_s": [], "fitted": True}],
        geometry={"source": "vehicle_file", "rotor_count": 1,
                  "rotors": [{"x": 0.15, "y": 0.15, "spin": 1}]},
        coefficients=_coefficients(),
        not_modelled=list(NOT_MODELLED),
    )
    return ModelFile(**{**base, **kw})


# --- the file --------------------------------------------------------------------------------


def test_write_then_read_gives_an_equal_model(tmp_path):
    model = _model()
    path = tmp_path / "model.yaml"
    write_model_file(model, path)
    assert read_model_file(path) == model


def test_keys_are_written_in_the_spec_order(tmp_path):
    path = tmp_path / "model.yaml"
    write_model_file(_model(), path)
    text = path.read_text(encoding="utf-8")
    top = [m[1] for m in re.finditer(r"^([a-z_]+):", text, re.MULTILINE)]
    assert top[: len(SPEC_ORDER)] == list(SPEC_ORDER)
    data = yaml.safe_load(text)
    assert data["format"] == MODEL_FORMAT == "spectra-flight-model"
    assert data["version"] == MODEL_VERSION == 3
    assert list(data["coefficients"]["thrust_per_kg"]) == [
        "value", "interval", "unit", "grade", "source"]
    assert list(data["flights"][0]) == [
        "log", "sha256", "duration_s", "mass_kg", "mass_source", "trim_rad_s2", "v_ref",
        "w_z_source", "thr_mdl_fac", "holdout_s", "fitted"]


def test_a_not_determined_coefficient_is_null_with_a_note(tmp_path):
    path = tmp_path / "model.yaml"
    write_model_file(_model(), path)
    entry = yaml.safe_load(path.read_text(encoding="utf-8"))["coefficients"]["inertia_zz"]
    assert entry["value"] is None and entry["source"] == "not_determined"
    assert entry["note"]


@pytest.mark.parametrize("coefficient, key", [
    (Coefficient(1.0, "kg m^2", "none", "not_determined", None, "why"), "value"),
    (Coefficient(None, "kg m^2", "none", "not_determined"), "note"),
    (Coefficient(None, "kg", "A", "identified"), "value"),
])
def test_an_inconsistent_coefficient_is_not_written(tmp_path, coefficient, key):
    path = tmp_path / "model.yaml"
    with pytest.raises(ModelFileError, match=rf"coefficients\.mu_z\.{key}"):
        write_model_file(_model(coefficients=_coefficients(mu_z=coefficient)), path)
    assert list(tmp_path.iterdir()) == []  # nothing written, not even a temporary file


def _edited(tmp_path, edit) -> Path:
    path = tmp_path / "model.yaml"
    write_model_file(_model(), path)
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    edit(data)
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return path


@pytest.mark.parametrize("edit, key", [
    (lambda d: d.update(format="spectra-flight-results"), "format"),
    (lambda d: d.update(version=4), "version"),
    (lambda d: d["coefficients"]["thrust_per_kg"].pop("unit"),
     r"coefficients\.thrust_per_kg\.unit"),
    (lambda d: d["coefficients"]["a"].update(source="guessed"), r"coefficients\.a\.source"),
    (lambda d: d["coefficients"]["a"].update(grade="D"), r"coefficients\.a\.grade"),
    (lambda d: d["coefficients"]["a"].update(interval=[1.0]), r"coefficients\.a\.interval"),
    (lambda d: d.pop("geometry"), "geometry"),
    (lambda d: d.update(colour="red"), "colour"),
])
def test_a_file_that_cannot_be_used_names_the_key(tmp_path, edit, key):
    path = _edited(tmp_path, edit)
    with pytest.raises(ModelFileError, match=key) as error:
        read_model_file(path)
    assert str(path) in str(error.value)


def _rotor(**kw) -> dict:
    return {"x": 0.15, "y": 0.15, "spin": 1, **kw}


def _coefficient(name: str, **kw):
    return lambda d: d["coefficients"][name].update(**kw)


@pytest.mark.parametrize("edit, key", [
    # version: the integer 1 only; type multicopter; text is text
    (lambda d: d.update(version=1.0), "version"),
    (lambda d: d.update(version=True), "version"),
    (lambda d: d.update(version="1"), "version"),
    (lambda d: d.update(type="submarine"), "type"),
    (lambda d: d.update(vehicle=3), "vehicle"),
    # geometry: source, rotor_count, rotor_count rotors of x, y, spin
    (lambda d: d.update(geometry=[]), "geometry"),
    (lambda d: d["geometry"].update(source="guess"), r"geometry\.source"),
    (lambda d: d["geometry"].pop("source"), r"geometry\.source"),
    (lambda d: d["geometry"].update(rotor_count=1.0), r"geometry\.rotor_count"),
    (lambda d: d["geometry"].update(rotor_count=0), r"geometry\.rotor_count"),
    (lambda d: d["geometry"].update(rotor_count=2), r"geometry\.rotors"),
    (lambda d: d["geometry"].update(rotors={"x": 0.1}), r"geometry\.rotors"),
    (lambda d: d["geometry"].update(rotors=[_rotor(x="0.15")]), r"geometry\.rotors\[0\]\.x"),
    (lambda d: d["geometry"].update(rotors=[_rotor(y=None)]), r"geometry\.rotors\[0\]\.y"),
    (lambda d: d["geometry"].update(rotors=[_rotor(spin=0)]), r"geometry\.rotors\[0\]\.spin"),
    (lambda d: d["geometry"].update(rotors=[_rotor(spin=1.0)]), r"geometry\.rotors\[0\]\.spin"),
    (lambda d: d["geometry"]["rotors"][0].pop("spin"), r"geometry\.rotors\[0\]\.spin"),
    (lambda d: d["geometry"]["rotors"][0].update(z=0.0), r"geometry\.rotors\[0\]\.z"),
    (lambda d: d["geometry"].update(colour="red"), r"geometry\.colour"),
    # flights: at least one; log text, sha256 64 hex digits, the known keys' types
    (lambda d: d.update(flights=[]), "flights"),
    (lambda d: d["flights"][0].update(log=7), r"flights\[0\]\.log"),
    (lambda d: d["flights"][0].update(log=""), r"flights\[0\]\.log"),
    (lambda d: d["flights"][0].update(sha256="ab" * 31), r"flights\[0\]\.sha256"),
    (lambda d: d["flights"][0].update(sha256="xy" * 32), r"flights\[0\]\.sha256"),
    (lambda d: d["flights"][0].update(sha256=12), r"flights\[0\]\.sha256"),
    (lambda d: d["flights"][0].update(duration_s="long"), r"flights\[0\]\.duration_s"),
    (lambda d: d["flights"][0].update(trim_rad_s2=[0.1]), r"flights\[0\]\.trim_rad_s2"),
    (lambda d: d["flights"][0].update(mass_source=2), r"flights\[0\]\.mass_source"),
    (lambda d: d["flights"][0].update(pilot="me"), r"flights\[0\]\.pilot"),
    # coefficients: every name of the contract, and no other
    (lambda d: d["coefficients"].pop("eff_y"), r"coefficients\.eff_y"),
    (lambda d: d["coefficients"].pop("bcoef_y"), r"coefficients\.bcoef_y"),
    (lambda d: d["coefficients"].update(eff_w=dict(d["coefficients"]["eff_x"])),
     r"coefficients\.eff_w"),
    # the grade goes with the source (GRADES_BY_SOURCE), a value with any source but
    # not_determined, an interval with identified only
    (_coefficient("eff_x", value=1.0, grade="A"), r"coefficients\.eff_x\.value"),
    (_coefficient("inertia_zz", grade="A"), r"coefficients\.inertia_zz\.grade"),
    (_coefficient("thrust_per_kg", grade="n/a"), r"coefficients\.thrust_per_kg\.grade"),
    (_coefficient("thrust_per_kg", grade="none"), r"coefficients\.thrust_per_kg\.grade"),
    (_coefficient("mass", grade="A"), r"coefficients\.mass\.grade"),
    (_coefficient("mass", grade="none"), r"coefficients\.mass\.grade"),
    (_coefficient("a", grade="B"), r"coefficients\.a\.grade"),
    (_coefficient("mass", interval=[2.0, 2.2]), r"coefficients\.mass\.interval"),
    # unit and note are text
    (_coefficient("thrust_per_kg", unit=5), r"coefficients\.thrust_per_kg\.unit"),
    (_coefficient("thrust_per_kg", unit=None), r"coefficients\.thrust_per_kg\.unit"),
    (_coefficient("a", note=3), r"coefficients\.a\.note"),
    (lambda d: d.update(excitation={"lift": 1.0}), r"excitation\.lift"),
])
def test_the_v1_contract_names_the_key_it_breaks(tmp_path, edit, key):
    path = _edited(tmp_path, edit)
    with pytest.raises(ModelFileError, match=key) as error:
        read_model_file(path)
    assert str(path) in str(error.value)


def _flight_model(**kw) -> ModelFile:
    flight = _model().flights[0] | {"thr_mdl_fac": 0.3,
                                    "holdout_s": [(60.0, 80.0), (140.0, 160.0)]} | kw
    return _model(flights=[flight])


def test_a_damping_fitted_without_the_moment_is_not_compared_to_one_with_it():
    """A single log may leave the speed stability out where the joint fit has it: its damping
    then holds a part of the moment, which says nothing of the vehicle."""
    def fit(damping, **held):
        both = ("damp_x", "damp_y")
        return types.SimpleNamespace(
            held=held, lag_split=False, values=dict.fromkeys(KEYS, math.nan) | dict.fromkeys(
                both, damping),
            intervals=dict.fromkeys(KEYS, (math.nan, math.nan)) | dict.fromkeys(
                both, (damping - 0.1, damping + 0.1)))
    grades = dict.fromkeys(KEYS, grade.CoefficientGrade("B", None))
    joint, alone = fit(0.8), fit(0.2, speed_x="too uncertain")
    (only,) = build.disagreements(Path("a.ulg"), joint, grades, alone, grades)
    assert "on damp_y" in only


def test_dampings_fitted_beside_parts_of_the_moment_are_not_compared():
    """Both fits hold the speed stability, one at 0 and one at the part it kept."""
    def fit(damping, speed_x):
        return types.SimpleNamespace(
            held={"speed_x": "weak"}, lag_split=False,
            values=dict.fromkeys(KEYS, math.nan) | {"damp_x": damping, "speed_x": speed_x},
            intervals=dict.fromkeys(KEYS, (math.nan, math.nan)) | {
                "damp_x": (damping - 0.1, damping + 0.1)})
    grades = dict.fromkeys(KEYS, grade.CoefficientGrade("B", None))

    def warned(joint, alone):
        return build.disagreements(Path("a.ulg"), fit(0.8, joint), grades, fit(0.2, alone), grades)

    assert warned(-0.7, 0.0) == [] == warned(-0.7, -0.2)
    assert len(warned(0.0, 0.0)) == 1


def test_version_3_round_trip(tmp_path):
    model = _flight_model()
    path = tmp_path / "model.yaml"
    write_model_file(model, path)
    text = path.read_text(encoding="utf-8")
    assert "\nversion: 3\n" in text
    assert "holdout_s: [[60.0, 80.0], [140.0, 160.0]]" in text
    assert MODEL_VERSIONS == (1, 2, 3)
    assert read_model_file(path) == model


def _without_speed(data):
    for key in ("speed_x", "speed_y"):
        data["coefficients"].pop(key)


@pytest.mark.parametrize("version", (1, 2))
def test_an_older_file_has_no_speed_moment_and_says_so(tmp_path, version):
    def edit(data):
        data["version"] = version
        _without_speed(data)
    path = (_version_1(tmp_path) if version == 1 else _edited(tmp_path, edit))
    model = read_model_file(path)
    assert set(model.coefficients) == set(COEFFICIENTS)
    for key in ("speed_x", "speed_y"):
        assert model.coefficients[key].source == "not_determined"
        assert f"version {version}" in model.coefficients[key].note
    again = tmp_path / "again.yaml"
    write_model_file(model, again)  # what was read can be written
    assert read_model_file(again) == model


def test_version_3_needs_the_speed_moment_and_version_2_refuses_it(tmp_path):
    with pytest.raises(ModelFileError, match=r"coefficients\.speed_x is missing"):
        read_model_file(_edited(tmp_path, _without_speed))
    with pytest.raises(ModelFileError, match=r"coefficients\.speed_x is not a coefficient"):
        read_model_file(_edited(tmp_path, lambda d: d.update(version=2)))


def _version_1(tmp_path, edit=lambda d: None) -> Path:
    def to_v1(data):
        data["version"] = 1
        _without_speed(data)
        for key in ("thr_mdl_fac", "holdout_s", "fitted"):
            data["flights"][0].pop(key)
        edit(data)
    return _edited(tmp_path, to_v1)


def test_version_1_still_reads(tmp_path):
    model = read_model_file(_version_1(tmp_path))
    assert model.flights[0]["thr_mdl_fac"] is None
    assert model.flights[0]["holdout_s"] == []
    assert model.flights[0]["fitted"] is True
    speed = {k: model.coefficients[k] for k in ("speed_x", "speed_y")}
    assert model == _model(coefficients=_coefficients(**speed))


@pytest.mark.parametrize("key, value", [("holdout_s", [[60.0, 80.0]]), ("fitted", True)])
def test_version_1_rejects_the_new_keys(tmp_path, key, value):
    path = _version_1(tmp_path, lambda d: d["flights"][0].update({key: value}))
    with pytest.raises(ModelFileError, match=rf"flights\[0\]\.{key}"):
        read_model_file(path)


@pytest.mark.parametrize("value", ["yes", 1, None, "missing"])
def test_fitted_is_true_or_false(tmp_path, value):
    """Version 2's flights[].fitted: required, true or false (false: held out whole)."""
    def edit(data):
        if value == "missing":
            del data["flights"][0]["fitted"]
        else:
            data["flights"][0]["fitted"] = value

    path = _edited(tmp_path, edit)
    with pytest.raises(ModelFileError, match=r"flights\[0\]\.fitted") as error:
        read_model_file(path)
    assert str(path) in str(error.value)
    held = _flight_model(fitted=False)
    out = tmp_path / "held.yaml"
    write_model_file(held, out)
    assert "fitted: false" in out.read_text(encoding="utf-8")
    assert read_model_file(out) == held


@pytest.mark.parametrize("spans", [
    [[80, 60]], [[60, 80], [70, 90]], [[60]], [["a", 2]], [[60, 80], [20, 40]],
    [[60, float("nan")]], [[60, 80, 90]], "60-80", [[True, 80]],
])
def test_holdout_spans_are_checked(tmp_path, spans):
    path = _edited(tmp_path, lambda d: d["flights"][0].update(holdout_s=spans))
    with pytest.raises(ModelFileError, match=r"flights\[0\]\.holdout_s"):
        read_model_file(path)


def test_thr_mdl_fac_is_a_number_or_null(tmp_path):
    path = _edited(tmp_path, lambda d: d["flights"][0].update(thr_mdl_fac="x"))
    with pytest.raises(ModelFileError, match=r"flights\[0\]\.thr_mdl_fac"):
        read_model_file(path)


def test_flight_by_sha256():
    model = _flight_model()
    assert model.flight("ab" * 32) is model.flights[0]
    assert model.flight("cd" * 32) is None


def test_file_sha256(tmp_path):
    path = tmp_path / "x.bin"
    path.write_bytes(b"spectra" * 400_000)  # more than one read block
    assert file_sha256(path) == hashlib.sha256(path.read_bytes()).hexdigest()


def test_the_contract_names_every_coefficient_the_build_writes():
    assert set(COEFFICIENTS) == set(KEYS) | {
        "thrust_max", "mass", "inertia_xx", "inertia_yy", "inertia_zz", "torque_to_thrust",
        "bcoef_x", "bcoef_y", "mcoef"}
    assert GRADES_BY_SOURCE == {
        "identified": ("A", "B", "C"), "measured": ("n/a",), "vehicle_file": ("n/a",),
        "catalog_bench": ("n/a",), "catalog_derived": ("n/a",),
        "override": ("n/a",), "log_parameter": ("none", "n/a"), "default": ("none", "n/a"),
        "not_determined": ("none",)}


def test_a_missing_or_broken_file_is_a_model_file_error(tmp_path):
    with pytest.raises(ModelFileError, match="nope.yaml"):
        read_model_file(tmp_path / "nope.yaml")
    bad = tmp_path / "bad.yaml"
    bad.write_text("format: [", encoding="utf-8")
    with pytest.raises(ModelFileError, match="bad.yaml"):
        read_model_file(bad)


@pytest.mark.skipif(os.name == "nt", reason="POSIX file modes")
def test_the_file_has_the_usual_mode(tmp_path):
    mask = os.umask(0o022)
    try:
        path = tmp_path / "model.yaml"
        write_model_file(_model(), path)
        assert path.stat().st_mode & 0o777 == 0o644
    finally:
        os.umask(mask)


def test_write_text_atomic(tmp_path, monkeypatch):
    """The file holds the text; a write that fails leaves the old file and no temporary one."""
    path = tmp_path / "out.txt"
    write_text_atomic(path, "first\nα\n")
    assert path.read_bytes() == "first\nα\n".encode()

    def refuse(src, dst):
        raise OSError("refused")

    monkeypatch.setattr(model_file.os, "replace", refuse)
    with pytest.raises(OSError, match="refused"):
        write_text_atomic(path, "second\n")
    assert path.read_text(encoding="utf-8") == "first\nα\n"
    assert sorted(p.name for p in tmp_path.iterdir()) == ["out.txt"]


def test_an_unquoted_created_time_reads_as_text(tmp_path):
    path = tmp_path / "model.yaml"
    write_model_file(_model(), path)
    text = path.read_text(encoding="utf-8").replace("'2026-11-22T10:00:00Z'",
                                                    "2026-11-22T10:00:00Z")
    path.write_text(text, encoding="utf-8")
    assert read_model_file(path).created == "2026-11-22T10:00:00Z"


# --- build_context ---------------------------------------------------------------------------


def test_build_context_detects_and_segments():
    log = quad_hover_log()
    data = VehicleData(mass_kg=1.0)
    ctx = pipeline.build_context(log, data)
    assert ctx.log is log and ctx.vehicle_data is data
    assert ctx.vehicle.vehicle_class == "multicopter"
    assert ctx.segments.in_air
    assert pipeline.build_context(log).vehicle_data is None


# --- build_model -----------------------------------------------------------------------------


@functools.cache
def _synthetic(name: str):
    knobs = {
        "a": {},
        "b": {"seed": 2},
        "heavy": {"seed": 3, "t_max_n": 6.0},
        "gappy": {},
        "fac0": {"seed": 4, "thr_mdl_fac_param": 0.0},
        "wide": {"seed": 5, "positions": tuple((1.25 * x, 1.25 * y)
                                               for x, y in MODEL_KNOBS["positions"])},
        "nosp": {"seed": 6},
    }
    if name == "fixed_wing":
        return quad_hover_log(vehicle_type=2)
    if name == "nosp":  # no rate setpoints: no instruments
        log = model_flight_log(duration_s=DURATION_S, **knobs[name])
        return dataclasses.replace(log, topics={
            k: v for k, v in log.topics.items() if k[0] != "vehicle_rates_setpoint"})
    return model_flight_log(duration_s=DURATION_S, **knobs[name])


@pytest.fixture
def logs(tmp_path, monkeypatch):
    """Placeholder files on disk (their bytes give the hashes); pipeline.load_ulog returns the
    synthetic flight named by the file's stem."""

    def load(path, topics=None):
        path = Path(path)
        return dataclasses.replace(_synthetic(path.stem), path=path)

    monkeypatch.setattr(pipeline, "load_ulog", load)

    def make(*names: str) -> list[Path]:
        paths = []
        for name in names:
            path = tmp_path / f"{name}.ulg"
            path.write_bytes(f"placeholder {name}".encode())
            paths.append(path)
        return paths

    return make


def _vehicle() -> VehicleData:
    return VehicleData(vehicle="synthetic_quad", mass_kg=MODEL_KNOBS["mass_kg"],
                       mass_source="file", rotor_positions_m=MODEL_KNOBS["positions"],
                       torque_to_thrust_m=MODEL_KNOBS["kappa"], source="vehicle.yaml")


@pytest.fixture(scope="module")
def two_of_one_vehicle(tmp_path_factory):
    """build_model on two flights of one vehicle (its own module-wide load_ulog patch)."""
    folder = tmp_path_factory.mktemp("two")
    paths = []
    for name in ("a", "b"):
        path = folder / f"{name}.ulg"
        path.write_bytes(f"placeholder {name}".encode())
        paths.append(path)
    patch = pytest.MonkeyPatch()
    patch.setattr(pipeline, "load_ulog", lambda p, topics=None: dataclasses.replace(
        _synthetic(Path(p).stem), path=Path(p)))
    stages = []
    try:
        model, warnings = build_model(paths, _vehicle(), lambda s, f: stages.append((s, f)))
    finally:
        patch.undo()
    return paths, model, warnings, stages


def test_two_flights_of_one_vehicle(two_of_one_vehicle):
    paths, model, warnings, stages = two_of_one_vehicle
    assert warnings == []
    c = model.coefficients
    assert c["thrust_per_kg"].value == pytest.approx(5.0, rel=0.05)
    assert c["thrust_per_kg"].source == "identified" and c["thrust_per_kg"].grade in "AB"
    assert c["thrust_max"].unit == "N" and c["thrust_max"].value == pytest.approx(5.0, rel=0.05)
    assert [f["log"] for f in model.flights] == [p.as_posix() for p in paths]
    for flight, path in zip(model.flights, paths, strict=True):
        assert flight["sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()
        assert flight["mass_kg"] == 1.0 and flight["mass_source"] == "file"
        assert len(flight["trim_rad_s2"]) == 3 and flight["v_ref"] > 14.0
        assert flight["w_z_source"] == "ground velocity"
        assert flight["duration_s"] == pytest.approx(DURATION_S, abs=1.0)
    assert model.vehicle == "synthetic_quad" and model.type == "multicopter"
    assert re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ", model.created)
    assert model.geometry["source"] == "vehicle_file" and model.geometry["rotor_count"] == 4
    assert [r["spin"] for r in model.geometry["rotors"]] == list(MODEL_KNOBS["spins"])
    assert model.not_modelled == list(NOT_MODELLED)
    assert "rotor inertia" in model.not_modelled and "ground effect" in model.not_modelled
    assert stages and stages[-1][1] == 1.0
    assert all(0.0 <= f <= 1.0 for _, f in stages)


def test_every_coefficient_has_its_source(two_of_one_vehicle):
    _, model, _, _ = two_of_one_vehicle
    c = model.coefficients
    for key in ("thrust_per_kg", "a", "c", "lag_total", "eff_x", "eff_y", "eff_z", "damp_x",
                "damp_y", "damp_z", "mu_z"):
        assert c[key].source == "identified", (key, c[key])
    assert c["mass"] == Coefficient(1.0, "kg", "n/a", "vehicle_file", None,
                                    "from the vehicle file (vehicle.yaml)")
    assert c["torque_to_thrust"].source == "measured"
    assert c["torque_to_thrust"].value == MODEL_KNOBS["kappa"]
    for ii, truth in zip(("xx", "yy", "zz"), MODEL_KNOBS["inertia"], strict=True):
        assert c[f"inertia_{ii}"].source == "identified"
        assert c[f"inertia_{ii}"].value == pytest.approx(truth, rel=0.10)
    assert set(model.excitation) == {"thrust", "roll", "pitch", "yaw"}


def test_the_model_writes_and_reads_back(two_of_one_vehicle, tmp_path):
    _, model, _, _ = two_of_one_vehicle
    path = tmp_path / "out" / "model.yaml"
    path.parent.mkdir()
    write_model_file(model, path)
    assert read_model_file(path) == model


def test_flights_that_disagree_warn_naming_the_log(logs):
    first, heavy = logs("a", "heavy")
    _, warnings = build_model([first, heavy], _vehicle())
    named = [w for w in warnings if str(heavy) in w]
    assert named and all("its own fit disagrees with the joint one" in w for w in named)
    assert any("thrust_per_kg" in w for w in named)


def test_without_a_mass_no_newtons_and_held_parts_say_so(logs):
    (path,) = logs("a")
    model, warnings = build_model([path], None)
    c = model.coefficients
    assert warnings == []
    assert c["thrust_max"].source == "not_determined" and c["thrust_max"].value is None
    assert "mass" in c["thrust_max"].note
    assert c["mass"].source == "not_determined" and "--mass-kg" in c["mass"].note
    assert c["torque_to_thrust"].source == "not_determined"
    assert c["inertia_zz"].source == "not_determined"
    assert model.geometry["source"] == "log_parameters"
    assert model.vehicle  # the airframe, without a vehicle file
    assert model.flights[0]["mass_kg"] is None


def test_mass_override_is_its_own_source(logs):
    (path,) = logs("a")
    model, _ = build_model([path], with_mass(None, 1.0))
    assert model.coefficients["mass"].source == "override"
    assert model.coefficients["thrust_max"].value == pytest.approx(5.0, rel=0.05)
    assert model.flights[0]["mass_source"] == "override"


def test_drag_not_determined_with_the_drag_jobs_reason(logs):
    (path,) = logs("a")
    model, _ = build_model([path], _vehicle())
    for key, unit in (("bcoef_x", "kg/m^2"), ("bcoef_y", "kg/m^2"), ("mcoef", "1/s")):
        entry = model.coefficients[key]
        assert entry.source == "not_determined" and entry.value is None and entry.unit == unit
        assert "Drag not measured" in entry.note and "straight legs" in entry.note


def test_drag_from_a_graded_drag_fit(logs, monkeypatch):
    first, second = logs("a", "b")
    graded = {"drag.grade": 2.0, "drag.bcoef_x": 41.0, "drag.bcoef_y": 47.0, "drag.mcoef": 0.15,
              "drag.wind_north_ms": 3.0, "drag.wind_east_ms": -2.0}

    def fake(ctx):
        if ctx.log.path.stem == "b":
            return AnalyzerOutput(measures=dict(graded))
        return AnalyzerOutput(measures={"drag.grade": 1.0})

    monkeypatch.setattr(drag, "run", fake)
    winds = {}
    real = build.model_samples

    def spy(ctx, wind_ne=None):
        winds[ctx.log.path.stem] = wind_ne
        return real(ctx, wind_ne)

    monkeypatch.setattr(build, "model_samples", spy)
    model, _ = build_model([first, second], _vehicle())
    assert winds == {"a": None, "b": (3.0, -2.0)}  # (north, east), as the drag job gives it
    c = model.coefficients
    assert c["bcoef_x"] == Coefficient(41.0, "kg/m^2", "B", "identified", None,
                                       f"from the drag fit of {second.as_posix()}, grade B")
    assert c["bcoef_y"].value == 47.0 and c["mcoef"].value == 0.15 and c["mcoef"].unit == "1/s"
    assert [f["w_z_source"] for f in model.flights] == ["ground velocity", "wind"]


def test_a_drag_job_that_fails_leaves_the_drag_not_determined(logs, monkeypatch):
    """`analyze` isolates a failing analyzer; the model command must too: the model builds,
    the drag coefficients say why they are missing, with the logs' paths as POSIX paths."""

    def broken(ctx):
        raise RuntimeError("boom")

    monkeypatch.setattr(drag, "run", broken)
    first, second = logs("a", "b")
    model, _ = build_model([first, second], _vehicle())
    for key in ("bcoef_x", "bcoef_y", "mcoef"):
        entry = model.coefficients[key]
        assert entry.source == "not_determined" and entry.value is None
        assert "the drag job failed: RuntimeError: boom" in entry.note
        assert first.as_posix() in entry.note and second.as_posix() in entry.note
    assert [f["w_z_source"] for f in model.flights] == ["ground velocity"] * 2
    assert model.coefficients["thrust_per_kg"].source == "identified"
    assert not [c.note for c in model.coefficients.values() if "\\" in c.note]


def test_drag_graded_c_is_not_used(logs, monkeypatch):
    (path,) = logs("a")
    monkeypatch.setattr(drag, "run", lambda ctx: AnalyzerOutput(measures={
        "drag.grade": 1.0, "drag.bcoef_x": 41.0, "drag.wind_north_ms": 3.0,
        "drag.wind_east_ms": -2.0}))
    model, _ = build_model([path], _vehicle())
    assert model.coefficients["bcoef_x"].source == "not_determined"
    assert "grade C" in model.coefficients["bcoef_x"].note
    assert model.flights[0]["w_z_source"] == "ground velocity"


@pytest.mark.parametrize("name, words", [
    ("missing", "cannot read"),
    ("fixed_wing", "not a multicopter"),
])
def test_a_log_that_cannot_be_used_names_it(logs, tmp_path, name, words):
    (good,) = logs("a")
    bad = tmp_path / f"{name}.ulg"
    if name != "missing":
        bad.write_bytes(b"placeholder")
    with pytest.raises(ModelBuildError, match=words) as error:
        build_model([good, bad], _vehicle())
    assert str(bad) in str(error.value)


def test_a_log_not_applicable_for_the_model_names_it(logs):
    (path,) = logs("a")
    data = dataclasses.replace(_vehicle(), rotor_positions_m=((0.2, 0.2),) * 6)
    with pytest.raises(ModelBuildError, match="rotor_positions_m") as error:
        build_model([path], data)
    assert str(path) in str(error.value)


def test_no_logs_is_an_error():
    with pytest.raises(ModelBuildError):
        build_model([], None)


def test_every_coefficient_not_determined_still_builds(logs, monkeypatch):
    (path,) = logs("a")
    none = build.CoefficientGrade("none", "not determined: synthetic")
    monkeypatch.setattr(build, "grade_fit", lambda fit: dict.fromkeys(build.KEYS, none))
    model, _ = build_model([path], None)
    assert not [k for k, c in model.coefficients.items() if c.source == "identified"]
    assert all(c.note for c in model.coefficients.values() if c.source == "not_determined")


def test_a_log_the_fit_cannot_use_is_named_among_good_logs(logs, monkeypatch):
    """Every stretch of one log shorter than the fit's minimum: that log is named."""
    real = build.model_samples

    def chopped(ctx, wind_ne=None):
        s = real(ctx, wind_ne)
        if ctx.log.path.stem != "gappy":
            return s
        piece = np.floor((s.t - s.t[0]) / 0.5).astype(np.int64)  # 0.5 s stretches
        return dataclasses.replace(s, stretch=np.unique(piece, return_inverse=True)[1])

    monkeypatch.setattr(build, "model_samples", chopped)
    good, gappy, other = logs("a", "gappy", "b")
    with pytest.raises(ModelBuildError, match="no stretch of at least 1 s") as error:
        build_model([good, gappy, other], _vehicle())
    assert str(gappy) in str(error.value)
    assert str(good) not in str(error.value) and str(other) not in str(error.value)


def test_excitation_uses_each_flights_own_geometry(logs, monkeypatch):
    seen = []
    real = build.excitation

    def spy(fit, flights):
        seen.extend(g for _, g in flights)
        return real(fit, flights)

    monkeypatch.setattr(build, "excitation", spy)
    first, wide = logs("a", "wide")
    _, warnings = build_model([first, wide], None)  # each log's own CA_ROTORn positions
    assert any("rotor positions" in w for w in warnings)
    assert [float(g.x[0]) for g in seen] == [0.2, 0.25]


def test_a_log_without_setpoints_is_named_in_the_bias_note(logs):
    """One log without rate setpoints leaves every axis to least squares: the note says
    which."""
    first, bare = logs("a", "nosp")
    model, _ = build_model([first, bare], _vehicle())
    named = f"{NO_SETPOINTS} ({bare.as_posix()} logs no vehicle_rates_setpoint)"
    for key in ("eff_x", "damp_y", "eff_z", "lag_total"):
        assert named in model.coefficients[key].note, key
    assert first.as_posix() not in model.coefficients["eff_x"].note


def test_logs_flying_different_thr_mdl_fac_warn(logs):
    first, fac0 = logs("a", "fac0")
    _, warnings = build_model([first, fac0], _vehicle())
    said = [w for w in warnings if "THR_MDL_FAC" in w]
    assert len(said) == 1 and str(first) in said[0] and str(fac0) in said[0]
    assert "0.3" in said[0] and ": 0" in said[0]


@pytest.mark.parametrize("logged, source", [(True, "log_parameter"), (False, "default")])
def test_a_held_thrust_curve_says_where_its_value_comes_from(logged, source):
    entry = {"value": 0.0 if not logged else 0.3, "interval": None, "grade": "none",
             "source": "held", "unit": "", "note": "not determined, held"}
    fit = types.SimpleNamespace(held={"a": "not determined, held"})
    c = build._from_block("a", entry, fit, a_logged=logged)
    assert c.source == source and c.grade == "none" and c.value == entry["value"]
    assert build._from_block("c", {**entry, "value": 0.0}, fit).source == "default"


# --- hold-out -----------------------------------------------------------------------------------


def _in_air(path: Path) -> list[tuple[float, float]]:
    ctx = pipeline.build_context(_synthetic(path.stem))
    return [(s.t0, s.t1) for s in ctx.segments.in_air]


def _close(a, b) -> bool:
    return a is b or (a is not None and b is not None and a == pytest.approx(b, rel=1e-9))


def _same_coefficients(first: ModelFile, second: ModelFile) -> None:
    assert first.coefficients.keys() == second.coefficients.keys()
    for name, c in first.coefficients.items():
        other = second.coefficients[name]
        assert _close(c.value, other.value), name
        assert (c.interval is None) == (other.interval is None), name
        if c.interval is not None:
            assert all(_close(x, y) for x, y in zip(c.interval, other.interval, strict=True))


def test_holdout_every_is_recorded(logs):
    (path,) = logs("a")
    model, warnings = build_model([path], None, holdout_every=4)
    spans = holdout_spans(_in_air(path), 4)
    assert spans
    assert model.flights[0]["holdout_s"] == [pytest.approx(s) for s in spans]
    assert model.flights[0]["fitted"] is True
    assert not [w for w in warnings if "holdout-every" in w]
    plain, _ = build_model([path], None)
    assert plain.flights[0]["holdout_s"] == []


def test_holdout_every_that_holds_nothing_out_warns(logs):
    """A log too short for every Nth 20 s block: a warning naming it, not a silent in-sample."""
    a, b = logs("a", "b")
    model, warnings = build_model([a, b], None, holdout_every=40)
    assert [f["holdout_s"] for f in model.flights] == [[], []]
    for path in (a, b):
        said = [w for w in warnings if str(path) in w and "holdout-every" in w]
        assert said == [f"{path}: too short for --holdout-every 40: nothing is held out"], said


def test_the_fit_does_not_see_the_holdout(logs, monkeypatch):
    (path,) = logs("a")
    spans = holdout_spans(_in_air(path), 4)
    log = _synthetic("a")
    rng = np.random.default_rng(7)
    topics = dict(log.topics)
    for key, columns in ((("vehicle_angular_velocity", 0),
                          [f"xyz_derivative[{i}]" for i in range(3)]),
                         (("vehicle_acceleration", 0), ["xyz[2]"])):
        table = dict(topics[key])
        inside = np.zeros(len(table["timestamp"]), dtype=bool)
        for t0, t1 in spans:
            inside |= (table["timestamp"] >= t0) & (table["timestamp"] < t1)
        for column in columns:
            values = np.array(table[column], dtype=np.float64)
            values[inside] = 50.0 * rng.standard_normal(int(inside.sum()))
            table[column] = values
        topics[key] = table
    corrupt = dataclasses.replace(log, topics=topics)
    base = pipeline.load_ulog  # the fixture's: by stem
    monkeypatch.setattr(pipeline, "load_ulog", lambda p, topics=None: (
        dataclasses.replace(corrupt, path=Path(p)) if Path(p).stem == "bad"
        else base(p, topics)))
    bad = path.with_name("bad.ulg")
    bad.write_bytes(b"placeholder bad")
    clean, _ = build_model([path], None, holdout_every=4)
    dirty, _ = build_model([bad], None, holdout_every=4)
    assert dirty.flights[0]["holdout_s"] == clean.flights[0]["holdout_s"]
    _same_coefficients(clean, dirty)


def test_a_held_out_log(logs):
    a, b = logs("a", "b")
    model, _ = build_model([a, b], None, holdout_logs=[b])
    alone, _ = build_model([a], None)
    held = model.flight(file_sha256(b))
    assert held is not None
    assert held["holdout_s"] == [pytest.approx(s) for s in _in_air(b)]
    assert held["trim_rad_s2"] is None and held["v_ref"] is None
    assert held["fitted"] is False
    assert held["thr_mdl_fac"] == pytest.approx(_synthetic("b").params["THR_MDL_FAC"])
    fitted = model.flight(file_sha256(a))
    assert fitted["holdout_s"] == [] and fitted["trim_rad_s2"] is not None
    assert fitted["fitted"] is True
    assert [f["log"] for f in model.flights] == [a.as_posix(), b.as_posix()]
    _same_coefficients(model, alone)


def test_a_held_out_log_need_not_be_among_the_logs(logs):
    a, b = logs("a", "b")
    model, _ = build_model([a], None, holdout_logs=[b])
    assert [f["log"] for f in model.flights] == [a.as_posix(), b.as_posix()]
    assert model.flight(file_sha256(b))["holdout_s"]


def test_the_same_log_under_two_names_is_refused(logs, tmp_path):
    """Two loaded logs of one SHA-256, fitted or held out: refused, naming both paths (else a
    fitted log listed again as held out would score as a hold-out on data the fit used)."""
    (a,) = logs("a")
    (tmp_path / "copy").mkdir()
    copy = tmp_path / "copy" / "a.ulg"  # the same stem: the fixture loads the same flight
    copy.write_bytes(a.read_bytes())
    for paths, held in (([copy, a], [copy]), ([a, copy], []), ([a], [copy])):
        with pytest.raises(ModelBuildError, match="the same log") as error:
            build_model(paths, None, holdout_logs=held)
        assert str(a) in str(error.value) and str(copy) in str(error.value), (paths, held)


def test_a_flight_listed_twice_is_refused(tmp_path):
    """One SHA-256 under two flights: the reader and the writer refuse it, naming the key."""
    def twice(data):
        data["flights"].append({**data["flights"][0], "log": "flights/copy.ulg"})

    path = _edited(tmp_path, twice)
    with pytest.raises(ModelFileError, match=r"flights\[1\]\.sha256") as error:
        read_model_file(path)
    assert str(path) in str(error.value) and "flights[0]" in str(error.value)
    flight = _model().flights[0]
    model = _model(flights=[flight, {**flight, "log": "flights/copy.ulg"}])
    out = tmp_path / "written.yaml"
    with pytest.raises(ModelFileError, match=r"flights\[1\]\.sha256"):
        write_model_file(model, out)
    assert not out.exists()


def test_nothing_left_to_fit(logs):
    a, b = logs("a", "b")
    with pytest.raises(ModelBuildError, match="no log is left to fit: every log is held out"):
        build_model([a, b], None, holdout_logs=[a, b])
    with pytest.raises(ModelBuildError, match="no log is left to fit"):
        build_model([], None, holdout_logs=[a])


def test_a_held_out_log_is_checked_against_the_fitted_ones(logs):
    a, wide = logs("a", "wide")
    _, warnings = build_model([a], None, holdout_logs=[wide])
    assert any(str(wide) in w and "rotor positions" in w for w in warnings)
    (plane,) = logs("fixed_wing")
    with pytest.raises(ModelBuildError, match="not a multicopter"):
        build_model([a], None, holdout_logs=[plane])


def test_the_fit_keeps_a_guard_from_the_holdout_spans(logs, monkeypatch):
    (path,) = logs("a")
    spans = holdout_spans(_in_air(path), 4)
    seen = []
    real = build.fit_model

    def spy(parts, *args, **kw):
        seen.extend(samples for samples, _ in parts)
        return real(parts, *args, **kw)

    monkeypatch.setattr(build, "fit_model", spy)
    build_model([path], None, holdout_every=4)
    assert seen
    for samples in seen:
        assert len(samples.t) > 0
        for t0, t1 in spans:
            near = (samples.t > t0 - HOLDOUT_GUARD_S) & (samples.t < t1 + HOLDOUT_GUARD_S)
            assert not near.any()


def test_a_slow_specific_force_is_not_interpolated_from_the_holdout(logs, monkeypatch):
    (path,) = logs("a")
    spans = holdout_spans(_in_air(path), 4)
    log = _synthetic("a")
    table = log.topics[("vehicle_acceleration", 0)]
    t_slow = np.arange(0.0, float(table["timestamp"][-1]), 0.05)  # 20 Hz against 250 Hz
    slow = {"timestamp": t_slow, **{k: np.interp(t_slow, table["timestamp"], table[k])
                                    for k in ("xyz[0]", "xyz[1]", "xyz[2]")}}
    inside = np.zeros(len(t_slow), dtype=bool)
    for t0, t1 in spans:
        inside |= (t_slow >= t0) & (t_slow < t1)
    noisy = dict(slow)
    noisy["xyz[2]"] = np.where(
        inside, 50.0 * np.random.default_rng(3).standard_normal(len(t_slow)), slow["xyz[2]"])
    variants = {
        "slow": dataclasses.replace(log, topics={**log.topics, ("vehicle_acceleration", 0): slow}),
        "noisy": dataclasses.replace(log, topics={**log.topics,
                                                  ("vehicle_acceleration", 0): noisy}),
    }
    monkeypatch.setattr(pipeline, "load_ulog", lambda p, topics=None: dataclasses.replace(
        variants[Path(p).stem], path=Path(p)))
    paths = []
    for name in variants:
        paths.append(path.with_name(f"{name}.ulg"))
        paths[-1].write_bytes(name.encode())
    clean, _ = build_model([paths[0]], None, holdout_every=4)
    dirty, _ = build_model([paths[1]], None, holdout_every=4)
    _same_coefficients(clean, dirty)


def test_a_guarded_sample_cannot_interpolate_from_inside_a_span():
    t0, t1 = 70.0, 90.0
    source = np.arange(0.0, 200.0, 0.05)  # a 20 Hz topic
    inside = (source >= t0) & (source < t1)
    t = np.arange(0.0, 200.0, 0.004)
    kept = t[~((t > t0 - HOLDOUT_GUARD_S) & (t < t1 + HOLDOUT_GUARD_S))]
    reach = np.searchsorted(source, kept, side="right")  # the two source samples np.interp uses
    used = np.stack([np.clip(reach - 1, 0, len(source) - 1), np.clip(reach, 0, len(source) - 1)])
    assert not inside[used].any()
