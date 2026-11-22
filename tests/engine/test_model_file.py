"""The model file (format spectra-flight-model, version 1) and build_model, which fits several
logs together into it (docs/design/2026-11-22-vehicle-model-multicopter.md, "The model file")."""

from __future__ import annotations

import dataclasses
import functools
import hashlib
import os
import re
import types
from pathlib import Path

import numpy as np
import pytest
import yaml

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers import drag
from spectra_flight.engine.analyzers.base import AnalyzerOutput
from spectra_flight.engine.analyzers.model import build
from spectra_flight.engine.analyzers.model.build import NOT_MODELLED, ModelBuildError, build_model
from spectra_flight.engine.model_file import (
    MODEL_FORMAT,
    MODEL_VERSION,
    Coefficient,
    ModelFile,
    ModelFileError,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.vehicle_file import VehicleData, with_mass
from tests.synth import MODEL_KNOBS, model_flight_log, quad_hover_log

SPEC_ORDER = ("format", "version", "vehicle", "type", "engine_version", "created", "flights",
              "geometry", "coefficients", "not_modelled")
DURATION_S = 150.0  # long enough for every coefficient, short enough to keep the tests quick


def _model(**kw) -> ModelFile:
    base = dict(
        vehicle="quad_x500",
        type="multicopter",
        engine_version="0.1.0.dev0",
        created="2026-11-22T10:00:00Z",
        flights=[{"log": "flights/a.ulg", "sha256": "ab" * 32, "duration_s": 612.4,
                  "mass_kg": 2.1, "mass_source": "file", "trim_rad_s2": [0.12, -0.05, 0.01],
                  "v_ref": 15.8, "w_z_source": "ground velocity"}],
        geometry={"source": "vehicle_file", "rotor_count": 1,
                  "rotors": [{"x": 0.15, "y": 0.15, "spin": 1}]},
        coefficients={
            "thrust_per_kg": Coefficient(4.96, "m/s^2", "A", "identified", (4.88, 5.03)),
            "a": Coefficient(0.3, "", "none", "log_parameter", None,
                             "not determined, held at the autopilot's value"),
            "inertia_zz": Coefficient(None, "kg m^2", "none", "not_determined", None,
                                      "needs torque_to_thrust_m (thrust stand)"),
            "mass": Coefficient(2.1, "kg", "n/a", "vehicle_file"),
        },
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
    assert data["version"] == MODEL_VERSION == 1
    assert list(data["coefficients"]["thrust_per_kg"]) == [
        "value", "interval", "unit", "grade", "source"]
    assert list(data["flights"][0])[:7] == [
        "log", "sha256", "duration_s", "mass_kg", "mass_source", "trim_rad_s2", "v_ref"]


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
    with pytest.raises(ModelFileError, match=rf"coefficients\.x\.{key}"):
        write_model_file(_model(coefficients={"x": coefficient}), path)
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
    (lambda d: d.update(version=2), "version"),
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
    }
    if name == "fixed_wing":
        return quad_hover_log(vehicle_type=2)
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
                                       f"from the drag fit of {second}, grade B")
    assert c["bcoef_y"].value == 47.0 and c["mcoef"].value == 0.15 and c["mcoef"].unit == "1/s"
    assert [f["w_z_source"] for f in model.flights] == ["ground velocity", "wind"]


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
