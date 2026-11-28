"""Tests for fixed-wing ModelFile schema, single-log fw_vehicle_model analyzer, and build_model."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
import yaml

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers import ALL
from spectra_flight.engine.analyzers.model import fixed_wing as fw_model
from spectra_flight.engine.analyzers.model.build import ModelBuildError, build_model
from spectra_flight.engine.model_file import (
    FW_COEFFICIENTS,
    MODEL_VERSION,
    Coefficient,
    ModelFile,
    ModelFileError,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth import quad_hover_log
from tests.synth_fw import FW_MODEL_KNOBS, fw_model_log


def _fw_vehicle() -> VehicleData:
    return VehicleData(
        vehicle="skywalker_x8",
        mass_kg=FW_MODEL_KNOBS["mass_kg"],
        wing_area_m2=FW_MODEL_KNOBS["wing_area_m2"],
        wing_span_m=FW_MODEL_KNOBS["wing_span_m"],
        inertia_xx_kg_m2=FW_MODEL_KNOBS["inertia_xx"],
        inertia_yy_kg_m2=FW_MODEL_KNOBS["inertia_yy"],
        inertia_zz_kg_m2=FW_MODEL_KNOBS["inertia_zz"],
        mass_source="file",
        source="skywalker.yaml",
    )


def _fw_model_obj(**kw) -> ModelFile:
    co = {
        k: Coefficient(None, fw_model.FW_UNITS[k], "none", "not_determined", None, "not fitted")
        for k in FW_COEFFICIENTS
    }
    co["roll_ctrl_eff"] = Coefficient(0.18, "rad/s^2/Pa", "A", "identified", (0.17, 0.19))
    co["pitch_ctrl_eff"] = Coefficient(0.12, "rad/s^2/Pa", "A", "identified", (0.11, 0.13))
    co["ld_max"] = Coefficient(12.5, "", "A", "identified", None, "from glide polar")
    co["mass"] = Coefficient(2.0, "kg", "n/a", "vehicle_file", None, "from vehicle.yaml")
    base = dict(
        vehicle="skywalker_x8",
        type="fixed_wing",
        engine_version="0.1.0.dev0",
        created="2026-11-28T12:00:00Z",
        flights=[{
            "log": "flights/fw_a.ulg",
            "sha256": "cd" * 32,
            "duration_s": 120.0,
            "mass_kg": 2.0,
            "mass_source": "file",
            "trim_rad_s2": [0.4, -0.6, 0.2],
            "v_ref": 18.0,
            "w_z_source": "logged",
            "thr_mdl_fac": None,
            "holdout_s": [(40.0, 60.0)],
            "fitted": True,
        }],
        geometry={
            "source": "vehicle_file",
            "wing_area_m2": 0.40,
            "wing_span_m": 1.80,
            "mean_chord_m": 0.40 / 1.80,
            "aspect_ratio": 1.80 ** 2 / 0.40,
            "airspd_trim_m_s": 18.0,
        },
        coefficients=co,
        not_modelled=list(fw_model.FW_NOT_MODELLED),
        excitation={"roll": 0.25, "pitch": 0.22, "yaw": 0.18, "glide": 10.5},
    )
    return ModelFile(**{**base, **kw})


# --- ModelFile schema tests ------------------------------------------------------------------


def test_fw_model_file_round_trip(tmp_path):
    model = _fw_model_obj()
    path = tmp_path / "fw.model.yaml"
    write_model_file(model, path)
    text = path.read_text(encoding="utf-8")
    data = yaml.safe_load(text)
    assert data["version"] == MODEL_VERSION == 2
    assert data["type"] == "fixed_wing"
    assert read_model_file(path) == model


@pytest.mark.parametrize("edit, key", [
    (lambda d: d.update(version=1), "type"),  # version 1 is multicopter-only
    (lambda d: d["geometry"].update(source="guessed"), r"geometry\.source"),
    (lambda d: d["geometry"].update(wing_area_m2=-0.5), r"geometry\.wing_area_m2"),
    (lambda d: d["geometry"].pop("wing_span_m"), r"geometry\.wing_span_m"),
    (lambda d: d["coefficients"].pop("roll_ctrl_eff"), r"coefficients\.roll_ctrl_eff"),
    (lambda d: d["coefficients"].update(thrust_per_kg=dict(d["coefficients"]["mass"])),
     r"coefficients\.thrust_per_kg"),
    (lambda d: d.update(excitation={"thrust": 0.5}), r"excitation\.thrust"),
])
def test_fw_model_file_validation_errors(tmp_path, edit, key):
    path = tmp_path / "fw.model.yaml"
    write_model_file(_fw_model_obj(), path)
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    edit(data)
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    with pytest.raises(ModelFileError, match=key):
        read_model_file(path)


# --- Single-log fw_vehicle_model analyzer tests ----------------------------------------------


def test_fw_analyzer_recovers_exact_derivatives_with_vehicle_file():
    log = fw_model_log(seed=7)
    vd = _fw_vehicle()
    results, _ = pipeline.analyze_log(log, ALL, vehicle_data=vd)
    assert results.model is not None
    m = results.model

    # Reduced-form rotational derivatives recovered tightly
    assert m["roll_ctrl_eff"]["value"] == pytest.approx(FW_MODEL_KNOBS["roll_ctrl_eff"], rel=0.06)
    assert m["roll_damp"]["value"] == pytest.approx(FW_MODEL_KNOBS["roll_damp"], rel=0.10)
    assert m["pitch_ctrl_eff"]["value"] == pytest.approx(FW_MODEL_KNOBS["pitch_ctrl_eff"], rel=0.06)
    assert m["pitch_damp"]["value"] == pytest.approx(FW_MODEL_KNOBS["pitch_damp"], rel=0.10)
    assert m["pitch_alpha"]["value"] == pytest.approx(FW_MODEL_KNOBS["pitch_alpha"], rel=0.12)
    assert m["yaw_ctrl_eff"]["value"] == pytest.approx(FW_MODEL_KNOBS["yaw_ctrl_eff"], rel=0.06)
    assert m["yaw_damp"]["value"] == pytest.approx(FW_MODEL_KNOBS["yaw_damp"], rel=0.12)
    for k in ("roll_ctrl_eff", "pitch_ctrl_eff", "yaw_ctrl_eff"):
        assert m[k]["grade"] in ("A", "B")

    # Dimensionless aerodynamic derivatives promoted cleanly
    s = FW_MODEL_KNOBS["wing_area_m2"]
    b = FW_MODEL_KNOBS["wing_span_m"]
    c = s / b
    exp_cl_da = FW_MODEL_KNOBS["roll_ctrl_eff"] * FW_MODEL_KNOBS["inertia_xx"] / (s * b)
    exp_cl_p = -2.0 * FW_MODEL_KNOBS["roll_damp"] * FW_MODEL_KNOBS["inertia_xx"] / (s * b * b)
    exp_cm_de = FW_MODEL_KNOBS["pitch_ctrl_eff"] * FW_MODEL_KNOBS["inertia_yy"] / (s * c)
    exp_cm_q = -2.0 * FW_MODEL_KNOBS["pitch_damp"] * FW_MODEL_KNOBS["inertia_yy"] / (s * c * c)
    assert m["cl_da"]["value"] == pytest.approx(exp_cl_da, rel=0.06)
    assert m["cl_p"]["value"] == pytest.approx(exp_cl_p, rel=0.10)
    assert m["cm_de"]["value"] == pytest.approx(exp_cm_de, rel=0.06)
    assert m["cm_q"]["value"] == pytest.approx(exp_cm_q, rel=0.10)

    # Drag polar & lift curve
    assert m["cd0"]["value"] == pytest.approx(FW_MODEL_KNOBS["cd0"], rel=0.12)
    assert m["oswald_e"]["value"] == pytest.approx(FW_MODEL_KNOBS["oswald_e"], rel=0.12)
    assert m["cl_alpha"]["value"] == pytest.approx(FW_MODEL_KNOBS["cl_alpha"], rel=0.08)
    assert m["cl_0"]["value"] == pytest.approx(FW_MODEL_KNOBS["cl_0"], abs=0.06)


def test_fw_analyzer_honest_not_determined_without_vehicle_or_excitation():
    log = fw_model_log(excite_yaw=False, excite_alpha=False, include_glides=False, seed=3)
    results, _ = pipeline.analyze_log(log, ALL, vehicle_data=None)
    assert results.model is not None
    m = results.model

    # Roll & pitch still determined even without vehicle.yaml!
    assert m["roll_ctrl_eff"]["value"] == pytest.approx(FW_MODEL_KNOBS["roll_ctrl_eff"], rel=0.08)
    assert m["pitch_ctrl_eff"]["value"] == pytest.approx(FW_MODEL_KNOBS["pitch_ctrl_eff"], rel=0.08)

    # Unexcited yaw & alpha and missing vehicle.yaml terms are honestly not_determined
    for key in ("yaw_ctrl_eff", "yaw_damp", "pitch_alpha", "cl_da", "cl_p", "cm_de",
                "cl_0", "cl_alpha", "cd0", "mass", "inertia_xx"):
        assert m[key]["value"] is None
        assert m[key]["source"] == "not_determined"
        assert m[key]["note"]


# --- Multi-log build_model tests -------------------------------------------------------------


def _patch_logs(monkeypatch, tmp_path: Path, mapping: dict[str, object]) -> dict[str, Path]:
    paths: dict[str, Path] = {}
    by_path: dict[Path, object] = {}
    for name, log_obj in mapping.items():
        p = tmp_path / name
        p.write_bytes(f"fake-ulg-{name}".encode())
        paths[name] = p
        by_path[p.resolve()] = log_obj

    def fake_load(path, topics=None):
        return by_path[Path(path).resolve()]

    monkeypatch.setattr(pipeline, "load_ulog", fake_load)
    return paths


def test_build_model_fixed_wing_multilog_and_holdout(monkeypatch, tmp_path):
    logs = _patch_logs(monkeypatch, tmp_path, {
        "fw1.ulg": fw_model_log(seed=1, trim_per_pa=(0.002, -0.003, 0.001)),
        "fw2.ulg": fw_model_log(seed=2, trim_per_pa=(-0.001, -0.002, 0.0005)),
        "fw_held.ulg": fw_model_log(seed=3),
    })
    model, warnings = build_model(
        [logs["fw1.ulg"], logs["fw2.ulg"]],
        _fw_vehicle(),
        holdout_every=4,
        holdout_logs=[logs["fw_held.ulg"]],
    )
    assert model.type == "fixed_wing"
    assert len(model.flights) == 3
    assert model.flights[0]["fitted"] is True and len(model.flights[0]["holdout_s"]) >= 1
    assert model.flights[1]["fitted"] is True and len(model.flights[1]["holdout_s"]) >= 1
    assert model.flights[2]["fitted"] is False
    assert model.flights[2]["trim_rad_s2"] is None
    assert model.flights[2]["v_ref"] is None

    # Round-trip through YAML
    out_path = tmp_path / "plane.model.yaml"
    write_model_file(model, out_path)
    loaded = read_model_file(out_path)
    assert loaded == model
    assert loaded.coefficients["roll_ctrl_eff"].value == pytest.approx(
        FW_MODEL_KNOBS["roll_ctrl_eff"], rel=0.06
    )
    assert loaded.coefficients["ld_max"].value is not None and math.isfinite(
        loaded.coefficients["ld_max"].value
    )
    assert not warnings


def test_build_model_refuses_mixed_vehicle_classes(monkeypatch, tmp_path):
    logs = _patch_logs(monkeypatch, tmp_path, {
        "fw1.ulg": fw_model_log(seed=1),
        "quad1.ulg": quad_hover_log(),
    })
    with pytest.raises(ModelBuildError, match="expected fixed_wing"):
        build_model([logs["fw1.ulg"], logs["quad1.ulg"]], None)


def test_fw_plot_signals_stay_aligned_when_roll_has_saturated_samples():
    """Per-channel plot_t ensures Signal.t and Signal.y lengths match even under asymmetric sat."""
    log = fw_model_log(seed=9)
    # Saturate aileron (channel 0) for 10 s so roll has fewer valid samples than pitch/yaw
    servos = log.topics[("actuator_servos", 0)]
    t = servos["timestamp"]
    servos["control[0]"][(t >= 20.0) & (t <= 30.0)] = 1.0
    results, derived = pipeline.analyze_log(log, ALL, vehicle_data=_fw_vehicle())
    assert results.model is not None
    for ch in ("x", "y", "yaw"):
        mk = f"model.fw.{ch}.measured"
        pk = f"model.fw.{ch}.predicted"
        assert mk in derived and pk in derived
        assert len(derived[mk].t) == len(derived[mk].y) > 0
        assert len(derived[pk].t) == len(derived[pk].y) == len(derived[mk].t)


def test_fw_multilog_handles_one_flight_missing_rudder(monkeypatch, tmp_path):
    log1 = fw_model_log(seed=12)
    log2 = fw_model_log(seed=13)
    log2.topics[("actuator_servos", 0)]["control[2]"][:] = float("nan")
    logs = _patch_logs(monkeypatch, tmp_path, {"fw1.ulg": log1, "fw2.ulg": log2})
    model, _ = build_model([logs["fw1.ulg"], logs["fw2.ulg"]], _fw_vehicle())
    assert model.coefficients["roll_ctrl_eff"].value is not None
    assert model.coefficients["pitch_ctrl_eff"].value is not None
    assert model.coefficients["yaw_ctrl_eff"].value is not None
    assert model.flights[1]["trim_rad_s2"] is not None
    assert model.flights[1]["trim_rad_s2"][2] is None

