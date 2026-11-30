"""Tests for VTOL simulator export (--to gazebo and --to sih) across all 3 PX4 VTOL types."""

from __future__ import annotations

import dataclasses
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers.model.build import build_model
from spectra_flight.engine.export import ExportError, ExportOptions, write_export
from spectra_flight.engine.model_file import Coefficient, write_model_file
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth_vtol import VTOL_MODEL_KNOBS, vtol_model_log


def _vtol_vehicle() -> VehicleData:
    k = VTOL_MODEL_KNOBS
    return VehicleData(
        vehicle="vtol_export_craft",
        type="vtol",
        mass_kg=k["mass_kg"],
        mass_source="file",
        torque_to_thrust_m=k["torque_to_thrust"],
        wing_area_m2=k["wing_area_m2"],
        wing_span_m=k["wing_span_m"],
        inertia_xx_kg_m2=k["inertia_xx"],
        inertia_yy_kg_m2=k["inertia_yy"],
        inertia_zz_kg_m2=k["inertia_zz"],
        source="vtol.yaml",
    )


def _build_vtol(monkeypatch, tmp_path: Path, vtol_type: str, *, hover_only: bool = False):
    p = tmp_path / f"{vtol_type}.ulg"
    p.write_bytes(f"vtol-export-{vtol_type}-{hover_only}".encode())
    log = vtol_model_log(vtol_type=vtol_type, hover_only=hover_only, seed=60)
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)
    model, _ = build_model([p], _vtol_vehicle())
    model_path = tmp_path / f"{vtol_type}.model.yaml"
    write_model_file(model, model_path)
    return model, model_path


@pytest.mark.parametrize("vtol_type", ("standard", "tiltrotor", "tailsitter"))
def test_vtol_gazebo_export_valid_sdf_params_and_manifest(monkeypatch, tmp_path, vtol_type):
    model, model_path = _build_vtol(monkeypatch, tmp_path, vtol_type)
    out_dir = tmp_path / f"gz_{vtol_type}"
    res = write_export(model, model_path, "gazebo", ExportOptions(), out_dir)

    assert (out_dir / "manifest.json").exists()
    assert (out_dir / "MANIFEST.md").exists()
    assert (out_dir / "vehicle.params").exists()
    assert (out_dir / "README.md").exists()
    sdf_path = out_dir / "model" / "vtol_export_craft" / "model.sdf"
    cfg_path = out_dir / "model" / "vtol_export_craft" / "model.config"
    assert sdf_path.exists() and cfg_path.exists()

    # Validate XML structure: 4 lift + 1 pusher MulticopterMotorModel, 4 AdvancedLiftDrag,
    # 4 JointPositionController, and airspeed sensor
    root = ET.fromstring(sdf_path.read_text(encoding="utf-8"))
    assert root.tag == "sdf"
    plugins = root.findall(".//plugin")
    motors = [
        pl for pl in plugins
        if pl.attrib.get("filename") == "gz-sim-multicopter-motor-model-system"
    ]
    assert len(motors) == 5  # 4 lift + 1 pusher
    assert [int(pl.findtext("motorNumber")) for pl in motors] == [0, 1, 2, 3, 4]

    lift_drag = [
        pl for pl in plugins if pl.attrib.get("filename") == "gz-sim-advanced-lift-drag-system"
    ]
    assert len(lift_drag) == 4
    assert float(lift_drag[0].findtext("area")) == pytest.approx(0.25, rel=0.01)
    assert float(lift_drag[0].findtext("CD0")) == pytest.approx(VTOL_MODEL_KNOBS["cd0"], rel=0.18)

    jpc = [
        pl for pl in plugins
        if pl.attrib.get("filename") == "gz-sim-joint-position-controller-system"
    ]
    assert len(jpc) == 4
    assert {pl.findtext("sub_topic") for pl in jpc} == {
        "servo_0", "servo_1", "servo_2", "servo_3"
    }
    assert root.find(".//sensor[@type='air_speed']") is not None

    # Validate PX4 parameters
    params_text = (out_dir / "vehicle.params").read_text(encoding="utf-8")
    assert "SYS_AUTOSTART 4004" in params_text
    assert "VT_TYPE 2" in params_text
    assert "CA_ROTOR_COUNT 5" in params_text
    assert "CA_ROTOR4_AX 1" in params_text
    assert "FW_AIRSPD_TRIM 18" in params_text
    assert "VT_ARSP_TRANS" in params_text
    for ch in range(1, 6):
        assert f"SIM_GZ_EC_FUNC{ch} {100 + ch}" in params_text
    for ch in range(1, 5):
        assert f"SIM_GZ_SV_FUNC{ch} {200 + ch}" in params_text

    manifest = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["target"] == "gazebo"
    dropped_whats = [n["what"] for n in manifest["dropped"]]
    if vtol_type == "tiltrotor":
        assert any("tiltrotor" in w for w in dropped_whats)
    elif vtol_type == "tailsitter":
        assert any("tailsitter" in w for w in dropped_whats)
    assert res.target_version


@pytest.mark.parametrize(
    "vtol_type, expected_autostart, expected_sih_type",
    [
        ("standard", "10043", "3"),
        ("tiltrotor", "10043", "3"),
        ("tailsitter", "10042", "2"),
    ],
)
def test_vtol_sih_export_airframe_and_params(
    monkeypatch, tmp_path, vtol_type, expected_autostart, expected_sih_type
):
    model, model_path = _build_vtol(monkeypatch, tmp_path, vtol_type)
    out_dir = tmp_path / f"sih_{vtol_type}"
    write_export(model, model_path, "sih", ExportOptions(), out_dir)

    params_text = (out_dir / "vehicle.params").read_text(encoding="utf-8")
    assert f"SYS_AUTOSTART {expected_autostart}" in params_text
    assert f"SIH_VEHICLE_TYPE {expected_sih_type}" in params_text
    assert "SIH_MASS 3" in params_text
    assert "SIH_IXX" in params_text
    assert "SIH_T_MAX" in params_text
    assert "SIH_L_ROLL 0.3" in params_text
    assert "SIH_L_PITCH 0.3" in params_text
    assert "SIH_T_TAU" in params_text
    assert "FW_AIRSPD_TRIM 18" in params_text
    assert "VT_ARSP_TRANS" in params_text

    manifest = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["target"] == "sih"
    assert any("aerodynamic" in n["what"] for n in manifest["dropped"])
    if vtol_type == "tiltrotor":
        assert any("tiltrotor" in n["what"] for n in manifest["dropped"])


def test_vtol_export_hover_only_assumes_nominal_cruise_and_records_note(monkeypatch, tmp_path):
    model, model_path = _build_vtol(monkeypatch, tmp_path, "standard", hover_only=True)
    out_dir = tmp_path / "gz_hover_only"
    write_export(model, model_path, "gazebo", ExportOptions(), out_dir)
    manifest = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
    assert any(n["what"] == "cruise aerodynamics" for n in manifest["assumed"])


def test_vtol_export_errors_when_neither_phase_determined(monkeypatch, tmp_path):
    model, model_path = _build_vtol(monkeypatch, tmp_path, "standard")
    empty_co = {
        k: Coefficient(None, c.unit, "none", "not_determined", None, "missing")
        for k, c in model.coefficients.items()
    }
    broken = dataclasses.replace(model, coefficients=empty_co)
    broken_path = tmp_path / "broken.model.yaml"
    write_model_file(broken, broken_path)

    with pytest.raises(ExportError, match="neither hover"):
        write_export(broken, broken_path, "gazebo", ExportOptions(), tmp_path / "out_err")
