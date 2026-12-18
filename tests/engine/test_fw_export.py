"""Tests for fixed-wing simulator export (--to gazebo and --to sih) and provenance manifests."""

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


def _build_fw_model(monkeypatch, tmp_path: Path, vehicle: VehicleData | None):
    p = tmp_path / "fw.ulg"
    p.write_bytes(b"fake-fw-ulg")
    log = fw_model_log(seed=4)
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)
    model, _ = build_model([p], vehicle)
    model_path = tmp_path / "skywalker.model.yaml"
    write_model_file(model, model_path)
    return model, model_path


def test_fw_gazebo_export_valid_sdf_and_manifest(monkeypatch, tmp_path):
    model, model_path = _build_fw_model(monkeypatch, tmp_path, _fw_vehicle())
    out_dir = tmp_path / "out_gz"
    res = write_export(model, model_path, "gazebo", ExportOptions(), out_dir)

    assert (out_dir / "manifest.json").exists()
    assert (out_dir / "MANIFEST.md").exists()
    assert (out_dir / "vehicle.params").exists()
    assert (out_dir / "README.md").exists()
    sdf_path = out_dir / "model" / "skywalker_x8" / "model.sdf"
    cfg_path = out_dir / "model" / "skywalker_x8" / "model.config"
    assert sdf_path.exists() and cfg_path.exists()

    # Parse XML cleanly and verify AdvancedLiftDrag & JointPositionController plugins
    root = ET.fromstring(sdf_path.read_text(encoding="utf-8"))
    assert root.tag == "sdf"
    plugins = root.findall(".//plugin")
    lift_drag = [
        pl for pl in plugins if pl.attrib.get("filename") == "gz-sim-advanced-lift-drag-system"
    ]
    assert len(lift_drag) == 4  # left wing, right wing, htail, vtail
    left_wing, right_wing, htail, vtail = lift_drag
    assert float(left_wing.findtext("area")) == pytest.approx(0.20, rel=0.01)
    assert float(left_wing.findtext("CD0")) == pytest.approx(FW_MODEL_KNOBS["cd0"], rel=0.15)
    wing_cla = float(left_wing.findtext("CLa"))
    htail_cla = float(htail.findtext("CLa"))
    htail_area = float(htail.findtext("area"))
    wing_area = 2.0 * float(left_wing.findtext("area"))
    # M1.5: horizontal tail provides identified static pitch stiffness M_alpha while preserving
    # exact total aircraft lift slope (S_wing * CLa_wing + S_ht * CLa_ht = S * CLa_total).
    assert htail_cla > 0.0
    total_cla = (wing_area * wing_cla + htail_area * htail_cla) / wing_area
    assert total_cla == pytest.approx(FW_MODEL_KNOBS["cl_alpha"], rel=0.12)
    tail_arm = abs(float(htail.findtext("cp").split()[0]))
    pitch_alpha_sdf = -(htail_area * tail_arm * htail_cla) / FW_MODEL_KNOBS["inertia_yy"]
    assert pitch_alpha_sdf == pytest.approx(FW_MODEL_KNOBS["pitch_alpha"], rel=0.20)
    assert float(left_wing.findtext("eff")) == pytest.approx(FW_MODEL_KNOBS["oswald_e"], rel=0.15)
    # Left and right ailerons share control_joint_rad_to_cl sign (PX4 drives CS0/CS1 oppositely)
    assert float(left_wing.findtext("control_joint_rad_to_cl")) == pytest.approx(
        float(right_wing.findtext("control_joint_rad_to_cl"))
    )
    jpc = [
        pl for pl in plugins
        if pl.attrib.get("filename") == "gz-sim-joint-position-controller-system"
    ]
    assert len(jpc) == 4
    assert {pl.findtext("sub_topic") for pl in jpc} == {
        "servo_0", "servo_1", "servo_2", "servo_3"
    }

    # Check airspeed sensor, PX4 4-servo params, and PX4_SIM_MODEL in README
    assert root.find(".//sensor[@type='air_speed']") is not None
    params_text = (out_dir / "vehicle.params").read_text(encoding="utf-8")
    assert "SYS_AUTOSTART 4008" in params_text
    assert "FW_AIRSPD_TRIM 18" in params_text
    for ch in range(1, 5):
        assert f"SIM_GZ_SV_FUNC{ch} {200 + ch}" in params_text
        assert f"SIM_GZ_SV_MIN{ch}" in params_text
        assert f"SIM_GZ_SV_MAX{ch}" in params_text
    assert "PX4_SIM_MODEL=gz_skywalker_x8" in (out_dir / "README.md").read_text(encoding="utf-8")

    # Manifest records assumed (max thrust) and dropped (rate damping)
    manifest = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["target"] == "gazebo"
    assert any(n["what"] == "max thrust" for n in manifest["assumed"])
    assert any(n["what"] == "rotational rate damping" for n in manifest["dropped"])
    assert res.target_version


def test_fw_sih_export_params_and_manifest(monkeypatch, tmp_path):
    model, model_path = _build_fw_model(monkeypatch, tmp_path, _fw_vehicle())
    out_dir = tmp_path / "out_sih"
    write_export(model, model_path, "sih", ExportOptions(), out_dir)

    params = dict(
        line.split()[:2]
        for line in (out_dir / "vehicle.params").read_text(encoding="utf-8").splitlines()
        if line and not line.startswith("#")
    )
    assert params["SYS_AUTOSTART"] == "10041"
    assert params["SIH_VEHICLE_TYPE"] == "1"
    assert float(params["SIH_MASS"]) == pytest.approx(FW_MODEL_KNOBS["mass_kg"])
    assert float(params["SIH_IXX"]) == pytest.approx(FW_MODEL_KNOBS["inertia_xx"])
    assert float(params["SIH_KDV"]) == 0.0
    assert float(params["SIH_KDW"]) > 0.0

    manifest = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
    assert any(n["what"] == "isotropic drag SIH_KDV" for n in manifest["assumed"])
    assert any(n["what"] == "control surface effectiveness" for n in manifest["dropped"])
    assert any(n["what"] == "parabolic drag polar and lift curve" for n in manifest["dropped"])


def test_fw_export_without_vehicle_file_notes_nominal_assumptions(monkeypatch, tmp_path):
    model, model_path = _build_fw_model(monkeypatch, tmp_path, None)
    out_dir = tmp_path / "out_nominal"
    write_export(model, model_path, "gazebo", ExportOptions(mass_kg=None), out_dir)
    manifest = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
    assumed_whats = {n["what"] for n in manifest["assumed"]}
    assert {"mass", "wing area", "wing span", "inertia", "max thrust"}.issubset(assumed_whats)


def test_fw_export_refuses_missing_required_effectiveness(monkeypatch, tmp_path):
    model, model_path = _build_fw_model(monkeypatch, tmp_path, _fw_vehicle())
    bad_co = dict(model.coefficients)
    bad_co["roll_ctrl_eff"] = Coefficient(
        None, "rad/s^2/Pa", "none", "not_determined", None, "no roll doublets"
    )
    bad_model = dataclasses.replace(model, coefficients=bad_co)
    for target in ("gazebo", "sih"):
        with pytest.raises(ExportError, match="roll_ctrl_eff"):
            write_export(bad_model, model_path, target, ExportOptions(), tmp_path / f"bad_{target}")


def test_fw_gazebo_export_vtail_weathercock_and_missing_pitch_alpha(monkeypatch, tmp_path):
    """M1.5: vertical tail CLa matches identified cn_beta; missing pitch_alpha sets htail CLa=0
    and records an honest dropped note."""
    model, model_path = _build_fw_model(monkeypatch, tmp_path, _fw_vehicle())
    co = dict(model.coefficients)
    co["cn_beta"] = Coefficient(0.12, "", "B", "identified", (0.10, 0.14))
    co["pitch_alpha"] = Coefficient(None, "rad/s^2/(Pa rad)", "none", "not_determined")
    mod = dataclasses.replace(model, coefficients=co)
    out_dir = tmp_path / "out_vtail"
    write_export(mod, model_path, "gazebo", ExportOptions(), out_dir)

    root = ET.fromstring((out_dir / "model" / "skywalker_x8" / "model.sdf").read_text("utf-8"))
    lift_drag = [
        pl for pl in root.findall(".//plugin")
        if pl.attrib.get("filename") == "gz-sim-advanced-lift-drag-system"
    ]
    _lw, _rw, htail, vtail = lift_drag
    assert float(htail.findtext("CLa")) == 0.0
    vtail_cla = float(vtail.findtext("CLa"))
    vtail_area = float(vtail.findtext("area"))
    tail_arm = abs(float(vtail.findtext("cp").split()[0]))
    cn_beta_sdf = (vtail_area * tail_arm * vtail_cla) / (
        FW_MODEL_KNOBS["wing_area_m2"] * FW_MODEL_KNOBS["wing_span_m"]
    )
    assert cn_beta_sdf == pytest.approx(0.12, rel=1e-4)

    manifest = json.loads((out_dir / "manifest.json").read_text("utf-8"))
    dropped_map = {n["what"]: n["text"] for n in manifest["dropped"]}
    assert "static pitch stability M_alpha" in dropped_map
    assert "CLa is set to 0" in dropped_map["static pitch stability M_alpha"]
    assert "cn_beta" not in dropped_map.get("extended lateral/cross derivatives", "")
