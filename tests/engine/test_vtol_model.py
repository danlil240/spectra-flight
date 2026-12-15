"""Tests for VTOL Phase 2: hover lift-rotor geometry, VTOL ModelFile schema, single-log
hover+cruise identification, and multi-log build_model across standard, tiltrotor, and tailsitter.
"""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers import ALL
from spectra_flight.engine.analyzers.model import fixed_wing as fw_model
from spectra_flight.engine.analyzers.model.build import ModelBuildError, build_model
from spectra_flight.engine.model_file import (
    MODEL_VERSION,
    VTOL_COEFFICIENTS,
    Coefficient,
    ModelFile,
    ModelFileError,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.rotors import GeometryError, hover_rotor_geometry, rotor_geometry
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth import quad_hover_log
from tests.synth_vtol import VTOL_MODEL_KNOBS, vtol_model_log


def _vtol_vehicle(*, with_inertia: bool = True) -> VehicleData:
    k = VTOL_MODEL_KNOBS
    return VehicleData(
        vehicle="vtol_test",
        type="vtol",
        mass_kg=k["mass_kg"],
        mass_source="file",
        torque_to_thrust_m=k["torque_to_thrust"],
        wing_area_m2=k["wing_area_m2"],
        wing_span_m=k["wing_span_m"],
        inertia_xx_kg_m2=k["inertia_xx"] if with_inertia else None,
        inertia_yy_kg_m2=k["inertia_yy"] if with_inertia else None,
        inertia_zz_kg_m2=k["inertia_zz"] if with_inertia else None,
        source="vtol.yaml",
    )


def _vtol_model_obj(**kw) -> ModelFile:
    co = {}
    for key in VTOL_COEFFICIENTS:
        unit = fw_model.FW_UNITS.get(key, "")
        co[key] = Coefficient(None, unit, "none", "not_determined", None, "not fitted")
    co["thrust_per_kg"] = Coefficient(5.0, "m/s^2", "A", "identified", (4.9, 5.1))
    co["eff_x"] = Coefficient(250.0, "rad/s^2/m", "A", "identified", (240.0, 260.0))
    co["eff_y"] = Coefficient(333.0, "rad/s^2/m", "A", "identified", (320.0, 345.0))
    co["eff_z"] = Coefficient(3.16, "rad/s^2", "A", "identified", (3.0, 3.3))
    co["lag_total"] = Coefficient(0.035, "s", "A", "identified", (0.030, 0.040))
    co["roll_ctrl_eff"] = Coefficient(0.16, "rad/s^2/Pa", "A", "identified", (0.15, 0.17))
    co["pitch_ctrl_eff"] = Coefficient(0.12, "rad/s^2/Pa", "A", "identified", (0.11, 0.13))
    co["mass"] = Coefficient(3.0, "kg", "n/a", "vehicle_file", None, "from vehicle.yaml")
    base = dict(
        vehicle="quadplane_demo",
        type="vtol",
        engine_version="0.1.0.dev0",
        created="2026-11-29T12:00:00Z",
        flights=[{
            "log": "flights/vtol_a.ulg",
            "sha256": "ab" * 32,
            "duration_s": 175.0,
            "mass_kg": 3.0,
            "mass_source": "file",
            "trim_rad_s2": [0.15, -0.10, 0.05],
            "v_ref": 24.0,
            "w_z_source": "ground velocity",
            "thr_mdl_fac": 0.35,
            "holdout_s": [(20.0, 40.0), (100.0, 120.0)],
            "fitted": True,
            "fw_v_ref_m_s": 19.0,
            "fw_trim_rad_s2": [0.3, -0.4, 0.15],
        }],
        geometry={
            "source": "vehicle_file",
            "vtol_type": "standard",
            "rotor_count": 4,
            "rotors": [
                {"x": 0.3, "y": 0.3, "spin": 1},
                {"x": -0.3, "y": -0.3, "spin": 1},
                {"x": 0.3, "y": -0.3, "spin": -1},
                {"x": -0.3, "y": 0.3, "spin": -1},
            ],
            "pusher_count": 1,
            "pusher_indices": [4],
            "wing_area_m2": 0.50,
            "wing_span_m": 2.00,
            "mean_chord_m": 0.25,
            "aspect_ratio": 8.0,
            "airspd_trim_m_s": 18.0,
        },
        coefficients=co,
        not_modelled=["transition aerodynamics"],
        excitation={
            "thrust": 0.30, "hover_roll": 4.0, "hover_pitch": 4.0, "hover_yaw": 1.2,
            "cruise_roll": 0.20, "cruise_pitch": 0.18, "cruise_yaw": 0.15, "glide": 38.0,
        },
    )
    return ModelFile(**{**base, **kw})


# --- Rotor geometry tests --------------------------------------------------------------------


def test_hover_rotor_geometry_separates_quadplane_pusher():
    log = vtol_model_log(vtol_type="standard")
    # Strict multicopter rotor_geometry rejects the 90-deg pusher
    with pytest.raises(GeometryError, match="tilted 90 degrees"):
        rotor_geometry(log.params, None)

    geom, lift_idx, pusher_idx = hover_rotor_geometry(log.params, None)
    assert geom.count == 4
    assert lift_idx == (0, 1, 2, 3)
    assert pusher_idx == (4,)
    assert geom.source == "log_parameters"


def test_hover_rotor_geometry_tiltrotor_and_tailsitter():
    for vtype in ("tiltrotor", "tailsitter"):
        log = vtol_model_log(vtol_type=vtype)
        geom, lift_idx, pusher_idx = hover_rotor_geometry(log.params, None)
        assert geom.count == 4
        assert lift_idx == (0, 1, 2, 3)
        assert pusher_idx == ()


# --- ModelFile schema tests ------------------------------------------------------------------


def test_vtol_model_file_round_trip(tmp_path):
    model = _vtol_model_obj()
    path = tmp_path / "vtol.model.yaml"
    write_model_file(model, path)
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    assert data["version"] == MODEL_VERSION == 3
    assert data["type"] == "vtol"
    assert set(data["coefficients"]) == set(VTOL_COEFFICIENTS)
    assert read_model_file(path) == model


@pytest.mark.parametrize("edit, key", [
    (lambda d: d.update(version=1), "type"),
    (lambda d: d["geometry"].update(vtol_type="bicopter"), "vtol_type"),
    (lambda d: d["geometry"].update(pusher_count=2), "pusher_indices"),
    (lambda d: d["coefficients"].pop("roll_ctrl_eff"), "roll_ctrl_eff"),
    (lambda d: d["coefficients"].pop("thrust_per_kg"), "thrust_per_kg"),
    (lambda d: d["excitation"].update(bogus=1.0), "bogus"),
])
def test_vtol_model_file_rejects_invalid_schema(tmp_path, edit, key):
    model = _vtol_model_obj()
    path = tmp_path / "vtol.model.yaml"
    write_model_file(model, path)
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    edit(data)
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    with pytest.raises(ModelFileError, match=key):
        read_model_file(path)


# --- Single-log analyze & multi-log build_model across all 3 VTOL types ----------------------


@pytest.mark.parametrize("vtol_type", ("standard", "tiltrotor", "tailsitter"))
def test_single_log_analyze_runs_hover_and_cruise_models(vtol_type):
    log = vtol_model_log(vtol_type=vtol_type, seed=1)
    out, _ = pipeline.analyze_log(log, ALL, vehicle_data=_vtol_vehicle())

    assert out.model is not None
    # Both hover (MC) and cruise (FW) model blocks are present and namespaced without collision
    assert "hover.thrust_per_kg" in out.model
    assert "hover.eff_x" in out.model
    assert "cruise.roll_ctrl_eff" in out.model
    assert "cruise.pitch_ctrl_eff" in out.model
    assert out.model["hover.thrust_per_kg"]["value"] == pytest.approx(
        VTOL_MODEL_KNOBS["thrust_per_kg"], rel=0.10
    )
    assert out.model["cruise.roll_ctrl_eff"]["value"] == pytest.approx(
        VTOL_MODEL_KNOBS["roll_ctrl_eff"], rel=0.12
    )
    assert out.model["cruise.pitch_ctrl_eff"]["value"] == pytest.approx(
        VTOL_MODEL_KNOBS["pitch_ctrl_eff"], rel=0.12
    )
    assert "hover.model.thrust_per_kg" in out.measures
    assert "cruise.model.fw.roll_ctrl_eff" in out.measures


@pytest.mark.parametrize("vtol_type", ("standard", "tiltrotor", "tailsitter"))
def test_build_model_recovers_hover_and_cruise_parameters(monkeypatch, tmp_path, vtol_type):
    p = tmp_path / f"{vtol_type}.ulg"
    p.write_bytes(f"fake-vtol-{vtol_type}".encode())
    log = vtol_model_log(vtol_type=vtol_type, seed=2)
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)

    model, warnings = build_model([p], _vtol_vehicle())
    assert model.type == "vtol"
    assert model.geometry["vtol_type"] == vtol_type
    assert model.geometry["rotor_count"] == 4
    assert model.geometry["pusher_count"] == (1 if vtol_type == "standard" else 0)
    assert set(model.coefficients) == set(VTOL_COEFFICIENTS)

    k = VTOL_MODEL_KNOBS
    t_max = k["thrust_per_kg"] * k["mass_kg"]
    # Hover MC parameters
    assert model.coefficients["thrust_per_kg"].value == pytest.approx(k["thrust_per_kg"], rel=0.08)
    assert model.coefficients["eff_x"].value == pytest.approx(t_max / k["inertia_xx"], rel=0.12)
    assert model.coefficients["eff_y"].value == pytest.approx(t_max / k["inertia_yy"], rel=0.12)
    assert model.coefficients["eff_z"].value == pytest.approx(
        t_max * k["torque_to_thrust"] / k["inertia_zz"], rel=0.15
    )
    assert model.coefficients["lag_total"].value == pytest.approx(k["lag_total"], abs=0.012)
    for key in ("speed_x", "speed_y"):  # a wing gives moments with the speed too: not fitted
        assert not model.coefficients[key].value, key
        assert "VTOL" in model.coefficients[key].note, key

    # Cruise FW parameters
    assert model.coefficients["roll_ctrl_eff"].value == pytest.approx(k["roll_ctrl_eff"], rel=0.10)
    assert model.coefficients["pitch_ctrl_eff"].value == pytest.approx(
        k["pitch_ctrl_eff"], rel=0.10
    )
    assert model.coefficients["yaw_ctrl_eff"].value == pytest.approx(k["yaw_ctrl_eff"], rel=0.12)
    assert model.coefficients["cd0"].value == pytest.approx(k["cd0"], rel=0.15)
    assert model.coefficients["ld_max"].value is not None

    # Model writes and reads back cleanly
    out_path = tmp_path / f"{vtol_type}.model.yaml"
    write_model_file(model, out_path)
    assert read_model_file(out_path) == model


def test_tailsitter_hover_inertia_swaps_into_cruise_dimensionless_derivatives(
    monkeypatch, tmp_path
):
    """Without measured inertia_kg_m2 in vehicle.yaml, hover identification determines MC
    inertia (I_xx_mc=0.060, I_zz_mc=0.095) and swaps I_xx <-> I_zz when computing tailsitter
    cruise dimensionless derivatives C_l_da and C_n_dr!
    """
    p = tmp_path / "ts.ulg"
    p.write_bytes(b"fake-tailsitter-swap")
    log = vtol_model_log(vtol_type="tailsitter", seed=3)
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)

    model, _ = build_model([p], _vtol_vehicle(with_inertia=False))
    k = VTOL_MODEL_KNOBS
    # Hover inertia in MC frame
    assert model.coefficients["inertia_xx"].source == "identified"
    assert model.coefficients["inertia_zz"].source == "identified"
    assert model.coefficients["inertia_xx"].value == pytest.approx(k["inertia_xx"], rel=0.15)
    assert model.coefficients["inertia_zz"].value == pytest.approx(k["inertia_zz"], rel=0.15)

    # Cruise C_l_da uses I_xx_fw = I_zz_mc (0.095), NOT I_xx_mc (0.060)!
    expected_cl_da = k["roll_ctrl_eff"] * k["inertia_zz"] / (k["wing_area_m2"] * k["wing_span_m"])
    expected_cn_dr = k["yaw_ctrl_eff"] * k["inertia_xx"] / (k["wing_area_m2"] * k["wing_span_m"])
    assert model.coefficients["cl_da"].value == pytest.approx(expected_cl_da, rel=0.18)
    assert model.coefficients["cn_dr"].value == pytest.approx(expected_cn_dr, rel=0.18)


def test_vtol_build_model_holdout_every_and_holdout_log(monkeypatch, tmp_path):
    p1 = tmp_path / "v1.ulg"
    p2 = tmp_path / "v2.ulg"
    p1.write_bytes(b"vtol-log-1")
    p2.write_bytes(b"vtol-log-2")
    logs = {
        p1: vtol_model_log(vtol_type="standard", seed=10),
        p2: vtol_model_log(vtol_type="standard", seed=11),
    }
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: logs[Path(path)])

    model, _ = build_model([p1], _vtol_vehicle(), holdout_every=3, holdout_logs=[p2])
    assert len(model.flights) == 2
    assert model.flights[0]["fitted"] is True
    assert model.flights[1]["fitted"] is False
    # Hold-out spans exist in BOTH hover (<56s) and cruise (>60s)
    spans = model.flights[0]["holdout_s"]
    assert any(t1 <= 56.0 for _, t1 in spans)
    assert any(t0 >= 60.0 for t0, _ in spans)


def test_vtol_build_model_hover_only_degrades_gracefully(monkeypatch, tmp_path):
    p = tmp_path / "hover_only.ulg"
    p.write_bytes(b"vtol-hover-only")
    log = vtol_model_log(vtol_type="standard", hover_only=True, seed=5)
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)

    model, _ = build_model([p], _vtol_vehicle())
    assert model.type == "vtol"
    assert model.coefficients["thrust_per_kg"].source == "identified"
    assert model.coefficients["roll_ctrl_eff"].source == "not_determined"
    assert model.coefficients["roll_ctrl_eff"].value is None
    assert "no cruise" in model.coefficients["roll_ctrl_eff"].note.lower()


def test_vtol_build_model_rejects_mixed_vehicle_classes(monkeypatch, tmp_path):
    p1 = tmp_path / "vtol.ulg"
    p2 = tmp_path / "quad.ulg"
    p1.write_bytes(b"vtol-mix")
    p2.write_bytes(b"quad-mix")
    logs = {
        str(p1): vtol_model_log(vtol_type="standard", seed=1),
        str(p2): quad_hover_log(),
    }
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: logs[str(path)])

    with pytest.raises(ModelBuildError, match="expected vtol"):
        build_model([p1, p2], _vtol_vehicle())
