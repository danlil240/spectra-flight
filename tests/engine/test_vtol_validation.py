"""Tests for VTOL hold-out validation: score_log, validate_logs, and analyze --model."""

from __future__ import annotations

from pathlib import Path

import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers import ALL
from spectra_flight.engine.analyzers.base import NotApplicable
from spectra_flight.engine.analyzers.model.build import build_model
from spectra_flight.engine.model_file import file_sha256, write_model_file
from spectra_flight.engine.validation import (
    read_validation,
    score_log,
    validate_logs,
    write_validation,
)
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth import quad_hover_log
from tests.synth_vtol import VTOL_MODEL_KNOBS, vtol_model_log


def _vtol_vehicle() -> VehicleData:
    k = VTOL_MODEL_KNOBS
    return VehicleData(
        vehicle="vtol_val",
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


@pytest.mark.parametrize("vtol_type", ("standard", "tiltrotor", "tailsitter"))
def test_vtol_validate_logs_on_held_out_and_new_flight(monkeypatch, tmp_path, vtol_type):
    p_train = tmp_path / f"{vtol_type}_train.ulg"
    p_test = tmp_path / f"{vtol_type}_test.ulg"
    p_train.write_bytes(f"train-{vtol_type}".encode())
    p_test.write_bytes(f"test-{vtol_type}".encode())

    logs = {
        p_train: vtol_model_log(vtol_type=vtol_type, seed=20),
        p_test: vtol_model_log(vtol_type=vtol_type, seed=21),
    }
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: logs[Path(path)])

    model, _ = build_model([p_train], _vtol_vehicle(), holdout_every=3)
    model_path = tmp_path / f"{vtol_type}.model.yaml"
    write_model_file(model, model_path)
    m_sha = file_sha256(model_path)

    # Validate on held-out spans + unseen flight, and verify JSON round-trip
    report = validate_logs(model, m_sha, [p_train, p_test], _vtol_vehicle())
    assert report.scope == "holdout"
    assert len(report.logs) == 2
    assert report.logs[0]["scope"] == "holdout"
    assert report.logs[1]["scope"] == "new_flight"
    assert report.axes["roll"].grade in ("A", "B")
    assert report.axes["pitch"].grade in ("A", "B")
    assert report.axes["yaw"].grade in ("A", "B")
    assert report.axes["thrust"].grade in ("A", "B")
    assert report.axes["drag"].grade in ("A", "B")
    assert "hover windows" in report.logs[1]["scope_note"]
    assert "cruise windows" in report.logs[1]["scope_note"]

    val_path = tmp_path / f"{vtol_type}.validation.json"
    write_validation(report, val_path)
    assert read_validation(val_path).axes["roll"].grade == report.axes["roll"].grade


def test_vtol_validation_detects_mismatched_vehicle_dynamics(monkeypatch, tmp_path):
    p_train = tmp_path / "train.ulg"
    p_bad = tmp_path / "bad.ulg"
    p_train.write_bytes(b"vtol-train-good")
    p_bad.write_bytes(b"vtol-test-mismatched")

    good_log = vtol_model_log(vtol_type="standard", seed=30)
    bad_log = vtol_model_log(
        vtol_type="standard",
        knobs={
            "thrust_per_kg": 8.5,
            "roll_ctrl_eff": 0.45,
            "pitch_ctrl_eff": 0.35,
            "inertia_xx": 0.025,
            "inertia_yy": 0.020,
        },
        seed=31,
    )
    logs = {p_train: good_log, p_bad: bad_log}
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: logs[Path(path)])

    model, _ = build_model([p_train], _vtol_vehicle())
    ctx_bad = pipeline.build_context(bad_log, _vtol_vehicle())
    score = score_log(ctx_bad, model, file_sha256(p_bad))
    assert score.scope == "new_flight"
    assert score.axes["roll"].grade == "none"
    assert score.axes["pitch"].grade == "none"
    assert score.axes["thrust"].grade == "none"


def test_vtol_analyze_with_model_produces_validation_block_and_plots(monkeypatch, tmp_path):
    p_train = tmp_path / "train.ulg"
    p_train.write_bytes(b"vtol-analyze-train")
    train_log = vtol_model_log(vtol_type="tailsitter", seed=40)
    test_log = vtol_model_log(vtol_type="tailsitter", seed=41)
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: train_log)

    model, _ = build_model([p_train], _vtol_vehicle())
    model_path = tmp_path / "ts.model.yaml"
    write_model_file(model, model_path)
    m_sha = file_sha256(model_path)

    out, _ = pipeline.analyze_log(
        test_log, ALL,
        vehicle_data=_vtol_vehicle(), model=model, model_sha256=m_sha,
        log_sha256="ee" * 32,
    )
    assert out.validation is not None
    assert out.validation["scope"] == "new_flight"
    assert out.validation["axes"]["roll"]["grade"] in ("A", "B")
    assert out.validation["axes"]["thrust"]["grade"] in ("A", "B")
    assert any(p.id == "validation.rates" for p in out.plots)
    assert any(p.id == "validation.thrust" for p in out.plots)
    assert any(f.id == "validation.scope" for f in out.findings)


def test_vtol_model_rejects_multicopter_log(monkeypatch, tmp_path):
    p = tmp_path / "vtol.ulg"
    p.write_bytes(b"vtol-only-check")
    log = vtol_model_log(vtol_type="standard", seed=50)
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)
    model, _ = build_model([p], _vtol_vehicle())

    ctx_mc = pipeline.build_context(quad_hover_log(), None)
    with pytest.raises(NotApplicable, match="not a VTOL"):
        score_log(ctx_mc, model, None)
