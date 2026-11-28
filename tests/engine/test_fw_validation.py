"""Tests for fixed-wing hold-out validation (score_log, validate_logs, analyze --model)."""

from __future__ import annotations

import dataclasses
from pathlib import Path

import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers import ALL
from spectra_flight.engine.analyzers.base import NotApplicable
from spectra_flight.engine.analyzers.model.build import build_model
from spectra_flight.engine.model_file import Coefficient, write_model_file
from spectra_flight.engine.validation import (
    read_validation,
    score_log,
    validate_logs,
    write_validation,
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


def test_fw_validation_new_flight_grades_a_and_wrong_model_degrades(monkeypatch, tmp_path):
    logs = _patch_logs(monkeypatch, tmp_path, {
        "train.ulg": fw_model_log(seed=1),
        "test.ulg": fw_model_log(seed=2, trim_per_pa=(-0.001, -0.002, 0.0005)),
    })
    model, _ = build_model([logs["train.ulg"]], _fw_vehicle())
    model_path = tmp_path / "fw.model.yaml"
    write_model_file(model, model_path)

    # 1. Exact vehicle on unseen flight -> grades A/B on roll/pitch/yaw & glide drag
    report = validate_logs(model, "aa" * 32, [logs["test.ulg"]], _fw_vehicle())
    assert report.scope == "holdout"
    for axis in ("roll", "pitch", "yaw"):
        assert report.axes[axis].grade in ("A", "B")
        assert report.axes[axis].windows >= 10
        assert report.axes[axis].in_sample is False
    assert report.axes["drag"].grade in ("A", "B")
    assert report.axes["thrust"].grade == "none"
    assert "fixed-wing" in report.axes["thrust"].note

    # Validation JSON round-trip
    val_path = tmp_path / "fw.validation.json"
    write_validation(report, val_path)
    assert read_validation(val_path) == report

    # 2. Perturb model roll/pitch/yaw effectiveness by 2x -> degrades sharply
    bad_co = dict(model.coefficients)
    for k in ("roll_ctrl_eff", "pitch_ctrl_eff", "yaw_ctrl_eff"):
        c = bad_co[k]
        assert c.value is not None
        bad_co[k] = Coefficient(c.value * 2.2, c.unit, "A", "identified", c.interval)
    bad_model = dataclasses.replace(model, coefficients=bad_co)
    bad_report = validate_logs(bad_model, "bb" * 32, [logs["test.ulg"]], _fw_vehicle())
    assert bad_report.axes["roll"].error > report.axes["roll"].error * 3.0
    assert bad_report.axes["roll"].grade == "none"
    assert bad_report.axes["pitch"].grade == "none"

    # 3. analyze --model flags warning when A-graded coefficient fails to predict
    results, _ = pipeline.analyze_log(
        fw_model_log(seed=2), ALL, vehicle_data=_fw_vehicle(),
        model=bad_model, model_sha256="bb" * 32, log_sha256="ee" * 32,
    )
    assert results.validation is not None
    roll_f = next(f for f in results.findings if f.id == "validation.roll")
    assert roll_f.level == "warning"
    assert "does not predict" in roll_f.detail


def test_fw_validation_holdout_spans_and_in_sample_cap(monkeypatch, tmp_path):
    logs = _patch_logs(monkeypatch, tmp_path, {
        "train_ho.ulg": fw_model_log(seed=10),
        "train_full.ulg": fw_model_log(seed=11),
    })
    # Holdout spans on train_ho
    model_ho, _ = build_model([logs["train_ho.ulg"]], _fw_vehicle(), holdout_every=4)
    rep_ho = validate_logs(model_ho, "cc" * 32, [logs["train_ho.ulg"]], _fw_vehicle())
    assert rep_ho.scope == "holdout"
    assert rep_ho.logs[0]["scope"] == "holdout"

    # No holdout on train_full -> in_sample capped at C
    model_full, _ = build_model([logs["train_full.ulg"]], _fw_vehicle())
    rep_in = validate_logs(model_full, "dd" * 32, [logs["train_full.ulg"]], _fw_vehicle())
    assert rep_in.scope == "in_sample"
    for axis in ("roll", "pitch", "yaw", "drag"):
        assert rep_in.axes[axis].grade in ("C", "none")
        assert rep_in.axes[axis].in_sample is True


def test_fw_model_rejects_multicopter_log(monkeypatch, tmp_path):
    logs = _patch_logs(monkeypatch, tmp_path, {"train.ulg": fw_model_log(seed=5)})
    model, _ = build_model([logs["train.ulg"]], _fw_vehicle())
    quad_ctx = pipeline.build_context(quad_hover_log())
    with pytest.raises(NotApplicable, match="not a fixed-wing"):
        score_log(quad_ctx, model, "ff" * 32)


def test_fw_validation_handles_nan_attitude_quaternions(monkeypatch, tmp_path):
    logs = _patch_logs(monkeypatch, tmp_path, {"train.ulg": fw_model_log(seed=15)})
    model, _ = build_model([logs["train.ulg"]], _fw_vehicle())
    bad_att = fw_model_log(seed=16)
    for i in range(4):
        bad_att.topics[("vehicle_attitude", 0)][f"q[{i}]"][:] = float("nan")
    ctx = pipeline.build_context(bad_att, _fw_vehicle())
    sc = score_log(ctx, model, "ab" * 32)
    assert sc.axes["roll"].grade in ("A", "B")

