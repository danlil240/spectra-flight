"""Mission 2 tests: shared air-relative velocity estimator across analyze/model/validate,
explicit strict vs conditional validation modes, structured nuisance provenance, and
multi-horizon error curves.
"""

from __future__ import annotations

import json

import numpy as np
import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.air_velocity import body_air_velocity, resolve_wind
from spectra_flight.engine.analyzers import model as model_analyzer
from spectra_flight.engine.validation import (
    VALIDATION_MODES,
    read_validation,
    score_log,
    validate_logs,
    write_validation,
)
from tests.engine.test_validation import DRAG_TRUTH, changed, true_model
from tests.synth import model_flight_log


def test_body_air_velocity_handles_constant_and_time_varying_wind():
    """Shared air_velocity.body_air_velocity handles both constant (w_n, w_e) and
    time-varying (n, 2) NED wind arrays consistently."""
    yaw = np.pi / 2.0
    q = np.tile(np.array([np.cos(yaw / 2.0), 0.0, 0.0, np.sin(yaw / 2.0)]), (4, 1))
    v_ned = np.array([[5.0, 2.0, -1.0]] * 4)
    w_const = (3.0, -1.0)  # wind North=+3, East=-1 -> v_air_ned = (2, 3, -1)
    v_b_const = body_air_velocity(v_ned, q, w_const)
    assert np.allclose(v_b_const, np.array([[3.0, -2.0, -1.0]] * 4), atol=1e-9)

    w_tv = np.tile(np.array([3.0, -1.0]), (4, 1))
    v_b_tv = body_air_velocity(v_ned, q, w_tv)
    assert np.allclose(v_b_tv, v_b_const, atol=1e-9)


def test_resolve_wind_uses_autopilot_airspeed_wind_consistently():
    """Shared resolve_wind extracts autopilot airspeed-fused wind and analyze applies it."""
    log = model_flight_log(seed=1, duration_s=90.0, gyro_feedback_noise=0.0)
    t_w = log.topics[("vehicle_local_position", 0)]["timestamp"]
    log.params["EKF2_ARSP_THR"] = 5.0
    log.topics[("airspeed_validated", 0)] = {
        "timestamp": t_w,
        "true_airspeed_m_s": np.full_like(t_w, 8.0),
    }
    log.topics[("wind", 0)] = {
        "timestamp": t_w,
        "windspeed_north": np.full_like(t_w, 4.0),
        "windspeed_east": np.full_like(t_w, -2.0),
    }
    ctx = pipeline.build_context(log)
    est = resolve_wind(ctx, allow_drag_fit=False)
    assert est.source == "autopilot_airspeed"
    assert est.independent is True
    assert est.wind_ne == pytest.approx((4.0, -2.0), abs=1e-6)

    out = model_analyzer.run(ctx)
    thrust = next(f for f in out.findings if f.id == "model.thrust")
    assert "autopilot_airspeed" in thrust.detail


def test_validate_uses_air_relative_velocity_under_crosswind():
    """With a strong speed stability moment and a known crosswind, validating with
    independent wind removes the crosswind acceleration discrepancy vs ground velocity."""
    log = model_flight_log(
        seed=2, duration_s=120.0, gyro_feedback_noise=0.0,
        speed_moment=(-2.0, 2.0),
    )
    wind = (3.0, -3.0)
    lp = log.topics[("vehicle_local_position", 0)]
    lp["vx"] = lp["vx"] + wind[0]
    lp["vy"] = lp["vy"] + wind[1]
    ctx = pipeline.build_context(log)
    model = true_model(speed_moment=(-2.0, 2.0), duration_s=120.0)

    no_wind = score_log(ctx, model, "new_sha", mode="strict")
    with_wind = score_log(ctx, model, "new_sha", mode="strict", wind_ne=wind)
    assert with_wind.wind_source == "explicit"
    assert with_wind.wind_ne == pytest.approx(wind)
    assert with_wind.axes["roll"].error < no_wind.axes["roll"].error
    assert with_wind.axes["pitch"].error < no_wind.axes["pitch"].error


def test_strict_mode_freezes_trims_and_v_ref_on_new_flight():
    """In strict mode, unseen flights must NOT refit trims or V_ref on scored data."""
    assert VALIDATION_MODES == ("conditional", "strict")
    log = model_flight_log(
        seed=3, duration_s=100.0, gyro_feedback_noise=0.0,
        trim=(2.5, -2.0, 0.1), v_start=13.5, v_end=12.5,
    )
    ctx = pipeline.build_context(log)
    model = true_model(duration_s=100.0)
    expected_v_ref = model.flights[0]["v_ref"]

    cond = score_log(ctx, model, "unseen_sha", mode="conditional")
    strict = score_log(ctx, model, "unseen_sha", mode="strict")

    assert cond.mode == "conditional"
    assert strict.mode == "strict"
    assert cond.nuisance["trim_roll"]["refitted_on_scored"] is True
    assert cond.nuisance["v_ref"]["refitted_on_scored"] is True
    assert strict.trim == (0.0, 0.0, 0.0)
    assert strict.nuisance["trim_roll"]["refitted_on_scored"] is False
    assert strict.nuisance["v_ref"]["refitted_on_scored"] is False
    assert strict.nuisance["v_ref"]["value"] == pytest.approx(expected_v_ref, abs=1e-3)
    assert strict.axes["roll"].error > cond.axes["roll"].error * 1.5
    assert set(cond.horizons["roll"]) >= {1.0, 2.0, 5.0}
    assert set(strict.horizons["roll"]) >= {1.0, 2.0, 5.0}


def test_strict_mode_does_not_refit_drag_wind_or_bias():
    """In strict mode, drag scoring freezes accel bias to zero and uses independent wind only."""
    from tests.synth import drag_flight_log

    log = drag_flight_log(seed=5, wind_ne=(4.0, -3.0), bias_xy=(0.4, -0.3))
    ctx = pipeline.build_context(log)
    model = changed(true_model(), **DRAG_TRUTH)

    cond = score_log(ctx, model, "unseen_sha", mode="conditional")
    strict = score_log(ctx, model, "unseen_sha", mode="strict")

    assert cond.nuisance["drag_accel_bias"]["refitted_on_scored"] is True
    assert strict.nuisance["drag_accel_bias"]["refitted_on_scored"] is False
    assert strict.nuisance["drag_accel_bias"]["value"] == [0.0, 0.0]
    assert strict.nuisance["drag_wind_ne"]["refitted_on_scored"] is False


def test_validation_file_round_trip_preserves_mode_and_v1_schema(tmp_path, monkeypatch):
    """write_validation / read_validation preserves mode and nuisance metadata while keeping
    version == 1 and the exact 7-key AxisScore contract."""
    log = model_flight_log(seed=4, duration_s=90.0, gyro_feedback_noise=0.0)
    p_log = tmp_path / "f.ulg"
    p_log.write_bytes(b"ulog-placeholder")
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)
    model = true_model(duration_s=90.0)

    report = validate_logs(model, "m_sha", [p_log], mode="strict")
    assert report.mode == "strict"
    assert report.logs[0]["mode"] == "strict"
    assert "nuisance" in report.logs[0]
    assert report.logs[0]["nuisance"]["trim_roll"]["refitted_on_scored"] is False

    out = tmp_path / "M.validation.json"
    write_validation(report, out)
    raw = json.loads(out.read_text(encoding="utf-8"))
    assert raw["version"] == 1
    assert raw["mode"] == "strict"
    assert list(raw["axes"]["roll"]) == [
        "windows", "accel_error", "error", "bias_pct", "grade", "note", "in_sample"
    ]
    assert read_validation(out) == report


def test_cli_validate_accepts_mode_and_wind(tmp_path, monkeypatch, capsys):
    """CLI `validate --mode strict --wind 2.0,-1.0` runs cleanly and writes strict report."""
    from spectra_flight import cli
    from spectra_flight.engine.model_file import write_model_file

    log = model_flight_log(seed=6, duration_s=90.0, gyro_feedback_noise=0.0)
    p_log = tmp_path / "flight.ulg"
    p_log.write_bytes(b"ulog-cli-placeholder")
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)
    m_path = tmp_path / "M.yaml"
    write_model_file(true_model(duration_s=90.0), m_path)
    out = tmp_path / "M.validation.json"

    rc = cli.main(["validate", str(m_path), str(p_log), "--mode", "strict",
                   "--wind", "2.0,-1.0", "--out", str(out), "--quiet"])
    assert rc == 0
    rep = read_validation(out)
    assert rep.mode == "strict"
    assert rep.logs[0]["wind_source"] == "explicit"
    assert rep.logs[0]["wind_ne"] == [2.0, -1.0]
