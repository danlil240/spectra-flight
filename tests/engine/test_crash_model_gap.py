"""Unit tests for physical model residual and per-rotor failure counterfactuals."""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from spectra_flight.engine.analyzers.crash.model_gap import (
    _model_values,
    analyze_model_gap,
    crash_samples,
    detect_model_divergence,
)
from spectra_flight.engine.model_file import (
    COEFFICIENTS,
    Coefficient,
    ModelFile,
)
from spectra_flight.engine.pipeline import build_context
from spectra_flight.engine.rotors import RotorGeometry, rotor_geometry
from spectra_flight.engine.signals import FlightLog


def _make_model_file(
    geom: RotorGeometry,
    *,
    thrust_per_kg: float = 5.0,
    eff: tuple[float, float, float] = (180.0, 180.0, 40.0),
    damp: tuple[float, float, float] = (0.5, 0.5, 0.3),
    mu_z: float = 0.1,
    tau_d: float = 0.0,
    tau_m: float = 0.0,
    a: float = 0.0,
) -> ModelFile:
    vals = {
        "thrust_per_kg": thrust_per_kg, "mu_z": mu_z, "a": a, "c": 0.0,
        "tau_d": tau_d, "tau_m": tau_m, "lag_total": tau_d + tau_m,
        "eff_x": eff[0], "eff_y": eff[1], "eff_z": eff[2],
        "damp_x": damp[0], "damp_y": damp[1], "damp_z": damp[2],
    }
    coeffs = {}
    for name in COEFFICIENTS:
        v = vals.get(name)
        if v is not None:
            coeffs[name] = Coefficient(value=v, interval=(v, v), unit="", grade="A",
                                       source="identified")
        else:
            coeffs[name] = Coefficient(value=None, interval=None, unit="", grade="none",
                                       source="not_determined", note="synthetic")
    geom_dict = {
        "source": geom.source,
        "rotor_count": geom.count,
        "rotors": [
            {"x": float(geom.x[i]), "y": float(geom.y[i]), "spin": int(geom.spin[i])}
            for i in range(geom.count)
        ],
    }
    return ModelFile(
        vehicle="synth_quad",
        type="multicopter",
        engine_version="0.1.0",
        created="2026-11-28T00:00:00Z",
        flights=[{
            "log": "train.ulg", "sha256": "a" * 64, "duration_s": 60.0,
            "mass_kg": None, "mass_source": None, "trim_rad_s2": None, "v_ref": None,
            "w_z_source": "ground velocity", "thr_mdl_fac": 0.0, "holdout_s": [], "fitted": True,
        }],
        geometry=geom_dict,
        coefficients=coeffs,
        not_modelled=[],
    )


def _synth_motor_fault_log(
    geom: RotorGeometry,
    *,
    fault_rotor_0based: int | None = 1,
    fault_factor: float = 0.0,
    t_fail: float = 25.0,
    duration_s: float = 30.0,
    rate_hz: float = 200.0,
    thrust_per_kg: float = 5.0,
    eff: tuple[float, float, float] = (180.0, 180.0, 40.0),
    damp: tuple[float, float, float] = (0.5, 0.5, 0.3),
    seed: int = 0,
) -> FlightLog:
    """Rigid-body synthetic flight obeying the exact multicopter model, with an optional
    sudden rotor thrust loss (pinned command on the failed rotor after `t_fail`)."""
    rng = np.random.default_rng(seed)
    n = int(duration_s * rate_hz) + 1
    t = np.linspace(0.0, duration_s, n)
    n_rot = geom.count

    # Hover + mild control excitation across all rotors
    u_cmd = np.full((n, n_rot), 0.5)
    for k in range(n_rot):
        u_cmd[:, k] += 0.08 * np.sin(2.0 * np.pi * (0.4 + 0.13 * k) * t + 0.5 * k)
    u_cmd = np.clip(u_cmd, 0.05, 0.95)

    # Effective rotor output actually produced by the hardware
    u_true = u_cmd.copy()
    if fault_rotor_0based is not None:
        # Controller pins the dead rotor to 1.0 while hardware outputs alpha * cmd
        u_cmd[t >= t_fail, fault_rotor_0based] = 1.0
        u_true[t >= t_fail, fault_rotor_0based] = (
            fault_factor * u_cmd[t >= t_fail, fault_rotor_0based]
        )

    xs, ys, spins = geom.x, geom.y, geom.spin

    # Torque and thrust regressors (body FRD, matching fit.py)
    reg_z = u_true.sum(axis=1)
    reg_x = u_true @ (-ys)
    reg_y = u_true @ xs
    reg_yaw = u_true @ spins

    w = np.zeros((n, 3))
    wdot = np.zeros((n, 3))
    dt = 1.0 / rate_hz
    regs = (reg_x, reg_y, reg_yaw)
    for k in range(n - 1):
        for ax in range(3):
            wd = eff[ax] * regs[ax][k] - damp[ax] * w[k, ax]
            wdot[k, ax] = wd
            w[k + 1, ax] = np.clip(w[k, ax] + wd * dt, -20.0, 20.0)
    wdot[-1] = wdot[-2]

    # Add realistic sensor noise
    wdot_meas = wdot + rng.normal(0.0, 0.15, wdot.shape)
    f_z_meas = -thrust_per_kg * reg_z + rng.normal(0.0, 0.08, n)

    # Status / land / attitude / position topics (airborne from 2 s to end)
    t_s = np.linspace(0.0, duration_s, int(duration_s * 10) + 1)
    armed = np.where(t_s >= 1.0, 2, 1).astype(np.uint8)
    landed = np.where(t_s >= 2.0, 0, 1).astype(np.uint8)
    fd = (
        np.where(t_s >= t_fail + 1.0, 1, 0).astype(np.uint16)
        if fault_rotor_0based is not None else np.zeros_like(t_s, dtype=np.uint16)
    )

    params = {
        "THR_MDL_FAC": 0.0,
        "CA_ROTOR_COUNT": float(n_rot),
    }
    for i in range(n_rot):
        params[f"CA_ROTOR{i}_PX"] = float(geom.x[i])
        params[f"CA_ROTOR{i}_PY"] = float(geom.y[i])
        params[f"CA_ROTOR{i}_KM"] = 0.05 * float(geom.spin[i])

    topics = {
        ("vehicle_status", 0): {
            "timestamp": t_s,
            "arming_state": armed,
            "nav_state": np.full(len(t_s), 2, dtype=np.uint8),
            "vehicle_type": np.ones(len(t_s), dtype=np.uint8),
            "is_vtol": np.zeros(len(t_s), dtype=np.uint8),
            "failsafe": np.zeros(len(t_s), dtype=np.uint8),
            "failure_detector_status": fd,
        },
        ("vehicle_land_detected", 0): {"timestamp": t_s, "landed": landed},
        ("vehicle_angular_velocity", 0): {
            "timestamp": t,
            "xyz[0]": w[:, 0], "xyz[1]": w[:, 1], "xyz[2]": w[:, 2],
            "xyz_derivative[0]": wdot_meas[:, 0],
            "xyz_derivative[1]": wdot_meas[:, 1],
            "xyz_derivative[2]": wdot_meas[:, 2],
        },
        ("actuator_motors", 0): {
            "timestamp": t,
            **{f"control[{i}]": u_cmd[:, i] for i in range(n_rot)},
        },
        ("vehicle_acceleration", 0): {
            "timestamp": t,
            "xyz[0]": np.zeros(n), "xyz[1]": np.zeros(n), "xyz[2]": f_z_meas,
        },
        ("vehicle_attitude", 0): {
            "timestamp": t_s,
            "q[0]": np.ones(len(t_s)), "q[1]": np.zeros(len(t_s)),
            "q[2]": np.zeros(len(t_s)), "q[3]": np.zeros(len(t_s)),
        },
        ("vehicle_local_position", 0): {
            "timestamp": t_s,
            "x": np.zeros(len(t_s)), "y": np.zeros(len(t_s)),
            "z": np.full(len(t_s), -10.0),
            "vx": np.zeros(len(t_s)), "vy": np.zeros(len(t_s)), "vz": np.zeros(len(t_s)),
        },
    }
    return FlightLog(
        path=None, duration_s=duration_s, start_time_utc=None, topics=topics,
        logged_topics=frozenset(k[0] for k in topics), params=params,
        default_params={}, changed_params=[], messages=[], info={}, dropouts=[],
    )


def _quad_geom() -> RotorGeometry:
    return RotorGeometry(
        x=np.array([0.15, -0.15, 0.15, -0.15]),
        y=np.array([0.15, -0.15, -0.15, 0.15]),
        spin=np.array([1.0, 1.0, -1.0, -1.0]),
        source="log_parameters",
    )


def _octo_geom() -> RotorGeometry:
    angles = np.array([(2.0 * math.pi * i) / 8.0 + math.pi / 8.0 for i in range(8)])
    return RotorGeometry(
        x=0.3 * np.cos(angles),
        y=0.3 * np.sin(angles),
        spin=np.array([1.0 if i % 2 == 0 else -1.0 for i in range(8)]),
        source="log_parameters",
    )


def test_quad_rotor2_complete_loss_identified_by_counterfactual():
    geom = _quad_geom()
    model = _make_model_file(geom)
    log = _synth_motor_fault_log(geom, fault_rotor_0based=1, fault_factor=0.0, t_fail=25.0)
    ctx = build_context(log, model=model)

    div = detect_model_divergence(ctx)
    assert div is not None
    assert div[0] == pytest.approx(25.0, abs=0.5)

    gap = analyze_model_gap(ctx, t_onset=25.0, t_event=26.0)
    assert gap.checked and gap.baseline_ok
    assert gap.residual_ratio is not None and gap.residual_ratio > 5.0
    assert gap.best_rotor == 2  # 1-based rotor index
    assert gap.fault_factor == pytest.approx(0.0)
    assert gap.residual_reduction is not None and gap.residual_reduction > 0.80
    assert "crash.model.x.counterfactual" in gap.derived


def test_octo_rotor5_complete_loss_identified_by_counterfactual():
    geom = _octo_geom()
    model = _make_model_file(geom, thrust_per_kg=2.5, eff=(120.0, 120.0, 25.0))
    log = _synth_motor_fault_log(
        geom, fault_rotor_0based=4, fault_factor=0.0, t_fail=25.0,
        thrust_per_kg=2.5, eff=(120.0, 120.0, 25.0),
    )
    ctx = build_context(log, model=model)
    gap = analyze_model_gap(ctx, t_onset=25.0, t_event=26.0)
    assert gap.checked and gap.baseline_ok
    assert gap.best_rotor == 5
    assert gap.residual_reduction is not None and gap.residual_reduction > 0.80


def test_quad_rotor3_partial_50pct_loss_identified():
    geom = _quad_geom()
    model = _make_model_file(geom)
    log = _synth_motor_fault_log(geom, fault_rotor_0based=2, fault_factor=0.5, t_fail=25.0)
    ctx = build_context(log, model=model)
    gap = analyze_model_gap(ctx, t_onset=25.0, t_event=26.0)
    assert gap.checked and gap.baseline_ok
    assert gap.best_rotor == 3
    assert gap.fault_factor == pytest.approx(0.5)
    assert gap.residual_reduction is not None and gap.residual_reduction > 0.70


def test_wrong_model_triggers_honesty_guard_and_never_blames_rotor():
    geom = _quad_geom()
    wrong_model = _make_model_file(geom, thrust_per_kg=10.0, eff=(450.0, 450.0, 120.0))
    log = _synth_motor_fault_log(geom, fault_rotor_0based=1, fault_factor=0.0, t_fail=25.0)
    ctx = build_context(log, model=wrong_model)
    gap = analyze_model_gap(ctx, t_onset=25.0, t_event=26.0)
    assert gap.checked
    assert not gap.baseline_ok
    assert gap.best_rotor is None
    assert "does not match" in gap.note.lower()


def test_clean_flight_has_no_model_divergence():
    geom = _quad_geom()
    model = _make_model_file(geom)
    log = _synth_motor_fault_log(geom, fault_rotor_0based=None)
    ctx = build_context(log, model=model)
    assert detect_model_divergence(ctx) is None
    gap = analyze_model_gap(ctx, t_onset=25.0, t_event=26.0)
    assert gap.checked and gap.baseline_ok
    assert gap.residual_ratio is not None and gap.residual_ratio < 2.0
    assert gap.best_rotor is None


def test_the_speed_moment_reaches_the_crash_prediction():
    """A moment left out would stand in the residual of every fast flight, as a fault does."""
    from spectra_flight.engine.analyzers.model.fit import predict
    from tests.engine.test_model_fit import MOMENT, truth
    from tests.synth import model_flight_log

    log = model_flight_log(speed_moment=MOMENT, duration_s=60.0)
    ctx = build_context(log)
    true = truth(speed_moment=MOMENT)
    model = _make_model_file(rotor_geometry(log.params, None))
    coefficients = {name: Coefficient(true[name], "", "A", "identified") if name in true else c
                    for name, c in model.coefficients.items()}
    ctx = build_context(log, model=dataclasses.replace(model, coefficients=coefficients))
    span = ctx.segments.in_air[0]
    samples, geometry = crash_samples(ctx, span.t0 + 2.0, span.t1 - 2.0)
    values = _model_values(ctx)
    assert (values["speed_x"], values["speed_y"]) == MOMENT
    with_it = predict(samples, geometry, values)
    without = predict(samples, geometry, {**values, "speed_x": 0.0, "speed_y": 0.0})
    for i, channel in enumerate(("x", "y")):
        kept, left = (np.var(p.measured[channel] - p.predicted[channel])
                      for p in (with_it, without))
        # what is left over without it is the moment itself, on top of the same noise
        moment = np.var(MOMENT[i] * samples.v_xy[:, 1 - i])
        assert left - kept == pytest.approx(moment, rel=0.15), channel


def test_rotor_count_mismatch_rejected_upfront():
    quad_geom = _quad_geom()
    octo_model = _make_model_file(_octo_geom())
    log = _synth_motor_fault_log(quad_geom, fault_rotor_0based=1, fault_factor=0.0, t_fail=25.0)
    ctx = build_context(log, model=octo_model)
    assert detect_model_divergence(ctx) is None
    gap = analyze_model_gap(ctx, t_onset=25.0, t_event=26.0)
    assert gap.checked
    assert not gap.baseline_ok
    assert gap.best_rotor is None


def test_early_crash_in_short_flight_still_detected_by_model_divergence():
    """Even when a crash occurs at 35% of a short flight (inside the old first-40% baseline),
    the robust percentile baseline must still detect the divergence."""
    geom = _quad_geom()
    model = _make_model_file(geom)
    log = _synth_motor_fault_log(
        geom, fault_rotor_0based=1, fault_factor=0.0, t_fail=7.0, duration_s=20.0,
    )
    ctx = build_context(log, model=model)
    div = detect_model_divergence(ctx)
    assert div is not None
    assert div[0] == pytest.approx(7.0, abs=0.5)


def test_ground_contact_on_takeoff_and_touchdown_does_not_trigger_model_divergence():
    """Ground contact forces during liftoff/touchdown (< 1 m AGL while land_detected is still 0)
    must not trigger a standalone model_divergence crash onset on a clean flight."""
    geom = _quad_geom()
    model = _make_model_file(geom)
    log = _synth_motor_fault_log(geom, fault_rotor_0based=None, duration_s=30.0)
    # Climb from 0 m at t=2 s to 10 m by t=4 s, hold until t=26 s, descend to 0 m by t=28..30 s
    t_s = log.topics[("vehicle_local_position", 0)]["timestamp"]
    alt = np.interp(t_s, [0.0, 2.5, 4.5, 26.0, 28.0, 30.0], [0.0, 0.1, 10.0, 10.0, 0.1, 0.0])
    log.topics[("vehicle_local_position", 0)]["z"] = -alt
    # Inject a large skid-contact pitch accel spike during touchdown (28.5..29.5 s, alt < 1 m)
    t_w = log.topics[("vehicle_angular_velocity", 0)]["timestamp"]
    wdy = log.topics[("vehicle_angular_velocity", 0)]["xyz_derivative[1]"].copy()
    wdy[(t_w >= 28.3) & (t_w <= 29.3)] += 15.0
    log.topics[("vehicle_angular_velocity", 0)]["xyz_derivative[1]"] = wdy
    ctx = build_context(log, model=model)
    assert detect_model_divergence(ctx) is None
