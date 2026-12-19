"""Regression tests for Gazebo x500, Eschmann 4-log lag/thrust, OE trims, and legacy PX4 FW logs."""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.model import fit as fit_mod
from spectra_flight.engine.analyzers.model.fixed_wing import fit_fw_model, fw_model_samples
from spectra_flight.engine.analyzers.model.output_error import (
    OutputErrorConfig,
    refine_output_error,
)
from spectra_flight.engine.analyzers.model.samples import _gz_esc_normalized
from spectra_flight.engine.benchmark import _synth_flight
from spectra_flight.engine.dynamics import MulticopterDynamics
from spectra_flight.engine.export.physical import Physical
from spectra_flight.engine.model_file import (
    COEFFICIENTS,
    Coefficient,
    ModelFile,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.results import Segment
from spectra_flight.engine.segments import FlightSegments
from spectra_flight.engine.signals import FlightLog
from spectra_flight.engine.vehicle import VehicleInfo


def test_gz_esc_normalized_rescales_nonzero_idle_min():
    um = np.array([[0.0, 0.5, 0.75, 1.0], [0.2, 0.6, 0.8, 0.9]], dtype=np.float64)
    params = {
        "SIM_GZ_EN": 1.0,
        "SIM_GZ_EC_FUNC1": 101.0,
        "SIM_GZ_EC_FUNC2": 102.0,
        "SIM_GZ_EC_FUNC3": 103.0,
        "SIM_GZ_EC_FUNC4": 104.0,
        "SIM_GZ_EC_MIN1": 150.0,
        "SIM_GZ_EC_MIN2": 150.0,
        "SIM_GZ_EC_MIN3": 150.0,
        "SIM_GZ_EC_MIN4": 150.0,
        "SIM_GZ_EC_MAX1": 1000.0,
        "SIM_GZ_EC_MAX2": 1000.0,
        "SIM_GZ_EC_MAX3": 1000.0,
        "SIM_GZ_EC_MAX4": 1000.0,
    }
    got = _gz_esc_normalized(um, (0, 1, 2, 3), params)
    expected = 0.15 + 0.85 * um
    np.testing.assert_allclose(got, expected, rtol=0, atol=1e-12)

    # Disabled or MIN=0 is an exact identity
    assert _gz_esc_normalized(um, (0, 1, 2, 3), {**params, "SIM_GZ_EN": 0.0}) is um
    zero_min = {**params, **{f"SIM_GZ_EC_MIN{i}": 0.0 for i in range(1, 5)}}
    assert _gz_esc_normalized(um, (0, 1, 2, 3), zero_min) is um


def test_speed_cross_identified_and_round_trips_model_file(tmp_path):
    """Cross-axis rotor rolling moment (roll by v_x, pitch by v_y) is recovered when present
    and stays None when absent."""
    s_plain, g, _ = _synth_flight(seed=7, duration_s=90.0, speed_moment=(-0.6, 0.6))
    fit_plain = fit_mod.fit_model([(s_plain, g)], bootstrap=30, seed=7)
    assert fit_plain.speed_x_vx is None
    assert fit_plain.speed_y_vy is None

    # Inject Gazebo-like cross-axis rolling moment: -0.25 * v_x on roll, -0.22 * v_y on pitch
    wdot_cross = s_plain.wdot.copy()
    assert s_plain.v_xy is not None
    wdot_cross[:, 0] += -0.25 * s_plain.v_xy[:, 0]
    wdot_cross[:, 1] += -0.22 * s_plain.v_xy[:, 1]
    s_cross = dataclasses.replace(s_plain, wdot=wdot_cross)
    fit_c = fit_mod.fit_model([(s_cross, g)], bootstrap=30, seed=7)
    assert fit_c.speed_x_vx == pytest.approx(-0.25, abs=0.05)
    assert fit_c.speed_y_vy == pytest.approx(-0.22, abs=0.05)

    # Prediction includes cross-axis terms cleanly
    pred = fit_mod.predict(
        s_cross,
        g,
        {**fit_c.values, "speed_x_vx": fit_c.speed_x_vx, "speed_y_vy": fit_c.speed_y_vy},
    )
    assert np.var(pred.measured["x"] - pred.predicted["x"]) < 0.05 * np.var(pred.measured["x"])

    # ModelFile YAML round-trip with optional speed_x_vx / speed_y_vy
    coeffs = {
        k: Coefficient(1.0, "", "A", "identified", (0.9, 1.1), "")
        for k in COEFFICIENTS
    }
    coeffs["speed_x_vx"] = Coefficient(
        float(fit_c.speed_x_vx), "rad/s^2/(m/s)", "A", "identified", (-0.28, -0.22), "cross"
    )
    coeffs["speed_y_vy"] = Coefficient(
        float(fit_c.speed_y_vy), "rad/s^2/(m/s)", "A", "identified", (-0.25, -0.19), "cross"
    )
    mf = ModelFile(
        vehicle="test_gz",
        type="multicopter",
        engine_version="0.3.0",
        created="2026-12-19T00:00:00Z",
        flights=[{
            "log": "a.ulg",
            "sha256": "0" * 64,
            "duration_s": 90.0,
            "mass_kg": 2.0,
            "mass_source": "file",
            "trim_rad_s2": [0.0, 0.0, 0.0],
            "v_ref": 15.0,
            "w_z_source": "ground velocity",
            "thr_mdl_fac": 0.0,
            "holdout_s": [],
            "fitted": True,
        }],
        geometry={
            "source": "vehicle_file",
            "rotor_count": 4,
            "rotors": [
                {"x": float(x), "y": float(y), "spin": int(sp)}
                for x, y, sp in zip(g.x, g.y, g.spin, strict=True)
            ],
        },
        coefficients=coeffs,
        not_modelled=[],
        excitation={"thrust": 0.3, "roll": 1.0, "pitch": 1.0, "yaw": 1.0},
    )
    path = tmp_path / "m.yaml"
    write_model_file(mf, path)
    loaded = read_model_file(path)
    assert loaded.coefficients["speed_x_vx"].value == pytest.approx(fit_c.speed_x_vx, rel=1e-4)
    assert loaded.coefficients["speed_y_vy"].value == pytest.approx(fit_c.speed_y_vy, rel=1e-4)

    # MulticopterDynamics includes speed_moment_cross
    phys = Physical(
        mass_kg=2.0,
        t_max_n=8.5,
        rotors=tuple(
            (float(x), float(y), int(sp))
            for x, y, sp in zip(g.x, g.y, g.spin, strict=True)
        ),
        inertia=(0.025, 0.025, 0.045),
        kappa_m=0.016,
        lag_s=0.02,
        damping=(0.0, 0.0, 0.0),
        mcoef=None,
        mu_z=None,
        bcoef=(None, None),
        a=1.0,
        flown_thr_mdl_fac=0.0,
        speed_moment=(-0.015, 0.015),
        speed_moment_cross=(-0.003, -0.003),
    )
    dyn = MulticopterDynamics.from_physical(phys)
    x = dyn.hover_state()
    x[3] = 5.0  # forward speed u_x = 5 m/s
    _, _, wdot = dyn.derivatives(x, dyn.hover_command())
    assert wdot[0] == pytest.approx((-0.003 * 5.0) / 0.025, rel=1e-6)
    assert wdot[1] == pytest.approx((0.015 * 5.0) / 0.025, rel=1e-6)


def test_z_channel_retains_hover_flight_and_per_log_delay_ignores_yaw_only_flight():
    """A quiet hover flight stays active on 'z' alongside a vertical-step flight, and a
    yaw-only flight with a different apparent yaw lag cannot collapse shared tau_m."""
    s_rp, g, _ = _synth_flight(seed=11, duration_s=80.0, tau_d=0.020, tau_m=0.025,
                               excite=(True, True, False))
    s_hover, _, _ = _synth_flight(seed=12, duration_s=80.0, tau_d=0.020, tau_m=0.025, quiet=True)
    # Yaw-only flight with artificially zero yaw delay (mimicking rotor spin-up phase lead)
    s_yaw, _, _ = _synth_flight(seed=13, duration_s=80.0, tau_d=0.0, tau_m=0.001,
                                excite=(False, False, True))
    fit = fit_mod.fit_model([(s_rp, g), (s_hover, g), (s_yaw, g)], bootstrap=20, seed=11)
    # Hover flight must still contribute on the thrust channel
    assert fit.flight_weights[1]["z"] > 0.0
    # Yaw-only flight must not collapse shared tau_m to 0
    assert fit.values["tau_m"] > 0.015
    assert fit.tau_d_per_flight is None


def test_oe_preserves_trim_of_zero_weighted_axis():
    """Output-error refinement must not drift trims on flight/axis pairs with weight 0."""
    s_rp, g, _ = _synth_flight(seed=21, duration_s=60.0, excite=(True, True, False))
    s_yaw, _, _ = _synth_flight(seed=22, duration_s=60.0, excite=(False, False, True))
    fit = fit_mod.fit_model([(s_rp, g), (s_yaw, g)], bootstrap=20, seed=21)
    # Confirm s_rp is gated out on yaw
    assert fit.flight_weights[0]["yaw"] == 0.0
    oe = refine_output_error([(s_rp, g), (s_yaw, g)], fit,
                             config=OutputErrorConfig(use_fit_priors=True, max_nfev=30))
    # Flight 0's yaw trim must stay anchored at its Level-1 value (not drift to ±20)
    assert oe.trims[0][2] == pytest.approx(float(fit.trims[0][2]), abs=1e-9)


def test_fw_legacy_actuator_controls_0_fallback():
    """PX4 v1.12 fixed-wing log without actuator_servos falls back to actuator_controls_0."""
    n = 1500
    fs = 50.0
    t = np.arange(n, dtype=np.float64) / fs
    v = np.full(n, 16.0, dtype=np.float64)
    qbar = 0.5 * 1.225 * v * v
    ail = 0.25 * np.sin(2.0 * math.pi * 0.4 * t) + 0.12 * np.sin(2.0 * math.pi * 1.1 * t)
    ele = 0.20 * np.cos(2.0 * math.pi * 0.35 * t) + 0.10 * np.sin(2.0 * math.pi * 0.9 * t)
    rud = 0.18 * np.sin(2.0 * math.pi * 0.3 * t)
    thr = np.full(n, 0.45, dtype=np.float64)

    # Simulate exact 1st-order rates for roll/pitch/yaw
    p = np.zeros(n)
    q = np.zeros(n)
    r = np.zeros(n)
    pdot = np.zeros(n)
    qdot = np.zeros(n)
    rdot = np.zeros(n)
    dt = 1.0 / fs
    for k in range(n - 1):
        pdot[k] = qbar[k] * (0.08 * ail[k] - 0.30 * p[k] / v[k])
        qdot[k] = qbar[k] * (0.05 * ele[k] - 0.20 * q[k] / v[k])
        rdot[k] = qbar[k] * (0.03 * rud[k] - 0.15 * r[k] / v[k])
        p[k + 1] = p[k] + pdot[k] * dt
        q[k + 1] = q[k] + qdot[k] * dt
        r[k + 1] = r[k] + rdot[k] * dt

    topics = {
        ("actuator_controls_0", 0): {
            "timestamp": t,
            "control[0]": ail,
            "control[1]": ele,
            "control[2]": rud,
            "control[3]": thr,
        },
        ("airspeed_validated", 0): {"timestamp": t, "true_airspeed_m_s": v},
        ("vehicle_angular_velocity", 0): {
            "timestamp": t,
            "xyz[0]": p,
            "xyz[1]": q,
            "xyz[2]": r,
        },
    }
    log = FlightLog(
        path=None,
        duration_s=float(t[-1]),
        start_time_utc=None,
        topics=topics,
        logged_topics=list(topics),
        params={"SYS_AUTOSTART": 1030.0},
        default_params={},
        changed_params=[],
        messages=[],
        info={},
        dropouts=[],
    )
    ctx = AnalysisContext(
        log=log,
        vehicle=VehicleInfo(
            vehicle_class="fixed_wing",
            is_vtol=False,
            airframe_id=1030,
            rotor_count=0,
            rotor_positions_m=[],
            firmware="v1.12.0",
            hardware="PX4_SITL",
            sys_name="PX4",
            source="test",
        ),
        segments=FlightSegments(
            armed=[Segment("armed", "armed", 0.0, float(t[-1]))],
            in_air=[Segment("in_air", "in_air", 0.5, float(t[-1]) - 0.5)],
            modes=[],
        ),
        vehicle_data=None,
    )
    samples = fw_model_samples(ctx)
    assert "actuator_controls_0" in samples.surface_map_note
    assert samples.throttle is not None
    fw_fit = fit_fw_model([samples], None)
    assert fw_fit.axes["roll"].ctrl_val == pytest.approx(0.08, rel=0.12)
    assert fw_fit.axes["pitch"].ctrl_val == pytest.approx(0.05, rel=0.12)
    assert fw_fit.axes["yaw"].ctrl_val == pytest.approx(0.03, rel=0.12)
