"""Mission 9 tests: unified 6-DOF vehicle dynamics engine (multicopter, fixed-wing, VTOL),
RK4 simulation, linearization Jacobians, and MATLAB export consistency checks.
"""

from __future__ import annotations

import numpy as np
import pytest

from spectra_flight.engine.dynamics import (
    FixedWingDynamics,
    MulticopterDynamics,
    VTOLDynamics,
    check_matlab_consistency,
    dynamics_from_model,
    linearize,
    simulate,
)
from spectra_flight.engine.model_file import Coefficient
from tests.engine.test_export_physical import _ident, _model


def test_multicopter_hover_equilibrium_and_5s_rk4():
    """Hover command produces zero state derivative and holds altitude within 1 mm over 5 s."""
    model = _model(
        tau_m_up=Coefficient(0.020, "s", "B", "identified", (0.018, 0.022)),
        tau_m_down=Coefficient(0.060, "s", "B", "identified", (0.055, 0.065)),
        speed_x=_ident(-0.5, grade="B"),
        speed_y=_ident(0.5, grade="B"),
    )
    dyn = dynamics_from_model(model)
    assert isinstance(dyn, MulticopterDynamics)

    x0 = dyn.hover_state(pos_ned=(0.0, 0.0, -10.0))
    u0 = dyn.hover_command()
    xdot, accel_body, omega_dot = dyn.derivatives(x0, u0)
    assert np.allclose(xdot, 0.0, atol=1e-9)
    assert accel_body[2] == pytest.approx(-9.80665, abs=1e-6)
    assert np.allclose(omega_dot, 0.0, atol=1e-9)

    trace = simulate(dyn, x0, u0, duration_s=5.0, dt=0.01)
    assert np.allclose(trace.x[-1, 0:3], [0.0, 0.0, -10.0], atol=1e-3)
    assert np.allclose(trace.x[-1, 3:6], 0.0, atol=1e-3)


def test_multicopter_asymmetric_motors_euler_coupling_and_wind():
    """MulticopterDynamics enforces asymmetric motor rates, exact -omega x (I omega) coupling,
    and air-relative crosswind speed stability."""
    model = _model(
        tau_m_up=Coefficient(0.020, "s", "B", "identified", (0.018, 0.022)),
        tau_m_down=Coefficient(0.080, "s", "B", "identified", (0.072, 0.088)),
        speed_x=_ident(-0.6, grade="B"),
        speed_y=_ident(0.6, grade="B"),
        mcoef=_ident(0.2, grade="B"),
    )
    dyn = dynamics_from_model(model)
    assert isinstance(dyn, MulticopterDynamics)

    # Asymmetric motor derivative: step up 4x faster than step down
    x0 = dyn.hover_state()
    u0 = dyn.hover_command()
    xdot_up, _, _ = dyn.derivatives(x0, u0 + 0.1)
    xdot_dn, _, _ = dyn.derivatives(x0, u0 - 0.1)
    assert xdot_up[13] == pytest.approx(0.1 / 0.020, rel=1e-6)
    assert xdot_dn[13] == pytest.approx(-0.1 / 0.080, rel=1e-6)

    # Rigid-body Euler cross-coupling: non-zero omega with distinct I_xx, I_yy, I_zz
    x_rot = x0.copy()
    x_rot[10:13] = [2.0, 3.0, 1.5]
    _, _, wdot = dyn.derivatives(x_rot, u0)
    omega = x_rot[10:13]
    expected_wdot = (
        (-dyn.damping * omega - np.cross(omega, dyn.inertia * omega)) / dyn.inertia
    )
    assert np.allclose(wdot, expected_wdot, atol=1e-9)

    # Crosswind (east = +3 m/s -> body v_y = -3 m/s -> roll speed moment)
    _, accel_w, wdot_w = dyn.derivatives(x0, u0, wind_ned=np.array([0.0, 3.0, 0.0]))
    expected_roll_acc = (dyn.speed_moment[0] * (-3.0)) / dyn.inertia[0]
    assert wdot_w[0] == pytest.approx(expected_roll_acc, rel=1e-6)
    assert accel_w[1] > 0.0  # east wind pushes body +y (right)


def test_fixed_wing_damping_sign_is_strictly_stabilizing():
    """FixedWingDynamics produces restoring (negative) rotational damping on all 3 axes and
    damps an initial angular-rate perturbation."""
    fw = FixedWingDynamics(
        mass_kg=2.0,
        inertia=np.array([0.08, 0.12, 0.18]),
        wing_area_m2=0.45,
        cl_0=0.25,
        cl_alpha=4.8,
        cd0=0.035,
        induced_k=0.05,
        t_max_n=12.0,
        ctrl_eff=np.array([0.08, 0.06, 0.03]),
        damping_per_pa=np.array([0.04, 0.05, 0.02]),
        pitch_alpha=-0.04,
    )
    x0 = np.array([0.0, 0.0, -50.0, 18.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5])
    u0 = np.array([0.0, 0.0, 0.0, 0.3])
    _, _, wdot = fw.derivatives(x0, u0)
    # Every axis with positive omega has negative restoring aerodynamic damping
    assert wdot[0] < 0.0
    assert wdot[1] < 0.0
    assert wdot[2] < 0.0

    # Simulate 0.5 s and verify total rotational energy decreases
    trace = simulate(fw, x0, u0, duration_s=0.5, dt=0.005)
    assert np.linalg.norm(trace.x[-1, 10:13]) < np.linalg.norm(x0[10:13])


def test_vtol_dynamics_blends_hover_and_cruise_including_tailsitter():
    """VTOLDynamics reproduces hover at blend=0 and engages cruise aero at blend=1."""
    mc = dynamics_from_model(_model())
    assert isinstance(mc, MulticopterDynamics)
    fw = FixedWingDynamics(
        mass_kg=mc.mass_kg,
        inertia=mc.inertia.copy(),
        wing_area_m2=0.40,
        cl_0=0.2,
        cl_alpha=4.5,
        cd0=0.04,
        induced_k=0.06,
        t_max_n=10.0,
        ctrl_eff=np.array([0.05, 0.05, 0.02]),
        damping_per_pa=np.array([0.03, 0.04, 0.02]),
        pitch_alpha=-0.03,
    )
    vtol = VTOLDynamics(hover=mc, cruise=fw, vtol_type="standard")
    x0 = mc.hover_state()
    u_mc = mc.hover_command()
    u_hover = np.concatenate([u_mc, [0.0, 0.0, 0.0, 0.0, 0.0]])  # blend = 0
    xdot_v, acc_v, wdot_v = vtol.derivatives(x0, u_hover)
    xdot_m, acc_m, wdot_m = mc.derivatives(x0, u_mc)
    assert np.allclose(xdot_v, xdot_m, atol=1e-9)
    assert np.allclose(acc_v, acc_m, atol=1e-9)

    # Tailsitter frame rotation R_y(-90 deg): body +z hover forward -> cruise +x
    ts = VTOLDynamics(hover=mc, cruise=fw, vtol_type="tailsitter")
    x_cruise = x0.copy()
    x_cruise[3:6] = [0.0, 0.0, -18.0]  # moving along hover -z (= tailsitter forward +x)
    u_cruise = np.concatenate([np.zeros_like(u_mc), [0.0, 0.0, 0.0, 0.2, 1.0]])  # blend = 1
    _, acc_ts, _ = ts.derivatives(x_cruise, u_cruise)
    assert np.all(np.isfinite(acc_ts))
    assert float(np.linalg.norm(acc_ts)) > 1.0  # aerodynamic lift + drag engaged


def test_linearize_and_matlab_export_consistency():
    """linearize matches analytical damping/motor eigenvalues and MATLAB consistency passes."""
    model = _model()
    dyn = dynamics_from_model(model)
    assert isinstance(dyn, MulticopterDynamics)
    x0 = dyn.hover_state()
    u0 = dyn.hover_command()
    a_mat, b_mat = linearize(dyn, x0, u0)

    n_x = len(x0)
    n_u = len(u0)
    assert a_mat.shape == (n_x, n_x)
    assert b_mat.shape == (n_x, n_u)
    # Roll damping diagonal entry A[10, 10] == -damping_x / I_xx
    assert a_mat[10, 10] == pytest.approx(-dyn.damping[0] / dyn.inertia[0], rel=1e-4)
    # Motor lag diagonal entry A[13, 13] == -1 / lag_s
    assert a_mat[13, 13] == pytest.approx(-1.0 / dyn.tau_m_up, rel=1e-3)

    report = check_matlab_consistency(model)
    assert report.ok, report.mismatches
