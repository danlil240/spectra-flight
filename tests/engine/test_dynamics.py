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


def test_multicopter_tau_d_preserved_and_simulated_with_asymmetric_lag():
    """Split tau_d is preserved alongside symmetric or asymmetric motor lag (never dropped),
    delays step inputs cleanly in simulate(), and wires into Gazebo/MATLAB exports."""
    import math

    from spectra_flight.engine.export import ExportOptions, gazebo, matlab

    # 1. Asymmetric + split tau_d: tau_d must NOT be lost
    model_asym = _model(
        tau_d=_ident(0.015, "s"),
        tau_m=_ident(0.035, "s"),
        lag_total=_ident(0.050, "s"),
        tau_m_up=Coefficient(0.020, "s", "B", "identified", (0.017, 0.023)),
        tau_m_down=Coefficient(0.060, "s", "B", "identified", (0.054, 0.066)),
    )
    dyn = dynamics_from_model(model_asym)
    assert isinstance(dyn, MulticopterDynamics)
    assert dyn.tau_d == pytest.approx(0.015)
    assert dyn.tau_m_up == pytest.approx(0.020)
    assert dyn.tau_m_down == pytest.approx(0.060)

    # Hover equilibrium holds exact despite transport delay
    x0 = dyn.hover_state(pos_ned=(0.0, 0.0, -10.0))
    u0 = dyn.hover_command()
    tr_hov = simulate(dyn, x0, u0, duration_s=0.2, dt=0.002)
    assert np.allclose(tr_hov.x[-1, 0:3], [0.0, 0.0, -10.0], atol=1e-5)

    # Step command at t = 0.050 s: motor state stays flat until t = 0.065 s, then rises
    def step_u(t: float, _x: np.ndarray) -> np.ndarray:
        return u0 + (0.2 if t >= 0.050 else 0.0)

    tr = simulate(dyn, x0, step_u, duration_s=0.12, dt=0.001)
    idx_before = int(round(0.063 / 0.001))
    idx_after = int(round(0.085 / 0.001))  # 20 ms (= 1*tau_m_up) after delay expires
    assert tr.x[idx_before, 13] == pytest.approx(u0[0], abs=1e-6)
    frac = (tr.x[idx_after, 13] - u0[0]) / 0.2
    assert frac == pytest.approx(1.0 - math.exp(-1.0), abs=0.04)

    # Gazebo folds tau_d into timeConstantUp/Down since Gazebo has no transport-delay block
    gz = gazebo.export(model_asym, ExportOptions(name="td_asym"))
    sdf = gz.files["model/td_asym/model.sdf"]
    assert "<timeConstantUp>0.035</timeConstantUp>" in sdf
    assert "<timeConstantDown>0.075</timeConstantDown>" in sdf

    # MATLAB exports p.tau_d and wires a Simulink Transport Delay block
    ml = matlab.export(model_asym, ExportOptions(name="td_asym"))
    assert "p.tau_d = 0.015;" in ml.files["td_asym_params.m"]
    assert "Transport Delay" in ml.files["build_td_asym_simulink.m"]
    rep = check_matlab_consistency(model_asym)
    assert rep.ok, rep.mismatches

    # 2. Symmetric split tau_d + tau_m uses pure tau_m for ODE lag and tau_d for delay
    model_sym = _model(
        tau_d=_ident(0.012, "s"),
        tau_m=_ident(0.038, "s"),
        lag_total=_ident(0.050, "s"),
    )
    dyn_sym = dynamics_from_model(model_sym)
    assert isinstance(dyn_sym, MulticopterDynamics)
    assert dyn_sym.tau_d == pytest.approx(0.012)
    assert dyn_sym.tau_m_up == pytest.approx(0.038)
    assert dyn_sym.tau_m_down == pytest.approx(0.038)
    assert check_matlab_consistency(model_sym).ok


def test_fixed_wing_and_vtol_servo_lag_dynamics_trim_linearize_and_matlab():
    """Identified servo_lag adds 3 first-order servo states to FixedWingDynamics, VTOLDynamics,
    stability trim/linearization/modes, and MATLAB export."""
    import dataclasses
    import math

    from spectra_flight.engine.export import ExportOptions, matlab
    from spectra_flight.engine.stability import analyze_modes, linearize_reduced, solve_trim
    from tests.engine.test_export_matlab import _fw_model

    base_fw = _fw_model()
    co_fw = dict(base_fw.coefficients)
    co_fw["servo_lag"] = Coefficient(0.040, "s", "B", "identified", (0.035, 0.045))
    fw_model = dataclasses.replace(base_fw, coefficients=co_fw)

    dyn = dynamics_from_model(fw_model)
    assert isinstance(dyn, FixedWingDynamics)
    assert dyn.tau_servo == pytest.approx(0.040)
    assert dyn.has_servo_states
    assert dyn.state_dim == 16

    trim = solve_trim(dyn, airspeed=17.5)
    assert trim.converged
    assert len(trim.x) == 16
    assert np.allclose(trim.x[13:16], trim.u[0:3], atol=1e-9)

    lin = linearize_reduced(dyn, trim.x, trim.u)
    assert lin.state_names[-3:] == ("delta_a", "delta_e", "delta_r")
    assert lin.A[-1, -1] == pytest.approx(-1.0 / 0.040, rel=1e-4)
    modes = analyze_modes(lin, dyn=dyn)
    act_modes = [m for m in modes.modes if m.kind == "actuator_lag"]
    assert len(act_modes) == 3
    for m in act_modes:
        assert m.eigval.real == pytest.approx(-1.0 / 0.040, rel=1e-3)

    # Step response on elevator matches exact 1 - exp(-t/tau_servo)
    u_step = trim.u.copy()
    u_step[1] = trim.u[1] + 0.2
    tr = simulate(dyn, trim.x, u_step, duration_s=0.040, dt=0.001)
    frac = (tr.x[-1, 14] - trim.x[14]) / 0.2
    assert frac == pytest.approx(1.0 - math.exp(-1.0), abs=0.02)

    # MATLAB export consistency & servo_lag_s parameter
    rep = check_matlab_consistency(fw_model)
    assert rep.ok, rep.mismatches
    ml = matlab.export(fw_model, ExportOptions(name="fw_sl"))
    assert "p.servo_lag_s = 0.04;" in ml.files["fw_sl_params.m"]
    assert "x(14:16)" in ml.files["fw_sl_dynamics.m"]
    assert any(n.what == "servo actuator limits" for n in ml.dropped)


def test_vtol_simulink_delays_only_the_lift_rotor_commands():
    """The VTOL Simulink builder delays the lift rotors by p.hover.tau_d and passes the surface,
    pusher and tilt commands straight through, as simulate() does."""
    import dataclasses

    from spectra_flight.engine.export import ExportOptions, matlab
    from tests.engine.test_octave_consistency import _rich_vtol_model

    base = _rich_vtol_model("standard")
    split = dataclasses.replace(
        base,
        coefficients={
            **base.coefficients,
            "tau_d": _ident(0.015, "s"),
            "tau_m": _ident(0.035, "s"),
            "lag_total": _ident(0.050, "s"),
        },
    )
    n = dynamics_from_model(split).hover.n_rotors
    build = matlab.export(split, ExportOptions(name="vt")).files["build_vt_simulink.m"]
    assert "'DelayTime', 'p.hover.tau_d'" in build
    assert f"'InitialOutput', 'x0(14:{13 + n})'" in build
    assert f"'Outputs', '[{n} 5]'" in build
    assert f"'Inputs', '[{n} 5]'" in build
    for src, dst in (
        ("u/1", "SplitInputs/1"),
        ("SplitInputs/1", "MotorDelay/1"),
        ("MotorDelay/1", "JoinInputs/1"),
        ("SplitInputs/2", "JoinInputs/2"),
        ("JoinInputs/1", "Dynamics/2"),
    ):
        assert f"add_line(mdl, '{src}', '{dst}'" in build
    assert "add_line(mdl, 'u/1', 'Dynamics/2'" not in build

    # lag_total equal to the mean of tau_m_up and tau_m_down leaves no implied delay
    no_delay = dataclasses.replace(
        split,
        coefficients={
            **split.coefficients,
            "tau_d": _ident(0.0, "s"),
            "lag_total": _ident(0.040, "s"),
        },
    )
    plain = matlab.export(no_delay, ExportOptions(name="vt")).files["build_vt_simulink.m"]
    assert "MotorDelay" not in plain
    assert "add_line(mdl, 'u/1', 'Dynamics/2'" in plain


def test_dynamic_not_modelled_reflects_fitted_coefficients():
    """_mc_not_modelled and _vtol_not_modelled omit items that were actually identified."""
    from spectra_flight.engine.analyzers.model.build import (
        NOT_MODELLED,
        VTOL_NOT_MODELLED,
        _mc_not_modelled,
        _vtol_not_modelled,
    )

    base_co = _model().coefficients
    assert _mc_not_modelled(base_co) == list(NOT_MODELLED)
    assert _vtol_not_modelled(base_co) == list(VTOL_NOT_MODELLED)

    # Fitted yaw_inertia removes "rotor inertia" but keeps "gyroscopic terms"
    co_yi = {**base_co, "yaw_inertia": _ident(0.18, "rad/s", grade="B")}
    nm_yi = _mc_not_modelled(co_yi)
    assert "rotor inertia" not in nm_yi
    assert "gyroscopic terms" in nm_yi
    assert "asymmetric motor response" in nm_yi
    assert "rotor inertia" not in _vtol_not_modelled(co_yi)

    # Fitted asymmetric motor lag removes "asymmetric motor response"
    co_asym = {
        **co_yi,
        "tau_m_up": _ident(0.020, "s", grade="B"),
        "tau_m_down": _ident(0.060, "s", grade="B"),
    }
    nm_asym = _mc_not_modelled(co_asym)
    assert "asymmetric motor response" not in nm_asym
    assert "asymmetric motor response" not in _vtol_not_modelled(co_asym)

    # Ungraded (grade="none") coefficients must NOT strip items from not_modelled
    co_ungraded = {
        **base_co,
        "yaw_inertia": Coefficient(0.18, "rad/s", "none", "default"),
        "tau_m_up": Coefficient(0.020, "s", "none", "default"),
        "tau_m_down": Coefficient(0.060, "s", "none", "default"),
    }
    assert _mc_not_modelled(co_ungraded) == list(NOT_MODELLED)


def test_asymmetric_motor_unresolved_split_recovers_implied_tau_d():
    """When asymmetric tau_m_up/tau_m_down are present without a graded tau_d split,
    physical() recovers the implied transport delay tau_d = lag_total - 0.5*(up + down)
    and forwards it through dynamics, Gazebo, and MATLAB exports."""
    import dataclasses

    from spectra_flight.engine.export import ExportOptions, gazebo, matlab
    from spectra_flight.engine.export.physical import physical

    base = _model()
    co = dict(base.coefficients)
    co["lag_total"] = _ident(0.055, "s")
    co["tau_m_up"] = _ident(0.020, "s")
    co["tau_m_down"] = _ident(0.060, "s")
    co.pop("tau_d", None)
    co.pop("tau_m", None)
    model = dataclasses.replace(base, coefficients=co)

    phys = physical(model)[0]
    assert phys.tau_d_s == pytest.approx(0.015)
    assert phys.lag_up_s == pytest.approx(0.020)
    assert phys.lag_down_s == pytest.approx(0.060)

    dyn = dynamics_from_model(model)
    assert isinstance(dyn, MulticopterDynamics)
    assert dyn.tau_d == pytest.approx(0.015)
    assert dyn.tau_m_up == pytest.approx(0.020)
    assert dyn.tau_m_down == pytest.approx(0.060)

    gz = gazebo.export(model, ExportOptions(name="asym_unsplit"))
    sdf = gz.files["model/asym_unsplit/model.sdf"]
    assert "<timeConstantUp>0.035</timeConstantUp>" in sdf
    assert "<timeConstantDown>0.075</timeConstantDown>" in sdf

    ml = matlab.export(model, ExportOptions(name="asym_unsplit"))
    assert "p.tau_d = 0.015;" in ml.files["asym_unsplit_params.m"]
    assert "p.tau_m_up = 0.02;" in ml.files["asym_unsplit_params.m"]
    assert "p.tau_m_down = 0.06;" in ml.files["asym_unsplit_params.m"]


def test_coefficient_block_keeps_ungraded_unsplit_lag_when_nondegenerate():
    """When lag_split is False but lag_total is graded, coefficient_block keeps (tau_d, tau_m)
    ungraded (grade='none', source='held') only when tau_m > 0.002 s, and omits degenerate
    pure-delay collapses (tau_m <= 0.002 s)."""
    import dataclasses

    from spectra_flight.engine.analyzers.model import coefficient_block
    from spectra_flight.engine.analyzers.model.fit import fit_model
    from spectra_flight.engine.analyzers.model.grade import grade_fit
    from spectra_flight.engine.benchmark import _synth_flight

    samples, geom, _ = _synth_flight(seed=0, duration_s=20.0)
    fit = fit_model([(samples, geom)], bootstrap=10, seed=0)
    grades = grade_fit(fit)
    # Force lag_split=False and lag_total graded B
    grades_forced = dict(grades)
    grades_forced["lag_total"] = dataclasses.replace(grades["lag_total"], grade="B", reason="")
    grades_forced["tau_d"] = dataclasses.replace(grades["tau_d"], grade="none", reason="split")
    grades_forced["tau_m"] = dataclasses.replace(grades["tau_m"], grade="none", reason="split")

    fit_nondeg = dataclasses.replace(
        fit,
        lag_split=False,
        values={**fit.values, "tau_d": 0.020, "tau_m": 0.030, "lag_total": 0.050},
    )
    ident = {"xx": (None, ""), "yy": (None, ""), "zz": (None, "")}
    blk = coefficient_block(None, fit_nondeg, grades_forced, ident, {})
    assert blk["tau_d"]["value"] == pytest.approx(0.020)
    assert blk["tau_m"]["value"] == pytest.approx(0.030)
    assert blk["tau_d"]["grade"] == "none"
    assert blk["tau_d"]["source"] == "held"
    assert "kept alongside lag_total" in blk["tau_d"]["note"]

    # Pure-delay collapse (tau_m <= 0.002) must stay not_determined
    fit_deg = dataclasses.replace(
        fit,
        lag_split=False,
        values={**fit.values, "tau_d": 0.050, "tau_m": 0.0, "lag_total": 0.050},
    )
    blk_deg = coefficient_block(None, fit_deg, grades_forced, ident, {})
    assert blk_deg["tau_d"]["value"] is None
    assert blk_deg["tau_d"]["source"] == "not_determined"
    assert blk_deg["tau_m"]["value"] is None
    assert blk_deg["tau_m"]["source"] == "not_determined"
