"""Mission 13 tests: automatic trim solver, 3-parameter attitude-error linearization,
modal decomposition & classification, controllability, Bode/stability margins, and LQR control.
"""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest
from scipy.linalg import expm

from spectra_flight.engine.dynamics import (
    FixedWingDynamics,
    G,
    VTOLDynamics,
    dynamics_from_model,
    simulate,
)
from spectra_flight.engine.stability import (
    StabilityError,
    analyze_modes,
    bode_response,
    check_controllability,
    linearize_reduced,
    loop_margins,
    lqr_gain,
    siso_margins,
    solve_trim,
    state_error,
)
from tests.engine.test_export_physical import _model as _mc_model


def _fw_aircraft(*, lateral: bool = True) -> FixedWingDynamics:
    kw: dict[str, float] = {}
    if not lateral:
        kw = {
            "cy_beta": 0.0,
            "cy_p": 0.0,
            "cy_r": 0.0,
            "cy_dr": 0.0,
            "cl_beta": 0.0,
            "cl_r": 0.0,
            "cl_dr": 0.0,
            "cn_beta": 0.0,
            "cn_p": 0.0,
            "cn_da": 0.0,
        }
    else:
        kw = {
            "cy_beta": -0.45,
            "cy_r": 0.12,
            "cy_dr": 0.14,
            "cl_beta": -0.09,
            "cl_r": 0.14,
            "cl_dr": 0.02,
            "cn_beta": 0.14,
            "cn_p": -0.05,
            "cn_da": -0.02,
        }
    return FixedWingDynamics.from_coefficients(
        mass_kg=1.8,
        inertia=(0.045, 0.065, 0.095),
        wing_area_m2=0.45,
        wing_span_m=1.80,
        mean_chord_m=0.25,
        t_max_n=14.0,
        cl_0=0.25,
        cl_alpha=4.8,
        cd0=0.032,
        induced_k=0.052,
        cm_0=0.015,
        cm_alpha=-0.60,
        cm_q=-10.0,
        cm_de=-0.95,
        cl_p=-0.52,
        cl_da=0.22,
        cn_r=-0.18 if lateral else 0.0,
        cn_dr=-0.12 if lateral else 0.0,
        **kw,
    )


def _mc_realistic():
    mc0 = dynamics_from_model(_mc_model())
    return replace(
        mc0,
        mass_kg=1.8,
        t_max_n=9.0,
        k_drag=np.array([0.018, 0.018], dtype=np.float64),
        mcoef=0.18,
        mu_z=0.08,
        speed_moment=np.array([-0.02, 0.02], dtype=np.float64),
        inertia=np.array([0.045, 0.065, 0.095], dtype=np.float64),
    )


def _vtol(vtol_type: str) -> VTOLDynamics:
    mc = _mc_realistic()
    is_ts = vtol_type == "tailsitter"
    fw = FixedWingDynamics.from_coefficients(
        mass_kg=mc.mass_kg,
        inertia=mc.inertia,
        wing_area_m2=0.32,
        wing_span_m=1.60,
        mean_chord_m=0.20,
        t_max_n=12.0,
        cl_0=0.04 if is_ts else 0.22,
        cl_alpha=4.8,
        cd0=0.035,
        induced_k=0.055,
        cm_0=0.0 if is_ts else 0.02,
        cm_alpha=-0.55,
        cm_q=-9.0,
        cm_de=-0.85,
        cl_p=-0.48,
        cl_da=0.18,
        cl_beta=-0.08,
        cl_r=0.12,
        cn_beta=0.12,
        cn_r=-0.16,
        cn_dr=-0.11,
        cy_beta=-0.45,
    )
    return VTOLDynamics(hover=mc, cruise=fw, vtol_type=vtol_type)


def test_trim_multicopter_hover_forward_flight_and_crosswind():
    mc = _mc_realistic()

    # 1. Still-air hover
    res_h = solve_trim(mc, airspeed=0.0)
    assert res_h.converged
    assert res_h.residual_norm < 1e-6
    assert np.allclose(res_h.u, mc.hover_command(), atol=1e-4)

    # 2. Forward level flight at 8 m/s -> pitches nose down (theta < 0) to overcome drag
    res_fwd = solve_trim(mc, airspeed=8.0)
    assert res_fwd.converged
    assert res_fwd.residual_norm < 1e-6
    assert res_fwd.theta_rad < -0.05
    assert abs(res_fwd.phi_rad) < 1e-4

    # 3. Stationary hover against 5 m/s East crosswind -> banks into wind (phi != 0)
    wind = np.array([0.0, 5.0, 0.0], dtype=np.float64)
    res_w = solve_trim(mc, airspeed=0.0, wind_ned=wind)
    assert res_w.converged
    assert res_w.residual_norm < 1e-6
    # Inertial velocity is zero, airspeed relative to wind requires banking into +East wind
    assert np.allclose(res_w.x[3:6], 0.0, atol=1e-5)
    assert abs(res_w.phi_rad) > 0.02


def test_trim_fixed_wing_level_climb_and_coordinated_turn():
    fw = _fw_aircraft(lateral=True)

    # 1. Level cruise at 11.5 m/s (CL_req > cl_0 + reflex threshold -> alpha > 0, de < 0)
    res_lvl = solve_trim(fw, airspeed=11.5)
    assert res_lvl.converged
    assert res_lvl.residual_norm < 1e-6
    assert abs(res_lvl.phi_rad) < 1e-4
    assert np.isclose(res_lvl.x[5], 0.0, atol=1e-5)
    assert 0.0 < res_lvl.theta_rad < 0.25  # positive AoA = nose-up pitch in level flight
    assert res_lvl.u[1] < 0.0  # negative elevator trims nose-down cm_alpha*alpha
    assert 0.01 < res_lvl.u[3] < 0.6

    # 2. Steady climb at +8 deg flight path angle requires more throttle & climbs in NED
    gamma = math.radians(8.0)
    res_clb = solve_trim(fw, airspeed=11.5, flight_path_angle_rad=gamma)
    assert res_clb.converged
    assert res_clb.residual_norm < 1e-6
    assert res_clb.u[3] > res_lvl.u[3] + 0.08
    assert np.isclose(res_clb.x[5], -11.5 * math.sin(gamma), atol=1e-4)

    # 3. Steady coordinated turn at 0.35 rad/s -> bank angle satisfies tan(phi) ~ V * omega / g
    psi_dot = 0.35
    res_trn = solve_trim(fw, airspeed=15.0, turn_rate_rad_s=psi_dot)
    assert res_trn.converged
    assert res_trn.residual_norm < 1e-6
    expected_phi = math.atan2(15.0 * psi_dot, G)
    assert math.isclose(res_trn.phi_rad, expected_phi, rel_tol=0.15, abs_tol=0.05)


def test_trim_vtol_hover_transition_and_cruise_all_types():
    # Standard quadplane: hover, transition at 8 m/s (below wing stall), cruise at 18 m/s
    std = _vtol("standard")
    for spd in (0.0, 8.0, 18.0):
        res = solve_trim(std, airspeed=spd)
        assert res.converged, f"standard failed at V={spd}"
        assert res.residual_norm < 1e-5
    r_h = solve_trim(std, airspeed=0.0)
    r_c = solve_trim(std, airspeed=18.0)
    assert np.mean(r_h.u[: std.hover.n_rotors]) > 0.2
    assert np.allclose(r_c.u[: std.hover.n_rotors], 0.0, atol=1e-5)

    # Tiltrotor: continuous tilt increases from 0 (hover) -> transition (8 m/s) -> 1 (cruise)
    tr = _vtol("tiltrotor")
    r_tr_h = solve_trim(tr, airspeed=0.0)
    r_tr_m = solve_trim(tr, airspeed=8.0)
    r_tr_c = solve_trim(tr, airspeed=18.0)
    for r in (r_tr_h, r_tr_m, r_tr_c):
        assert r.converged
        assert r.residual_norm < 1e-5
    assert r_tr_h.u[-1] < 0.1
    assert 0.05 < r_tr_m.u[-1] < 0.95
    assert r_tr_c.u[-1] > 0.85

    # Tailsitter: fuselage pitch sweeps smoothly from ~0 deg (hover) toward -90 deg (cruise)
    ts = _vtol("tailsitter")
    pitches = []
    for spd in (0.0, 8.0, 18.0):
        res = solve_trim(ts, airspeed=spd)
        assert res.converged, f"tailsitter failed at V={spd}"
        assert res.residual_norm < 1e-5
        pitches.append(res.theta_rad)
    assert abs(pitches[0]) < 0.1
    assert -1.45 < pitches[1] < -0.15
    assert pitches[2] < -1.35


def test_linearize_reduced_removes_quaternion_false_mode_and_matches_nonlinear_step():
    mc = dynamics_from_model(_mc_model())
    tr = solve_trim(mc, airspeed=0.0)
    lin = linearize_reduced(mc, tr.x, tr.u)

    # 12 rigid-body states + n_r motor lag states (NO 4th quaternion redundant state!)
    assert lin.A.shape == (12 + mc.n_rotors, 12 + mc.n_rotors)
    assert lin.B.shape == (12 + mc.n_rotors, mc.input_dim)
    assert len(lin.state_names) == 12 + mc.n_rotors

    # No Baumgarte -20.0 artifact in eigenvalues
    eigs_body = np.linalg.eigvals(lin.A_body)
    assert not np.any(np.isclose(eigs_body, -20.0, atol=0.5))

    # Linear prediction closely tracks small-amplitude nonlinear rollout
    dx0_b = np.zeros(lin.nx, dtype=np.float64)
    dx0_b[7] = 0.02  # +0.02 rad pitch error
    dx0_b[10] = 0.03  # small roll rate
    # Construct matching nonlinear initial state
    q_pert = tr.x[6:10] + np.array([0.0, 0.5 * 0.0, 0.5 * 0.02, 0.0])
    q_pert /= np.linalg.norm(q_pert)
    x0 = tr.x.copy()
    x0[6:10] = q_pert
    x0[10] += 0.03

    dt = 0.25
    trace = simulate(mc, x0, tr.u, duration_s=dt, dt=0.005)
    dx_nl = state_error(trace.x[-1], tr.x, n_rotors=mc.n_rotors)
    dx_lin = expm(lin.A * dt) @ state_error(x0, tr.x, n_rotors=mc.n_rotors)
    assert np.allclose(dx_nl, dx_lin, atol=2e-3)


def test_fixed_wing_modal_classification_and_missing_sideslip_gating():
    fw = _fw_aircraft(lateral=True)
    tr = solve_trim(fw, airspeed=18.0)
    lin = linearize_reduced(fw, tr.x, tr.u)
    report = analyze_modes(lin, dyn=fw)

    kinds = {m.kind for m in report.modes}
    assert "short_period" in kinds
    assert "phugoid" in kinds
    assert "dutch_roll" in kinds
    assert "roll_subsidence" in kinds
    assert report.lateral_observability_ok

    sp = next(m for m in report.modes if m.kind == "short_period")
    ph = next(m for m in report.modes if m.kind == "phugoid")
    dr = next(m for m in report.modes if m.kind == "dutch_roll")
    rs = next(m for m in report.modes if m.kind == "roll_subsidence")

    # Physical frequency & damping ordering checks
    assert sp.omega_n > ph.omega_n
    assert sp.zeta > 0.2
    assert dr.zeta > 0.0
    assert rs.eigval.real < -1.0

    # Refusal / gating when sideslip derivatives are missing
    fw_nolat = _fw_aircraft(lateral=False)
    tr_nl = solve_trim(fw_nolat, airspeed=18.0)
    lin_nl = linearize_reduced(fw_nolat, tr_nl.x, tr_nl.u)

    with pytest.raises(StabilityError):
        analyze_modes(lin_nl, dyn=fw_nolat, require_lateral=True)

    rep_nl = analyze_modes(lin_nl, dyn=fw_nolat, require_lateral=False)
    assert not rep_nl.lateral_observability_ok
    nl_kinds = {m.kind for m in rep_nl.modes}
    assert "dutch_roll" not in nl_kinds
    assert "short_period" in nl_kinds
    assert "phugoid" in nl_kinds


def test_controllability_bode_margins_and_lqr_stabilization():
    # 1. Analytical SISO Bode & margin check on known 3rd-order plant L(s) = 2 / (s + 1)^3
    # At w = sqrt(3): phase = -180 deg, |L(j*sqrt(3))| = 2 / (1 + 3)^(3/2) = 2/8 = 0.25 -> GM = 4.0
    a_t = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, -3.0, -3.0]], dtype=np.float64)
    b_t = np.array([[0.0], [0.0], [2.0]], dtype=np.float64)
    c_t = np.array([[1.0, 0.0, 0.0]], dtype=np.float64)
    bode = bode_response(a_t, b_t, c_t, w_min=0.05, w_max=20.0, n_pts=400)
    m_siso = siso_margins(bode.omega, bode.resp[:, 0, 0])
    assert math.isclose(m_siso.gain_margin, 4.0, rel_tol=0.03)
    assert math.isclose(m_siso.w_pc_rad_s, math.sqrt(3.0), rel_tol=0.03)
    assert m_siso.phase_margin_deg > 30.0

    # 2. Controllability check + LQR stabilization on multicopter hover
    mc = dynamics_from_model(_mc_model())
    tr_h = solve_trim(mc, airspeed=0.0)
    lin_mc = linearize_reduced(mc, tr_h.x, tr_h.u)

    ctrl = check_controllability(lin_mc.A_body, lin_mc.B_body)
    assert ctrl.is_controllable
    assert ctrl.rank == lin_mc.A_body.shape[0]

    # Uncontrollable dummy column check
    a_bad = np.diag([-1.0, -2.0])
    b_bad = np.array([[1.0], [0.0]])
    ctrl_bad = check_controllability(a_bad, b_bad)
    assert not ctrl_bad.is_controllable
    assert ctrl_bad.rank == 1

    # LQR on full 12+n_r multicopter hover regulates position, attitude, rates & motors
    q_diag = np.ones(lin_mc.nx, dtype=np.float64)
    q_diag[0:3] = 2.0
    q_diag[3:6] = 1.0
    q_diag[6:9] = 15.0
    q_diag[9:12] = 0.5
    q_diag[12:] = 0.1
    lqr = lqr_gain(lin_mc.A, lin_mc.B, np.diag(q_diag), 5.0 * np.eye(mc.input_dim))
    assert lqr.is_stable
    assert np.all(np.real(lqr.closed_loop_eigs) < -1e-3)

    # Fundamental LQR guarantee: return-ratio L(jw) = K (jwI - A)^{-1} B has PM >= 60 deg
    lm = loop_margins(lin_mc.A, lin_mc.B, lqr.K, w_min=1e-2, w_max=200.0)
    assert lm.disk_margin_phase_deg >= 35.0
    assert lm.min_channel_phase_margin_deg >= 58.0

    # Closed-loop nonlinear simulation recovers from an initial 10 deg roll + 0.8 m/s upset!
    x_dist = tr_h.x.copy()
    phi0 = math.radians(10.0)
    x_dist[6:10] = [math.cos(0.5 * phi0), math.sin(0.5 * phi0), 0.0, 0.0]
    x_dist[4] = 0.8  # +0.8 m/s lateral velocity

    def fb(_t: float, x_cur: np.ndarray) -> np.ndarray:
        dx = state_error(x_cur, tr_h.x, n_rotors=mc.n_rotors)
        return np.clip(tr_h.u - lqr.K @ dx, 0.0, 1.0)

    cl_trace = simulate(mc, x_dist, fb, duration_s=4.0, dt=0.01)
    end_err = np.linalg.norm(state_error(cl_trace.x[-1], tr_h.x, n_rotors=mc.n_rotors)[3:12])
    assert end_err < 0.05

    # 3. Fixed-wing LQR cruise disturbance rejection
    fw = _fw_aircraft(lateral=True)
    tr_fw = solve_trim(fw, airspeed=18.0)
    lin_fw = linearize_reduced(fw, tr_fw.x, tr_fw.u)
    assert check_controllability(lin_fw.A_body, lin_fw.B_body).is_controllable

    # Regulate dynamic body core [v_b(3), att_err(3), omega(3)] in cruise
    a_core = lin_fw.A_core
    b_core = lin_fw.B_core
    lqr_fw = lqr_gain(
        a_core,
        b_core,
        np.diag([1.0, 2.0, 2.0, 15.0, 20.0, 1.0, 0.5, 0.5, 0.5]),
        np.diag([2.0, 2.0, 2.0, 2.0]),
    )
    assert lqr_fw.is_stable

    x_fw0 = tr_fw.x.copy()
    x_fw0[11] += 0.5  # pitch rate upset +0.5 rad/s

    def fb_fw(_t: float, x_cur: np.ndarray) -> np.ndarray:
        dx_core = state_error(x_cur, tr_fw.x, n_rotors=0)[3:12]
        return tr_fw.u - lqr_fw.K @ dx_core

    fw_cl = simulate(fw, x_fw0, fb_fw, duration_s=3.0, dt=0.005)
    assert abs(fw_cl.x[-1, 11]) < 0.03


@pytest.mark.parametrize("wind", [(5.0, -3.0, 0.0), (-4.0, 2.0, 0.0)])
def test_turning_trim_in_a_constant_wind_is_the_air_relative_turn(wind):
    """A steady turn in a constant wind is steady in the air, not over the ground: the trim is
    that of the same turn in still air (same bank, pitch and controls), and it converges."""
    fw = _fw_aircraft()
    still = solve_trim(fw, airspeed=15.0, turn_rate_rad_s=0.35)
    windy = solve_trim(fw, airspeed=15.0, turn_rate_rad_s=0.35,
                       wind_ned=np.array(wind, dtype=np.float64))
    assert still.converged and windy.converged, (still.residual_norm, windy.residual_norm)
    assert windy.phi_rad == pytest.approx(still.phi_rad, abs=1e-4)
    assert windy.theta_rad == pytest.approx(still.theta_rad, abs=1e-4)
    assert np.allclose(windy.u, still.u, atol=1e-4), (windy.u, still.u)


def test_stability_cli_multicopter_and_fixed_wing(tmp_path, capsys):
    """M3.4: `spectra-flight stability` solves trim, linearizes (A, B), reports modes, and
    respects --require-lateral and --out/--json."""
    import json

    from spectra_flight import cli
    from spectra_flight.engine.model_file import write_model_file
    from tests.engine.test_export_matlab import _fw_model
    from tests.engine.test_export_physical import _ident

    mc_path = tmp_path / "quad.model.yaml"
    write_model_file(_mc_model(), mc_path)
    out_json = tmp_path / "quad.stability.json"
    rc = cli.main(["stability", str(mc_path), "--out", str(out_json)])
    assert rc == 0
    out_text = capsys.readouterr().out
    assert "regime: hover" in out_text
    assert "Wrote stability JSON" in out_text
    payload = json.loads(out_json.read_text(encoding="utf-8"))
    assert payload["format"] == "spectra-flight-stability"
    assert payload["converged"] is True
    assert len(payload["linear"]["A"]) == len(payload["linear"]["state_names"])
    assert len(payload["modes"]) > 0

    # Fixed-wing without sideslip derivatives refuses --require-lateral
    fw_base = _fw_model()
    fw_path = tmp_path / "fw_nolat.model.yaml"
    write_model_file(fw_base, fw_path)
    rc_fail = cli.main(["stability", str(fw_path), "--require-lateral"])
    assert rc_fail != 0
    assert "sideslip" in capsys.readouterr().err.lower()

    # With sideslip derivatives populated, --require-lateral --json succeeds in a windy turn
    co = dict(fw_base.coefficients)
    co.update({
        "cy_beta": _ident(-0.45),
        "cl_beta": _ident(-0.09),
        "cn_beta": _ident(0.14),
    })
    fw_lat = replace(fw_base, coefficients=co)
    fw_lat_path = tmp_path / "fw_lat.model.yaml"
    write_model_file(fw_lat, fw_lat_path)
    rc_ok = cli.main([
        "stability", str(fw_lat_path), "--airspeed", "18",
        "--turn-rate-deg-s", "10", "--wind", "4,-2,0",
        "--require-lateral", "--json",
    ])
    assert rc_ok == 0
    fw_payload = json.loads(capsys.readouterr().out)
    assert fw_payload["converged"] is True
    assert fw_payload["lateral_observability_ok"] is True
    kinds = {m["kind"] for m in fw_payload["modes"]}
    assert "short_period" in kinds
    assert "dutch_roll" in kinds


@pytest.mark.parametrize("vehicle", ("fixed_wing", "multicopter", "vtol"))
def test_core_matrices_keep_the_control_paths_through_actuator_states(vehicle):
    """With servo or motor states the inputs reach the body only through those states. The core
    matrices reduce them to their steady-state gain, so they match the lag-free vehicle."""
    if vehicle == "fixed_wing":
        lag_free, airspeed = _fw_aircraft(lateral=True), 18.0
        lagged = replace(lag_free, tau_servo=0.05)
    elif vehicle == "multicopter":
        lagged, airspeed = _mc_realistic(), 0.0
        lag_free = replace(lagged, tau_m_up=0.0, tau_m_down=0.0)
    else:
        base, airspeed = _vtol("standard"), 0.0
        lagged = replace(base, cruise=replace(base.cruise, tau_servo=0.05))
        lag_free = replace(base, hover=replace(base.hover, tau_m_up=0.0, tau_m_down=0.0))

    def core(dyn):
        trim = solve_trim(dyn, airspeed=airspeed)
        lin = linearize_reduced(dyn, trim.x, trim.u)
        return lin.A_core, lin.B_core

    a_lag, b_lag = core(lagged)
    a_free, b_free = core(lag_free)
    assert a_lag.shape == (9, 9)
    assert np.linalg.norm(b_free) > 1.0
    assert np.allclose(a_lag, a_free, atol=1e-4)
    assert np.allclose(b_lag, b_free, atol=1e-4 * np.linalg.norm(b_free))
    assert check_controllability(a_lag, b_lag).is_controllable
