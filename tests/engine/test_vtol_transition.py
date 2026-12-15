"""Mission 12 tests: physical component-based VTOL transition dynamics across hover,
transition, and cruise (propwash slipstream, local airflow omega x r, post-stall blending,
tiltrotor vectoring, and tailsitter 0..90 deg pitch continuity).
"""

from __future__ import annotations

import math

import numpy as np

from spectra_flight.engine.dynamics import (
    FixedWingDynamics,
    G,
    VTOLDynamics,
    dynamics_from_model,
    simulate,
)
from tests.engine.test_export_physical import _model as _mc_model


def _make_vtol(vtol_type: str = "standard", **kw) -> VTOLDynamics:
    mc = dynamics_from_model(_mc_model())
    fw = FixedWingDynamics.from_coefficients(
        mass_kg=mc.mass_kg,
        inertia=mc.inertia,
        wing_area_m2=0.45,
        wing_span_m=1.80,
        mean_chord_m=0.25,
        t_max_n=12.0,
        cl_0=0.25,
        cl_alpha=4.8,
        cd0=0.035,
        induced_k=0.055,
        cm_0=0.02,
        cm_alpha=-0.55,
        cm_q=-9.0,
        cm_de=-0.85,
        cl_p=-0.48,
        cl_da=0.18,
        cn_beta=0.12,
        cn_r=-0.16,
        cn_dr=-0.11,
        cy_beta=-0.45,
    )
    return VTOLDynamics(hover=mc, cruise=fw, vtol_type=vtol_type, **kw)


def test_vtol_standard_transition_depends_on_airflow_not_lambda():
    """Standard VTOL engages wing lift & control surfaces from local airflow alone,
    even when the legacy blend slot u[-1] is 0."""
    vtol = _make_vtol("standard")
    x = vtol.hover.hover_state()
    x[3:6] = [18.0, 0.0, 1.0]  # forward airspeed with small positive alpha
    x[13:] = 0.0  # lift rotors off

    u_no_blend = np.concatenate([np.zeros(vtol.hover.n_rotors), [0.0, -0.2, 0.0, 0.3, 0.0]])
    u_with_blend = np.concatenate([np.zeros(vtol.hover.n_rotors), [0.0, -0.2, 0.0, 0.3, 1.0]])
    xdot0, acc0, wdot0 = vtol.derivatives(x, u_no_blend)
    xdot1, acc1, wdot1 = vtol.derivatives(x, u_with_blend)

    # Physical aerodynamics do not depend on commanded blend lambda on standard VTOL
    assert np.allclose(xdot0, xdot1, atol=1e-9)
    assert np.allclose(acc0, acc1, atol=1e-9)
    assert np.allclose(wdot0, wdot1, atol=1e-9)
    # Wing produces strong upward lift (-z body) and positive nose-up pitch moment from de < 0
    assert -acc0[2] > 0.5 * G
    assert wdot0[1] > 1.0


def test_vtol_tailsitter_hover_propwash_gives_elevon_authority():
    """Tailsitter wing/elevon strips sit in rotor slipstream, giving roll & pitch control
    torques at V=0 hover and zero control torque when lift rotors are stopped."""
    ts = _make_vtol("tailsitter")
    x = ts.hover.hover_state()  # V=0, omega=0
    u_hover = ts.hover.hover_command()

    u_neut = np.concatenate([u_hover, [0.0, 0.0, 0.0, 0.0, 0.0]])
    u_elev = np.concatenate([u_hover, [0.0, -0.3, 0.0, 0.0, 0.0]])
    u_ail = np.concatenate([u_hover, [0.3, 0.0, 0.0, 0.0, 0.0]])

    _, _, wdot_neut = ts.derivatives(x, u_neut)
    _, _, wdot_elev = ts.derivatives(x, u_elev)
    _, _, wdot_ail = ts.derivatives(x, u_ail)

    # Elevon deflections generate substantial pitch and roll authority at V=0 via slipstream!
    assert abs(wdot_elev[1] - wdot_neut[1]) > 0.5
    assert abs(wdot_ail[0] - wdot_neut[0]) > 0.3

    # With rotors stopped (x[13:]=0, u_lift=0) at V=0, slipstream vanishes -> zero elevon torque
    x_off = x.copy()
    x_off[13:] = 0.0
    u_off_elev = np.concatenate([np.zeros(ts.hover.n_rotors), [0.0, -0.3, 0.0, 0.0, 0.0]])
    _, _, wdot_off = ts.derivatives(x_off, u_off_elev)
    assert np.allclose(wdot_off, 0.0, atol=1e-9)


def test_vtol_tailsitter_continuous_0_to_90deg_pitch_sweep_with_post_stall():
    """Sweeping tailsitter body pitch from 0 deg (hover) through 45 deg (post-stall) to
    90 deg (cruise) at V=14 m/s produces continuous forces with peak drag in high-alpha stall."""
    ts = _make_vtol("tailsitter")
    n_r = ts.hover.n_rotors
    u = np.concatenate([np.zeros(n_r), [0.0, 0.0, 0.0, 0.0, 0.0]])
    v_fwd = 14.0

    # Sweep attitude pitch-down theta in [0, 90] deg (for tailsitter: theta=0 is hover nose-up,
    # theta=-90 deg pitches MC nose forward onto horizon so cruise +x_fw aligns with +x_ned!)
    angles_deg = np.linspace(0.0, 90.0, 37)
    drag_along_vel = []
    lift_perp_vel = []
    for deg in angles_deg:
        th = -math.radians(deg)  # pitch MC -z toward +x NED
        q = np.array([math.cos(th / 2.0), 0.0, math.sin(th / 2.0), 0.0])
        x = ts.hover.hover_state()
        x[3:6] = [v_fwd, 0.0, 0.0]
        x[6:10] = q
        x[13:] = 0.0
        _, acc_b, _ = ts.derivatives(x, u)
        # Convert body force back to NED to measure drag (-x_ned) and lift (-z_ned)
        c, s = math.cos(th), math.sin(th)
        r_bn = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
        f_ned = r_bn @ (ts.hover.mass_kg * acc_b)
        drag_along_vel.append(-float(f_ned[0]))
        lift_perp_vel.append(-float(f_ned[2]))

    drag_arr = np.array(drag_along_vel)
    lift_arr = np.array(lift_perp_vel)
    assert np.all(np.isfinite(drag_arr))
    assert np.all(np.isfinite(lift_arr))
    # Continuity: max adjacent step over 2.5 deg increments is smooth (no discrete switching jump)
    assert float(np.max(np.abs(np.diff(drag_arr)))) < 12.0
    assert float(np.max(np.abs(np.diff(lift_arr)))) < 12.0
    # High-alpha hover-face attitude (deg=0 -> alpha_fw = 90 deg) has much higher flat-plate
    # drag than attached cruise attitude (deg=90 -> alpha_fw = 0 deg)
    assert drag_arr[0] > 5.0 * drag_arr[-1]
    # Mid-transition peak lift occurs before deep stall (~15-30 deg from cruise -> deg=60..75)
    assert float(np.max(lift_arr)) > drag_arr[-1]


def test_vtol_tiltrotor_nacelle_tilt_and_hover_download():
    """Tiltrotor tilts thrust continuously from vertical (hover download on immersed wing)
    through oblique yaw+roll coupling to forward cruise flight."""
    tr = _make_vtol("tiltrotor")
    x = tr.hover.hover_state()  # V=0
    u_mc = tr.hover.hover_command()

    # Hover (tilt=0): rotor downwash impinges on wing from above -> physical download (+z_mc > 0)
    u_t0 = np.concatenate([u_mc, [0.0, 0.0, 0.0, 0.0, 0.0]])
    _, acc_t0, _ = tr.derivatives(x, u_t0)
    # Without download, thrust == weight -> acc_z == -G; download reduces net upward accel
    assert acc_t0[2] > -G + 0.05

    # Half tilt (u_tilt=0.5 -> chi=45 deg): thrust splits equally between +x (forward) and -z (up)
    u_t05 = np.concatenate([u_mc, [0.0, 0.0, 0.0, 0.0, 0.5]])
    _, acc_t05, _ = tr.derivatives(x, u_t05)
    assert acc_t05[0] > 0.3 * G
    assert -acc_t05[2] > 0.3 * G

    # Differential left/right rotor thrust at full forward tilt (chi=90 deg) creates yaw torque!
    u_diff = np.array([u_mc[0] + 0.1, u_mc[1] - 0.1, u_mc[2] - 0.1, u_mc[3] + 0.1])
    x_diff = x.copy()
    x_diff[13:] = u_diff
    u_t1_diff = np.concatenate([u_diff, [0.0, 0.0, 0.0, 0.0, 1.0]])
    _, acc_t1, wdot_t1 = tr.derivatives(x_diff, u_t1_diff)
    assert acc_t1[0] > 0.5 * G
    assert abs(wdot_t1[2]) > 0.5


def test_vtol_local_airflow_omega_cross_r_gives_aerodynamic_damping():
    """Even with explicit cruise & hover damping zeroed, strip local airflow
    v_local = v_air + omega x r produces restoring aerodynamic damping on roll, pitch, yaw."""
    mc = dynamics_from_model(_mc_model())
    mc = mc.__class__(**{**mc.__dict__, "damping": np.zeros(3)})
    fw = FixedWingDynamics.from_coefficients(
        mass_kg=mc.mass_kg,
        inertia=mc.inertia,
        wing_area_m2=0.45,
        wing_span_m=1.80,
        mean_chord_m=0.25,
        cl_0=0.25,
        cl_alpha=4.8,
        cl_p=0.0,
        cm_q=0.0,
        cn_r=0.0,
        cm_alpha=-0.4,
        cn_beta=0.12,
    )
    vtol = VTOLDynamics(hover=mc, cruise=fw, vtol_type="standard")
    x = mc.hover_state()
    x[3:6] = [18.0, 0.0, 0.0]
    x[10:13] = [0.6, 0.6, 0.6]  # positive p, q, r
    x[13:] = 0.0
    u = np.concatenate([np.zeros(mc.n_rotors), [0.0, 0.0, 0.0, 0.0, 1.0]])

    _, _, wdot = vtol.derivatives(x, u)
    # Strip omega x r kinematics must damp positive rates -> negative aerodynamic accelerations
    assert wdot[0] < -1.0
    assert wdot[1] < -0.5
    assert wdot[2] < -0.2


def test_vtol_standard_cruise_matches_fixed_wing_attached_forces_and_moments():
    """In steady attached cruise with lift rotors stopped, component-based VTOLDynamics
    reproduces FixedWingDynamics forces and moments closely without blend tuning."""
    vtol = _make_vtol("standard")
    x_mc = vtol.hover.hover_state()
    x_mc[3:6] = [18.0, 0.4, 0.8]
    x_mc[10:13] = 0.0
    x_mc[13:] = 0.0

    # Zero surface deflections & idle pusher compare pure airframe aerodynamics at omega = 0
    u_fw = np.array([0.0, 0.0, 0.0, 0.0], dtype=np.float64)
    u_vtol = np.concatenate([np.zeros(vtol.hover.n_rotors), u_fw, [0.0]])
    _, acc_v, wdot_v = vtol.derivatives(x_mc, u_vtol)
    _, acc_fw, wdot_fw = vtol.cruise.derivatives(x_mc[:13], u_fw)
    assert np.allclose(acc_v, acc_fw, rtol=0.05, atol=0.15)
    assert np.allclose(wdot_v, wdot_fw, rtol=0.05, atol=0.15)

    # Non-zero control deflections match rotational torques accurately at omega = 0
    u_ctrl = np.array([0.08, -0.06, 0.04, 0.0], dtype=np.float64)
    u_vtol_c = np.concatenate([np.zeros(vtol.hover.n_rotors), u_ctrl, [0.0]])
    _, _, wdot_vc = vtol.derivatives(x_mc, u_vtol_c)
    _, _, wdot_fwc = vtol.cruise.derivatives(x_mc[:13], u_ctrl)
    assert np.allclose(wdot_vc, wdot_fwc, rtol=0.05, atol=0.25)

    # With roll/pitch rates (r = 0), forces and roll/pitch damping closely match FixedWingDynamics
    x_mc[10:13] = [0.15, -0.10, 0.0]
    _, acc_vr0, wdot_vr0 = vtol.derivatives(x_mc, u_vtol)
    _, acc_fwr0, wdot_fwr0 = vtol.cruise.derivatives(x_mc[:13], u_fw)
    assert np.allclose(acc_vr0, acc_fwr0, rtol=0.06, atol=0.15)
    assert np.allclose(wdot_vr0[:2], wdot_fwr0[:2], rtol=0.06, atol=0.25)

    # Adding positive yaw rate (r > 0) increases left-wing dynamic pressure relative to right wing,
    # producing natural positive roll-due-to-yaw-rate (Cl_r > 0) on the 3D spanwise strips
    x_mc[10:13] = [0.15, -0.10, 0.08]
    _, acc_vr, wdot_vr = vtol.derivatives(x_mc, u_vtol)
    _, acc_fwr, wdot_fwr = vtol.cruise.derivatives(x_mc[:13], u_fw)
    assert np.allclose(acc_vr, acc_fwr, rtol=0.06, atol=0.15)
    assert np.allclose(wdot_vr[1], wdot_fwr[1], rtol=0.06, atol=0.25)
    assert wdot_vr[0] > wdot_vr0[0] + 1.0

    # Firing pusher increases tail elevator pitch authority via pusher slipstream over tail
    u_ctrl_pwr = np.array([0.0, -0.25, 0.0, 0.9], dtype=np.float64)
    u_ctrl_idle = np.array([0.0, -0.25, 0.0, 0.0], dtype=np.float64)
    _, _, wdot_pwr = vtol.derivatives(
        x_mc, np.concatenate([np.zeros(vtol.hover.n_rotors), u_ctrl_pwr, [0.0]])
    )
    _, _, wdot_idle = vtol.derivatives(
        x_mc, np.concatenate([np.zeros(vtol.hover.n_rotors), u_ctrl_idle, [0.0]])
    )
    assert abs(wdot_pwr[1]) > abs(wdot_idle[1])


def test_vtol_transition_simulation_0_to_cruise_airspeed():
    """Simulating standard & tiltrotor VTOLs from hover (V=0) through transition to forward
    flight produces smooth monotonic airspeed buildup and wing lift generation."""
    for vtype in ("standard", "tiltrotor"):
        vtol = _make_vtol(vtype)
        x0 = vtol.hover.hover_state()
        u_hc = vtol.hover.hover_command()

        def ctrl(t_s: float, _x: np.ndarray, vt: str = vtype, u_h: np.ndarray = u_hc) -> np.ndarray:
            if vt == "tiltrotor":
                # Smoothly tilt nacelles from 0 -> 75 deg while maintaining collective thrust
                tilt = min(1.0, max(0.0, t_s / 1.5)) * 0.83
                return np.concatenate([u_h * 1.15, [0.0, 0.0, 0.0, 0.0, tilt]])
            # Standard quadplane: hold lift rotors and fire pusher
            return np.concatenate([u_h, [0.0, 0.0, 0.0, 0.8, 0.0]])

        trace = simulate(vtol, x0, ctrl, duration_s=2.0, dt=0.01)
        assert np.all(np.isfinite(trace.x))
        assert np.all(np.isfinite(trace.accel_body))
        # Accelerates smoothly forward into wing-borne speed
        assert trace.x[-1, 3] > 5.0
        assert trace.x[-1, 3] > trace.x[len(trace.t) // 4, 3]

