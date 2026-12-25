"""Automatic equilibrium trim solver, attitude-error linearization, and stability analysis.

Provides nonlinear 6-DOF trim finding and small-perturbation linear analysis on top of
``spectra_flight.engine.dynamics``:

- ``solve_trim``: Finds ``(x_trim, u_trim)`` where translational body-velocity rate
  (including centripetal turn acceleration ``omega x v_b``) and rotational acceleration
  vanish for multicopters (hover, forward flight, wind), fixed-wing aircraft (level,
  climb/descent, coordinated turn), and VTOL aircraft (hover, transition, cruise).
- ``linearize_reduced``: Linearizes about trim using a 3-parameter body attitude error
  ``dtheta_b`` (avoiding quaternion unit-norm Baumgarte artifacts) and body velocity
  ``v_b``, returning ``(A, B)`` along with kinematic-stripped ``A_body`` / ``A_core``.
- ``analyze_modes``: Computes eigenvalues, damping ratios, natural frequencies, time
  constants, and selective modal participation factors; classifies longitudinal,
  lateral-directional, and hover modes while refusing lateral classification when
  sideslip derivatives are absent.
- ``check_controllability``, ``bode_response``, ``siso_margins``, ``loop_margins``,
  and ``lqr_gain``: Full classical & state-space control design and margin diagnostics.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from scipy.linalg import LinAlgError, solve_continuous_are
from scipy.optimize import least_squares

from .dynamics import (
    RHO_SEA_LEVEL,
    FixedWingDynamics,
    G,
    MulticopterDynamics,
    VehicleDynamics,
    VTOLDynamics,
    _quat_to_dcm,
)


class StabilityError(ValueError):
    """Raised when trim, linearization, modal classification, or LQR synthesis fails."""


# --- quaternion & attitude-error helpers -----------------------------------------------------


def _euler_zyx_to_quat(phi: float, theta: float, psi: float) -> np.ndarray:
    """Convert ZYX aerospace Euler angles [roll, pitch, yaw] (rad) to [qw, qx, qy, qz]."""
    c1, s1 = math.cos(0.5 * phi), math.sin(0.5 * phi)
    c2, s2 = math.cos(0.5 * theta), math.sin(0.5 * theta)
    c3, s3 = math.cos(0.5 * psi), math.sin(0.5 * psi)
    q = np.array(
        [
            c3 * c2 * c1 + s3 * s2 * s1,
            c3 * c2 * s1 - s3 * s2 * c1,
            c3 * s2 * c1 + s3 * c2 * s1,
            s3 * c2 * c1 - c3 * s2 * s1,
        ],
        dtype=np.float64,
    )
    return q / max(float(np.linalg.norm(q)), 1e-12)


def _quat_to_euler_zyx(q: np.ndarray) -> tuple[float, float, float]:
    """Extract (phi, theta, psi) (rad) from quaternion [w, x, y, z] cleanly near +/-90 deg."""
    _, r = _quat_to_dcm(np.asarray(q, dtype=np.float64))
    s_th = min(max(-float(r[2, 0]), -1.0), 1.0)
    theta = math.asin(s_th)
    if abs(s_th) < 0.9999:
        phi = math.atan2(float(r[2, 1]), float(r[2, 2]))
        psi = math.atan2(float(r[1, 0]), float(r[0, 0]))
    else:
        phi = 0.0
        psi = math.atan2(-float(r[0, 1]), float(r[1, 1]))
    return phi, theta, psi


def _quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = (float(v) for v in q1)
    w2, x2, y2, z2 = (float(v) for v in q2)
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float64,
    )


def _quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float64)


def _rotvec_to_quat(rotvec: np.ndarray) -> np.ndarray:
    ang = float(np.linalg.norm(rotvec))
    if ang < 1e-8:
        return np.array([1.0 - 0.125 * ang * ang, *(0.5 * rotvec)], dtype=np.float64)
    half = 0.5 * ang
    s = math.sin(half) / ang
    return np.array([math.cos(half), *(s * rotvec)], dtype=np.float64)


def _quat_to_rotvec(dq: np.ndarray) -> np.ndarray:
    q = np.asarray(dq, dtype=np.float64)
    if q[0] < 0.0:
        q = -q
    v_norm = float(np.linalg.norm(q[1:4]))
    if v_norm < 1e-8:
        return 2.0 * q[1:4]
    ang = 2.0 * math.atan2(v_norm, float(q[0]))
    return (ang / v_norm) * q[1:4]


def state_error(x: np.ndarray, x_ref: np.ndarray, *, n_rotors: int = 0) -> np.ndarray:
    """Compute reduced error state ``[dp_ned(3), dv_b(3), dtheta_b(3), domega(3), du_mot]``."""
    xa = np.asarray(x, dtype=np.float64)
    xr = np.asarray(x_ref, dtype=np.float64)
    qn, r_bn = _quat_to_dcm(xa[6:10])
    qnr, r_bn_r = _quat_to_dcm(xr[6:10])
    dp = xa[0:3] - xr[0:3]
    dv_b = r_bn.T @ xa[3:6] - r_bn_r.T @ xr[3:6]
    dtheta_b = _quat_to_rotvec(_quat_mul(_quat_conj(qnr), qn))
    domega = xa[10:13] - xr[10:13]
    parts = [dp, dv_b, dtheta_b, domega]
    if n_rotors > 0:
        parts.append(xa[13 : 13 + n_rotors] - xr[13 : 13 + n_rotors])
    return np.concatenate(parts)


# --- equilibrium trim solver -----------------------------------------------------------------


@dataclass(frozen=True)
class TrimResult:
    """Result of solving nonlinear 6-DOF equilibrium trim."""

    x: np.ndarray
    u: np.ndarray
    phi_rad: float
    theta_rad: float
    psi_rad: float
    airspeed_m_s: float
    flight_path_angle_rad: float
    turn_rate_rad_s: float
    residual_norm: float
    converged: bool
    nfev: int
    regime: str


def _vtol_rotor_commands(
    mc: MulticopterDynamics,
    c_coll: float,
    c_roll: float,
    c_pitch: float,
    c_yaw: float,
) -> np.ndarray:
    """Map collective + normalized roll/pitch/yaw mixer offsets to ``[0, 1]`` motor cmds."""
    y_norm = mc.rotors_y / max(float(np.max(np.abs(mc.rotors_y))), 1e-6)
    x_norm = mc.rotors_x / max(float(np.max(np.abs(mc.rotors_x))), 1e-6)
    spin = mc.rotors_spin
    return np.clip(c_coll - c_roll * y_norm + c_pitch * x_norm + c_yaw * spin, 0.0, 1.0)


def _trim_residual_state(
    dyn: VehicleDynamics,
    vel_ned_target: np.ndarray,
    pos_ned: np.ndarray,
    q: np.ndarray,
    turn_rate_rad_s: float,
    u: np.ndarray,
    *,
    n_rotors: int,
    wind_ned: np.ndarray | None,
    rho: float,
    v_ratio: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Evaluate 6-DOF steady-state residual ``[v_air_b_dot(3), omega_dot(3)]`` and full state ``x``.

    Steady flight is steady in the air: in a constant wind the ground velocity's body components
    turn with the wind's while the vehicle turns, the air-relative velocity's do not. Its rate in
    body axes is ``a + g - omega x (v - w)_b`` (the wind's body components change at
    ``-omega x w_b``), so the transport term takes the air-relative velocity."""
    qn, r_bn = _quat_to_dcm(q)
    omega = r_bn.T @ np.array([0.0, 0.0, float(turn_rate_rad_s)], dtype=np.float64)
    x = np.zeros(dyn.state_dim, dtype=np.float64)
    x[0:3] = pos_ned
    x[3:6] = vel_ned_target
    x[6:10] = qn
    x[10:13] = omega
    if n_rotors > 0:
        x[13 : 13 + n_rotors] = np.clip(u[:n_rotors], 0.0, 1.0)
    if isinstance(dyn, FixedWingDynamics) and dyn.has_servo_states:
        x[13:16] = np.clip(u[0:3], -1.0, 1.0)
    elif isinstance(dyn, VTOLDynamics) and dyn.has_servo_states:
        x[13 + n_rotors : 16 + n_rotors] = np.clip(u[n_rotors : n_rotors + 3], -1.0, 1.0)

    _, accel_body, omega_dot = dyn.derivatives(
        x, u, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio
    )
    wind = np.zeros(3) if wind_ned is None else np.asarray(wind_ned, dtype=np.float64)
    v_air_b = r_bn.T @ (vel_ned_target - wind)
    g_b = r_bn.T @ np.array([0.0, 0.0, G], dtype=np.float64)
    v_air_b_dot = accel_body + g_b - np.cross(omega, v_air_b)
    return np.concatenate([v_air_b_dot, omega_dot]), x


def _target_vel_ned(
    airspeed: float,
    gamma: float,
    heading: float,
    wind_ned: np.ndarray | None,
) -> np.ndarray:
    if airspeed <= 1e-6:
        return np.zeros(3, dtype=np.float64)
    v_air = airspeed * np.array(
        [
            math.cos(gamma) * math.cos(heading),
            math.cos(gamma) * math.sin(heading),
            -math.sin(gamma),
        ],
        dtype=np.float64,
    )
    return v_air if wind_ned is None else v_air + np.asarray(wind_ned, dtype=np.float64)


def _solve_lsq(
    fun,
    z0: np.ndarray,
    lb: np.ndarray,
    ub: np.ndarray,
    max_nfev: int,
) -> object:
    z0_clip = np.clip(z0, lb + 1e-9, ub - 1e-9)
    return least_squares(
        fun,
        z0_clip,
        bounds=(lb, ub),
        ftol=1e-12,
        xtol=1e-12,
        gtol=1e-12,
        max_nfev=max_nfev,
    )


def _trim_multicopter(
    mc: MulticopterDynamics,
    vel_ned: np.ndarray,
    pos_ned: np.ndarray,
    heading: float,
    turn_rate: float,
    wind_ned: np.ndarray | None,
    rho: float,
    v_ratio: float,
    airspeed: float,
    max_nfev: int,
) -> tuple[np.ndarray, np.ndarray, int]:
    n_r = mc.n_rotors
    u_h = float(mc.hover_esc())
    z0 = np.array([0.0, -0.05 if airspeed > 1.0 else 0.0, *([u_h] * n_r)], dtype=np.float64)
    lb = np.array([-1.25, -1.25, *([0.0] * n_r)], dtype=np.float64)
    ub = np.array([1.25, 1.25, *([1.0] * n_r)], dtype=np.float64)

    def fun(z: np.ndarray) -> np.ndarray:
        q = _euler_zyx_to_quat(float(z[0]), float(z[1]), heading)
        u_vec = np.asarray(z[2:], dtype=np.float64)
        res6, _ = _trim_residual_state(
            mc, vel_ned, pos_ned, q, turn_rate, u_vec,
            n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
        )
        if n_r > 4:
            tie = 1e-4 * (u_vec - float(np.mean(u_vec)))
            return np.concatenate([res6, tie])
        return res6

    sol = _solve_lsq(fun, z0, lb, ub, max_nfev)
    q = _euler_zyx_to_quat(float(sol.x[0]), float(sol.x[1]), heading)
    u = np.asarray(sol.x[2:], dtype=np.float64)
    _, x = _trim_residual_state(
        mc, vel_ned, pos_ned, q, turn_rate, u,
        n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
    )
    return x, u, int(sol.nfev)


def _trim_fixed_wing(
    fw: FixedWingDynamics,
    vel_ned: np.ndarray,
    pos_ned: np.ndarray,
    heading: float,
    gamma: float,
    turn_rate: float,
    wind_ned: np.ndarray | None,
    rho: float,
    airspeed: float,
    pitch_hint_rad: float | None,
    max_nfev: int,
) -> tuple[np.ndarray, np.ndarray, int]:
    v_eff = max(airspeed, 2.0)
    qbar = 0.5 * rho * v_eff * v_eff
    phi0 = float(np.clip(math.atan2(v_eff * turn_rate, G), -1.25, 1.25))
    n_load = 1.0 / max(math.cos(phi0), 0.25)
    cl_req = (fw.mass_kg * G * n_load * math.cos(gamma)) / max(qbar * fw.wing_area_m2, 1e-6)
    alpha0 = float(np.clip((cl_req - fw.cl_0) / max(fw.cl_alpha, 0.5), -0.35, 0.45))
    theta0 = pitch_hint_rad if pitch_hint_rad is not None else float(
        np.clip(gamma + alpha0, -1.25, 1.25)
    )
    c_wing = fw.mean_chord_m if fw.mean_chord_m is not None else fw.wing_area_m2 / fw.wing_span_m
    cm_a_coef = float(fw.inertia[1]) * float(fw.pitch_alpha) / max(fw.wing_area_m2 * c_wing, 1e-9)
    cm_de_coef = float(fw.inertia[1]) * float(fw.ctrl_eff[1]) / max(fw.wing_area_m2 * c_wing, 1e-9)
    de0 = (
        float(np.clip(-(fw.cm_0 + cm_a_coef * alpha0) / cm_de_coef, -0.8, 0.8))
        if abs(cm_de_coef) > 1e-6
        else 0.0
    )
    cd_est = fw.cd0 + fw.induced_k * cl_req * cl_req
    thr0 = float(
        np.clip(
            (qbar * fw.wing_area_m2 * cd_est + fw.mass_kg * G * math.sin(gamma))
            / max(fw.t_max_n, 1e-6),
            0.01,
            0.99,
        )
    )

    z0 = np.array([phi0, theta0, 0.0, de0, 0.0, thr0], dtype=np.float64)
    lb = np.array([-1.35, gamma - 0.85, -1.0, -1.0, -1.0, 0.0], dtype=np.float64)
    ub = np.array([1.35, gamma + 0.85, 1.0, 1.0, 1.0, 1.0], dtype=np.float64)

    def fun(z: np.ndarray) -> np.ndarray:
        q = _euler_zyx_to_quat(float(z[0]), float(z[1]), heading)
        res6, _ = _trim_residual_state(
            fw, vel_ned, pos_ned, q, turn_rate, z[2:6],
            n_rotors=0, wind_ned=wind_ned, rho=rho, v_ratio=1.0,
        )
        return res6

    sol = _solve_lsq(fun, z0, lb, ub, max_nfev)
    q = _euler_zyx_to_quat(float(sol.x[0]), float(sol.x[1]), heading)
    u = np.asarray(sol.x[2:6], dtype=np.float64)
    _, x = _trim_residual_state(
        fw, vel_ned, pos_ned, q, turn_rate, u,
        n_rotors=0, wind_ned=wind_ned, rho=rho, v_ratio=1.0,
    )
    return x, u, int(sol.nfev)


def _vtol_pack_tailsitter(
    vtol: VTOLDynamics,
    vel_ned: np.ndarray,
    pos_ned: np.ndarray,
    heading: float,
    gamma: float,
    turn_rate: float,
    wind_ned: np.ndarray | None,
    rho: float,
    v_ratio: float,
    airspeed: float,
    pitch_hint_rad: float | None,
    tol: float,
    max_nfev: int,
) -> tuple[np.ndarray, np.ndarray, int, str]:
    n_r = vtol.hover.n_rotors
    fw = vtol.cruise
    v_cruise_est = math.sqrt(
        (2.0 * vtol.hover.mass_kg * G)
        / max(rho * fw.wing_area_m2 * (fw.cl_0 + fw.cl_alpha * 0.14), 1e-3)
    )
    if pitch_hint_rad is not None:
        pitch0 = float(pitch_hint_rad)
    else:
        frac = min(1.0, airspeed / max(0.85 * v_cruise_est, 1.0))
        pitch0 = gamma - frac * (0.5 * math.pi - 0.10)

    q_base = _euler_zyx_to_quat(0.0, pitch0, heading)
    u_h = float(vtol.hover.hover_esc())
    c0 = u_h * (1.0 - 0.55 * min(1.0, airspeed / max(v_cruise_est, 1.0)))

    def _u_from(c_coll: float, c_r: float, c_p: float, c_y: float, da: float, de: float):
        u_rot = _vtol_rotor_commands(vtol.hover, c_coll, c_r, c_p, c_y)
        return np.concatenate([u_rot, [da, de, 0.0, 0.0, 0.0]])

    z0 = np.array([0.0, 0.0, c0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
    lb = np.array([-0.9, -1.2, 0.0, -0.35, -0.35, -0.35, -1.0, -1.0], dtype=np.float64)
    ub = np.array([0.9, 1.2, 1.0, 0.35, 0.35, 0.35, 1.0, 1.0], dtype=np.float64)

    def fun(z: np.ndarray) -> np.ndarray:
        dq = _rotvec_to_quat(np.array([float(z[0]), float(z[1]), 0.0], dtype=np.float64))
        q = _quat_mul(q_base, dq)
        u_vec = _u_from(
            float(z[2]), float(z[3]), float(z[4]), float(z[5]), float(z[6]), float(z[7])
        )
        res6, _ = _trim_residual_state(
            vtol, vel_ned, pos_ned, q, turn_rate, u_vec,
            n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
        )
        reg = np.array(
            [1e-2 * z[3], 1e-2 * z[4], 1e-2 * z[5], 1e-3 * z[6], 1e-3 * z[7]],
            dtype=np.float64,
        )
        return np.concatenate([res6, reg])

    sol = _solve_lsq(fun, z0, lb, ub, max_nfev)
    dq = _rotvec_to_quat(np.array([float(sol.x[0]), float(sol.x[1]), 0.0], dtype=np.float64))
    q = _quat_mul(q_base, dq)
    u = _u_from(
        float(sol.x[2]), float(sol.x[3]), float(sol.x[4]),
        float(sol.x[5]), float(sol.x[6]), float(sol.x[7]),
    )
    _, x = _trim_residual_state(
        vtol, vel_ned, pos_ned, q, turn_rate, u,
        n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
    )
    if airspeed < 1.0:
        regime = "hover"
    elif airspeed >= 0.9 * v_cruise_est:
        regime = "cruise"
    else:
        regime = "transition"
    del tol
    return x, u, int(sol.nfev), regime


def _trim_vtol(
    vtol: VTOLDynamics,
    vel_ned: np.ndarray,
    pos_ned: np.ndarray,
    heading: float,
    gamma: float,
    turn_rate: float,
    wind_ned: np.ndarray | None,
    rho: float,
    v_ratio: float,
    airspeed: float,
    tilt_hint: float | None,
    pitch_hint_rad: float | None,
    tol: float,
    max_nfev: int,
) -> tuple[np.ndarray, np.ndarray, int, str]:
    if vtol.vtol_type == "tailsitter":
        return _vtol_pack_tailsitter(
            vtol, vel_ned, pos_ned, heading, gamma, turn_rate,
            wind_ned, rho, v_ratio, airspeed, pitch_hint_rad, tol, max_nfev,
        )

    n_r = vtol.hover.n_rotors
    fw = vtol.cruise
    v_cruise_est = math.sqrt(
        (2.0 * vtol.hover.mass_kg * G)
        / max(rho * fw.wing_area_m2 * (fw.cl_0 + fw.cl_alpha * 0.14), 1e-3)
    )
    u_h = float(vtol.hover.hover_esc())
    total_nfev = 0

    # Pure hover regime (V ~ 0)
    if airspeed < 0.5 and tilt_hint is None:
        z0 = np.array([0.0, 0.0, *([u_h] * n_r)], dtype=np.float64)
        lb = np.array([-1.2, -1.2, *([0.0] * n_r)], dtype=np.float64)
        ub = np.array([1.2, 1.2, *([1.0] * n_r)], dtype=np.float64)

        def fun_h(z: np.ndarray) -> np.ndarray:
            q = _euler_zyx_to_quat(float(z[0]), float(z[1]), heading)
            u_vec = np.concatenate([z[2:], [0.0, 0.0, 0.0, 0.0, 0.0]])
            res6, _ = _trim_residual_state(
                vtol, vel_ned, pos_ned, q, turn_rate, u_vec,
                n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
            )
            return res6

        sol = _solve_lsq(fun_h, z0, lb, ub, max_nfev)
        q = _euler_zyx_to_quat(float(sol.x[0]), float(sol.x[1]), heading)
        u = np.concatenate([sol.x[2:], [0.0, 0.0, 0.0, 0.0, 0.0]])
        _, x = _trim_residual_state(
            vtol, vel_ned, pos_ned, q, turn_rate, u,
            n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
        )
        return x, u, int(sol.nfev), "hover"

    if vtol.vtol_type == "standard":
        # Try clean wing-borne cruise (lift rotors OFF) when airspeed is near/above cruise speed
        if airspeed >= 0.85 * v_cruise_est:
            z0_c = np.array([0.0, gamma + 0.05, 0.0, -0.05, 0.0, 0.25], dtype=np.float64)
            lb_c = np.array([-1.3, gamma - 0.5, -1.0, -1.0, -1.0, 0.0], dtype=np.float64)
            ub_c = np.array([1.3, gamma + 0.5, 1.0, 1.0, 1.0, 1.0], dtype=np.float64)

            def fun_sc(z: np.ndarray) -> np.ndarray:
                q = _euler_zyx_to_quat(float(z[0]), float(z[1]), heading)
                u_vec = np.concatenate([np.zeros(n_r), z[2:6], [0.0]])
                res6, _ = _trim_residual_state(
                    vtol, vel_ned, pos_ned, q, turn_rate, u_vec,
                    n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
                )
                return res6

            sol_c = _solve_lsq(fun_sc, z0_c, lb_c, ub_c, max_nfev)
            total_nfev += int(sol_c.nfev)
            qc = _euler_zyx_to_quat(float(sol_c.x[0]), float(sol_c.x[1]), heading)
            uc = np.concatenate([np.zeros(n_r), sol_c.x[2:6], [0.0]])
            res_c, xc = _trim_residual_state(
                vtol, vel_ned, pos_ned, qc, turn_rate, uc,
                n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
            )
            if float(np.linalg.norm(res_c)) < max(tol, 1e-5) and abs(sol_c.x[1] - gamma) < 0.35:
                return xc, uc, total_nfev, "cruise"

        # Transition / boosted cruise: combine lift rotors + pusher + aero surfaces
        wing_frac = min(0.95, (airspeed / max(v_cruise_est, 1.0)) ** 2)
        c0 = max(0.05, u_h * math.sqrt(max(1.0 - wing_frac, 0.05)))
        z0_t = np.array([0.0, gamma, c0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.35], dtype=np.float64)
        lb_t = np.array([-1.2, gamma - 0.5, 0.0, -0.3, -0.3, -0.3, -1.0, -1.0, -1.0, 0.0])
        ub_t = np.array([1.2, gamma + 0.5, 1.0, 0.3, 0.3, 0.3, 1.0, 1.0, 1.0, 1.0])

        def fun_st(z: np.ndarray) -> np.ndarray:
            q = _euler_zyx_to_quat(float(z[0]), float(z[1]), heading)
            u_rot = _vtol_rotor_commands(vtol.hover, z[2], z[3], z[4], z[5])
            u_vec = np.concatenate([u_rot, z[6:10], [0.0]])
            res6, _ = _trim_residual_state(
                vtol, vel_ned, pos_ned, q, turn_rate, u_vec,
                n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
            )
            reg = np.array([1e-3 * (z[1] - gamma), 1e-3 * z[3], 1e-3 * z[4], 1e-3 * z[5]])
            return np.concatenate([res6, reg])

        sol_t = _solve_lsq(fun_st, z0_t, lb_t, ub_t, max_nfev)
        q = _euler_zyx_to_quat(float(sol_t.x[0]), float(sol_t.x[1]), heading)
        u_rot = _vtol_rotor_commands(vtol.hover, sol_t.x[2], sol_t.x[3], sol_t.x[4], sol_t.x[5])
        u = np.concatenate([u_rot, sol_t.x[6:10], [0.0]])
        _, x = _trim_residual_state(
            vtol, vel_ned, pos_ned, q, turn_rate, u,
            n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
        )
        return x, u, total_nfev + int(sol_t.nfev), "transition"

    # Tiltrotor: cruise at tilt=1 (or hint) above cruise speed, smooth tilt transition otherwise
    if airspeed >= 0.85 * v_cruise_est and tilt_hint is None:
        tilt_f = 1.0
        z0_tr = np.array([0.0, gamma + 0.05, 0.25, 0.0, -0.05, 0.0], dtype=np.float64)
        lb_tr = np.array([-1.2, gamma - 0.5, 0.0, -1.0, -1.0, -1.0], dtype=np.float64)
        ub_tr = np.array([1.2, gamma + 0.5, 1.0, 1.0, 1.0, 1.0], dtype=np.float64)

        def fun_tr_c(z: np.ndarray) -> np.ndarray:
            q = _euler_zyx_to_quat(float(z[0]), float(z[1]), heading)
            u_rot = np.full(n_r, float(z[2]), dtype=np.float64)
            u_vec = np.concatenate([u_rot, z[3:6], [0.0, tilt_f]])
            res6, _ = _trim_residual_state(
                vtol, vel_ned, pos_ned, q, turn_rate, u_vec,
                n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
            )
            return res6

        sol_tc = _solve_lsq(fun_tr_c, z0_tr, lb_tr, ub_tr, max_nfev)
        total_nfev += int(sol_tc.nfev)
        qt = _euler_zyx_to_quat(float(sol_tc.x[0]), float(sol_tc.x[1]), heading)
        ut = np.concatenate([np.full(n_r, float(sol_tc.x[2])), sol_tc.x[3:6], [0.0, tilt_f]])
        res_tc, xt = _trim_residual_state(
            vtol, vel_ned, pos_ned, qt, turn_rate, ut,
            n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
        )
        if float(np.linalg.norm(res_tc)) < max(tol, 1e-5) and abs(sol_tc.x[1] - gamma) < 0.35:
            return xt, ut, total_nfev, "cruise"

    tilt0 = (
        float(np.clip(tilt_hint, 0.0, 1.0))
        if tilt_hint is not None
        else float(np.clip((airspeed / max(v_cruise_est, 1.0)) ** 1.1, 0.05, 0.95))
    )
    tilt_lo = tilt0 if tilt_hint is not None else 0.02
    tilt_hi = tilt0 if tilt_hint is not None else 0.98
    z0_m = np.array([0.0, gamma, u_h * 0.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, tilt0], float)
    lb_m = np.array([-1.2, gamma - 0.5, 0.0, -0.3, -0.3, -0.3, -1.0, -1.0, -1.0, tilt_lo - 1e-6])
    ub_m = np.array([1.2, gamma + 0.5, 1.0, 0.3, 0.3, 0.3, 1.0, 1.0, 1.0, tilt_hi + 1e-6])

    def fun_tr_m(z: np.ndarray) -> np.ndarray:
        q = _euler_zyx_to_quat(float(z[0]), float(z[1]), heading)
        u_rot = _vtol_rotor_commands(vtol.hover, z[2], z[3], z[4], z[5])
        u_vec = np.concatenate([u_rot, z[6:9], [0.0, float(np.clip(z[9], 0.0, 1.0))]])
        res6, _ = _trim_residual_state(
            vtol, vel_ned, pos_ned, q, turn_rate, u_vec,
            n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
        )
        reg = np.array([
            2e-3 * (z[1] - gamma),
            1e-3 * z[3],
            1e-3 * z[4],
            1e-3 * z[5],
            1e-3 * (z[9] - tilt0),
        ])
        return np.concatenate([res6, reg])

    sol_m = _solve_lsq(fun_tr_m, z0_m, lb_m, ub_m, max_nfev)
    q = _euler_zyx_to_quat(float(sol_m.x[0]), float(sol_m.x[1]), heading)
    u_rot = _vtol_rotor_commands(vtol.hover, sol_m.x[2], sol_m.x[3], sol_m.x[4], sol_m.x[5])
    u = np.concatenate([u_rot, sol_m.x[6:9], [0.0, float(np.clip(sol_m.x[9], 0.0, 1.0))]])
    _, x = _trim_residual_state(
        vtol, vel_ned, pos_ned, q, turn_rate, u,
        n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
    )
    regime = "cruise" if u[-1] > 0.85 else "transition"
    return x, u, total_nfev + int(sol_m.nfev), regime


def solve_trim(
    dyn: VehicleDynamics,
    *,
    airspeed: float = 0.0,
    flight_path_angle_rad: float = 0.0,
    turn_rate_rad_s: float = 0.0,
    heading_rad: float = 0.0,
    pos_ned: Sequence[float] = (0.0, 0.0, -10.0),
    wind_ned: np.ndarray | None = None,
    rho: float = RHO_SEA_LEVEL,
    v_ratio: float = 1.0,
    tilt_hint: float | None = None,
    pitch_hint_rad: float | None = None,
    tol: float = 1e-5,
    strict: bool = False,
    max_nfev: int = 400,
) -> TrimResult:
    """Solve for steady 6-DOF equilibrium ``(x_trim, u_trim)``."""
    v_spd = float(airspeed)
    gamma = float(flight_path_angle_rad)
    omega_turn = float(turn_rate_rad_s)
    psi = float(heading_rad)
    pos = np.asarray(pos_ned, dtype=np.float64)
    vel_ned = _target_vel_ned(v_spd, gamma, psi, wind_ned)

    if isinstance(dyn, MulticopterDynamics):
        x, u, nfev = _trim_multicopter(
            dyn, vel_ned, pos, psi, omega_turn, wind_ned, rho, v_ratio, v_spd, max_nfev
        )
        n_r = dyn.n_rotors
        regime = "hover" if v_spd < 0.5 else "forward_flight"
    elif isinstance(dyn, FixedWingDynamics):
        x, u, nfev = _trim_fixed_wing(
            dyn, vel_ned, pos, psi, gamma, omega_turn, wind_ned,
            rho, v_spd, pitch_hint_rad, max_nfev,
        )
        n_r = 0
        regime = "coordinated_turn" if abs(omega_turn) > 1e-4 else (
            "climb" if gamma > 1e-3 else ("descent" if gamma < -1e-3 else "cruise")
        )
    elif isinstance(dyn, VTOLDynamics):
        x, u, nfev, regime = _trim_vtol(
            dyn, vel_ned, pos, psi, gamma, omega_turn, wind_ned, rho, v_ratio, v_spd,
            tilt_hint, pitch_hint_rad, tol, max_nfev,
        )
        n_r = dyn.hover.n_rotors
    else:
        raise StabilityError(f"unsupported VehicleDynamics type: {type(dyn).__name__}")

    res6, _ = _trim_residual_state(
        dyn, vel_ned, pos, x[6:10], omega_turn, u,
        n_rotors=n_r, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio,
    )
    res_norm = float(np.linalg.norm(res6))
    converged = bool(res_norm <= max(tol, 1e-5))
    phi, theta, psi_out = _quat_to_euler_zyx(x[6:10])
    if strict and not converged:
        raise StabilityError(
            f"trim solver failed to converge for {regime} (residual={res_norm:.3e})"
        )
    return TrimResult(
        x=x,
        u=u,
        phi_rad=phi,
        theta_rad=theta,
        psi_rad=psi_out,
        airspeed_m_s=v_spd,
        flight_path_angle_rad=gamma,
        turn_rate_rad_s=omega_turn,
        residual_norm=res_norm,
        converged=converged,
        nfev=nfev,
        regime=regime,
    )


# --- 3-parameter attitude-error linearization ------------------------------------------------


@dataclass(frozen=True)
class LinearizedSystem:
    """Reduced state-space model ``dx_dot = A dx + B du`` without quaternion norm artifacts.

    ``A_core`` / ``B_core`` hold the 9 body states ``[v_b, dtheta, omega]`` with the actuator
    states (motor and servo lags) reduced to their steady-state gain, so the inputs keep their
    path to the body. ``A`` / ``A_body`` keep the lags as states.
    """

    A: np.ndarray
    B: np.ndarray
    A_body: np.ndarray
    B_body: np.ndarray
    A_core: np.ndarray
    B_core: np.ndarray
    state_names: tuple[str, ...]
    input_names: tuple[str, ...]
    x_trim: np.ndarray
    u_trim: np.ndarray
    airspeed_m_s: float

    @property
    def nx(self) -> int:
        return int(self.A.shape[0])

    @property
    def nu(self) -> int:
        return int(self.B.shape[1])


def _reduced_names(dyn: VehicleDynamics) -> tuple[tuple[str, ...], tuple[str, ...]]:
    base_states = ["pN", "pE", "pD", "u_b", "v_b", "w_b", "dphi", "dtheta", "dpsi", "p", "q", "r"]
    if isinstance(dyn, MulticopterDynamics):
        extra_states = [f"u_mot_{i}" for i in range(dyn.n_rotors)]
        inputs = [f"u_mc_{i}" for i in range(dyn.n_rotors)]
    elif isinstance(dyn, FixedWingDynamics):
        extra_states = ["delta_a", "delta_e", "delta_r"] if dyn.has_servo_states else []
        inputs = ["da", "de", "dr", "thr"]
    elif isinstance(dyn, VTOLDynamics):
        n_r = dyn.hover.n_rotors
        extra_states = [f"u_mot_{i}" for i in range(n_r)] + (
            ["delta_a", "delta_e", "delta_r"] if dyn.has_servo_states else []
        )
        inputs = [f"u_mc_{i}" for i in range(n_r)] + ["da", "de", "dr", "thr_p", "tilt"]
    else:
        n_extra = max(0, dyn.state_dim - 13)
        extra_states = [f"u_mot_{i}" for i in range(n_extra)]
        inputs = [f"u_{i}" for i in range(dyn.input_dim)]
    return tuple(base_states + extra_states), tuple(inputs)


def _core_matrices(a_mat: np.ndarray, b_mat: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Body core ``(A, B)`` with the actuator states at steady state (``x_act_dot = 0``)."""
    core, act = slice(3, 12), slice(12, None)
    a_core, b_core = a_mat[core, core], b_mat[core, :]
    if a_mat.shape[0] > 12:
        # An actuator without lag has an all-zero row and column here; pinv leaves it out, and
        # its input already acts on the body directly.
        gain = a_mat[core, act] @ np.linalg.pinv(a_mat[act, act])
        a_core = a_core - gain @ a_mat[act, core]
        b_core = b_core - gain @ b_mat[act, :]
    return a_core, b_core


def linearize_reduced(
    dyn: VehicleDynamics,
    x_trim: np.ndarray,
    u_trim: np.ndarray,
    *,
    wind_ned: np.ndarray | None = None,
    rho: float = RHO_SEA_LEVEL,
    v_ratio: float = 1.0,
    eps: float = 1e-5,
) -> LinearizedSystem:
    """Linearize ``dyn`` in reduced 3-parameter attitude-error coordinates around trim."""
    x0 = np.asarray(x_trim, dtype=np.float64)
    u0 = np.asarray(u_trim, dtype=np.float64)
    n_r = max(0, dyn.state_dim - 13)
    nx = 12 + n_r
    nu = int(u0.shape[0])

    qn0, r_bn0 = _quat_to_dcm(x0[6:10])
    v_b0 = r_bn0.T @ x0[3:6]
    omega0 = x0[10:13]
    v_air0 = v_b0 - (r_bn0.T @ np.asarray(wind_ned, float) if wind_ned is not None else 0.0)
    airspeed = float(np.linalg.norm(v_air0))
    g_ned = np.array([0.0, 0.0, G], dtype=np.float64)

    def _eval_red(dx_vec: np.ndarray, du_vec: np.ndarray) -> np.ndarray:
        dp = dx_vec[0:3]
        dv_b = dx_vec[3:6]
        dth = dx_vec[6:9]
        dw = dx_vec[9:12]
        q_p = _quat_mul(qn0, _rotvec_to_quat(dth))
        qn_p, r_p = _quat_to_dcm(q_p)
        v_b_p = v_b0 + dv_b
        vel_ned_p = r_p @ v_b_p
        omega_p = omega0 + dw

        xp = np.empty_like(x0)
        xp[0:3] = x0[0:3] + dp
        xp[3:6] = vel_ned_p
        xp[6:10] = qn_p
        xp[10:13] = omega_p
        if n_r > 0:
            xp[13 : 13 + n_r] = x0[13 : 13 + n_r] + dx_vec[12 : 12 + n_r]

        xdot, acc_b, wdot = dyn.derivatives(
            xp, u0 + du_vec, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio
        )
        v_b_dot = acc_b + r_p.T @ g_ned - np.cross(omega_p, v_b_p)
        dth_dot = dw - np.cross(omega0, dth)
        parts = [vel_ned_p, v_b_dot, dth_dot, wdot]
        if n_r > 0:
            parts.append(xdot[13 : 13 + n_r])
        return np.concatenate(parts)

    a_mat = np.zeros((nx, nx), dtype=np.float64)
    b_mat = np.zeros((nx, nu), dtype=np.float64)

    for j in range(nx):
        dx = np.zeros(nx, dtype=np.float64)
        scale = 1.0 if j < 12 else max(1.0, abs(float(x0[13 + j - 12])))
        h = eps * scale
        # For u_mot at boundary (e.g. 0.0 or 1.0), keep finite-difference smooth
        dx[j] = h
        fp = _eval_red(dx, np.zeros(nu, dtype=np.float64))
        dx[j] = -h
        fm = _eval_red(dx, np.zeros(nu, dtype=np.float64))
        a_mat[:, j] = (fp - fm) / (2.0 * h)

    for j in range(nu):
        du = np.zeros(nu, dtype=np.float64)
        h = eps * max(1.0, abs(float(u0[j])))
        du[j] = h
        fp = _eval_red(np.zeros(nx, dtype=np.float64), du)
        du[j] = -h
        fm = _eval_red(np.zeros(nx, dtype=np.float64), du)
        b_mat[:, j] = (fp - fm) / (2.0 * h)

    s_names, u_names = _reduced_names(dyn)
    a_core, b_core = _core_matrices(a_mat, b_mat)
    return LinearizedSystem(
        A=a_mat,
        B=b_mat,
        A_body=a_mat[3:, 3:],
        B_body=b_mat[3:, :],
        A_core=a_core,
        B_core=b_core,
        state_names=s_names,
        input_names=u_names,
        x_trim=x0.copy(),
        u_trim=u0.copy(),
        airspeed_m_s=airspeed,
    )


# --- modal decomposition & classification ----------------------------------------------------


@dataclass(frozen=True)
class ModeInfo:
    """Single dynamic mode extracted from linearized eigenvalues/eigenvectors."""

    kind: str
    eigval: complex
    omega_n: float
    zeta: float
    freq_hz: float
    time_constant_s: float
    period_s: float
    is_oscillatory: bool
    is_stable: bool
    participation: dict[str, float]


@dataclass(frozen=True)
class ModalReport:
    """Modal analysis and lateral-directional observability report."""

    modes: tuple[ModeInfo, ...]
    lateral_observability_ok: bool
    warnings: tuple[str, ...]
    dominant_stability: bool


def has_sideslip_derivatives(dyn: VehicleDynamics) -> bool:
    """True when lateral-directional sideslip derivatives are populated on ``dyn``."""
    if isinstance(dyn, FixedWingDynamics):
        return any(abs(float(v)) > 1e-12 for v in (dyn.cy_beta, dyn.cn_beta, dyn.cl_beta))
    return True


def _deduplicate_modes(
    eigvals: np.ndarray, right_vecs: np.ndarray
) -> list[tuple[int, complex, np.ndarray]]:
    """Pair complex conjugates once (imag >= 0) while preserving participation weights."""
    n = len(eigvals)
    try:
        left_vecs = np.linalg.pinv(right_vecs, rcond=1e-10)
        part_mat = np.abs(right_vecs * left_vecs.T)
    except LinAlgError:
        part_mat = np.abs(right_vecs) ** 2

    used = np.zeros(n, dtype=bool)
    unique: list[tuple[int, complex, np.ndarray]] = []
    for k in range(n):
        if used[k]:
            continue
        lam = complex(eigvals[k])
        col_p = part_mat[:, k].astype(np.float64)
        s = float(np.sum(col_p))
        p_norm = col_p / s if s > 1e-12 else (np.abs(right_vecs[:, k]) ** 2)
        p_norm = p_norm / max(float(np.sum(p_norm)), 1e-12)

        if abs(lam.imag) > 1e-8:
            best_j = -1
            best_dist = 1e-4
            for j in range(k + 1, n):
                if not used[j]:
                    d = abs(complex(eigvals[j]) - complex(lam.real, -lam.imag))
                    if d < best_dist:
                        best_dist = d
                        best_j = j
            if best_j >= 0:
                used[best_j] = True
            rep = complex(lam.real, abs(lam.imag))
        else:
            rep = complex(lam.real, 0.0)
        used[k] = True
        unique.append((k, rep, p_norm))
    return unique


def analyze_modes(
    lin: LinearizedSystem,
    *,
    dyn: VehicleDynamics | None = None,
    require_lateral: bool = False,
) -> ModalReport:
    """Extract and classify dynamic modes from ``lin.A_body``."""
    lat_ok = True if dyn is None else has_sideslip_derivatives(dyn)
    warnings: list[str] = []
    if not lat_ok:
        msg = (
            "Lateral-directional sideslip derivatives (cy_beta, cn_beta, cl_beta) are zero; "
            "lateral modes (dutch_roll, spiral) refused."
        )
        if require_lateral:
            raise StabilityError(msg)
        warnings.append(msg)

    a_b = np.asarray(lin.A_body, dtype=np.float64)
    body_names = lin.state_names[3:]
    eigvals, r_vecs = np.linalg.eig(a_b)
    raw_list = _deduplicate_modes(eigvals, r_vecs)

    # First pass: compute physical parameters & preliminary axis grouping
    fwd_flight = lin.airspeed_m_s >= 3.0 and (
        dyn is None or isinstance(dyn, (FixedWingDynamics, VTOLDynamics))
    )
    entries: list[dict] = []
    for _, lam, p_norm in raw_list:
        sigma, wd = float(lam.real), float(lam.imag)
        wn = math.hypot(sigma, wd)
        zeta = -sigma / wn if wn > 1e-12 else 0.0
        tau = -1.0 / sigma if abs(sigma) > 1e-12 else math.inf
        period = (2.0 * math.pi / wd) if wd > 1e-9 else math.inf
        is_osc = wd > 1e-6

        p_lon = float(p_norm[0] + p_norm[2] + p_norm[4] + p_norm[7])  # u, w, dtheta, q
        # v, dphi, dpsi, p, r
        p_lat = float(p_norm[1] + p_norm[3] + p_norm[5] + p_norm[6] + p_norm[8])
        p_mot = float(np.sum(p_norm[9:])) if len(p_norm) > 9 else 0.0

        part_dict = {body_names[idx]: float(p_norm[idx]) for idx in range(len(body_names))}
        entries.append(
            {
                "lam": lam,
                "wn": wn,
                "zeta": zeta,
                "freq_hz": wn / (2.0 * math.pi),
                "tau": tau,
                "period": period,
                "is_osc": is_osc,
                "is_stable": bool(sigma <= 1e-7),
                "part": part_dict,
                "p_norm": p_norm,
                "p_lon": p_lon,
                "p_lat": p_lat,
                "p_mot": p_mot,
                "kind": "unclassified",
            }
        )

    # Tag actuator & heading integrator modes first
    unassigned: list[dict] = []
    for e in entries:
        pn = e["p_norm"]
        if len(pn) > 9 and e["p_mot"] > 0.45:
            e["kind"] = "actuator_lag"
        elif e["wn"] < 1e-5 and float(pn[5]) > 0.25:
            e["kind"] = "heading_integrator"
        else:
            unassigned.append(e)

    if fwd_flight:
        lon_osc = [e for e in unassigned if e["p_lon"] >= e["p_lat"] and e["is_osc"]]
        lon_real = [e for e in unassigned if e["p_lon"] >= e["p_lat"] and not e["is_osc"]]
        lat_all = [e for e in unassigned if e["p_lat"] > e["p_lon"]]

        lon_osc.sort(key=lambda item: item["wn"], reverse=True)
        if lon_osc:
            lon_osc[0]["kind"] = "short_period"
            for e in lon_osc[1:]:
                e["kind"] = "phugoid"
        for e in lon_real:
            e["kind"] = (
                "short_period" if (e["wn"] > 1.5 and not lon_osc) else "longitudinal_aperiodic"
            )

        if not lat_ok:
            for e in lat_all:
                e["kind"] = "unmodeled_lateral"
        else:
            lat_osc = [e for e in lat_all if e["is_osc"]]
            lat_real = [e for e in lat_all if not e["is_osc"]]
            for e in lat_osc:
                e["kind"] = "dutch_roll"
            # Roll subsidence = fastest negative roll-rate pole; spiral = slowest near-zero pole
            lat_real.sort(key=lambda item: float(item["lam"].real))
            if lat_real:
                # Pick highest roll-rate participation among fast stable poles for roll_subsidence
                roll_cand = max(
                    lat_real,
                    key=lambda item: float(item["p_norm"][6]) - 0.05 * float(item["lam"].real),
                )
                roll_cand["kind"] = "roll_subsidence"
                rem = [e for e in lat_real if e is not roll_cand]
                if rem:
                    spiral_cand = max(rem, key=lambda item: float(item["lam"].real))
                    spiral_cand["kind"] = "spiral"
                    for extra in rem:
                        if extra is not spiral_cand:
                            extra["kind"] = "lateral_aperiodic"
    else:
        for e in unassigned:
            pn = e["p_norm"]
            if e["wn"] < 1e-5:
                e["kind"] = "heading_integrator"
            elif float(pn[2]) > 0.35 and not e["is_osc"]:
                e["kind"] = "heave"
            elif float(pn[8]) > 0.35 and not e["is_osc"]:
                e["kind"] = "yaw_damping"
            elif e["p_lon"] >= e["p_lat"]:
                e["kind"] = "hover_longitudinal"
            else:
                e["kind"] = "hover_lateral"

    modes = tuple(
        ModeInfo(
            kind=e["kind"],
            eigval=e["lam"],
            omega_n=e["wn"],
            zeta=e["zeta"],
            freq_hz=e["freq_hz"],
            time_constant_s=e["tau"],
            period_s=e["period"],
            is_oscillatory=e["is_osc"],
            is_stable=e["is_stable"],
            participation=e["part"],
        )
        for e in sorted(entries, key=lambda item: (-item["wn"], item["kind"]))
    )
    dominant_stable = all(m.is_stable for m in modes)
    return ModalReport(
        modes=modes,
        lateral_observability_ok=lat_ok,
        warnings=tuple(warnings),
        dominant_stability=dominant_stable,
    )


# --- controllability, Bode, stability margins & LQR ------------------------------------------


@dataclass(frozen=True)
class ControllabilityResult:
    """Result of state-space controllability analysis."""

    rank: int
    state_dim: int
    is_controllable: bool
    pbh_min_singular_value: float
    kalman_min_singular_value: float


def check_controllability(
    a_mat: np.ndarray,
    b_mat: np.ndarray,
    *,
    rtol: float = 1e-7,
) -> ControllabilityResult:
    """Check Kalman rank (column-normalized) and PBH singular value controllability."""
    a = np.asarray(a_mat, dtype=np.float64)
    b = np.asarray(b_mat, dtype=np.float64)
    n = int(a.shape[0])
    blocks = [b]
    cur = b
    for _ in range(1, n):
        cur = a @ cur
        blocks.append(cur)
    ctrl_raw = np.hstack(blocks)

    # Normalize each non-zero column so high powers A^k do not bias SVD conditioning
    col_norms = np.linalg.norm(ctrl_raw, axis=0)
    keep = col_norms > 1e-14
    if not np.any(keep):
        return ControllabilityResult(0, n, False, 0.0, 0.0)
    ctrl_norm = ctrl_raw[:, keep] / col_norms[keep]
    sv = np.linalg.svd(ctrl_norm, compute_uv=False)
    thresh = rtol * max(float(sv[0]), 1.0)
    rank = int(np.sum(sv > thresh))

    # PBH test across all eigenvalues of A
    eigs = np.linalg.eigvals(a)
    pbh_svs = [
        float(
            np.linalg.svd(
                np.hstack([lam * np.eye(n, dtype=np.complex128) - a, b]), compute_uv=False
            )[-1]
        )
        for lam in eigs
    ]
    pbh_min = min(pbh_svs) if pbh_svs else 0.0
    kalman_min = float(sv[min(rank, len(sv)) - 1]) if rank > 0 else 0.0
    return ControllabilityResult(
        rank=rank,
        state_dim=n,
        is_controllable=(rank == n and pbh_min > 1e-8),
        pbh_min_singular_value=pbh_min,
        kalman_min_singular_value=kalman_min,
    )


@dataclass(frozen=True)
class BodeResponse:
    """MIMO/SISO Bode frequency response across angular frequencies ``omega`` (rad/s)."""

    omega: np.ndarray  # (W,)
    resp: np.ndarray  # (W, ny, nu) complex
    mag: np.ndarray  # (W, ny, nu)
    mag_db: np.ndarray  # (W, ny, nu)
    phase_deg: np.ndarray  # (W, ny, nu) unwrapped
    sigma_max: np.ndarray  # (W,)
    sigma_min: np.ndarray  # (W,)


@dataclass(frozen=True)
class SISOMargins:
    """Classical gain and phase margins for a SISO negative-feedback loop ``L(jw)``."""

    gain_margin: float
    gain_margin_db: float
    w_pc_rad_s: float
    phase_margin_deg: float
    w_gc_rad_s: float
    sensitivity_peak: float


@dataclass(frozen=True)
class LoopMargins:
    """Multi-loop state-feedback stability margins for ``L(jw) = K (jw I - A)^{-1} B``."""

    channel_margins: tuple[SISOMargins, ...]
    min_channel_gain_margin: float
    min_channel_phase_margin_deg: float
    mimo_sensitivity_peak: float
    disk_margin_phase_deg: float
    disk_margin_gain_ratio: float


def bode_response(
    a_mat: np.ndarray,
    b_mat: np.ndarray,
    c_mat: np.ndarray,
    d_mat: np.ndarray | None = None,
    *,
    omega: np.ndarray | None = None,
    w_min: float = 1e-2,
    w_max: float = 1e3,
    n_pts: int = 300,
) -> BodeResponse:
    """Evaluate ``G(jw) = C (jw I - A)^{-1} B + D`` across ``omega``."""
    a = np.asarray(a_mat, dtype=np.float64)
    b = np.asarray(b_mat, dtype=np.float64)
    c = np.asarray(c_mat, dtype=np.float64)
    n, nu = int(a.shape[0]), int(b.shape[1])
    ny = int(c.shape[0])
    d = (
        np.zeros((ny, nu), dtype=np.float64)
        if d_mat is None
        else np.asarray(d_mat, dtype=np.float64)
    )

    w_grid = (
        np.logspace(math.log10(w_min), math.log10(w_max), n_pts, dtype=np.float64)
        if omega is None
        else np.asarray(omega, dtype=np.float64)
    )
    eye_n = np.eye(n, dtype=np.complex128)
    resp = np.empty((len(w_grid), ny, nu), dtype=np.complex128)
    s_max = np.empty(len(w_grid), dtype=np.float64)
    s_min = np.empty(len(w_grid), dtype=np.float64)

    for k, wk in enumerate(w_grid):
        g_w = c @ np.linalg.solve(1j * float(wk) * eye_n - a, b) + d
        resp[k] = g_w
        sv = np.linalg.svd(g_w, compute_uv=False)
        s_max[k] = float(sv[0]) if len(sv) else 0.0
        s_min[k] = float(sv[-1]) if len(sv) else 0.0

    mag = np.abs(resp)
    mag_db = 20.0 * np.log10(np.maximum(mag, 1e-12))
    phase_deg = np.degrees(np.unwrap(np.angle(resp), axis=0))
    return BodeResponse(
        omega=w_grid,
        resp=resp,
        mag=mag,
        mag_db=mag_db,
        phase_deg=phase_deg,
        sigma_max=s_max,
        sigma_min=s_min,
    )


def siso_margins(omega: np.ndarray, resp_1d: np.ndarray) -> SISOMargins:
    """Compute classical gain/phase margins and sensitivity peak of SISO loop ``L(jw)``."""
    w = np.asarray(omega, dtype=np.float64)
    l_jw = np.asarray(resp_1d, dtype=np.complex128)
    mag = np.abs(l_jw)
    m_s = float(np.max(1.0 / np.maximum(np.abs(1.0 + l_jw), 1e-12)))

    # Gain crossovers: |L(jw)| = 1
    log_m = np.log10(np.maximum(mag, 1e-12))
    pms: list[tuple[float, float]] = []
    for k in range(len(w) - 1):
        m0, m1 = float(log_m[k]), float(log_m[k + 1])
        if (m0 >= 0.0 and m1 < 0.0) or (m0 <= 0.0 and m1 > 0.0) or m0 == 0.0:
            frac = 0.0 if abs(m1 - m0) < 1e-15 else -m0 / (m1 - m0)
            frac = min(max(frac, 0.0), 1.0)
            w_gc = float(w[k] * (w[k + 1] / w[k]) ** frac)
            l_gc = l_jw[k] * (1.0 - frac) + l_jw[k + 1] * frac
            # Signed phase margin in (-180, 180] via angle of -L(jw_gc)
            pm = math.degrees(math.atan2(-float(l_gc.imag), -float(l_gc.real)))
            pms.append((pm, w_gc))

    if pms:
        pm_min, w_gc_min = min(pms, key=lambda item: item[0])
    else:
        pm_min, w_gc_min = math.inf, math.nan

    # Phase crossovers: negative real axis crossing (imag changes sign with real < 0)
    gms: list[tuple[float, float]] = []
    for k in range(len(w) - 1):
        y0, y1 = float(l_jw[k].imag), float(l_jw[k + 1].imag)
        if (y0 * y1 <= 0.0) and (abs(y0) + abs(y1) > 1e-15):
            frac = abs(y0) / max(abs(y0 - y1), 1e-15)
            frac = min(max(frac, 0.0), 1.0)
            l_pc = l_jw[k] * (1.0 - frac) + l_jw[k + 1] * frac
            if l_pc.real < -1e-12:
                w_pc = float(w[k] * (w[k + 1] / w[k]) ** frac)
                gm = 1.0 / abs(float(l_pc.real))
                gms.append((gm, w_pc))

    if gms:
        gm_min, w_pc_min = min(gms, key=lambda item: item[0])
        gm_db = 20.0 * math.log10(max(gm_min, 1e-12))
    else:
        gm_min, gm_db, w_pc_min = math.inf, math.inf, math.nan

    return SISOMargins(
        gain_margin=gm_min,
        gain_margin_db=gm_db,
        w_pc_rad_s=w_pc_min,
        phase_margin_deg=pm_min,
        w_gc_rad_s=w_gc_min,
        sensitivity_peak=m_s,
    )


def loop_margins(
    a_mat: np.ndarray,
    b_mat: np.ndarray,
    k_gain: np.ndarray,
    *,
    w_min: float = 1e-2,
    w_max: float = 1e3,
    n_pts: int = 400,
) -> LoopMargins:
    """Compute MIMO sensitivity disk margin and loop-broken input-channel margins."""
    a = np.asarray(a_mat, dtype=np.float64)
    b = np.asarray(b_mat, dtype=np.float64)
    k_mat = np.asarray(k_gain, dtype=np.float64)
    nu = int(b.shape[1])

    # Full MIMO return ratio L(jw) = K (jw I - A)^{-1} B -> sensitivity (I + L)^{-1}
    bode_full = bode_response(a, b, k_mat, w_min=w_min, w_max=w_max, n_pts=n_pts)
    eye_u = np.eye(nu, dtype=np.complex128)
    ms_vals = [
        float(np.linalg.svd(np.linalg.inv(eye_u + g_w), compute_uv=False)[0])
        for g_w in bode_full.resp
    ]
    ms_peak = max(ms_vals) if ms_vals else math.inf
    arg = min(1.0, 1.0 / max(2.0 * ms_peak, 1e-9))
    disk_pm = 2.0 * math.degrees(math.asin(arg))
    disk_gm = 1.0 + 1.0 / max(ms_peak, 1e-9)

    # Single-loop-broken SISO margin at each input channel j (keeping remaining channels closed)
    ch_margins: list[SISOMargins] = []
    for j in range(nu):
        keep = [idx for idx in range(nu) if idx != j]
        a_other = a - b[:, keep] @ k_mat[keep, :] if keep else a
        bode_j = bode_response(
            a_other, b[:, [j]], k_mat[[j], :], omega=bode_full.omega
        )
        ch_margins.append(siso_margins(bode_j.omega, bode_j.resp[:, 0, 0]))

    min_gm = min(m.gain_margin for m in ch_margins) if ch_margins else math.inf
    min_pm = min(m.phase_margin_deg for m in ch_margins) if ch_margins else math.inf
    return LoopMargins(
        channel_margins=tuple(ch_margins),
        min_channel_gain_margin=min_gm,
        min_channel_phase_margin_deg=min_pm,
        mimo_sensitivity_peak=ms_peak,
        disk_margin_phase_deg=disk_pm,
        disk_margin_gain_ratio=disk_gm,
    )


@dataclass(frozen=True)
class LQRResult:
    """Continuous-time infinite-horizon LQR controller ``u = -K dx``."""

    K: np.ndarray
    P: np.ndarray
    closed_loop_eigs: np.ndarray
    is_stable: bool


def lqr_gain(
    a_mat: np.ndarray,
    b_mat: np.ndarray,
    q_mat: np.ndarray,
    r_mat: np.ndarray,
) -> LQRResult:
    """Compute optimal state-feedback gain ``K = R^{-1} B^T P`` via CARE."""
    a = np.asarray(a_mat, dtype=np.float64)
    b = np.asarray(b_mat, dtype=np.float64)
    q = np.asarray(q_mat, dtype=np.float64)
    r = np.asarray(r_mat, dtype=np.float64)

    n, m = int(b.shape[0]), int(b.shape[1])
    if a.shape != (n, n) or q.shape != (n, n) or r.shape != (m, m):
        raise StabilityError("incompatible (A, B, Q, R) matrix dimensions for LQR")
    r_sym = 0.5 * (r + r.T)
    q_sym = 0.5 * (q + q.T)
    if float(np.min(np.linalg.eigvalsh(r_sym))) <= 0.0:
        raise StabilityError("LQR weight matrix R must be strictly positive definite")
    if float(np.min(np.linalg.eigvalsh(q_sym))) < -1e-10:
        raise StabilityError("LQR weight matrix Q must be positive semidefinite")

    try:
        p_mat = solve_continuous_are(a, b, q_sym, r_sym)
        k_mat = np.linalg.solve(r_sym, b.T @ p_mat)
    except (LinAlgError, ValueError) as exc:
        raise StabilityError(f"CARE failed (system may not be stabilizable): {exc}") from exc

    a_cl = a - b @ k_mat
    eigs_cl = np.linalg.eigvals(a_cl)
    is_stable = bool(np.all(np.real(eigs_cl) < -1e-9))
    return LQRResult(K=k_mat, P=p_mat, closed_loop_eigs=eigs_cl, is_stable=is_stable)


# --- high-level model stability analysis & serialization (CLI / MATLAB / GUI) ----------------


@dataclass(frozen=True)
class StabilityAnalysis:
    """Complete trim, reduced linearization, modal analysis, and controllability bundle."""

    vehicle: str
    vehicle_type: str
    trim: TrimResult
    linear: LinearizedSystem
    modes: ModalReport
    controllability: ControllabilityResult


def _finite_or_none(val: float) -> float | None:
    return float(val) if math.isfinite(val) else None


def analyze_model_stability(
    model,
    *,
    airspeed: float | None = None,
    flight_path_angle_rad: float = 0.0,
    turn_rate_rad_s: float = 0.0,
    heading_rad: float = 0.0,
    wind_ned: np.ndarray | None = None,
    rho: float = RHO_SEA_LEVEL,
    v_ratio: float = 1.0,
    tilt_hint: float | None = None,
    mass_kg: float | None = None,
    require_lateral: bool = False,
    strict_trim: bool = False,
) -> StabilityAnalysis:
    """Run trim, 3-parameter attitude-error linearization, modal analysis, and controllability
    on a ``ModelFile``."""
    from .dynamics import dynamics_from_model

    dyn = dynamics_from_model(model, mass_kg=mass_kg)
    if airspeed is None:
        if isinstance(dyn, FixedWingDynamics):
            v_trim = model.geometry.get("airspd_trim_m_s")
            airspeed = float(v_trim) if v_trim is not None else 16.0
        else:
            airspeed = 0.0

    trim = solve_trim(
        dyn,
        airspeed=float(airspeed),
        flight_path_angle_rad=float(flight_path_angle_rad),
        turn_rate_rad_s=float(turn_rate_rad_s),
        heading_rad=float(heading_rad),
        wind_ned=wind_ned,
        rho=float(rho),
        v_ratio=float(v_ratio),
        tilt_hint=tilt_hint,
        strict=strict_trim,
    )
    lin = linearize_reduced(
        dyn,
        trim.x,
        trim.u,
        wind_ned=wind_ned,
        rho=float(rho),
        v_ratio=float(v_ratio),
    )
    modes = analyze_modes(lin, dyn=dyn, require_lateral=require_lateral)
    ctrl = check_controllability(lin.A_core, lin.B_core)
    return StabilityAnalysis(
        vehicle=str(model.vehicle),
        vehicle_type=str(model.type),
        trim=trim,
        linear=lin,
        modes=modes,
        controllability=ctrl,
    )


def stability_to_dict(analysis: StabilityAnalysis) -> dict:
    """Convert a ``StabilityAnalysis`` into a JSON-serializable dictionary."""
    t = analysis.trim
    lin = analysis.linear
    mr = analysis.modes
    ctrl = analysis.controllability
    return {
        "format": "spectra-flight-stability",
        "version": 1,
        "vehicle": analysis.vehicle,
        "type": analysis.vehicle_type,
        "regime": t.regime,
        "converged": bool(t.converged),
        "residual_norm": float(t.residual_norm),
        "trim": {
            "airspeed_m_s": float(t.airspeed_m_s),
            "flight_path_angle_rad": float(t.flight_path_angle_rad),
            "turn_rate_rad_s": float(t.turn_rate_rad_s),
            "phi_rad": float(t.phi_rad),
            "theta_rad": float(t.theta_rad),
            "psi_rad": float(t.psi_rad),
            "x_trim": [float(v) for v in t.x],
            "u_trim": [float(v) for v in t.u],
        },
        "linear": {
            "state_names": list(lin.state_names),
            "input_names": list(lin.input_names),
            "A": [[float(v) for v in row] for row in lin.A],
            "B": [[float(v) for v in row] for row in lin.B],
            "A_body": [[float(v) for v in row] for row in lin.A_body],
            "B_body": [[float(v) for v in row] for row in lin.B_body],
            "A_core": [[float(v) for v in row] for row in lin.A_core],
            "B_core": [[float(v) for v in row] for row in lin.B_core],
        },
        "modes": [
            {
                "kind": m.kind,
                "real": float(m.eigval.real),
                "imag": float(m.eigval.imag),
                "omega_n_rad_s": float(m.omega_n),
                "zeta": float(m.zeta),
                "freq_hz": float(m.freq_hz),
                "time_constant_s": _finite_or_none(m.time_constant_s),
                "period_s": _finite_or_none(m.period_s),
                "is_oscillatory": bool(m.is_oscillatory),
                "is_stable": bool(m.is_stable),
                "participation": {k: float(v) for k, v in m.participation.items()},
            }
            for m in mr.modes
        ],
        "lateral_observability_ok": bool(mr.lateral_observability_ok),
        "dominant_stability": bool(mr.dominant_stability),
        "warnings": list(mr.warnings),
        "controllability": {
            "rank": int(ctrl.rank),
            "state_dim": int(ctrl.state_dim),
            "is_controllable": bool(ctrl.is_controllable),
            "pbh_min_singular_value": float(ctrl.pbh_min_singular_value),
            "kalman_min_singular_value": float(ctrl.kalman_min_singular_value),
        },
    }
