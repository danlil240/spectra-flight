"""Synthetic PX4 VTOL ULog builder covering standard (quadplane), tiltrotor, and tailsitter.

Constructs physically consistent hover (multicopter), front/back transition, and cruise
(fixed-wing) segments with known MC drag coefficients, known FW parabolic drag polar, TECS,
servos, and exact PX4 tailsitter 90-degree body-frame rotation in cruise.
"""

from __future__ import annotations

import math

import numpy as np

from spectra_flight.engine.signals import FlightLog
from tests.synth_fw import _euler_to_quat, _second_order_response

G = 9.80665
RHO_SEA_LEVEL = 1.225
_INV_SQRT2 = math.sqrt(0.5)

_NAV_ALTCTL = 1
_NAV_POSCTL = 2
_NAV_AUTO_MISSION = 3
_NAV_AUTO_LAND = 18
_NAV_AUTO_VTOL_TAKEOFF = 22

_VTOL_TO_FW = 1
_VTOL_TO_MC = 2
_VTOL_MC = 3
_VTOL_FW = 4


def _quat_fw_to_mc(q_fw: np.ndarray) -> np.ndarray:
    """Inverse of quat_mc_to_fw: q_mc = q_fw (x) q_y(-pi/2)."""
    w, x, y, z = np.asarray(q_fw, dtype=np.float64)
    # q_y(-pi/2) = [c, 0, -c, 0]
    return np.stack([
        _INV_SQRT2 * (w + y),
        _INV_SQRT2 * (x + z),
        _INV_SQRT2 * (y - w),
        _INV_SQRT2 * (z - x),
    ], axis=0)


def _vec_fw_to_mc(
    vx: np.ndarray, vy: np.ndarray, vz: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Inverse of vec_mc_to_fw: v_mc = R_y(+pi/2) v_fw = (v_z, v_y, -v_x)."""
    return vz, vy, -vx


def vtol_flight_log(
    *,
    vtol_type: str = "standard",
    duration_s: float = 150.0,
    mass_kg: float = 3.0,
    wing_area_m2: float = 0.50,
    wing_span_m: float = 2.00,
    cd0: float = 0.032,
    oswald_e: float = 0.78,
    bcoef_x: float = 25.0,
    bcoef_y: float = 20.0,
    mcoef: float = 0.18,
    hover_only: bool = False,
    use_vtol_status_topic: bool = True,
    include_glides: bool = True,
    glide_speeds: tuple[float, ...] = (14.0, 17.0, 21.0, 25.0),
    front_alt_loss_m: float = 1.5,
    back_alt_excursion_m: float = 2.0,
    aborted_transition: bool = False,
    low_handoff_airspeed: bool = False,
    transition_crash: bool = False,
    cruise_stall_at_s: float = 0.0,
    hover_motor_fail_at_s: float = 0.0,
    end_in_air: bool = False,
    seed: int = 0,
) -> FlightLog:
    """Build an in-memory PX4 v1.15 VTOL FlightLog with exact hover, transition, and cruise data."""
    assert vtol_type in ("standard", "tiltrotor", "tailsitter")
    rng = np.random.default_rng(seed)
    ar = (wing_span_m ** 2) / wing_area_m2
    k_ind = 1.0 / (math.pi * oswald_e * ar)
    weight = mass_kg * G

    fs = 100.0
    dt = 1.0 / fs
    n = int(duration_s * fs) + 1
    t = np.linspace(0.0, duration_s, n)
    t10 = np.linspace(0.0, duration_s, int(duration_s * 10) + 1)

    # Phase timing
    t_arm = 2.0
    t_takeoff = 4.0
    t_f_start = 46.0
    t_f_end = 52.0
    t_b_start = 118.0
    t_b_end = 124.0
    t_land = 144.0
    t_disarm = 146.0

    # Arming / landing
    if end_in_air:
        armed10 = np.where(t10 >= t_arm, 2, 1).astype(np.uint8)
        landed10 = np.where(t10 >= t_takeoff, 0, 1).astype(np.uint8)
    else:
        armed10 = np.where((t10 >= t_arm) & (t10 < t_disarm), 2, 1).astype(np.uint8)
        landed10 = np.where((t10 >= t_takeoff) & (t10 < t_land), 0, 1).astype(np.uint8)

    # VTOL state on 100 Hz and 10 Hz clocks
    def _state_at(ts: np.ndarray) -> np.ndarray:
        st = np.full(len(ts), _VTOL_MC, dtype=np.uint8)
        if hover_only:
            return st
        if aborted_transition:
            st[(ts >= t_f_start) & (ts < t_f_end)] = _VTOL_TO_FW
            # Aborts directly back to hover (MC) instead of entering FW
            return st
        st[(ts >= t_f_start) & (ts < t_f_end)] = _VTOL_TO_FW
        st[(ts >= t_f_end) & (ts < t_b_start)] = _VTOL_FW
        st[(ts >= t_b_start) & (ts < t_b_end)] = _VTOL_TO_MC
        return st

    vtol_st = _state_at(t)
    vtol_st10 = _state_at(t10)

    is_mc = vtol_st == _VTOL_MC
    is_to_fw = vtol_st == _VTOL_TO_FW
    is_fw = vtol_st == _VTOL_FW
    is_to_mc = vtol_st == _VTOL_TO_MC

    # Nav state
    nav10 = np.full(len(t10), _NAV_POSCTL, dtype=np.uint8)
    nav10[t10 < 10.0] = _NAV_AUTO_VTOL_TAKEOFF
    if not hover_only and not aborted_transition:
        nav10[(t10 >= t_f_start) & (t10 < t_b_end)] = _NAV_AUTO_MISSION
        if include_glides:
            nav10[(t10 >= 74.0) & (t10 < 114.0)] = _NAV_ALTCTL
    if not end_in_air:
        nav10[t10 >= 136.0] = _NAV_AUTO_LAND

    # Kinematics in NED
    vx = np.zeros(n)
    vy = np.zeros(n)
    vz = np.zeros(n)
    alt = np.zeros(n)
    v_tas = np.zeros(n)

    # Hover 1 (4..46 s): climb to 80 m then fly 4-heading legs for hover MC drag identification
    m_climb = (t >= t_takeoff) & (t < 14.0)
    alt[m_climb] = 80.0 * (t[m_climb] - t_takeoff) / 10.0
    vz[m_climb] = -8.0
    m_h1 = (t >= 14.0) & (t < t_f_start)
    alt[m_h1] = 80.0
    # 4 legs (8 s each): North, East, South, West with varying speeds (up to 7 m/s)
    yaw_cmd = np.zeros(n)
    for leg_i, (a, b, hdg, spd) in enumerate((
        (14.0, 22.0, 0.0, 6.5),
        (22.0, 30.0, math.pi / 2, 7.0),
        (30.0, 38.0, math.pi, 6.0),
        (38.0, 46.0, -math.pi / 2, 5.5),
    )):
        ml = (t >= a) & (t < b)
        u_leg = (t[ml] - a) / (b - a)
        env = np.sin(math.pi * u_leg) ** 2
        yaw_cmd[ml] = hdg
        vx[ml] = spd * env * math.cos(hdg)
        vy[ml] = spd * env * math.sin(hdg)
        # Also inject sideways component on alternating legs for body-y excitation
        if leg_i % 2 == 1:
            vx[ml] += 3.5 * env * (-math.sin(hdg))
            vy[ml] += 3.5 * env * math.cos(hdg)
    v_tas[m_h1] = np.hypot(vx[m_h1], vy[m_h1])

    # Default post-46s if hover_only or aborted
    if hover_only or aborted_transition:
        m_rest = (t >= t_f_start) & (t < t_land)
        alt[m_rest] = 80.0
        if aborted_transition:
            mf = is_to_fw
            u = (t[mf] - t_f_start) / (t_f_end - t_f_start)
            v_tas[mf] = 9.0 * u
            vx[mf] = v_tas[mf]
            alt[mf] = 80.0 - front_alt_loss_m * np.sin(math.pi * u)
    else:
        # Front transition (46..52 s)
        u_f = (t[is_to_fw] - t_f_start) / (t_f_end - t_f_start)
        v_end_f = 9.0 if (low_handoff_airspeed or transition_crash) else 18.0
        v_tas[is_to_fw] = 2.0 + (v_end_f - 2.0) * u_f
        vx[is_to_fw] = v_tas[is_to_fw]
        loss_amp = 14.0 if transition_crash else front_alt_loss_m
        alt[is_to_fw] = 80.0 - loss_amp * np.sin(math.pi * u_f)
        vz[is_to_fw] = -np.gradient(alt[is_to_fw], dt)

        # Cruise (52..118 s)
        alt[is_fw] = 120.0
        v_tas[is_fw] = 18.0
        vx[is_fw] = 18.0
        # Gentle climb from 80 -> 120 m at start of cruise (52..62 s)
        m_cclimb = (t >= t_f_end) & (t < 62.0)
        u_cc = (t[m_cclimb] - t_f_end) / 10.0
        alt[m_cclimb] = 80.0 + 40.0 * u_cc
        vz[m_cclimb] = -4.0

        # Glides during cruise (74..114 s): 4 x 10 s glides obeying exact parabolic polar
        glide_mask = np.zeros(n, dtype=bool)
        if include_glides:
            cur_alt = 120.0
            for idx, vg in enumerate(glide_speeds):
                g0 = 74.0 + idx * 10.0
                g1 = g0 + 10.0
                mg = (t >= g0) & (t < g1)
                glide_mask |= mg
                qbar = 0.5 * RHO_SEA_LEVEL * vg * vg
                cl = weight / (qbar * wing_area_m2)
                cd = cd0 + k_ind * cl * cl
                sink = vg * (cd / cl)
                v_tas[mg] = vg
                vx[mg] = vg
                vz[mg] = sink
                alt[mg] = cur_alt - sink * (t[mg] - g0)
                cur_alt = float(alt[mg][-1]) if np.any(mg) else cur_alt
            m_rec = (t >= 74.0 + len(glide_speeds) * 10.0) & is_fw
            if np.any(m_rec):
                alt[m_rec] = max(cur_alt, 60.0)

        # Low handoff airspeed dip into early cruise
        if low_handoff_airspeed:
            m_lo = (t >= t_f_end) & (t < t_f_end + 3.0)
            v_tas[m_lo] = 9.0
            vx[m_lo] = 9.0

        # Cruise stall fault
        if cruise_stall_at_s > 0.0:
            m_st = (t >= cruise_stall_at_s) & (t < cruise_stall_at_s + 5.0)
            v_tas[m_st] = 6.0
            vx[m_st] = 6.0
            vz[m_st] = 7.0

        # Back transition (118..124 s)
        u_b = (t[is_to_mc] - t_b_start) / (t_b_end - t_b_start)
        v_tas[is_to_mc] = 18.0 * (1.0 - u_b)
        vx[is_to_mc] = v_tas[is_to_mc]
        a_b0 = float(alt[is_fw][-1]) if np.any(is_fw) else 80.0
        alt[is_to_mc] = a_b0 + back_alt_excursion_m * np.sin(math.pi * u_b)
        vz[is_to_mc] = -np.gradient(alt[is_to_mc], dt)

        # Hover 2 (124..144 s)
        m_h2 = (t >= t_b_end) & (t < t_land)
        alt[m_h2] = a_b0 * np.clip(1.0 - (t[m_h2] - 134.0) / 10.0, 0.0, 1.0)
        vz[m_h2] = np.where(t[m_h2] >= 134.0, a_b0 / 10.0, 0.0)

    if end_in_air:
        alt[t >= t_land] = 40.0
    else:
        alt[t >= t_land] = 0.0

    # Integrate horizontal position from velocity
    pos_x = np.cumsum(vx) * dt
    pos_y = np.cumsum(vy) * dt
    pos_z = -alt

    # Rate & attitude setpoints + responses (in active control frame: MC in hover, FW in cruise)
    r_sp = np.zeros(n)
    p_sp = np.zeros(n)
    y_sp = np.zeros(n)
    # Hover doublets (16..42 s)
    for t_step in (17.0, 24.0, 32.0):
        r_sp[(t >= t_step) & (t < t_step + 0.6)] = 0.45
        r_sp[(t >= t_step + 0.6) & (t < t_step + 1.2)] = -0.45
        p_sp[(t >= t_step + 1.5) & (t < t_step + 2.1)] = 0.40
        p_sp[(t >= t_step + 2.1) & (t < t_step + 2.7)] = -0.40
        y_sp[(t >= t_step + 3.0) & (t < t_step + 3.6)] = 0.35
    # Cruise doublets (54..72 s)
    if not hover_only and not aborted_transition:
        for t_step in (55.0, 62.0, 68.0):
            r_sp[(t >= t_step) & (t < t_step + 0.6)] = 0.40
            r_sp[(t >= t_step + 0.6) & (t < t_step + 1.2)] = -0.40
            p_sp[(t >= t_step + 1.5) & (t < t_step + 2.1)] = 0.30
            p_sp[(t >= t_step + 2.1) & (t < t_step + 2.7)] = -0.30
            y_sp[(t >= t_step + 3.0) & (t < t_step + 3.6)] = 0.20

    r_meas = _second_order_response(r_sp, dt, wn=18.0, zeta=0.72, delay_s=0.02)
    p_meas = _second_order_response(p_sp, dt, wn=18.0, zeta=0.72, delay_s=0.02)
    y_meas = _second_order_response(y_sp, dt, wn=12.0, zeta=0.80, delay_s=0.03)
    r_meas += rng.normal(0.0, 0.008, n)
    p_meas += rng.normal(0.0, 0.008, n)
    y_meas += rng.normal(0.0, 0.008, n)

    # Attitude (active-frame roll, pitch, yaw)
    roll = np.zeros(n)
    pitch = np.zeros(n)
    yaw = yaw_cmd.copy()
    roll_sp = np.zeros(n)
    pitch_sp = np.zeros(n)
    yaw_sp = yaw_cmd.copy()

    # Small banking during cruise (outside glides so glides stay straight)
    if not hover_only and not aborted_transition:
        m_bank = (t >= 54.0) & (t < 72.0)
        roll_sp[m_bank] = np.radians(12.0) * np.sin(2.0 * math.pi * 0.12 * (t[m_bank] - 54.0))
        roll[m_bank] = _second_order_response(roll_sp[m_bank], dt, wn=8.0, zeta=0.8, delay_s=0.04)
        pitch_sp[is_fw] = np.radians(3.0)
        pitch[is_fw] = np.radians(3.0) + rng.normal(0.0, 0.004, int(np.sum(is_fw)))

    # Specific force in active frame:
    # In hover, exact EKF2 drag law: f_bx = -(0.5*rho/bcoef_x)*|u|*u - mcoef*u, f_by = ...
    f_x = np.zeros(n)
    f_y = np.zeros(n)
    f_z = np.full(n, -G)
    # Rotate NED velocity into hover body frame using yaw_cmd (small tilt approximation)
    cy_h, sy_h = np.cos(yaw_cmd), np.sin(yaw_cmd)
    v_bx = cy_h * vx + sy_h * vy
    v_by = -sy_h * vx + cy_h * vy
    vbx_mc, vby_mc = v_bx[is_mc], v_by[is_mc]
    f_x[is_mc] = -(0.5 * RHO_SEA_LEVEL / bcoef_x) * np.abs(vbx_mc) * vbx_mc - mcoef * vbx_mc
    f_y[is_mc] = -(0.5 * RHO_SEA_LEVEL / bcoef_y) * np.abs(vby_mc) * vby_mc - mcoef * vby_mc
    # Tilt in hover matches drag (a = f_x -> pitch ≈ atan(-f_x / g))
    pitch[is_mc] = np.arctan2(f_x[is_mc], G)
    roll[is_mc] = np.arctan2(-f_y[is_mc], G)
    pitch_sp[is_mc] = pitch[is_mc]
    roll_sp[is_mc] = roll[is_mc]

    # Build active-frame quaternions
    q = _euler_to_quat(roll, pitch, yaw)
    q_sp = _euler_to_quat(roll_sp, pitch_sp, yaw_sp)

    # Tailsitter: rotate cruise samples into PX4's MC (hover) logged frame, and sweep pitch
    # 0 -> -90 deg during transitions.
    r_log, p_log, y_log = r_meas.copy(), p_meas.copy(), y_meas.copy()
    rsp_log, psp_log, ysp_log = r_sp.copy(), p_sp.copy(), y_sp.copy()
    fx_log, fy_log, fz_log = f_x.copy(), f_y.copy(), f_z.copy()
    if vtol_type == "tailsitter":
        if np.any(is_fw):
            q[:, is_fw] = _quat_fw_to_mc(q[:, is_fw])
            q_sp[:, is_fw] = _quat_fw_to_mc(q_sp[:, is_fw])
            r_log[is_fw], p_log[is_fw], y_log[is_fw] = _vec_fw_to_mc(
                r_meas[is_fw], p_meas[is_fw], y_meas[is_fw]
            )
            rsp_log[is_fw], psp_log[is_fw], ysp_log[is_fw] = _vec_fw_to_mc(
                r_sp[is_fw], p_sp[is_fw], y_sp[is_fw]
            )
            fx_log[is_fw], fy_log[is_fw], fz_log[is_fw] = _vec_fw_to_mc(
                f_x[is_fw], f_y[is_fw], f_z[is_fw]
            )
        if np.any(is_to_fw):
            u = (t[is_to_fw] - t_f_start) / (t_f_end - t_f_start)
            p_sw = -0.5 * math.pi * u
            q[:, is_to_fw] = _euler_to_quat(np.zeros_like(u), p_sw, np.zeros_like(u))
            q_sp[:, is_to_fw] = q[:, is_to_fw]
        if np.any(is_to_mc):
            u = (t[is_to_mc] - t_b_start) / (t_b_end - t_b_start)
            p_sw = -0.5 * math.pi * (1.0 - u)
            q[:, is_to_mc] = _euler_to_quat(np.zeros_like(u), p_sw, np.zeros_like(u))
            q_sp[:, is_to_mc] = q[:, is_to_mc]

    # Actuators: motors and servos
    motors = {f"control[{i}]": np.full(n, np.nan, dtype=np.float64) for i in range(12)}
    glide_m = np.zeros(n, dtype=bool)
    if not hover_only and not aborted_transition and include_glides:
        glide_m = (t >= 74.0) & (t < 74.0 + len(glide_speeds) * 10.0) & is_fw

    in_air_m = (t >= t_takeoff) & (t < (duration_s + 1.0 if end_in_air else t_land))
    if vtol_type == "standard":
        # 4 lift motors (0..3) + 1 forward pusher (4)
        for i in range(4):
            m_arr = np.zeros(n)
            m_arr[is_mc & in_air_m] = 0.55 + rng.normal(0.0, 0.02, int(np.sum(is_mc & in_air_m)))
            m_arr[is_to_fw] = 0.55 * (1.0 - (t[is_to_fw] - t_f_start) / (t_f_end - t_f_start))
            m_arr[is_to_mc] = 0.55 * ((t[is_to_mc] - t_b_start) / (t_b_end - t_b_start))
            motors[f"control[{i}]"] = np.clip(m_arr, 0.0, 1.0)
        pusher = np.zeros(n)
        pusher[is_to_fw] = 0.80
        pusher[is_fw & (~glide_m)] = 0.55
        pusher[glide_m] = 0.0
        motors["control[4]"] = pusher
    else:
        # Tiltrotor (4 tilting rotors) or tailsitter (4 fixed rotors)
        for i in range(4):
            m_arr = np.zeros(n)
            m_arr[is_mc & in_air_m] = 0.55 + rng.normal(0.0, 0.02, int(np.sum(is_mc & in_air_m)))
            m_arr[is_to_fw] = 0.70
            m_arr[is_fw & (~glide_m)] = 0.45
            m_arr[glide_m] = 0.0
            m_arr[is_to_mc] = 0.50
            motors[f"control[{i}]"] = np.clip(m_arr, 0.0, 1.0)

    # Control surfaces (servos 0..3) active in cruise
    servos = {f"control[{i}]": np.full(n, np.nan, dtype=np.float64) for i in range(8)}
    for i in range(4):
        s_arr = np.zeros(n)
        s_arr[is_fw] = 0.12 * np.sin(2.0 * math.pi * 0.25 * t[is_fw] + i)
        servos[f"control[{i}]"] = s_arr

    # Failure detector & VTOL failure flags
    fd10 = np.zeros(len(t10), dtype=np.uint16)
    fw_fail10 = np.zeros(len(t10), dtype=np.uint8)
    failsafe10 = np.zeros(len(t10), dtype=np.uint8)
    if aborted_transition:
        fw_fail10[t10 >= t_f_end - 0.5] = 1
    if transition_crash:
        fw_fail10[t10 >= t_f_start + 3.0] = 1
        fd10[t10 >= t_f_start + 4.0] = 1  # roll failure
    if cruise_stall_at_s > 0.0:
        fd10[t10 >= cruise_stall_at_s + 1.2] = 3  # roll | pitch failure
    if hover_motor_fail_at_s > 0.0:
        m_fail = t >= hover_motor_fail_at_s
        motors["control[0]"][m_fail] = 0.0
        motors["control[1]"][m_fail] = 0.99
        fd10[t10 >= hover_motor_fail_at_s + 0.8] = 1 | 128

    # Unallocated torque & rate integrators
    unalloc = {f"unallocated_torque[{i}]": np.zeros(n) for i in range(3)}
    if hover_motor_fail_at_s > 0.0:
        unalloc["unallocated_torque[0]"][t >= hover_motor_fail_at_s] = 0.45
    rate_integ = {
        "rollspeed_integ": np.full(n, 0.02),
        "pitchspeed_integ": np.full(n, 0.02),
        "yawspeed_integ": np.full(n, 0.01),
    }

    # TECS (10 Hz)
    v_tas10 = np.interp(t10, t, v_tas)
    alt10 = np.interp(t10, t, alt)
    hdot10 = np.interp(t10, t, -vz)
    tecs_sp_v = np.where(vtol_st10 == _VTOL_FW, v_tas10 + 0.3, np.nan)
    tecs_sp_alt = np.where(vtol_st10 == _VTOL_FW, alt10 + 0.5, np.nan)
    tecs_sp_hr = np.where(vtol_st10 == _VTOL_FW, hdot10 + 0.1, np.nan)

    # Local position setpoints (active in hover)
    pos_sp_x = np.where(is_mc, pos_x + 0.05, np.nan)
    pos_sp_y = np.where(is_mc, pos_y - 0.05, np.nan)
    pos_sp_z = np.where(is_mc, pos_z + 0.04, np.nan)
    vel_sp_x = np.where(is_mc, vx + 0.05, np.nan)
    vel_sp_y = np.where(is_mc, vy - 0.05, np.nan)
    vel_sp_z = np.where(is_mc, vz + 0.04, np.nan)

    # PX4 vehicle_type switches 1 (MC) <-> 2 (FW)
    vtype10 = np.where(vtol_st10 == _VTOL_FW, 2, 1).astype(np.uint8)
    in_tr10 = np.isin(vtol_st10, [_VTOL_TO_FW, _VTOL_TO_MC]).astype(np.uint8)
    to_fw10 = (vtol_st10 == _VTOL_TO_FW).astype(np.uint8)

    topics: dict[tuple[str, int], dict[str, np.ndarray]] = {
        ("vehicle_status", 0): {
            "timestamp": t10,
            "arming_state": armed10,
            "nav_state": nav10,
            "nav_state_user_intention": nav10.copy(),
            "vehicle_type": vtype10,
            "is_vtol": np.ones(len(t10), dtype=np.uint8),
            "is_vtol_tailsitter": np.full(
                len(t10), 1 if vtol_type == "tailsitter" else 0, dtype=np.uint8
            ),
            "in_transition_mode": in_tr10,
            "in_transition_to_fw": to_fw10,
            "failsafe": failsafe10,
            "failure_detector_status": fd10,
        },
        ("vehicle_land_detected", 0): {"timestamp": t10, "landed": landed10},
        ("vehicle_attitude", 0): {
            "timestamp": t, "q[0]": q[0], "q[1]": q[1], "q[2]": q[2], "q[3]": q[3],
        },
        ("vehicle_attitude_setpoint", 0): {
            "timestamp": t,
            "q_d[0]": q_sp[0], "q_d[1]": q_sp[1], "q_d[2]": q_sp[2], "q_d[3]": q_sp[3],
        },
        ("vehicle_angular_velocity", 0): {
            "timestamp": t, "xyz[0]": r_log, "xyz[1]": p_log, "xyz[2]": y_log,
        },
        ("vehicle_rates_setpoint", 0): {
            "timestamp": t, "roll": rsp_log, "pitch": psp_log, "yaw": ysp_log,
        },
        ("vehicle_acceleration", 0): {
            "timestamp": t, "xyz[0]": fx_log, "xyz[1]": fy_log, "xyz[2]": fz_log,
        },
        ("vehicle_local_position", 0): {
            "timestamp": t,
            "x": pos_x, "y": pos_y, "z": pos_z,
            "vx": vx, "vy": vy, "vz": vz,
            "ax": np.gradient(vx, dt), "ay": np.gradient(vy, dt),
            "xy_valid": np.ones(n, dtype=np.uint8),
            "z_valid": np.ones(n, dtype=np.uint8),
        },
        ("vehicle_local_position_setpoint", 0): {
            "timestamp": t,
            "x": pos_sp_x, "y": pos_sp_y, "z": pos_sp_z,
            "vx": vel_sp_x, "vy": vel_sp_y, "vz": vel_sp_z,
        },
        ("airspeed_validated", 0): {
            "timestamp": t,
            "true_airspeed_m_s": v_tas,
            "indicated_airspeed_m_s": v_tas,
            "calibrated_airspeed_m_s": v_tas,
            "airspeed_source": np.ones(n, dtype=np.int8),
        },
        ("vehicle_air_data", 0): {
            "timestamp": t10, "rho": np.full(len(t10), RHO_SEA_LEVEL),
        },
        ("tecs_status", 0): {
            "timestamp": t10,
            "altitude_sp": tecs_sp_alt,
            "altitude_filtered": alt10,
            "height_rate_setpoint": tecs_sp_hr,
            "height_rate": hdot10,
            "true_airspeed_sp": tecs_sp_v,
            "true_airspeed_filtered": v_tas10,
            "throttle_integ": np.full(len(t10), 0.1),
            "pitch_integ": np.full(len(t10), 0.05),
        },
        ("actuator_motors", 0): {"timestamp": t, **motors},
        ("actuator_servos", 0): {"timestamp": t, **servos},
        ("control_allocator_status", 0): {"timestamp": t, **unalloc},
        ("rate_ctrl_status", 0): {"timestamp": t, **rate_integ},
        ("battery_status", 0): {
            "timestamp": t10,
            "voltage_v": np.linspace(24.8, 22.8, len(t10)),
            "current_a": np.full(len(t10), 15.0),
            "remaining": np.linspace(1.0, 0.65, len(t10)),
            "discharged_mah": np.linspace(0.0, 1200.0, len(t10)),
        },
        ("vehicle_imu_status", 0): {
            "timestamp": t10,
            "accel_vibration_metric": np.full(len(t10), 5.0),
            "accel_clipping[0]": np.zeros(len(t10), dtype=np.uint32),
            "accel_clipping[1]": np.zeros(len(t10), dtype=np.uint32),
            "accel_clipping[2]": np.zeros(len(t10), dtype=np.uint32),
        },
        ("vehicle_gps_position", 0): {
            "timestamp": t10,
            "fix_type": np.full(len(t10), 3, dtype=np.uint8),
            "satellites_used": np.full(len(t10), 12, dtype=np.uint8),
            "eph": np.full(len(t10), 0.8),
        },
    }

    if use_vtol_status_topic:
        topics[("vtol_vehicle_status", 0)] = {
            "timestamp": t10,
            "vehicle_vtol_state": vtol_st10,
            "fixed_wing_system_failure": fw_fail10,
        }

    if vtol_type == "tiltrotor":
        tilt = np.zeros(len(t10))
        if not hover_only:
            m_tf = vtol_st10 == _VTOL_TO_FW
            if np.any(m_tf):
                tilt[m_tf] = (t10[m_tf] - t_f_start) / (t_f_end - t_f_start)
            tilt[vtol_st10 == _VTOL_FW] = 1.0
            m_tb = vtol_st10 == _VTOL_TO_MC
            if np.any(m_tb):
                tilt[m_tb] = 1.0 - (t10[m_tb] - t_b_start) / (t_b_end - t_b_start)
        topics[("tiltrotor_extra_controls", 0)] = {
            "timestamp": t10,
            "collective_tilt_normalized_setpoint": np.clip(tilt, 0.0, 1.0),
        }

    ca_airframe = {"standard": 2.0, "tiltrotor": 3.0, "tailsitter": 4.0}[vtol_type]
    vt_type = {"tailsitter": 0.0, "tiltrotor": 1.0, "standard": 2.0}[vtol_type]
    autostart = {"standard": 13000.0, "tiltrotor": 13005.0, "tailsitter": 13003.0}[vtol_type]
    params: dict[str, float] = {
        "SYS_AUTOSTART": autostart,
        "CA_AIRFRAME": ca_airframe,
        "VT_TYPE": vt_type,
        "VT_ARSP_TRANS": 14.0,
        "CA_ROTOR_COUNT": 5.0 if vtol_type == "standard" else 4.0,
        "MC_RR_INT_LIM": 0.3,
        "MC_PR_INT_LIM": 0.3,
        "MC_YR_INT_LIM": 0.3,
        "FW_RR_IMAX": 0.2,
        "FW_PR_IMAX": 0.4,
        "FW_YR_IMAX": 0.2,
        "MPC_XY_VEL_MAX": 12.0,
        "MPC_TILTMAX_AIR": 45.0,
        "MPC_MAN_TILT_MAX": 35.0,
        "MPC_Z_VEL_MAX_UP": 10.0,
        "MPC_Z_VEL_MAX_DN": 4.0,
        "MPC_ACC_HOR_MAX": 5.0,
        "FW_R_LIM": 50.0,
        "FW_P_LIM_MAX": 30.0,
        "FW_P_LIM_MIN": -30.0,
        "FW_AIRSPD_MAX": 28.0,
        "FW_AIRSPD_MIN": 12.0,
        "FW_AIRSPD_STALL": 10.0,
        "FW_T_CLMB_MAX": 8.0,
        "FW_T_SINK_MAX": 8.0,
    }
    for i, (px, py) in enumerate(((0.3, 0.3), (-0.3, -0.3), (0.3, -0.3), (-0.3, 0.3))):
        params[f"CA_ROTOR{i}_PX"] = px
        params[f"CA_ROTOR{i}_PY"] = py
        params[f"CA_ROTOR{i}_PZ"] = 0.0
        params[f"CA_ROTOR{i}_AX"] = 0.0
        params[f"CA_ROTOR{i}_AZ"] = -1.0
    if vtol_type == "standard":
        params["CA_ROTOR4_PX"] = -0.5
        params["CA_ROTOR4_PY"] = 0.0
        params["CA_ROTOR4_PZ"] = 0.0
        params["CA_ROTOR4_AX"] = 1.0
        params["CA_ROTOR4_AZ"] = 0.0

    return FlightLog(
        path=None,
        duration_s=duration_s,
        start_time_utc="2026-11-29T00:00:00Z",
        topics=topics,
        logged_topics=list(topics.keys()),
        params=params,
        default_params={},
        changed_params=[],
        messages=[],
        info={
            "ver_sw_release": str((1 << 24) | (15 << 16) | (4 << 8)),
            "ver_hw": "SYNTH_VTOL",
            "sys_name": "PX4",
        },
        dropouts=[],
    )


VTOL_MODEL_KNOBS: dict[str, float] = {
    "mass_kg": 3.0,
    "inertia_xx": 0.060,  # MC hover roll (= FW yaw on tailsitter)
    "inertia_yy": 0.045,  # MC hover pitch (= FW pitch on tailsitter)
    "inertia_zz": 0.095,  # MC hover yaw (= FW roll on tailsitter)
    "torque_to_thrust": 0.020,
    "thrust_per_kg": 5.0,  # 15 N per lift rotor -> 60 N total on 3 kg
    "a": 0.35,
    "tau_d": 0.010,
    "tau_m": 0.025,
    "lag_total": 0.035,
    "damp_x": 0.40,
    "damp_y": 0.35,
    "damp_z": 0.25,
    "mu_z": 0.12,
    "wing_area_m2": 0.50,
    "wing_span_m": 2.00,
    "cd0": 0.032,
    "oswald_e": 0.78,
    "roll_ctrl_eff": 0.16,
    "roll_damp": 0.018,
    "pitch_ctrl_eff": 0.12,
    "pitch_damp": 0.022,
    "pitch_alpha": -0.040,
    "yaw_ctrl_eff": 0.055,
    "yaw_damp": 0.012,
}


def vtol_model_log(
    *,
    vtol_type: str = "standard",
    knobs: dict[str, float] | None = None,
    hover_only: bool = False,
    seed: int = 0,
) -> FlightLog:
    """Build a physically exact PX4 v1.15 VTOL log for Phase 2 model ID, validation, and export.

    Hover (5..55 s) obeys the exact MC lag + quadratic thrust + rigid-body dynamics on the 4 lift
    rotors. Cruise (61..165 s) obeys the exact dynamic-pressure-scaled FW rotational ODEs and
    parabolic glide polar, rotated into PX4's MC body frame when `vtol_type == 'tailsitter'`.
    """
    assert vtol_type in ("standard", "tiltrotor", "tailsitter")
    k = {**VTOL_MODEL_KNOBS, **(knobs or {})}
    rng = np.random.default_rng(seed)

    mass = k["mass_kg"]
    ixx, iyy, izz = k["inertia_xx"], k["inertia_yy"], k["inertia_zz"]
    kappa = k["torque_to_thrust"]
    t_per_kg = k["thrust_per_kg"]
    t_max = t_per_kg * mass
    eff_x = t_max / ixx
    eff_y = t_max / iyy
    eff_z = t_max * kappa / izz
    a_curve = k["a"]
    tau_d, tau_m = k["tau_d"], k["tau_m"]
    damp_mc = np.array([k["damp_x"], k["damp_y"], k["damp_z"]], dtype=np.float64)
    mu_z = k["mu_z"]

    wing_area = k["wing_area_m2"]
    wing_span = k["wing_span_m"]
    ar = (wing_span ** 2) / wing_area
    k_ind = 1.0 / (math.pi * k["oswald_e"] * ar)
    cd0 = k["cd0"]

    duration_s = 70.0 if hover_only else 175.0
    fs = 100.0
    dt = 1.0 / fs
    n = int(duration_s * fs) + 1
    t = np.linspace(0.0, duration_s, n)
    t10 = np.linspace(0.0, duration_s, int(duration_s * 10) + 1)

    t_arm, t_takeoff = 1.0, 2.0
    t_f_start, t_f_end = 56.0, 60.0
    t_b_start, t_b_end = 160.0, 164.0
    t_land, t_disarm = duration_s - 4.0, duration_s - 2.0

    def _state_at(ts: np.ndarray) -> np.ndarray:
        st = np.full(len(ts), _VTOL_MC, dtype=np.uint8)
        if hover_only:
            return st
        st[(ts >= t_f_start) & (ts < t_f_end)] = _VTOL_TO_FW
        st[(ts >= t_f_end) & (ts < t_b_start)] = _VTOL_FW
        st[(ts >= t_b_start) & (ts < t_b_end)] = _VTOL_TO_MC
        return st

    vtol_st = _state_at(t)
    vtol_st10 = _state_at(t10)
    is_mc = vtol_st == _VTOL_MC
    is_to_fw = vtol_st == _VTOL_TO_FW
    is_fw = vtol_st == _VTOL_FW
    is_to_mc = vtol_st == _VTOL_TO_MC

    # Rotor geometry: 4 lift rotors in quad-X (FRD)
    rx = np.array([0.30, -0.30, 0.30, -0.30], dtype=np.float64)
    ry = np.array([0.30, -0.30, -0.30, 0.30], dtype=np.float64)
    rspin = np.array([1.0, 1.0, -1.0, -1.0], dtype=np.float64)

    # --- 1. Hover ESC commands & exact MC rigid-body simulation (whole MC spans) ---
    # Hover equilibrium command: 4 * t_per_kg * f(c_hov) = G -> f(c_hov) = G / (4 * t_per_kg)
    f_hov = G / (4.0 * t_per_kg)
    c_hov = (-(1.0 - a_curve) + math.sqrt((1.0 - a_curve) ** 2 + 4.0 * a_curve * f_hov)) / (
        2.0 * a_curve
    ) if a_curve > 0 else f_hov

    # Orthogonal multi-sine excitations for collective, roll, pitch, yaw (within [0.12, 0.88])
    phase_off = float(rng.uniform(0.0, 2.0 * math.pi))
    coll = (
        c_hov
        + 0.14 * np.sin(2.0 * math.pi * 0.23 * t + phase_off)
        + 0.08 * np.sin(2.0 * math.pi * 0.51 * t + 0.7)
    )
    d_roll = (
        0.075 * np.sin(2.0 * math.pi * 0.67 * t + 0.2 + phase_off)
        + 0.050 * np.sin(2.0 * math.pi * 1.31 * t + 1.1)
    )
    d_pitch = (
        0.075 * np.sin(2.0 * math.pi * 0.79 * t + 0.9 + phase_off)
        + 0.050 * np.sin(2.0 * math.pi * 1.49 * t + 2.0)
    )
    d_yaw = (
        0.070 * np.sin(2.0 * math.pi * 0.43 * t + 1.5 + phase_off)
        + 0.045 * np.sin(2.0 * math.pi * 0.97 * t + 0.4)
    )

    c_esc = np.zeros((n, 4), dtype=np.float64)
    for j in range(4):
        c_esc[:, j] = (
            coll
            - np.sign(ry[j]) * d_roll
            + np.sign(rx[j]) * d_pitch
            + rspin[j] * d_yaw
        )
    c_esc = np.clip(c_esc, 0.08, 0.92)

    # Apply exact motor delay tau_d and exact step-held first-order lag tau_m
    c_del = np.stack([np.interp(t - tau_d, t, c_esc[:, j]) for j in range(4)], axis=1)
    alpha_lag = math.exp(-dt / tau_m) if tau_m > 0 else 0.0
    ub = np.empty_like(c_del)
    ub[0] = c_del[0]
    for i in range(1, n):
        ub[i] = alpha_lag * ub[i - 1] + (1.0 - alpha_lag) * c_del[i - 1]
    g_eff = (1.0 - a_curve) * ub + a_curve * (ub ** 2)

    # Exact MC rotational rates & angular accelerations in hover
    trim_mc = np.array([0.15, -0.10, 0.05], dtype=np.float64)
    torq_x = eff_x * (g_eff @ (-ry))
    torq_y = eff_y * (g_eff @ rx)
    torq_z = eff_z * (g_eff @ rspin)
    drive_mc = np.column_stack([torq_x, torq_y, torq_z]) + trim_mc

    w_mc = np.zeros((n, 3), dtype=np.float64)
    wdot_mc = np.zeros((n, 3), dtype=np.float64)
    for i in range(n):
        wdot_mc[i] = drive_mc[i] - damp_mc * w_mc[i]
        if i + 1 < n:
            w_mc[i + 1] = w_mc[i] + dt * wdot_mc[i]

    # Exact hover vertical dynamics (f_z and w_z)
    w_z_mc = 0.8 * np.sin(2.0 * math.pi * 0.19 * t)
    f_z_mc = -t_per_kg * g_eff.sum(axis=1) - mu_z * w_z_mc

    # Logged actuator_motors thrust demand u = (1 - a_fac) c + a_fac c^2 (PX4 THR_MDL_FAC)
    u_logged = (1.0 - a_curve) * c_esc + a_curve * (c_esc ** 2)

    # --- 2. Cruise FW simulation (60..160 s) ---
    v_tas = np.full(n, 0.0, dtype=np.float64)
    vx = np.zeros(n, dtype=np.float64)
    vy = np.zeros(n, dtype=np.float64)
    vz = np.zeros(n, dtype=np.float64)
    alt = np.full(n, 45.0, dtype=np.float64)
    alt[t <= t_takeoff] = 0.0
    m_rise = (t > t_takeoff) & (t < t_takeoff + 2.0)
    alt[m_rise] = 45.0 * (t[m_rise] - t_takeoff) / 2.0
    alt[t >= t_land] = 0.0
    vz[is_mc] = w_z_mc[is_mc]

    w_fw = np.zeros((n, 3), dtype=np.float64)
    wdot_fw = np.zeros((n, 3), dtype=np.float64)
    ail_cmd = np.zeros(n, dtype=np.float64)
    ele_cmd = np.zeros(n, dtype=np.float64)
    rud_cmd = np.zeros(n, dtype=np.float64)
    alpha_fw = np.zeros(n, dtype=np.float64)
    glide_m = np.zeros(n, dtype=bool)
    f_z_fw = np.full(n, -G, dtype=np.float64)

    if not hover_only:
        # Front transition
        u_f = (t[is_to_fw] - t_f_start) / (t_f_end - t_f_start)
        v_tas[is_to_fw] = 2.0 + 16.0 * u_f
        vx[is_to_fw] = v_tas[is_to_fw]
        alt[is_to_fw] = 45.0 + 35.0 * u_f

        # Powered cruise (60..118 s): varying airspeed 16..22 m/s + multi-sine surface excitations
        m_pow = (t >= t_f_end) & (t < 118.0)
        v_tas[m_pow] = 19.0 + 3.0 * np.sin(2.0 * math.pi * 0.05 * (t[m_pow] - t_f_end))
        alt[m_pow] = 120.0
        # 4 unpowered glides (118..158 s, 10 s each) at 14, 17, 21, 25 m/s
        glide_speeds = (14.0, 17.0, 21.0, 25.0)
        cur_alt = 120.0
        for g_idx, vg in enumerate(glide_speeds):
            g0 = 118.0 + g_idx * 10.0
            g1 = g0 + 10.0
            mg = (t >= g0) & (t < g1) & is_fw
            glide_m |= mg
            qbar_g = 0.5 * RHO_SEA_LEVEL * vg * vg
            cl_g = (mass * G) / (qbar_g * wing_area)
            cd_g = cd0 + k_ind * cl_g * cl_g
            sink = vg * (cd_g / cl_g)
            v_tas[mg] = vg
            vz[mg] = sink
            alt[mg] = cur_alt - sink * (t[mg] - g0)
            cur_alt = float(alt[mg][-1]) if np.any(mg) else cur_alt
        m_tail_c = (t >= 158.0) & is_fw
        v_tas[m_tail_c] = 18.0
        alt[m_tail_c] = max(cur_alt, 60.0)

        # Back transition
        u_b = (t[is_to_mc] - t_b_start) / (t_b_end - t_b_start)
        v_tas[is_to_mc] = 18.0 * (1.0 - u_b)
        vx[is_to_mc] = v_tas[is_to_mc]
        alt[is_to_mc] = max(cur_alt, 60.0)

        # Control surfaces in cruise (zero in glides so glides stay straight/unexcited)
        ail_cmd[m_pow] = (
            0.30 * np.sin(2.0 * math.pi * 0.41 * t[m_pow] + phase_off)
            + 0.18 * np.sin(2.0 * math.pi * 0.89 * t[m_pow] + 0.5)
        )
        ele_cmd[m_pow] = (
            0.25 * np.sin(2.0 * math.pi * 0.37 * t[m_pow] + 1.2 + phase_off)
            + 0.15 * np.sin(2.0 * math.pi * 0.83 * t[m_pow] + 0.3)
        )
        rud_cmd[m_pow] = (
            0.22 * np.sin(2.0 * math.pi * 0.31 * t[m_pow] + 0.8 + phase_off)
            + 0.14 * np.sin(2.0 * math.pi * 0.71 * t[m_pow] + 1.9)
        )
        # Angle of attack excitation (orthogonal to elevator)
        alpha_fw[m_pow] = (
            math.radians(4.0)
            + math.radians(3.5) * np.sin(2.0 * math.pi * 0.17 * t[m_pow] + 2.1)
        )
        # Set NED vx/vz in powered cruise so atan2(w_b, u_b) equals alpha_fw when pitch == 0
        vx[m_pow] = v_tas[m_pow] * np.cos(alpha_fw[m_pow])
        vz[m_pow] = v_tas[m_pow] * np.sin(alpha_fw[m_pow])
        vx[glide_m] = v_tas[glide_m]
        vx[m_tail_c] = v_tas[m_tail_c]

        # Exact FW rotational ODEs over cruise
        fw_idx = np.flatnonzero(is_fw)
        tau_fw_pa = np.array([0.0015, -0.0020, 0.0008], dtype=np.float64)
        for i in fw_idx:
            vi = max(float(v_tas[i]), 8.0)
            qb = 0.5 * RHO_SEA_LEVEL * vi * vi
            p_i, q_i, r_i = w_fw[i]
            pdot = qb * (
                k["roll_ctrl_eff"] * ail_cmd[i] - k["roll_damp"] * (p_i / vi) + tau_fw_pa[0]
            )
            qdot = qb * (
                k["pitch_ctrl_eff"] * ele_cmd[i]
                - k["pitch_damp"] * (q_i / vi)
                + k["pitch_alpha"] * alpha_fw[i]
                + tau_fw_pa[1]
            )
            rdot = qb * (k["yaw_ctrl_eff"] * rud_cmd[i] - k["yaw_damp"] * (r_i / vi) + tau_fw_pa[2])
            wdot_fw[i] = (pdot, qdot, rdot)
            if i + 1 < n and is_fw[i + 1]:
                w_fw[i + 1] = w_fw[i] + dt * wdot_fw[i]

    # Combine active-frame signals
    rates = np.where(is_fw[:, None], w_fw, w_mc)
    ang_acc = np.where(is_fw[:, None], wdot_fw, wdot_mc)
    f_x = np.zeros(n, dtype=np.float64)
    f_y = np.zeros(n, dtype=np.float64)
    f_z = np.where(is_fw, f_z_fw, f_z_mc)

    # Rate setpoints (strong instruments in hover)
    w_sp = rates.copy()
    q = _euler_to_quat(np.zeros(n), np.zeros(n), np.zeros(n))
    q_sp = q.copy()

    # Tailsitter: rotate cruise attitude, rates, angular_accel, setpoints, and accel into MC frame
    r_log, p_log, y_log = rates[:, 0].copy(), rates[:, 1].copy(), rates[:, 2].copy()
    rd_log, pd_log, yd_log = ang_acc[:, 0].copy(), ang_acc[:, 1].copy(), ang_acc[:, 2].copy()
    rsp_log, psp_log, ysp_log = w_sp[:, 0].copy(), w_sp[:, 1].copy(), w_sp[:, 2].copy()
    fx_log, fy_log, fz_log = f_x.copy(), f_y.copy(), f_z.copy()
    if vtol_type == "tailsitter":
        if np.any(is_fw):
            q[:, is_fw] = _quat_fw_to_mc(q[:, is_fw])
            q_sp[:, is_fw] = _quat_fw_to_mc(q_sp[:, is_fw])
            r_log[is_fw], p_log[is_fw], y_log[is_fw] = _vec_fw_to_mc(
                rates[is_fw, 0], rates[is_fw, 1], rates[is_fw, 2]
            )
            rd_log[is_fw], pd_log[is_fw], yd_log[is_fw] = _vec_fw_to_mc(
                ang_acc[is_fw, 0], ang_acc[is_fw, 1], ang_acc[is_fw, 2]
            )
            rsp_log[is_fw], psp_log[is_fw], ysp_log[is_fw] = _vec_fw_to_mc(
                w_sp[is_fw, 0], w_sp[is_fw, 1], w_sp[is_fw, 2]
            )
            fx_log[is_fw], fy_log[is_fw], fz_log[is_fw] = _vec_fw_to_mc(
                f_x[is_fw], f_y[is_fw], f_z[is_fw]
            )
        if np.any(is_to_fw):
            u_sw = (t[is_to_fw] - t_f_start) / (t_f_end - t_f_start)
            q[:, is_to_fw] = _euler_to_quat(
                np.zeros_like(u_sw), -0.5 * math.pi * u_sw, np.zeros_like(u_sw)
            )
        if np.any(is_to_mc):
            u_sw = (t[is_to_mc] - t_b_start) / (t_b_end - t_b_start)
            q[:, is_to_mc] = _euler_to_quat(
                np.zeros_like(u_sw), -0.5 * math.pi * (1.0 - u_sw), np.zeros_like(u_sw)
            )

    # Motors & servos
    motors = {f"control[{i}]": np.full(n, np.nan, dtype=np.float64) for i in range(12)}
    in_air_m = (t >= t_takeoff) & (t < t_land)
    for j in range(4):
        m_arr = np.zeros(n, dtype=np.float64)
        m_arr[is_mc & in_air_m] = u_logged[is_mc & in_air_m, j]
        if vtol_type == "standard":
            m_arr[is_to_fw] = 0.4
            m_arr[is_to_mc] = 0.4
        else:
            m_arr[is_to_fw] = 0.65
            m_arr[is_fw & (~glide_m)] = 0.45
            m_arr[glide_m] = 0.0
            m_arr[is_to_mc] = 0.50
        motors[f"control[{j}]"] = np.clip(m_arr, 0.0, 1.0)
    if vtol_type == "standard":
        pusher = np.zeros(n, dtype=np.float64)
        pusher[is_to_fw] = 0.80
        pusher[is_fw & (~glide_m)] = 0.55
        pusher[glide_m] = 0.0
        motors["control[4]"] = pusher

    servos = {f"control[{i}]": np.full(n, np.nan, dtype=np.float64) for i in range(8)}
    servos["control[0]"] = ail_cmd.copy()  # left aileron (CS0 TYPE=1)
    servos["control[1]"] = -ail_cmd.copy()  # right aileron (CS1 TYPE=2)
    servos["control[2]"] = ele_cmd.copy()  # elevator (CS2 TYPE=3)
    servos["control[3]"] = rud_cmd.copy()  # rudder (CS3 TYPE=4)

    armed10 = np.where((t10 >= t_arm) & (t10 < t_disarm), 2, 1).astype(np.uint8)
    landed10 = np.where((t10 >= t_takeoff) & (t10 < t_land), 0, 1).astype(np.uint8)
    nav10 = np.full(len(t10), _NAV_POSCTL, dtype=np.uint8)
    vtype10 = np.where(vtol_st10 == _VTOL_FW, 2, 1).astype(np.uint8)
    in_tr10 = np.isin(vtol_st10, [_VTOL_TO_FW, _VTOL_TO_MC]).astype(np.uint8)
    to_fw10 = (vtol_st10 == _VTOL_TO_FW).astype(np.uint8)

    # Small measurement noise on angular acceleration (keeps fit clean and realistic)
    rd_log += rng.normal(0.0, 0.015, n)
    pd_log += rng.normal(0.0, 0.015, n)
    yd_log += rng.normal(0.0, 0.010, n)
    fz_log += rng.normal(0.0, 0.02, n)

    pos_x = np.cumsum(vx) * dt
    pos_y = np.cumsum(vy) * dt
    pos_z = -alt

    topics: dict[tuple[str, int], dict[str, np.ndarray]] = {
        ("vehicle_status", 0): {
            "timestamp": t10,
            "arming_state": armed10,
            "nav_state": nav10,
            "nav_state_user_intention": nav10.copy(),
            "vehicle_type": vtype10,
            "is_vtol": np.ones(len(t10), dtype=np.uint8),
            "is_vtol_tailsitter": np.full(
                len(t10), 1 if vtol_type == "tailsitter" else 0, dtype=np.uint8
            ),
            "in_transition_mode": in_tr10,
            "in_transition_to_fw": to_fw10,
            "failsafe": np.zeros(len(t10), dtype=np.uint8),
            "failure_detector_status": np.zeros(len(t10), dtype=np.uint16),
        },
        ("vtol_vehicle_status", 0): {
            "timestamp": t10,
            "vehicle_vtol_state": vtol_st10,
            "fixed_wing_system_failure": np.zeros(len(t10), dtype=np.uint8),
        },
        ("vehicle_land_detected", 0): {"timestamp": t10, "landed": landed10},
        ("vehicle_attitude", 0): {
            "timestamp": t, "q[0]": q[0], "q[1]": q[1], "q[2]": q[2], "q[3]": q[3],
        },
        ("vehicle_attitude_setpoint", 0): {
            "timestamp": t,
            "q_d[0]": q_sp[0], "q_d[1]": q_sp[1], "q_d[2]": q_sp[2], "q_d[3]": q_sp[3],
        },
        ("vehicle_angular_velocity", 0): {
            "timestamp": t,
            "xyz[0]": r_log, "xyz[1]": p_log, "xyz[2]": y_log,
            "xyz_derivative[0]": rd_log, "xyz_derivative[1]": pd_log, "xyz_derivative[2]": yd_log,
        },
        ("vehicle_rates_setpoint", 0): {
            "timestamp": t, "roll": rsp_log, "pitch": psp_log, "yaw": ysp_log,
        },
        ("vehicle_acceleration", 0): {
            "timestamp": t, "xyz[0]": fx_log, "xyz[1]": fy_log, "xyz[2]": fz_log,
        },
        ("vehicle_local_position", 0): {
            "timestamp": t,
            "x": pos_x, "y": pos_y, "z": pos_z,
            "vx": vx, "vy": vy, "vz": vz,
            "ax": np.gradient(vx, dt), "ay": np.gradient(vy, dt),
            "xy_valid": np.ones(n, dtype=np.uint8),
            "z_valid": np.ones(n, dtype=np.uint8),
        },
        ("airspeed_validated", 0): {
            "timestamp": t,
            "true_airspeed_m_s": v_tas,
            "indicated_airspeed_m_s": v_tas,
            "calibrated_airspeed_m_s": v_tas,
            "airspeed_source": np.ones(n, dtype=np.int8),
        },
        ("vehicle_air_data", 0): {
            "timestamp": t10, "rho": np.full(len(t10), RHO_SEA_LEVEL),
        },
        ("actuator_motors", 0): {"timestamp": t, **motors},
        ("actuator_servos", 0): {"timestamp": t, **servos},
        ("hover_thrust_estimate", 0): {
            "timestamp": t10,
            "hover_thrust": np.full(len(t10), f_hov),
            "valid": np.ones(len(t10), dtype=np.uint8),
        },
        ("battery_status", 0): {
            "timestamp": t10,
            "voltage_v": np.full(len(t10), 24.0),
            "current_a": np.full(len(t10), 18.0),
            "remaining": np.linspace(1.0, 0.70, len(t10)),
            "discharged_mah": np.linspace(0.0, 900.0, len(t10)),
        },
    }

    ca_airframe = {"standard": 2.0, "tiltrotor": 3.0, "tailsitter": 4.0}[vtol_type]
    vt_type = {"tailsitter": 0.0, "tiltrotor": 1.0, "standard": 2.0}[vtol_type]
    autostart = {"standard": 13000.0, "tiltrotor": 13005.0, "tailsitter": 13003.0}[vtol_type]
    params: dict[str, float] = {
        "SYS_AUTOSTART": autostart,
        "CA_AIRFRAME": ca_airframe,
        "VT_TYPE": vt_type,
        "VT_ARSP_TRANS": 14.0,
        "FW_AIRSPD_TRIM": 18.0,
        "FW_AIRSPD_MIN": 12.0,
        "FW_AIRSPD_MAX": 28.0,
        "THR_MDL_FAC": a_curve,
        "CA_ROTOR_COUNT": 5.0 if vtol_type == "standard" else 4.0,
        "CA_SV_CS0_TYPE": 1.0,
        "CA_SV_CS1_TYPE": 2.0,
        "CA_SV_CS2_TYPE": 3.0,
        "CA_SV_CS3_TYPE": 4.0,
    }
    for j in range(4):
        params[f"CA_ROTOR{j}_PX"] = float(rx[j])
        params[f"CA_ROTOR{j}_PY"] = float(ry[j])
        params[f"CA_ROTOR{j}_PZ"] = 0.0
        params[f"CA_ROTOR{j}_AX"] = 0.0
        params[f"CA_ROTOR{j}_AZ"] = -1.0
        params[f"CA_ROTOR{j}_KM"] = float(rspin[j] * kappa)
    if vtol_type == "standard":
        params["CA_ROTOR4_PX"] = -0.50
        params["CA_ROTOR4_PY"] = 0.0
        params["CA_ROTOR4_PZ"] = 0.0
        params["CA_ROTOR4_AX"] = 1.0
        params["CA_ROTOR4_AZ"] = 0.0
        params["CA_ROTOR4_KM"] = 0.0

    return FlightLog(
        path=None,
        duration_s=duration_s,
        start_time_utc="2026-11-29T00:00:00Z",
        topics=topics,
        logged_topics=list(topics.keys()),
        params=params,
        default_params={},
        changed_params=[],
        messages=[],
        info={
            "ver_sw_release": str((1 << 24) | (15 << 16) | (4 << 8)),
            "ver_hw": "SYNTH_VTOL_MODEL",
            "sys_name": "PX4",
        },
        dropouts=[],
    )
