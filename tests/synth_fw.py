"""Synthetic fixed-wing PX4 ULog builder with exact parabolic drag polar, TECS, and faults."""

from __future__ import annotations

import math

import numpy as np
from scipy.signal import cont2discrete, lfilter

from spectra_flight.engine.signals import FlightLog

G = 9.80665
RHO_SEA_LEVEL = 1.225

# PX4 nav_state constants
_NAV_STAB = 15
_NAV_ALTCTL = 1
_NAV_POSCTL = 2
_NAV_AUTO_MISSION = 3
_NAV_AUTO_TAKEOFF = 17
_NAV_AUTO_LAND = 18


def _euler_to_quat(roll: np.ndarray, pitch: np.ndarray, yaw: np.ndarray) -> np.ndarray:
    cr, sr = np.cos(roll * 0.5), np.sin(roll * 0.5)
    cp, sp = np.cos(pitch * 0.5), np.sin(pitch * 0.5)
    cy, sy = np.cos(yaw * 0.5), np.sin(yaw * 0.5)
    return np.stack([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ], axis=0)


def _second_order_response(u: np.ndarray, dt: float, wn: float, zeta: float,
                           delay_s: float) -> np.ndarray:
    num = [wn * wn]
    den = [1.0, 2.0 * zeta * wn, wn * wn]
    b, a, _ = cont2discrete((num, den), dt, method="zoh")
    y = lfilter(b.ravel(), a.ravel(), u)
    shift = int(round(delay_s / dt))
    if shift > 0 and shift < len(y):
        y = np.concatenate([np.zeros(shift), y[:-shift]])
    return y


def fixed_wing_flight_log(
    *,
    duration_s: float = 120.0,
    mass_kg: float = 2.0,
    wing_area_m2: float = 0.40,
    wing_span_m: float = 1.80,
    cd0: float = 0.030,
    oswald_e: float = 0.80,
    rho: float = RHO_SEA_LEVEL,
    include_airspeed: bool = True,
    include_glides: bool = True,
    include_motors: bool = True,
    accelerating_glide: bool = False,
    glide_speeds: tuple[float, ...] = (13.0, 16.0, 20.0, 24.0),
    v115_tecs: bool = True,
    v114_airspeed_idx: bool = False,
    dropouts: tuple[tuple[float, float], ...] = (),
    end_in_air: bool = False,
    stall_at_s: float = 0.0,
    pitot_fail_s: float = 0.0,
    servo_sat_s: float = 0.0,
    roll_exceed_deg: float = 0.0,
    tecs_airspeed_err: float = 0.35,
    tecs_alt_err: float = 0.6,
    seed: int = 0,
) -> FlightLog:
    """Build an in-memory PX4 v1.15 fixed-wing FlightLog with known aerodynamics & control loops.

    Flight profile (120 s default):
    - 0..5 s: armed on ground, land_detected = 1
    - 5..20 s: takeoff climb to ~140 m AGL (AUTO_TAKEOFF -> AUTO_MISSION)
    - 20..46 s: steady cruise at 18 m/s (with roll/pitch/yaw rate doublets for tuning)
    - 46..90 s: 4 unpowered throttle-off glides (11 s each) at `glide_speeds` obeying the exact
      parabolic drag polar C_D = cd0 + C_L^2 / (pi * oswald_e * AR)
    - 90..108 s: powered climb/cruise recovery at 18 m/s
    - 108..116 s: landing descent, touchdown at 116 s, disarm at 117 s (unless `end_in_air=True`)
    """
    rng = np.random.default_rng(seed)
    ar = (wing_span_m ** 2) / wing_area_m2
    k_ind = 1.0 / (math.pi * oswald_e * ar)
    weight = mass_kg * G

    # High-rate clock (100 Hz) for IMU, rates, attitude, servos, airspeed
    fs = 100.0
    dt = 1.0 / fs
    n = int(duration_s * fs) + 1
    t = np.linspace(0.0, duration_s, n)

    # Low-rate clock (10 Hz) for status, TECS, GPS, battery
    t10 = np.linspace(0.0, duration_s, int(duration_s * 10) + 1)

    # Arming / landing state
    if end_in_air:
        armed10 = np.where(t10 >= 2.0, 2, 1).astype(np.uint8)
        landed10 = np.where(t10 >= 5.0, 0, 1).astype(np.uint8)
    else:
        armed10 = np.where((t10 >= 2.0) & (t10 < 117.0), 2, 1).astype(np.uint8)
        landed10 = np.where((t10 >= 5.0) & (t10 < 116.0), 0, 1).astype(np.uint8)

    nav10 = np.full(len(t10), _NAV_AUTO_MISSION, dtype=np.uint8)
    nav10[t10 < 12.0] = _NAV_AUTO_TAKEOFF
    nav10[(t10 >= 20.0) & (t10 < 35.0)] = _NAV_POSCTL
    nav10[(t10 >= 46.0) & (t10 < 90.0)] = _NAV_ALTCTL if include_glides else _NAV_AUTO_MISSION
    if not end_in_air:
        nav10[t10 >= 108.0] = _NAV_AUTO_LAND

    # Airspeed, throttle, and climb/sink rate profile on the 100 Hz clock
    v_tas = np.full(n, 18.0)
    throttle = np.full(n, 0.55)
    hdot = np.zeros(n)

    # Ground roll & climb
    v_tas[t < 5.0] = 0.0
    throttle[t < 5.0] = 0.0
    climb = (t >= 5.0) & (t < 20.0)
    v_tas[climb] = np.interp(t[climb], [5.0, 10.0, 20.0], [10.0, 16.0, 18.0])
    throttle[climb] = 0.85
    hdot[climb] = 3.5

    # Unpowered glide segments: 45..89.5 s (four 10 s legs separated by 1.5 s powered cruise)
    if include_glides:
        leg_s = 10.0
        step_s = 11.5
        for idx, v_leg in enumerate(glide_speeds):
            a = 45.0 + idx * step_s
            b = a + leg_s
            m = (t >= a) & (t < b)
            throttle[m] = 0.0
            if accelerating_glide:
                # Ramp airspeed across +-1.5 m/s during each glide to test V*Vdot/g correction
                v_seg = np.linspace(max(11.0, v_leg - 1.5), v_leg + 1.5, int(np.sum(m)))
                v_dot = np.gradient(v_seg, dt)
            else:
                v_seg = np.full(int(np.sum(m)), v_leg)
                v_dot = np.zeros(int(np.sum(m)))
            v_tas[m] = v_seg
            # Exact parabolic polar: D = 0.5*rho*V^2*S*cd0 + k_ind*W^2/(0.5*rho*V^2*S)
            qbar_s = 0.5 * rho * (v_seg ** 2) * wing_area_m2
            drag_n = qbar_s * cd0 + k_ind * (weight ** 2) / qbar_s
            v_sink_steady = v_seg * drag_n / weight
            # Total-energy balance: hdot + V*Vdot/g = -v_sink_steady
            hdot[m] = -v_sink_steady - (v_seg * v_dot) / G

    # Recovery climb 90..108 s
    rec = (t >= 90.0) & (t < 108.0)
    throttle[rec] = 0.80
    hdot[rec] = 2.0
    v_tas[rec] = 18.0

    # Landing descent 108..116 s
    if not end_in_air:
        lnd = (t >= 108.0) & (t < 116.0)
        throttle[lnd] = 0.15
        v_tas[lnd] = np.interp(t[lnd], [108.0, 116.0], [16.0, 11.0])
        hdot[lnd] = -1.8
        v_tas[t >= 116.0] = 0.0
        throttle[t >= 116.0] = 0.0

    # Optional stall or pitot failure injection
    fd10 = np.zeros(len(t10), dtype=np.uint16)
    as_source = np.ones(n, dtype=np.int8)  # 1 = primary pitot sensor valid
    if stall_at_s > 0.0:
        st_m = t >= stall_at_s
        v_tas[st_m] = np.maximum(5.0, 18.0 - 4.0 * (t[st_m] - stall_at_s))
        hdot[st_m] = -6.5
        throttle[st_m] = 0.10
        fd10[t10 >= stall_at_s + 1.5] = 1  # roll failure detector trips shortly after stall
    if pitot_fail_s > 0.0:
        pf_m = t >= pitot_fail_s
        v_tas[pf_m] = 0.0
        as_source[pf_m] = -1
        fd10[t10 >= pitot_fail_s + 1.5] = 2  # pitch failure detector after bad airspeed

    # Integrate altitude (NED z = -alt)
    alt = np.maximum(0.0, 120.0 + np.cumsum(hdot) * dt - 120.0 * (t < 5.0))
    # Smoothly start at 0 at t=5 s and climb nicely to >= 100 m before glides
    alt = np.zeros(n)
    for k in range(1, n):
        alt[k] = max(0.0, alt[k - 1] + hdot[k] * dt)
    if include_glides:
        # Ensure plane starts glides with plenty of altitude (> 80 m)
        alt = np.where(t >= 5.0, alt + 80.0 * np.clip((t - 5.0) / 15.0, 0.0, 1.0), 0.0)
        # Recompute consistent hdot from alt only outside glide segments
        vz = -hdot
    else:
        vz = -hdot

    # Attitude & rate loops (with rate doublets during 22..42 s)
    r_sp = np.zeros((3, n))
    for i, t_start in enumerate((22.0, 26.0, 30.0, 34.0, 38.0)):
        ax = i % 3
        r_sp[ax, (t >= t_start) & (t < t_start + 0.6)] = 0.6
        r_sp[ax, (t >= t_start + 0.6) & (t < t_start + 1.2)] = -0.6

    w_meas = np.zeros((3, n))
    for ax in range(3):
        w_meas[ax] = (
            _second_order_response(r_sp[ax], dt, wn=25.0, zeta=0.65, delay_s=0.03)
            + rng.normal(0.0, 0.008, n)
        )

    # Attitude Euler angles (roll, pitch, yaw)
    roll = np.zeros(n)
    pitch = np.full(n, math.radians(3.0))
    pitch[climb] = math.radians(10.0)
    if stall_at_s > 0.0:
        pitch[(t >= stall_at_s - 0.3) & (t < stall_at_s + 1.2)] = math.radians(24.0)
        roll[t >= stall_at_s + 1.2] = math.radians(75.0)
    if roll_exceed_deg > 0.0:
        roll[(t >= 25.0) & (t <= 27.0)] = math.radians(roll_exceed_deg)
    yaw = np.zeros(n)
    q_meas = _euler_to_quat(roll, pitch, yaw)
    q_sp = _euler_to_quat(roll * 0.95, pitch * 0.95, yaw)

    # Control surfaces (actuator_servos: aileron, elevator, rudder, flap) in [-1, 1]
    servos = np.zeros((4, n))
    servos[0] = 0.25 * r_sp[0] + rng.normal(0.0, 0.005, n)
    servos[1] = 0.30 * r_sp[1] - 0.10 + rng.normal(0.0, 0.005, n)
    servos[2] = 0.20 * r_sp[2] + rng.normal(0.0, 0.005, n)
    if servo_sat_s > 0.0:
        servos[1, (t >= 30.0) & (t < 30.0 + servo_sat_s)] = 1.0

    # TECS status on 10 Hz clock (altitude_sp and vehicle_global_position.alt are both AMSL)
    alt_amsl10 = 100.0 + np.interp(t10, t, alt)
    v10 = np.interp(t10, t, v_tas)
    hdot10 = np.interp(t10, t, hdot)
    tecs_alt_sp = alt_amsl10 + tecs_alt_err * np.sin(0.3 * t10)
    tecs_v_sp = v10 + tecs_airspeed_err * np.cos(0.4 * t10)
    tecs_hr_sp = hdot10 + 0.15 * np.sin(0.5 * t10)
    if include_glides:
        # Glides are manual throttle-cut, leave TECS setpoints NaN during glides
        gl10 = (t10 >= 45.0) & (t10 < 90.0)
        tecs_alt_sp[gl10] = np.nan
        tecs_v_sp[gl10] = np.nan
        tecs_hr_sp[gl10] = np.nan
    tecs_alt_sp[t10 < 5.0] = np.nan
    tecs_v_sp[t10 < 5.0] = np.nan
    tecs_hr_sp[t10 < 5.0] = np.nan

    # Indicated airspeed = TAS * sqrt(rho / rho0)
    v_ias = v_tas * math.sqrt(rho / RHO_SEA_LEVEL)
    v_tas_noisy = np.where(v_tas > 0.5, v_tas + rng.normal(0.0, 0.04, n), v_tas)
    v_ias_noisy = np.where(v_ias > 0.5, v_ias + rng.normal(0.0, 0.04, n), v_ias)

    # Local velocity (NED): flying North at v_tas (plus small groundspeed when pitot fails)
    vx = np.where(pitot_fail_s > 0.0, 18.0, v_tas)
    vx[t < 5.0] = 0.0
    if not end_in_air:
        vx[t >= 116.0] = 0.0

    params: dict[str, float] = {
        "CA_AIRFRAME": 1.0,
        "SYS_AUTOSTART": 2100.0,
        "FW_AIRSPD_STALL": 10.0,
        "FW_AIRSPD_MIN": 12.0,
        "FW_AIRSPD_TRIM": 18.0,
        "FW_AIRSPD_MAX": 28.0,
        "FW_R_LIM": 45.0,
        "FW_P_LIM_MAX": 30.0,
        "FW_P_LIM_MIN": -30.0,
        "FW_T_CLMB_MAX": 5.0,
        "FW_T_SINK_MAX": 5.0,
        "FW_RR_IMAX": 0.2,
        "FW_PR_IMAX": 0.4,
        "FW_YR_IMAX": 0.2,
    }

    topics: dict[tuple[str, int], dict[str, np.ndarray]] = {
        ("vehicle_status", 0): {
            "timestamp": t10,
            "arming_state": armed10,
            "nav_state": nav10,
            "nav_state_user_intention": nav10.copy(),
            "vehicle_type": np.full(len(t10), 2, dtype=np.uint8),
            "is_vtol": np.zeros(len(t10), dtype=np.uint8),
            "failsafe": np.zeros(len(t10), dtype=np.uint8),
            "failure_detector_status": fd10,
            "gcs_connection_lost": np.zeros(len(t10), dtype=np.uint8),
        },
        ("vehicle_land_detected", 0): {
            "timestamp": t10,
            "landed": landed10,
            "freefall": np.zeros(len(t10), dtype=np.uint8),
        },
        ("vehicle_angular_velocity", 0): {
            "timestamp": t,
            "xyz[0]": w_meas[0], "xyz[1]": w_meas[1], "xyz[2]": w_meas[2],
        },
        ("vehicle_rates_setpoint", 0): {
            "timestamp": t,
            "roll": r_sp[0], "pitch": r_sp[1], "yaw": r_sp[2],
        },
        ("vehicle_attitude", 0): {
            "timestamp": t,
            "q[0]": q_meas[0], "q[1]": q_meas[1], "q[2]": q_meas[2], "q[3]": q_meas[3],
            "quat_reset_counter": np.zeros(n, dtype=np.uint8),
        },
        ("vehicle_attitude_setpoint", 0): {
            "timestamp": t,
            "q_d[0]": q_sp[0], "q_d[1]": q_sp[1], "q_d[2]": q_sp[2], "q_d[3]": q_sp[3],
        },
        ("vehicle_local_position", 0): {
            "timestamp": t,
            "x": np.cumsum(vx) * dt, "y": np.zeros(n), "z": -alt,
            "vx": vx, "vy": np.zeros(n), "vz": vz,
            "xy_valid": np.ones(n, dtype=np.uint8), "z_valid": np.ones(n, dtype=np.uint8),
            "xy_reset_counter": np.zeros(n, dtype=np.uint8),
            "z_reset_counter": np.zeros(n, dtype=np.uint8),
            "vxy_reset_counter": np.zeros(n, dtype=np.uint8),
            "vz_reset_counter": np.zeros(n, dtype=np.uint8),
            "heading_reset_counter": np.zeros(n, dtype=np.uint8),
        },
        ("actuator_servos", 0): {
            "timestamp": t,
            **{f"control[{i}]": servos[i] for i in range(4)},
            **{f"control[{i}]": np.full(n, np.nan) for i in range(4, 8)},
        },
        ("vehicle_global_position", 0): {
            "timestamp": t10,
            "alt": alt_amsl10,
        },
        ("rate_ctrl_status", 0): {
            "timestamp": t10,
            "rollspeed_integ": np.full(len(t10), 0.02),
            "pitchspeed_integ": np.full(len(t10), 0.05),
            "yawspeed_integ": np.full(len(t10), 0.01),
        },
        ("control_allocator_status", 0): {
            "timestamp": t10,
            "unallocated_torque[0]": np.zeros(len(t10)),
            "unallocated_torque[1]": np.zeros(len(t10)),
            "unallocated_torque[2]": np.zeros(len(t10)),
        },
        ("tecs_status", 0): {
            "timestamp": t10,
            "altitude_sp": tecs_alt_sp,
            **({} if v115_tecs else {"altitude_filtered": alt_amsl10}),
            "height_rate_setpoint": tecs_hr_sp,
            "height_rate": hdot10,
            "true_airspeed_sp": tecs_v_sp,
            "true_airspeed_filtered": v10,
            "throttle_integ": np.full(len(t10), 0.08),
            "throttle_trim": np.full(len(t10), 0.55),
            "pitch_integ": np.full(len(t10), 0.04),
        },
        ("vehicle_air_data", 0): {
            "timestamp": t10,
            "rho": np.full(len(t10), rho),
        },
        ("battery_status", 0): {
            "timestamp": t10,
            "voltage_v": np.linspace(16.2, 15.1, len(t10)),
            "current_a": np.full(len(t10), 12.0),
            "remaining": np.linspace(1.0, 0.72, len(t10)),
            "discharged_mah": np.linspace(0.0, 900.0, len(t10)),
            "warning": np.zeros(len(t10), dtype=np.uint8),
        },
        ("vehicle_imu_status", 0): {
            "timestamp": t10,
            "accel_vibration_metric": np.full(len(t10), 4.0),
            "accel_clipping[0]": np.zeros(len(t10), dtype=np.uint32),
            "accel_clipping[1]": np.zeros(len(t10), dtype=np.uint32),
            "accel_clipping[2]": np.zeros(len(t10), dtype=np.uint32),
        },
        ("vehicle_gps_position", 0): {
            "timestamp": t10,
            "fix_type": np.full(len(t10), 3, dtype=np.uint8),
            "satellites_used": np.full(len(t10), 14, dtype=np.uint8),
            "eph": np.full(len(t10), 0.7),
        },
        ("input_rc", 0): {
            "timestamp": t10,
            "rc_lost": np.zeros(len(t10), dtype=np.uint8),
        },
    }
    if include_motors:
        topics[("actuator_motors", 0)] = {
            "timestamp": t,
            "control[0]": throttle,
        }
    if include_airspeed:
        src_field = "selected_airspeed_index" if v114_airspeed_idx else "airspeed_source"
        topics[("airspeed_validated", 0)] = {
            "timestamp": t,
            "true_airspeed_m_s": v_tas_noisy,
            "indicated_airspeed_m_s": v_ias_noisy,
            "calibrated_airspeed_m_s": v_ias_noisy,
            src_field: as_source,
        }

    return FlightLog(
        path=None,
        duration_s=duration_s,
        start_time_utc="2026-11-28T12:00:00Z",
        topics=topics,
        logged_topics=frozenset(k[0] for k in topics),
        params=params,
        default_params={},
        changed_params=[],
        messages=[],
        info={"ver_sw_release": str(0x010F0400), "ver_hw": "PX4_SITL"},
        dropouts=list(dropouts),
    )


FW_MODEL_KNOBS: dict[str, float] = {
    "mass_kg": 2.0,
    "wing_area_m2": 0.40,
    "wing_span_m": 1.80,
    "inertia_xx": 0.08,
    "inertia_yy": 0.12,
    "inertia_zz": 0.18,
    "cd0": 0.030,
    "oswald_e": 0.80,
    "cl_0": 0.25,
    "cl_alpha": 4.8,
    # Reduced-form rotational derivatives:
    # pdot = qbar * (L_da * da - L_p * p / V + tau_p)
    "roll_ctrl_eff": 0.18,      # rad/s^2/Pa
    "roll_damp": 0.45,          # m/(Pa*s^2)
    "pitch_ctrl_eff": 0.12,     # rad/s^2/Pa
    "pitch_damp": 0.35,         # m/(Pa*s^2)
    "pitch_alpha": -0.09,       # rad/s^2/(Pa*rad) (statically stable)
    "yaw_ctrl_eff": 0.07,       # rad/s^2/Pa
    "yaw_damp": 0.22,           # m/(Pa*s^2)
}


def fw_model_log(
    *,
    duration_s: float = 120.0,
    knobs: dict[str, float] | None = None,
    trim_per_pa: tuple[float, float, float] = (0.002, -0.003, 0.001),
    include_glides: bool = True,
    excite_roll: bool = True,
    excite_pitch: bool = True,
    excite_yaw: bool = True,
    excite_alpha: bool = True,
    noise_acc: float = 0.05,
    seed: int = 0,
) -> FlightLog:
    """Build a synthetic fixed-wing FlightLog obeying exact dynamic-pressure-scaled rigid-body
    rotational dynamics, parabolic drag polar, and lift curve for Phase 2 model/validation tests."""
    k = {**FW_MODEL_KNOBS, **(knobs or {})}
    base = fixed_wing_flight_log(
        duration_s=duration_s,
        mass_kg=k["mass_kg"],
        wing_area_m2=k["wing_area_m2"],
        wing_span_m=k["wing_span_m"],
        cd0=k["cd0"],
        oswald_e=k["oswald_e"],
        include_glides=include_glides,
        seed=seed,
    )
    rng = np.random.default_rng(seed + 101)
    t = base.topics[("vehicle_angular_velocity", 0)]["timestamp"]
    n = len(t)
    dt = float(np.median(np.diff(t)))
    v_tas = np.maximum(
        base.topics[("airspeed_validated", 0)]["true_airspeed_m_s"].copy(), 0.0
    )
    rho = RHO_SEA_LEVEL
    qbar = 0.5 * rho * (v_tas ** 2)

    # Rich multi-frequency control-surface excitation during flying periods (12..44 s and 91..107 s)
    fly = (t >= 12.0) & (t <= 107.0)
    if include_glides:
        # Keep glides steady (low bank) so glide polar stays exact, excite during cruise/climb legs
        excite_win = ((t >= 12.0) & (t < 44.0)) | ((t >= 91.0) & (t < 107.0))
    else:
        excite_win = fly

    servos = np.zeros((4, n))
    # Smooth multi-sine doublets well within the 8 Hz filter passband (0.4..2.2 Hz)
    if excite_roll:
        servos[0, excite_win] = (
            0.30 * np.sin(2.0 * math.pi * 0.55 * t[excite_win])
            + 0.22 * np.sin(2.0 * math.pi * 1.35 * t[excite_win] + 0.7)
            + 0.12 * np.cos(2.0 * math.pi * 2.1 * t[excite_win] + 1.4)
        )
    if excite_pitch:
        servos[1, excite_win] = (
            0.28 * np.sin(2.0 * math.pi * 0.65 * t[excite_win] + 0.3)
            + 0.20 * np.cos(2.0 * math.pi * 1.55 * t[excite_win] + 1.1)
        )
    if excite_yaw:
        servos[2, excite_win] = (
            0.25 * np.sin(2.0 * math.pi * 0.45 * t[excite_win] + 1.2)
            + 0.18 * np.sin(2.0 * math.pi * 1.15 * t[excite_win] + 2.0)
        )

    # Independent angle-of-attack excitation (slower phugoid / speed-change oscillation, uncorrelated
    # with fast elevator doublets so M_alpha and C_L_alpha are cleanly identifiable)
    alpha = np.full(n, math.radians(3.0))
    if excite_alpha:
        alpha[excite_win] = (
            math.radians(3.0)
            + math.radians(5.5) * np.sin(2.0 * math.pi * 0.17 * t[excite_win] + 0.9)
            + math.radians(2.5) * np.cos(2.0 * math.pi * 0.29 * t[excite_win] + 2.3)
        )

    # Integrate exact rigid-body angular rates p, q, r from the physical equations
    rates = np.zeros((3, n))
    acc_true = np.zeros((3, n))
    ctrls = (k["roll_ctrl_eff"], k["pitch_ctrl_eff"], k["yaw_ctrl_eff"])
    damps = (k["roll_damp"], k["pitch_damp"], k["yaw_damp"])
    m_alpha = k["pitch_alpha"] if excite_alpha else 0.0

    for i in range(n - 1):
        if v_tas[i] < 8.0:
            rates[:, i + 1] = 0.0
            continue
        qb = qbar[i]
        vi = v_tas[i]
        for ax in range(3):
            drive = qb * (ctrls[ax] * servos[ax, i] + trim_per_pa[ax])
            if ax == 1:
                drive += qb * m_alpha * alpha[i]
            d_eff = qb * damps[ax] / vi
            acc_true[ax, i] = drive - d_eff * rates[ax, i]
            # Exact step for held drive & damping
            if d_eff > 1e-9:
                e = math.exp(-d_eff * dt)
                rates[ax, i + 1] = rates[ax, i] * e + (drive / d_eff) * (1.0 - e)
            else:
                rates[ax, i + 1] = rates[ax, i] + drive * dt
    acc_true[:, -1] = acc_true[:, -2]

    acc_meas = acc_true + rng.normal(0.0, noise_acc, (3, n))
    rates_meas = rates + rng.normal(0.0, 0.002, (3, n))

    # Build consistent attitude & NED velocity so body-frame atan2(w_b, u_b) == alpha during excite_win
    # (keep glides flat with pitch=3 deg, bank=0 so glide polar stays exact!)
    pitch = np.full(n, math.radians(3.0))
    pitch[excite_win] = alpha[excite_win]
    roll = np.zeros(n)
    yaw = np.zeros(n)
    q_meas = _euler_to_quat(roll, pitch, yaw)

    loc = base.topics[("vehicle_local_position", 0)]
    vx = loc["vx"].copy()
    vz = loc["vz"].copy()
    # During excite_win, keep level flight path (vz = 0, vx = v_tas) so atan2(w_b, u_b) == pitch == alpha!
    vx[excite_win] = v_tas[excite_win]
    vz[excite_win] = 0.0

    # Body-z specific force obeying C_L = cl_0 + cl_alpha * alpha during excite_win
    cl_vals = k["cl_0"] + k["cl_alpha"] * alpha
    az_b = np.full(n, -G)
    az_b[excite_win] = -(qbar[excite_win] * k["wing_area_m2"] * cl_vals[excite_win]) / k["mass_kg"]
    az_b = az_b + rng.normal(0.0, 0.05, n)

    topics = dict(base.topics)
    topics[("vehicle_angular_velocity", 0)] = {
        "timestamp": t,
        "xyz[0]": rates_meas[0], "xyz[1]": rates_meas[1], "xyz[2]": rates_meas[2],
        "xyz_derivative[0]": acc_meas[0],
        "xyz_derivative[1]": acc_meas[1],
        "xyz_derivative[2]": acc_meas[2],
    }
    topics[("actuator_servos", 0)] = {
        "timestamp": t,
        **{f"control[{i}]": servos[i] for i in range(4)},
        **{f"control[{i}]": np.full(n, np.nan) for i in range(4, 8)},
    }
    topics[("vehicle_attitude", 0)] = {
        "timestamp": t,
        "q[0]": q_meas[0], "q[1]": q_meas[1], "q[2]": q_meas[2], "q[3]": q_meas[3],
        "quat_reset_counter": np.zeros(n, dtype=np.uint8),
    }
    topics[("vehicle_local_position", 0)] = {
        **loc,
        "vx": vx,
        "vz": vz,
    }
    topics[("sensor_combined", 0)] = {
        "timestamp": t,
        "accelerometer_m_s2[0]": np.zeros(n),
        "accelerometer_m_s2[1]": np.zeros(n),
        "accelerometer_m_s2[2]": az_b,
    }

    return FlightLog(
        path=None,
        duration_s=base.duration_s,
        start_time_utc=base.start_time_utc,
        topics=topics,
        logged_topics=frozenset(k_[0] for k_ in topics),
        params=dict(base.params),
        default_params={},
        changed_params=[],
        messages=[],
        info=dict(base.info),
        dropouts=list(base.dropouts),
    )
