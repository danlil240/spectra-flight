"""Canonical signal names mapped to the (topic, field) pairs PX4 logs them under.

Analyzers ask for canonical names ("rate.roll.measured"); this table is the only place that
knows where PX4 puts them, so a firmware rename is a one-line change here. Each canonical name
has a list of candidate signal references (see signals.parse_ref), tried in order.

Field names are the flattened names pyulog produces: array fields are "name[i]".
Verified against PX4 1.14+ logs (a quadrotor and an octorotor on v1.16-era firmware).
"""

from __future__ import annotations

from collections.abc import Iterable

import numpy as np

from .signals import FlightLog, Signal, parse_ref

AXES = ("roll", "pitch", "yaw")


def _build() -> dict[str, list[str]]:
    table: dict[str, list[str]] = {}

    for i, axis in enumerate(AXES):
        table[f"rate.{axis}.measured"] = [f"vehicle_angular_velocity.xyz[{i}]"]
        table[f"rate.{axis}.setpoint"] = [f"vehicle_rates_setpoint.{axis}"]

    for i in range(4):
        table[f"attitude.q{i}"] = [f"vehicle_attitude.q[{i}]"]
        table[f"attitude_setpoint.q{i}"] = [f"vehicle_attitude_setpoint.q_d[{i}]"]
    # The collective thrust demand that goes with q_d: body z, normalised, negative up (-1..0);
    # what an Offboard attitude setpoint sets
    table["attitude_setpoint.thrust_z"] = ["vehicle_attitude_setpoint.thrust_body[2]"]
    # The yaw rate the attitude controller feeds forward with the setpoint (rad/s, about the
    # world z axis; NaN for none, as Offboard attitude setpoints sent without it)
    table["attitude_setpoint.yaw_sp_move_rate"] = ["vehicle_attitude_setpoint.yaw_sp_move_rate"]

    # vehicle_local_position, NED frame
    for axis in "xyz":
        table[f"position.{axis}"] = [f"vehicle_local_position.{axis}"]
        table[f"velocity.{axis}"] = [f"vehicle_local_position.v{axis}"]
    # The position controller's setpoints, NED; NaN on an axis it does not control.
    for axis in "xyz":
        table[f"position_setpoint.{axis}"] = [f"vehicle_local_position_setpoint.{axis}"]
        table[f"velocity_setpoint.{axis}"] = [f"vehicle_local_position_setpoint.v{axis}"]
    # The pilot's sticks, -1..1, in the modes that read them (the rate loop's instrument).
    for axis in AXES:
        table[f"stick.{axis}"] = [f"manual_control_setpoint.{axis}"]
    table["position.xy_valid"] = ["vehicle_local_position.xy_valid"]
    table["position.z_valid"] = ["vehicle_local_position.z_valid"]
    table["position.dist_bottom"] = ["vehicle_local_position.dist_bottom"]

    table["battery.voltage"] = ["battery_status.voltage_v"]
    table["battery.current"] = ["battery_status.current_a"]
    table["battery.remaining"] = ["battery_status.remaining"]
    table["battery.discharged_mah"] = ["battery_status.discharged_mah"]

    # Normalised motor commands first; PWM outputs are only a fallback (different units).
    for i in range(12):
        table[f"motors.output{i}"] = [
            f"actuator_motors.control[{i}]",
            f"actuator_outputs.output[{i}]",
        ]

    # ESC telemetry (EscStatus.msg / EscReport.msg, PX4 1.14+).
    table["esc.count"] = ["esc_status.esc_count"]
    table["esc.online_flags"] = ["esc_status.esc_online_flags"]
    table["esc.armed_flags"] = ["esc_status.esc_armed_flags"]
    for i in range(12):
        table[f"esc.rpm{i}"] = [f"esc_status.esc[{i}].esc_rpm"]
        table[f"esc.voltage{i}"] = [f"esc_status.esc[{i}].esc_voltage"]
        table[f"esc.current{i}"] = [f"esc_status.esc[{i}].esc_current"]
        table[f"esc.temperature{i}"] = [f"esc_status.esc[{i}].esc_temperature"]
        table[f"esc.error_count{i}"] = [f"esc_status.esc[{i}].esc_errorcount"]
        table[f"esc.failures{i}"] = [f"esc_status.esc[{i}].failures"]
        table[f"esc.actuator_function{i}"] = [f"esc_status.esc[{i}].actuator_function"]
        table[f"esc.timestamp{i}"] = [f"esc_status.esc[{i}].timestamp"]

    # Rate controller integrators (unitless, limited by MC_{RR,PR,YR}_INT_LIM) and the torque
    # the control allocator could not deliver (normalised, -1..1).
    for i, axis in enumerate(AXES):
        table[f"rate_ctrl.{axis}_integ"] = [f"rate_ctrl_status.{axis}speed_integ"]
        table[f"allocator.unallocated_torque{i}"] = [
            f"control_allocator_status.unallocated_torque[{i}]"
        ]

    table["status.nav_state"] = ["vehicle_status.nav_state"]
    table["status.arming_state"] = ["vehicle_status.arming_state"]
    table["status.vehicle_type"] = ["vehicle_status.vehicle_type"]
    table["status.is_vtol"] = ["vehicle_status.is_vtol"]
    table["status.is_vtol_tailsitter"] = ["vehicle_status.is_vtol_tailsitter"]
    table["status.in_transition_mode"] = ["vehicle_status.in_transition_mode"]
    table["status.in_transition_to_fw"] = ["vehicle_status.in_transition_to_fw"]
    table["status.failsafe"] = ["vehicle_status.failsafe"]
    # VTOL vehicle status (VtolVehicleStatus.msg, PX4 1.14–1.16).
    # vehicle_vtol_state: 0 undefined, 1 transition_to_fw, 2 transition_to_mc, 3 MC, 4 FW.
    table["vtol.state"] = ["vtol_vehicle_status.vehicle_vtol_state"]
    table["vtol.fw_system_failure"] = [
        "vtol_vehicle_status.fixed_wing_system_failure",
        "vtol_vehicle_status.vtol_transition_failsafe",
    ]
    # Tiltrotor nacelle collective tilt setpoint [0..1] (0 = vertical/MC, 1 = forward/FW).
    table["tiltrotor.tilt"] = [
        "tiltrotor_extra_controls.collective_tilt_normalized_setpoint",
    ]
    # Failure detector bitmask (VehicleStatus.msg FAILURE_*): ROLL=1, PITCH=2, ALT=4, EXT=8, ...
    table["status.failure_detector"] = ["vehicle_status.failure_detector_status"]
    table["land.landed"] = ["vehicle_land_detected.landed"]

    # The mode the user or the mission asked for; nav_state is the mode actually flown, which
    # differs while a failsafe holds the vehicle. PX4 1.14+.
    table["status.nav_state_user_intention"] = ["vehicle_status.nav_state_user_intention"]
    # Commands (MAVLink command ids) and the answers to them. Both are event topics: one
    # sample per message, and the logger does not keep every one.
    table["command.id"] = ["vehicle_command.command"]
    table["command.from_external"] = ["vehicle_command.from_external"]
    table["command_ack.id"] = ["vehicle_command_ack.command"]
    table["command_ack.result"] = ["vehicle_command_ack.result"]
    # The offboard stream: offboard_control_mode arrives with every external setpoint;
    # trajectory_setpoint holds the position, velocity and acceleration asked for (NED). It is
    # the demand in every mode (the flight task's, or the offboard stream's), before the
    # position controller adds its correction of the position error; NaN on what is not set
    # (the velocity of a position-only setpoint, as in Hold).
    table["offboard.heartbeat"] = ["offboard_control_mode.position"]
    for i, axis in enumerate("xyz"):
        table[f"trajectory_setpoint.{axis}"] = [f"trajectory_setpoint.position[{i}]"]
        table[f"trajectory_setpoint.v{axis}"] = [f"trajectory_setpoint.velocity[{i}]"]
    table["acceleration.x"] = ["vehicle_local_position.ax"]
    table["acceleration.y"] = ["vehicle_local_position.ay"]

    # Body (FRD) specific force, m/s^2, for the drag fit. vehicle_acceleration is the
    # estimator's bias-corrected one; sensor_combined is the raw IMU, with no bias correction.
    for i, axis in enumerate("xyz"):
        table[f"specific_force.{axis}"] = [
            f"vehicle_acceleration.xyz[{i}]",
            f"sensor_combined.accelerometer_m_s2[{i}]",
        ]
    # PX4's own filtered derivative of the rate (IMU_DGYRO_CUTOFF), rad/s^2, body FRD
    for i, axis in enumerate("xyz"):
        table[f"angular_accel.{axis}"] = [f"vehicle_angular_velocity.xyz_derivative[{i}]"]
    table["hover_thrust"] = ["hover_thrust_estimate.hover_thrust"]
    table["hover_thrust.valid"] = ["hover_thrust_estimate.valid"]
    table["air.rho"] = ["vehicle_air_data.rho"]  # kg/m^3
    # The estimator's wind, m/s NED: msg/Wind.msg fields windspeed_north, windspeed_east, as
    # in the `wind` format of a v1.15.4 SITL log and of v1.16-era logs. EKF2 publishes it only
    # while it fuses airspeed or drag; otherwise the topic is declared but holds no samples.
    table["wind.north"] = ["wind.windspeed_north"]
    table["wind.east"] = ["wind.windspeed_east"]
    # True airspeed, m/s, NAN when invalid: EKF2 fuses airspeed_validated, or the raw airspeed
    # topic when that is missing (v1.15.4 EKF2.cpp, UpdateAirspeedSample).
    table["air.true_airspeed"] = [
        "airspeed_validated.true_airspeed_m_s",
        "airspeed.true_airspeed_m_s",
    ]
    table["air.indicated_airspeed"] = [
        "airspeed_validated.indicated_airspeed_m_s",
        "airspeed.indicated_airspeed_m_s",
    ]
    table["air.calibrated_airspeed"] = ["airspeed_validated.calibrated_airspeed_m_s"]
    # PX4 v1.15+ logs airspeed_source; v1.14 logged selected_airspeed_index
    # (-1 invalid, 0 synthetic ground-minus-wind, 1..3 pitot sensors).
    table["air.airspeed_source"] = [
        "airspeed_validated.airspeed_source",
        "airspeed_validated.selected_airspeed_index",
    ]

    # Fixed-wing TECS energy controller and control-surface servo outputs (PX4 1.14–1.16).
    # PX4 v1.14 logged tecs_status.altitude_filtered (AMSL); v1.15+ removed it, matching
    # vehicle_global_position.alt (AMSL) against tecs_status.altitude_sp (AMSL).
    table["tecs.altitude_sp"] = ["tecs_status.altitude_sp"]
    table["tecs.altitude_filtered"] = [
        "tecs_status.altitude_filtered",
        "vehicle_global_position.alt",
    ]
    table["tecs.height_rate_sp"] = ["tecs_status.height_rate_setpoint"]
    table["tecs.height_rate"] = ["tecs_status.height_rate"]
    table["tecs.airspeed_sp"] = [
        "tecs_status.true_airspeed_sp",
        "tecs_status.equivalent_airspeed_sp",
    ]
    table["tecs.airspeed_filtered"] = ["tecs_status.true_airspeed_filtered"]
    table["tecs.throttle_integ"] = ["tecs_status.throttle_integ"]
    table["tecs.throttle_trim"] = ["tecs_status.throttle_trim"]
    table["tecs.pitch_integ"] = ["tecs_status.pitch_integ"]
    for i in range(8):
        table[f"servos.output{i}"] = [f"actuator_servos.control[{i}]"]
    # Legacy PX4 (v1.11-v1.13, pre-control-allocation) normalized control group 0:
    # roll/aileron [-1, 1], pitch/elevator [-1, 1], yaw/rudder [-1, 1], throttle [0, 1].
    for i, name in enumerate(("roll", "pitch", "yaw", "throttle")):
        table[f"controls.{name}"] = [f"actuator_controls_0.control[{i}]"]

    for i in range(3):
        table[f"imu.accel_clipping{i}"] = [f"vehicle_imu_status.accel_clipping[{i}]"]
    table["imu.accel_vibration_metric"] = ["vehicle_imu_status.accel_vibration_metric"]
    table["imu.gyro_vibration_metric"] = ["vehicle_imu_status.gyro_vibration_metric"]
    table["imu.delta_angle_coning_metric"] = ["vehicle_imu_status.delta_angle_coning_metric"]

    # Raw gyro for the noise analyzer, board frame. sensor_gyro_fifo is read whole by
    # engine/fifo.py (32-sample batches); this name only makes a filtered load include the
    # topic. sensor_gyro (rad/s) stands in for it when logged near its native rate.
    table["gyro_fifo.dt"] = ["sensor_gyro_fifo.dt"]
    for axis in "xyz":
        table[f"gyro.{axis}"] = [f"sensor_gyro.{axis}"]

    table["gps.fix_type"] = ["vehicle_gps_position.fix_type", "sensor_gps.fix_type"]
    table["gps.satellites"] = ["vehicle_gps_position.satellites_used", "sensor_gps.satellites_used"]
    table["gps.eph"] = ["vehicle_gps_position.eph", "sensor_gps.eph"]

    # No RC link in the log is not the same as a lost one; failsafe_flags is the fallback for
    # setups where RC arrives as MAVLink manual control and input_rc is not logged.
    table["rc.signal_lost"] = [
        "input_rc.rc_lost",
        "failsafe_flags.manual_control_signal_lost",
    ]

    # Ground station / data link lost. 1.16 logs it in vehicle_status, older ones as data_link_lost.
    table["link.gcs_lost"] = [
        "vehicle_status.gcs_connection_lost",
        "vehicle_status.data_link_lost",
        "failsafe_flags.gcs_connection_lost",
    ]

    # Estimator reset counters: they step by one every time the estimator resets that state.
    for name in ("xy", "z", "vxy", "vz", "heading"):
        table[f"estimator.{name}_reset_counter"] = [f"vehicle_local_position.{name}_reset_counter"]
    table["estimator.quat_reset_counter"] = ["vehicle_attitude.quat_reset_counter"]

    # Crash investigation signals (PX4 1.14–1.16 public topics).
    table["status.disarming_reason"] = ["vehicle_status.latest_disarming_reason"]
    table["failure_detector.motor"] = ["failure_detector_status.fd_motor"]
    table["failure_detector.motor_mask"] = ["failure_detector_status.motor_failure_mask"]
    table["failure_detector.imbalanced_prop"] = ["failure_detector_status.fd_imbalanced_prop"]
    table["failure_detector.battery"] = ["failure_detector_status.fd_battery"]

    table["failsafe.battery_warning"] = ["failsafe_flags.battery_warning"]
    table["failsafe.battery_unhealthy"] = ["failsafe_flags.battery_unhealthy"]
    table["failsafe.attitude_invalid"] = ["failsafe_flags.attitude_invalid"]
    table["failsafe.angular_velocity_invalid"] = ["failsafe_flags.angular_velocity_invalid"]
    table["failsafe.local_position_invalid"] = ["failsafe_flags.local_position_invalid"]
    table["failsafe.local_velocity_invalid"] = ["failsafe_flags.local_velocity_invalid"]
    table["failsafe.offboard_lost"] = ["failsafe_flags.offboard_control_signal_lost"]
    table["failsafe.fd_critical"] = ["failsafe_flags.fd_critical_failure"]
    table["failsafe.fd_motor"] = ["failsafe_flags.fd_motor_failure"]
    table["failsafe.fd_imbalanced_prop"] = ["failsafe_flags.fd_imbalanced_prop"]

    table["allocator.handled_motor_failure_mask"] = [
        "control_allocator_status.handled_motor_failure_mask"
    ]
    for i in range(12):
        table[f"allocator.actuator_saturation{i}"] = [
            f"control_allocator_status.actuator_saturation[{i}]"
        ]

    table["land.freefall"] = ["vehicle_land_detected.freefall"]
    table["armed.manual_lockdown"] = ["actuator_armed.manual_lockdown"]
    table["switches.kill_switch"] = ["manual_control_switches.kill_switch"]
    table["stick.throttle"] = ["manual_control_setpoint.throttle"]
    table["battery.warning"] = ["battery_status.warning"]
    table["battery.faults"] = ["battery_status.faults"]

    table["estimator.vel_test_ratio"] = ["estimator_status.vel_test_ratio"]
    table["estimator.pos_test_ratio"] = ["estimator_status.pos_test_ratio"]
    table["estimator.hgt_test_ratio"] = ["estimator_status.hgt_test_ratio"]
    # PX4 v1.15 logs mag_test_ratio; v1.16 renamed it to hdg_test_ratio.
    table["estimator.mag_test_ratio"] = [
        "estimator_status.mag_test_ratio",
        "estimator_status.hdg_test_ratio",
    ]
    table["estimator.filter_fault_flags"] = ["estimator_status.filter_fault_flags"]
    table["estimator.cs_mag_field_disturbed"] = [
        "estimator_status_flags.cs_mag_field_disturbed"
    ]
    table["estimator.cs_mag_fault"] = ["estimator_status_flags.cs_mag_fault"]
    table["estimator.cs_inertial_dead_reckoning"] = [
        "estimator_status_flags.cs_inertial_dead_reckoning"
    ]
    table["estimator.fs_bad_acc_clipping"] = ["estimator_status_flags.fs_bad_acc_clipping"]
    table["estimator.reject_hor_vel"] = ["estimator_status_flags.reject_hor_vel"]
    table["estimator.reject_ver_vel"] = ["estimator_status_flags.reject_ver_vel"]
    table["estimator.reject_hor_pos"] = ["estimator_status_flags.reject_hor_pos"]
    table["estimator.reject_yaw"] = ["estimator_status_flags.reject_yaw"]
    table["estimator.gps_data_stopped"] = ["estimator_event_flags.gps_data_stopped"]
    table["estimator.gps_fusion_timeout"] = ["estimator_event_flags.gps_fusion_timout"]
    table["estimator.stopping_mag_use"] = ["estimator_event_flags.stopping_mag_use"]
    table["estimator.emergency_yaw_reset"] = [
        "estimator_event_flags.emergency_yaw_reset_mag_stopped"
    ]
    table["estimator.instance_changed_count"] = [
        "estimator_selector_status.instance_changed_count"
    ]

    table["gps.jamming_state"] = [
        "vehicle_gps_position.jamming_state",
        "sensor_gps.jamming_state",
    ]
    table["gps.spoofing_state"] = [
        "vehicle_gps_position.spoofing_state",
        "sensor_gps.spoofing_state",
    ]
    for i, axis in enumerate("xyz"):
        table[f"mag.{axis}"] = [
            f"vehicle_magnetometer.magnetometer_ga[{i}]",
            f"sensor_mag.{axis}",
        ]
    for i in range(3):
        table[f"imu.gyro_clipping{i}"] = [f"vehicle_imu_status.gyro_clipping[{i}]"]
    table["imu.accel_inconsistency0"] = ["sensors_status_imu.accel_inconsistency_m_s_s[0]"]

    return table


CANONICAL: dict[str, list[str]] = _build()

# PX4 1.14+ vehicle_status.nav_state (VehicleStatus.msg NAVIGATION_STATE_*).
NAV_STATES: dict[int, str] = {
    0: "MANUAL",
    1: "ALTCTL",
    2: "POSCTL",
    3: "AUTO_MISSION",
    4: "AUTO_LOITER",
    5: "AUTO_RTL",
    6: "POSITION_SLOW",
    10: "ACRO",
    12: "DESCEND",
    13: "TERMINATION",
    14: "OFFBOARD",
    15: "STAB",
    17: "AUTO_TAKEOFF",
    18: "AUTO_LAND",
    19: "AUTO_FOLLOW_TARGET",
    20: "AUTO_PRECLAND",
    21: "ORBIT",
    22: "AUTO_VTOL_TAKEOFF",
    **{23 + i: f"EXTERNAL{i + 1}" for i in range(8)},
}


def nav_state_name(value: int) -> str:
    """Name of a nav_state value; unknown values become "NAV_<n>"."""
    return NAV_STATES.get(int(value), f"NAV_{int(value)}")


# PX4 1.14+ vtol_vehicle_status.vehicle_vtol_state (VtolVehicleStatus.msg VEHICLE_VTOL_STATE_*).
VTOL_STATES: dict[int, str] = {
    0: "undefined",
    1: "transition_to_fw",
    2: "transition_to_mc",
    3: "hover",
    4: "cruise",
}


def vtol_state_name(value: int) -> str:
    """Phase name for a vehicle_vtol_state value; unknown values become "undefined"."""
    return VTOL_STATES.get(int(value), "undefined")


def _present(log: FlightLog, ref: str) -> bool:
    _, topic, multi_id, field_name = parse_ref(ref)
    return log.has(topic, multi_id) and field_name in log.topics[(topic, multi_id)]


def resolve(log: FlightLog, canonical: str) -> str | None:
    """First candidate reference of `canonical` that the log holds, else None.

    Raises KeyError for a name that is not in CANONICAL (a bug in the caller, not in the log).
    """
    for ref in CANONICAL[canonical]:
        if _present(log, ref):
            return ref
    return None


def get(log: FlightLog, canonical: str) -> Signal | None:
    """The canonical signal as a Signal named by the reference that was found, or None."""
    ref = resolve(log, canonical)
    return None if ref is None else log.signal(ref)


def motor_signals(log: FlightLog, indices: Iterable[int]) -> list[Signal | None]:
    """The motor commands at `indices` (motors.output<i>), all from the topic output 0 resolves
    to: None for an output that topic does not log, never one from the other topic. Each output
    resolves on its own, so a log whose actuator_motors holds fewer outputs would otherwise mix
    in PWM actuator_outputs (another clock, microseconds). All None when output 0 is absent."""
    ref0 = resolve(log, "motors.output0")
    if ref0 is None:
        return [None for _ in indices]
    source = parse_ref(ref0)[1:3]
    out: list[Signal | None] = []
    for i in indices:
        ref = resolve(log, f"motors.output{i}")
        out.append(log.signal(ref) if ref is not None and parse_ref(ref)[1:3] == source
                   else None)
    return out


def _instance_ref(topic: str, multi_id: int, field_name: str) -> str:
    return f"{topic}#{multi_id}.{field_name}" if multi_id else f"{topic}.{field_name}"


def resolve_all(log: FlightLog, canonical: str) -> list[str]:
    """References of every instance of the first candidate the log holds, instance order.

    For topics logged once per sensor (vehicle_imu_status, battery_status). Instances whose field
    is all-NaN are left out. Empty when no candidate is present.
    """
    for candidate in CANONICAL[canonical]:
        _, topic, _, field_name = parse_ref(candidate)
        refs = [
            _instance_ref(topic, multi_id, field_name)
            for name, multi_id in sorted(log.topics)
            if name == topic and _present(log, _instance_ref(name, multi_id, field_name))
            and np.isfinite(log.topics[(name, multi_id)][field_name].astype(np.float64)).any()
        ]
        if refs:
            return refs
    return []


def topics_for(canonicals: Iterable[str]) -> set[str]:
    """Every topic name any candidate of the given canonical names refers to."""
    return {parse_ref(ref)[1] for name in canonicals for ref in CANONICAL[name]}
