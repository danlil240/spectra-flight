import dataclasses

import numpy as np
import pytest

from spectra_flight.engine.signals import Signal
from spectra_flight.engine.topic_map import (
    CANONICAL,
    NAV_STATES,
    get,
    resolve,
    resolve_all,
    topics_for,
)
from tests.synth import drag_flight_log, quad_hover_log


@pytest.fixture(scope="module")
def log():
    return quad_hover_log()


def test_minimum_canonical_set_is_declared():
    required = ["status.nav_state", "status.arming_state", "status.vehicle_type",
                "status.is_vtol", "status.failsafe", "land.landed", "gps.fix_type",
                "gps.satellites", "gps.eph", "rc.signal_lost", "battery.voltage",
                "battery.current", "battery.remaining", "battery.discharged_mah",
                "position.xy_valid", "position.z_valid", "position.dist_bottom"]
    for axis in ("roll", "pitch", "yaw"):
        required += [f"rate.{axis}.measured", f"rate.{axis}.setpoint"]
    for axis in "xyz":
        required += [f"position.{axis}", f"velocity.{axis}"]
        required += [f"position_setpoint.{axis}", f"velocity_setpoint.{axis}"]
    for i in range(4):
        required += [f"attitude.q{i}", f"attitude_setpoint.q{i}"]
    for i in range(3):
        required += [f"imu.accel_clipping{i}"]
    for i in range(12):
        required += [f"motors.output{i}"]
    required += [f"angular_accel.{axis}" for axis in "xyz"]
    required += ["hover_thrust", "hover_thrust.valid"]
    missing = [name for name in required if name not in CANONICAL]
    assert not missing


def test_angular_acceleration_and_hover_thrust_references():
    assert CANONICAL["angular_accel.y"] == ["vehicle_angular_velocity.xyz_derivative[1]"]
    assert CANONICAL["hover_thrust"] == ["hover_thrust_estimate.hover_thrust"]
    assert CANONICAL["hover_thrust.valid"] == ["hover_thrust_estimate.valid"]


def test_every_canonical_name_resolves_on_the_synthetic_log():
    # rate_ctrl_status, the position setpoint, the raw gyro, the stick and what the commands
    # job reads only with these knobs
    log = quad_hover_log(
        integrator_windup=True, velocity_loop=True, gyro_fifo=True, closed_loop=True,
        commands=True,
    )
    # the drag fit's signals (specific force, air density, the estimator's wind, the airspeed
    # sensor's): a drag flight whose wind came from airspeed fusion
    drag = drag_flight_log(autopilot_wind="airspeed")
    # the hover thrust estimator's topic, which no synthetic flight logs
    # and the attitude setpoint's yaw feed-forward, which no synthetic flight logs either
    t2 = np.array([0.0, 1.0])
    z2 = np.array([0, 0], np.int8)
    f2 = np.array([0.0, 0.0])
    crash_topics = {
        ("vehicle_status", 0): {
            **log.topics[("vehicle_status", 0)],
            "latest_disarming_reason": np.zeros(len(log.topics[("vehicle_status", 0)]["timestamp"]),
                                                np.uint8),
        },
        ("failure_detector_status", 0): {
            "timestamp": t2, "fd_motor": z2, "motor_failure_mask": np.array([0, 0], np.uint16),
            "fd_imbalanced_prop": z2, "fd_battery": z2,
        },
        ("failsafe_flags", 0): {
            "timestamp": t2, "battery_warning": z2, "battery_unhealthy": z2,
            "attitude_invalid": z2, "angular_velocity_invalid": z2,
            "local_position_invalid": z2, "local_velocity_invalid": z2,
            "offboard_control_signal_lost": z2, "fd_critical_failure": z2,
            "fd_motor_failure": z2, "fd_imbalanced_prop": z2,
        },
        ("control_allocator_status", 0): {
            **log.topics[("control_allocator_status", 0)],
            "handled_motor_failure_mask": np.zeros(
                len(log.topics[("control_allocator_status", 0)]["timestamp"]), np.uint16),
            **{f"actuator_saturation[{i}]": np.zeros(
                len(log.topics[("control_allocator_status", 0)]["timestamp"]), np.int8)
                for i in range(12)},
        },
        ("vehicle_land_detected", 0): {
            **log.topics[("vehicle_land_detected", 0)],
            "freefall": np.zeros(
                len(log.topics[("vehicle_land_detected", 0)]["timestamp"]), np.int8),
        },
        ("actuator_armed", 0): {"timestamp": t2, "manual_lockdown": z2},
        ("manual_control_switches", 0): {"timestamp": t2, "kill_switch": z2},
        ("manual_control_setpoint", 0): {
            **log.topics[("manual_control_setpoint", 0)],
            "throttle": np.full(len(log.topics[("manual_control_setpoint", 0)]["timestamp"]), 0.5),
        },
        ("battery_status", 0): {
            **log.topics[("battery_status", 0)],
            "warning": np.zeros(len(log.topics[("battery_status", 0)]["timestamp"]), np.uint8),
            "faults": np.zeros(len(log.topics[("battery_status", 0)]["timestamp"]), np.uint16),
        },
        ("estimator_status", 0): {
            "timestamp": t2, "vel_test_ratio": f2, "pos_test_ratio": f2,
            "hgt_test_ratio": f2, "mag_test_ratio": f2,
            "filter_fault_flags": np.array([0, 0], np.uint32),
        },
        ("estimator_status_flags", 0): {
            "timestamp": t2, "cs_mag_field_disturbed": z2, "cs_mag_fault": z2,
            "cs_inertial_dead_reckoning": z2, "fs_bad_acc_clipping": z2,
            "reject_hor_vel": z2, "reject_ver_vel": z2, "reject_hor_pos": z2, "reject_yaw": z2,
        },
        ("estimator_event_flags", 0): {
            "timestamp": t2, "gps_data_stopped": z2, "gps_fusion_timout": z2,
            "stopping_mag_use": z2, "emergency_yaw_reset_mag_stopped": z2,
        },
        ("estimator_selector_status", 0): {"timestamp": t2, "instance_changed_count": z2},
        ("vehicle_gps_position", 0): {
            **log.topics[("vehicle_gps_position", 0)],
            "jamming_state": np.zeros(
                len(log.topics[("vehicle_gps_position", 0)]["timestamp"]), np.uint8),
            "spoofing_state": np.zeros(
                len(log.topics[("vehicle_gps_position", 0)]["timestamp"]), np.uint8),
        },
        ("vehicle_magnetometer", 0): {
            "timestamp": t2, "magnetometer_ga[0]": f2,
            "magnetometer_ga[1]": f2, "magnetometer_ga[2]": f2,
        },
        ("vehicle_imu_status", 0): {
            **log.topics[("vehicle_imu_status", 0)],
            **{f"gyro_clipping[{i}]": np.zeros(
                len(log.topics[("vehicle_imu_status", 0)]["timestamp"]), np.uint32)
                for i in range(3)},
        },
        ("sensors_status_imu", 0): {"timestamp": t2, "accel_inconsistency_m_s_s[0]": f2},
        ("esc_status", 0): {
            "timestamp": t2,
            "esc_count": np.array([12, 12], np.uint8),
            "esc_online_flags": np.array([4095, 4095], np.uint16),
            "esc_armed_flags": np.array([4095, 4095], np.uint16),
            **{f"esc[{i}].esc_rpm": np.array([5000, 5000], np.int32) for i in range(12)},
            **{f"esc[{i}].esc_voltage": np.array([22.0, 22.0]) for i in range(12)},
            **{f"esc[{i}].esc_current": np.array([5.0, 5.0]) for i in range(12)},
            **{f"esc[{i}].esc_temperature": np.array([35.0, 35.0]) for i in range(12)},
            **{f"esc[{i}].esc_errorcount": np.array([0, 0], np.uint32) for i in range(12)},
            **{f"esc[{i}].failures": np.array([0, 0], np.uint16) for i in range(12)},
            **{f"esc[{i}].actuator_function": np.array([101 + i, 101 + i], np.uint8)
               for i in range(12)},
            **{f"esc[{i}].timestamp": np.array([1_000_000, 2_000_000], np.uint64)
               for i in range(12)},
        },
    }
    hover = dataclasses.replace(log, topics={**log.topics, **crash_topics,
        ("hover_thrust_estimate", 0): {
            "timestamp": t2, "hover_thrust": np.array([0.5, 0.5]),
            "valid": np.array([1, 1], np.int8),
        }, ("vehicle_attitude_setpoint", 0): {
            "timestamp": t2, "yaw_sp_move_rate": np.array([0.0, 0.1]),
        }, ("actuator_controls_0", 0): {
            "timestamp": t2,
            "control[0]": f2, "control[1]": f2, "control[2]": f2, "control[3]": f2,
        }})
    from tests.synth_fw import fixed_wing_flight_log
    from tests.synth_vtol import vtol_flight_log

    fw = fixed_wing_flight_log()
    vtol = vtol_flight_log(vtol_type="tiltrotor")
    unresolved = [
        name for name in CANONICAL
        if resolve(log, name) is None and resolve(drag, name) is None
        and resolve(hover, name) is None and resolve(fw, name) is None
        and resolve(vtol, name) is None
    ]
    assert unresolved == []
    assert resolve(log, "velocity_setpoint.z") == "vehicle_local_position_setpoint.vz"
    assert resolve(log, "position_setpoint.x") == "vehicle_local_position_setpoint.x"
    assert resolve(log, "trajectory_setpoint.vz") == "trajectory_setpoint.velocity[2]"


def test_crash_mag_test_ratio_supports_both_v115_and_v116(log):
    assert CANONICAL["estimator.mag_test_ratio"] == [
        "estimator_status.mag_test_ratio",
        "estimator_status.hdg_test_ratio",
    ]
    v116 = dataclasses.replace(log, topics={
        **log.topics,
        ("estimator_status", 0): {"timestamp": np.array([0.0, 1.0]),
                                  "hdg_test_ratio": np.array([0.1, 0.2])},
    })
    assert resolve(v116, "estimator.mag_test_ratio") == "estimator_status.hdg_test_ratio"


def test_resolve_returns_first_present_candidate(log):
    assert resolve(log, "rate.roll.measured") == "vehicle_angular_velocity.xyz[0]"
    assert resolve(log, "rate.yaw.setpoint") == "vehicle_rates_setpoint.yaw"
    assert resolve(log, "motors.output3") == "actuator_motors.control[3]"


def test_resolve_falls_back_in_candidate_order(log):
    assert CANONICAL["motors.output0"][:2] == [
        "actuator_motors.control[0]",
        "actuator_outputs.output[0]",
    ]
    topics = dict(log.topics)
    motors = topics.pop(("actuator_motors", 0))
    topics[("actuator_outputs", 0)] = {
        "timestamp": motors["timestamp"],
        "output[0]": motors["control[0]"],
    }
    fallback = dataclasses.replace(log, topics=topics)
    assert resolve(fallback, "motors.output0") == "actuator_outputs.output[0]"
    sig = get(fallback, "motors.output0")
    assert sig is not None and sig.name == "actuator_outputs.output[0]"


def test_resolve_needs_the_field_not_only_the_topic(log):
    topics = dict(log.topics)
    status = dict(topics[("vehicle_status", 0)])
    del status["nav_state"]
    topics[("vehicle_status", 0)] = status
    assert resolve(dataclasses.replace(log, topics=topics), "status.nav_state") is None


def test_missing_canonical_gives_none(log):
    topics = {k: v for k, v in log.topics.items() if k[0] != "battery_status"}
    stripped = dataclasses.replace(log, topics=topics)
    assert resolve(stripped, "battery.voltage") is None
    assert get(stripped, "battery.voltage") is None


def test_unknown_canonical_name_raises(log):
    with pytest.raises(KeyError):
        resolve(log, "no.such.signal")


def test_get_returns_signal(log):
    sig = get(log, "battery.voltage")
    assert isinstance(sig, Signal)
    assert sig.name == "battery_status.voltage_v"
    assert sig.t.shape == sig.y.shape
    assert np.all(np.diff(sig.t) > 0)


def test_topics_for_collects_every_candidate_topic():
    assert topics_for(["rate.roll.measured", "rate.roll.setpoint"]) == {
        "vehicle_angular_velocity",
        "vehicle_rates_setpoint",
    }
    assert topics_for(["motors.output0"]) == {"actuator_motors", "actuator_outputs"}
    assert topics_for([]) == set()


def test_topics_for_accepts_the_whole_table():
    topics = topics_for(CANONICAL)
    assert {"vehicle_status", "vehicle_local_position", "battery_status"} <= topics
    assert all("." not in t and "#" not in t for t in topics)


def test_nav_states():
    assert NAV_STATES[0] == "MANUAL"
    assert NAV_STATES[1] == "ALTCTL"
    assert NAV_STATES[2] == "POSCTL"
    assert NAV_STATES[3] == "AUTO_MISSION"
    assert NAV_STATES[4] == "AUTO_LOITER"
    assert NAV_STATES[5] == "AUTO_RTL"
    assert NAV_STATES[10] == "ACRO"
    assert NAV_STATES[14] == "OFFBOARD"
    assert NAV_STATES[15] == "STAB"
    assert NAV_STATES[17] == "AUTO_TAKEOFF"
    assert NAV_STATES[18] == "AUTO_LAND"
    assert 99 not in NAV_STATES


def test_resolve_all_lists_every_instance_and_skips_all_nan(log):
    assert resolve_all(log, "imu.accel_vibration_metric") == [
        "vehicle_imu_status.accel_vibration_metric"
    ]
    base = log.topics[("vehicle_imu_status", 0)]
    nan = {**base, "accel_vibration_metric": np.full_like(base["accel_vibration_metric"], np.nan)}
    many = dataclasses.replace(log, topics={
        **log.topics, ("vehicle_imu_status", 1): dict(base), ("vehicle_imu_status", 2): nan,
    })
    assert resolve_all(many, "imu.accel_vibration_metric") == [
        "vehicle_imu_status.accel_vibration_metric", "vehicle_imu_status#1.accel_vibration_metric",
    ]
    assert resolve_all(dataclasses.replace(log, topics={}), "imu.accel_vibration_metric") == []


def _motors_and_pwm(n_motor_fields: int):
    """A hover log whose actuator_motors holds only control[0..n-1], with PWM actuator_outputs
    (16 outputs, another rate) beside it."""
    log = quad_hover_log()
    motors = {k: v for k, v in log.topics[("actuator_motors", 0)].items()
              if k == "timestamp" or k in {f"control[{i}]" for i in range(n_motor_fields)}}
    t_pwm = np.arange(0.0, float(log.duration_s), 0.02)
    pwm = {"timestamp": t_pwm, **{f"output[{i}]": np.full(len(t_pwm), 1500.0)
                                  for i in range(16)}}
    return dataclasses.replace(log, topics={**log.topics, ("actuator_motors", 0): motors,
                                            ("actuator_outputs", 0): pwm})


def test_motor_signals_come_from_output_0s_topic_only():
    from spectra_flight.engine.topic_map import motor_signals

    log = _motors_and_pwm(3)
    got = motor_signals(log, range(6))
    assert [s is not None for s in got] == [True, True, True, False, False, False]
    assert all(s.name.startswith("actuator_motors.") for s in got if s is not None)


def test_motor_signals_fall_back_to_pwm_only_as_a_whole():
    from spectra_flight.engine.topic_map import motor_signals

    log = _motors_and_pwm(3)
    pwm_only = dataclasses.replace(log, topics={k: v for k, v in log.topics.items()
                                                if k[0] != "actuator_motors"})
    got = motor_signals(pwm_only, range(4))
    assert all(s is not None and s.name.startswith("actuator_outputs.") for s in got)
