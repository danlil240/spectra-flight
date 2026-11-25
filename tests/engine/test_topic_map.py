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
    hover = dataclasses.replace(log, topics={**log.topics, ("hover_thrust_estimate", 0): {
        "timestamp": np.array([0.0, 1.0]), "hover_thrust": np.array([0.5, 0.5]),
        "valid": np.array([1, 1], np.int8)}, ("vehicle_attitude_setpoint", 0): {
        "timestamp": np.array([0.0, 1.0]), "yaw_sp_move_rate": np.array([0.0, 0.1])}})
    unresolved = [name for name in CANONICAL if resolve(log, name) is None
                  and resolve(drag, name) is None and resolve(hover, name) is None]
    assert unresolved == []
    assert resolve(log, "velocity_setpoint.z") == "vehicle_local_position_setpoint.vz"
    assert resolve(log, "position_setpoint.x") == "vehicle_local_position_setpoint.x"
    assert resolve(log, "trajectory_setpoint.vz") == "trajectory_setpoint.velocity[2]"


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
