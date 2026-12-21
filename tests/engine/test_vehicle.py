import dataclasses

import numpy as np
import pytest

from spectra_flight.engine import vehicle
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.vehicle import VEHICLE_CLASSES, VehicleInfo, detect_vehicle
from tests.synth import quad_hover_log


def _without(log, *keys):
    topics = {k: v for k, v in log.topics.items() if k not in keys}
    return dataclasses.replace(log, topics=topics)


def _with_params(log, **params):
    return dataclasses.replace(log, params={**log.params, **params})


def test_synthetic_quad():
    info = detect_vehicle(quad_hover_log())
    assert isinstance(info, VehicleInfo)
    assert info.vehicle_class == "multicopter"
    assert info.is_vtol is False
    assert info.airframe_id == 4001
    assert info.rotor_count == 4
    assert info.source == "vehicle_status.vehicle_type"
    assert info.firmware == "v1.16.2"
    assert info.hardware == "SYNTHETIC"
    assert info.sys_name == "PX4"
    assert info.rotor_positions_m[0] == pytest.approx((0.15, 0.15, 0.0))
    assert len(info.rotor_positions_m) == 4


def test_values_are_plain_python_types():
    info = detect_vehicle(quad_hover_log())
    assert type(info.airframe_id) is int
    assert type(info.rotor_count) is int
    assert type(info.is_vtol) is bool
    for pos in info.rotor_positions_m:
        assert isinstance(pos, tuple)
        assert all(type(v) is float for v in pos)


def test_fixed_wing_override():
    info = detect_vehicle(quad_hover_log(vehicle_type=2))
    assert info.vehicle_class == "fixed_wing"
    assert info.is_vtol is False


def test_vtol_override():
    info = detect_vehicle(quad_hover_log(is_vtol=True))
    assert info.vehicle_class == "vtol"
    assert info.is_vtol is True
    assert info.source == "vehicle_status.is_vtol"


def test_status_missing_falls_back_to_mav_type():
    log = _without(quad_hover_log(), ("vehicle_status", 0))
    info = detect_vehicle(log)
    assert info.vehicle_class == "multicopter"
    assert info.source == "param:MAV_TYPE"


def test_status_missing_ca_airframe_wins_over_mav_type():
    log = _with_params(_without(quad_hover_log(), ("vehicle_status", 0)), CA_AIRFRAME=2.0)
    info = detect_vehicle(log)
    assert info.vehicle_class == "vtol"
    assert info.is_vtol is True
    assert info.source == "param:CA_AIRFRAME"


def test_unknown_when_no_evidence():
    log = _without(quad_hover_log(), ("vehicle_status", 0))
    params = {k: v for k, v in log.params.items() if k not in ("MAV_TYPE", "CA_AIRFRAME")}
    info = detect_vehicle(dataclasses.replace(log, params=params))
    assert info.vehicle_class == "unknown"
    assert info.source == "unknown"
    assert info.vehicle_class in VEHICLE_CLASSES


def test_vehicle_type_unknown_value_falls_through_to_params():
    info = detect_vehicle(quad_hover_log(vehicle_type=0))
    assert info.vehicle_class == "multicopter"
    assert info.source == "param:MAV_TYPE"


def test_vehicle_type_is_the_value_while_armed():
    log = quad_hover_log()
    status = dict(log.topics[("vehicle_status", 0)])
    vtype = status["vehicle_type"].copy()
    vtype[status["timestamp"] < 4.0] = 2  # disarmed boot noise, must be ignored
    status["vehicle_type"] = vtype
    topics = {**log.topics, ("vehicle_status", 0): status}
    info = detect_vehicle(dataclasses.replace(log, topics=topics))
    assert info.vehicle_class == "multicopter"


def test_rotor_count_falls_back_to_finite_motor_outputs():
    log = quad_hover_log()
    params = {k: v for k, v in log.params.items() if not k.startswith("CA_ROTOR")}
    info = detect_vehicle(dataclasses.replace(log, params=params))
    assert info.rotor_count == 4  # outputs 4..11 are all-NaN and must not count
    assert info.rotor_positions_m == []


def test_firmware_unparseable_falls_back_to_ver_sw():
    log = quad_hover_log()
    info_dict = {k: v for k, v in log.info.items() if k != "ver_sw_release"}
    info_dict["ver_sw"] = "abc123"
    info = detect_vehicle(dataclasses.replace(log, info=info_dict))
    assert info.firmware == "abc123"


def test_fixed_wing_params_override_stale_rotary_status():
    """PX4 fixed-wing log with CA_AIRFRAME=1, is_vtol=0, and 1 pusher motor must classify as
    fixed_wing even when vehicle_status.vehicle_type stayed at 1."""
    log = _with_params(
        quad_hover_log(vehicle_type=1, is_vtol=False),
        CA_AIRFRAME=1.0,
        MAV_TYPE=1.0,
        CA_ROTOR_COUNT=1.0,
        SYS_AUTOSTART=2100.0,
    )
    info = detect_vehicle(log)
    assert info.vehicle_class == "fixed_wing"
    assert info.is_vtol is False
    assert info.source == "param:CA_AIRFRAME"


def test_required_topics_come_from_the_topic_map():
    assert {"vehicle_status", "actuator_motors"} <= vehicle.REQUIRED_TOPICS


@pytest.mark.reallog
def test_real_quad_log(quad_log):
    info = detect_vehicle(quad_log)
    assert info.vehicle_class == "multicopter"
    assert info.rotor_count == 4
    assert len(info.rotor_positions_m) == 4
    assert info.airframe_id == 4019
    assert info.firmware == "v1.16.2"
    assert info.hardware == "PX4_FMU_V6X"


@pytest.mark.reallog
def test_real_octo_log(octo_log_path):
    log = load_ulog(octo_log_path, vehicle.REQUIRED_TOPICS)
    info = detect_vehicle(log)
    assert info.vehicle_class == "multicopter"
    assert info.rotor_count == 8
    assert len(info.rotor_positions_m) == 8
    assert info.airframe_id == 12001
    assert np.isfinite(np.array(info.rotor_positions_m)).all()
