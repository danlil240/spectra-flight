"""VTOL subtype detection, phase segmentation, check `phase` selection, and frame adapters."""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.tuning.attitude import quat_to_euler
from spectra_flight.engine.analyzers.vtol.frames import (
    quat_mc_to_fw,
    standard_hover_log,
    tailsitter_fw_log,
    vec_mc_to_fw,
)
from spectra_flight.engine.check_selection import Clause, parse_when, selection_spans
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth_fw import _euler_to_quat
from tests.synth_vtol import _quat_fw_to_mc, _vec_fw_to_mc, vtol_flight_log


@pytest.mark.parametrize("vtol_type", ["standard", "tiltrotor", "tailsitter"])
def test_detect_vehicle_all_three_vtol_types(vtol_type):
    log = vtol_flight_log(vtol_type=vtol_type)
    info = detect_vehicle(log)
    assert info.vehicle_class == "vtol"
    assert info.is_vtol is True
    assert info.vtol_type == vtol_type


def test_detect_vtol_subtype_fallbacks():
    # Without is_vtol_tailsitter or VT_TYPE, CA_AIRFRAME decides
    log = vtol_flight_log(vtol_type="tiltrotor")
    params = {k: v for k, v in log.params.items() if k != "VT_TYPE"}
    info = detect_vehicle(dataclasses.replace(log, params=params))
    assert info.vtol_type == "tiltrotor"

    # Without VT_TYPE or CA_AIRFRAME, MAV_TYPE decides
    params = {k: v for k, v in params.items() if k != "CA_AIRFRAME"}
    params["MAV_TYPE"] = 22.0  # MAV_TYPE_VTOL_FIXEDROTOR (standard)
    info = detect_vehicle(dataclasses.replace(log, params=params))
    assert info.vtol_type == "standard"

    # With no subtype evidence, reports "unknown" honestly
    params.pop("MAV_TYPE")
    info = detect_vehicle(dataclasses.replace(log, params=params))
    assert info.vehicle_class == "vtol"
    assert info.vtol_type == "unknown"


@pytest.mark.parametrize("use_vtol_topic", [True, False])
def test_phase_segmentation_primary_and_fallback(use_vtol_topic):
    log = vtol_flight_log(vtol_type="standard", use_vtol_status_topic=use_vtol_topic)
    seg = segment_flight(log)
    names = [p.name for p in seg.phases]
    assert names == ["hover", "transition_to_fw", "cruise", "transition_to_mc", "hover"]
    assert all(p.kind == "phase" for p in seg.phases)
    # Clipped to in_air: first hover starts at takeoff (~4 s), last ends at landing (~144 s)
    assert seg.phases[0].t0 == pytest.approx(4.0, abs=0.2)
    assert seg.phases[-1].t1 == pytest.approx(144.0, abs=0.2)
    assert seg.in_phase("cruise")[0].t0 == pytest.approx(52.0, abs=0.2)
    assert seg.in_phase("cruise")[0].t1 == pytest.approx(118.0, abs=0.2)
    # All phases included in seg.all()
    assert sum(1 for s in seg.all() if s.kind == "phase") == 5


def test_when_phase_parsing_and_selection_spans():
    assert parse_when("phase == hover") == (Clause("phase", "==", "hover"),)
    assert parse_when("phase == fw") == (Clause("phase", "==", "cruise"),)
    assert parse_when("phase == transition") == (
        Clause("phase", "in", ("transition_to_fw", "transition_to_mc")),
    )
    assert parse_when("phase in [mc, transition]") == (
        Clause("phase", "in", ("hover", "transition_to_fw", "transition_to_mc")),
    )

    log = vtol_flight_log(vtol_type="standard")
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    cruise_spans = selection_spans(parse_when("phase == cruise"), ctx, "mode")
    assert len(cruise_spans) == 1
    assert cruise_spans[0][0] == pytest.approx(52.0, abs=0.2)
    assert cruise_spans[0][1] == pytest.approx(118.0, abs=0.2)

    tr_spans = selection_spans(parse_when("phase == transition"), ctx, "mode")
    assert len(tr_spans) == 2
    assert tr_spans[0][0] == pytest.approx(46.0, abs=0.2)
    assert tr_spans[1][0] == pytest.approx(118.0, abs=0.2)


def test_tailsitter_quaternion_and_vector_roundtrip_and_bank_accuracy():
    roll = np.radians([0.0, 25.0, -35.0, 15.0])
    pitch = np.radians([0.0, 5.0, -8.0, 12.0])
    yaw = np.radians([0.0, 45.0, -110.0, 170.0])
    q_fw = _euler_to_quat(roll, pitch, yaw)
    q_mc = _quat_fw_to_mc(q_fw)
    q_back = quat_mc_to_fw(q_mc)

    euler_back = quat_to_euler(q_back)
    assert np.allclose(euler_back[0], roll, atol=1e-10)
    assert np.allclose(euler_back[1], pitch, atol=1e-10)
    # Yaw modulo 2*pi
    dyaw = (euler_back[2] - yaw + math.pi) % (2.0 * math.pi) - math.pi
    assert np.allclose(dyaw, 0.0, atol=1e-10)

    # Vector roundtrip: v_fw -> v_mc -> v_fw
    vx, vy, vz = np.array([0.4, -0.2]), np.array([0.1, 0.5]), np.array([-0.3, 0.2])
    mx, my, mz = _vec_fw_to_mc(vx, vy, vz)
    rx, ry, rz = vec_mc_to_fw(mx, my, mz)
    assert np.allclose(rx, vx)
    assert np.allclose(ry, vy)
    assert np.allclose(rz, vz)

    # Tailsitter log adapter rotates topics without mutating original
    log = vtol_flight_log(vtol_type="tailsitter")
    raw_q0 = log.topics[("vehicle_attitude", 0)]["q[0]"].copy()
    fw_log, repls = tailsitter_fw_log(log)
    assert np.array_equal(log.topics[("vehicle_attitude", 0)]["q[0]"], raw_q0)
    assert "vehicle_angular_velocity.xyz[0]" in repls
    assert "vehicle_rates_setpoint.roll" in repls


def test_standard_hover_log_masks_pusher_but_keeps_failed_lift_motor():
    # Pusher motor 4 masked via CA_ROTOR4_AX/AZ
    log = vtol_flight_log(vtol_type="standard")
    seg = segment_flight(log)
    hlog = standard_hover_log(log, seg.phase_spans("hover"), seg.phase_spans("cruise"))
    assert np.all(np.isnan(hlog.topics[("actuator_motors", 0)]["control[4]"]))
    assert np.all(np.isfinite(hlog.topics[("actuator_motors", 0)]["control[0]"]))

    # Fallback without CA_ROTOR*_AX/AZ: still masks pusher 4 (idle in hover, active in cruise),
    # while keeping a dead lift motor 0 (idle in hover AND idle in cruise) visible!
    params = {k: v for k, v in log.params.items() if not (k.endswith("_AX") or k.endswith("_AZ"))}
    m = dict(log.topics[("actuator_motors", 0)])
    m["control[0]"] = np.zeros_like(m["control[0]"])  # dead lift motor
    dead_log = dataclasses.replace(
        log, params=params, topics={**log.topics, ("actuator_motors", 0): m}
    )
    hlog2 = standard_hover_log(dead_log, seg.phase_spans("hover"), seg.phase_spans("cruise"))
    assert np.all(np.isnan(hlog2.topics[("actuator_motors", 0)]["control[4]"]))
    assert np.all(np.isfinite(hlog2.topics[("actuator_motors", 0)]["control[0]"]))
