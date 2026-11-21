"""The drag fit's samples: what prepare_samples keeps from a flight, and why it gives none."""

import dataclasses

import numpy as np
import pytest

from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.drag.samples import (
    EDGE_TRIM_S,
    FIT_RATE_HZ,
    MIN_HEIGHT_M,
    prepare_samples,
)
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth import DRAG_EVENTS, drag_flight_log, quad_hover_log


def context(log, vehicle_data=None):
    return AnalysisContext(log, detect_vehicle(log), segment_flight(log), vehicle_data=vehicle_data)


def without(log, topic):
    return dataclasses.replace(log, topics={k: v for k, v in log.topics.items() if k[0] != topic})


@pytest.fixture(scope="module")
def flight():
    return drag_flight_log()


@pytest.fixture(scope="module")
def samples(flight):
    found, reason = prepare_samples(context(flight))
    assert found is not None, reason
    return found


def test_samples_keep_the_legs(flight, samples):
    s = samples
    n = len(s.t)
    assert n > 1000
    assert s.v_ned.shape == (n, 3) and s.r_bn.shape == (n, 3, 3) and s.f_xy.shape == (n, 2)
    assert s.yaw.shape == s.f_z.shape == s.rho.shape == s.tilt.shape == (n,)
    assert np.all(np.diff(s.t) > 0)
    assert np.allclose(np.diff(s.t).min(), 1.0 / FIT_RATE_HZ)
    pos = flight.topics[("vehicle_local_position", 0)]
    height = -np.interp(s.t, pos["timestamp"], pos["z"])
    assert height.min() >= MIN_HEIGHT_M
    assert s.t.min() >= DRAG_EVENTS["takeoff"] + EDGE_TRIM_S
    assert s.t.max() <= DRAG_EVENTS["land"] - EDGE_TRIM_S
    yaw_deg = np.degrees(s.yaw)
    for yaw in (0.0, 90.0, 180.0, 270.0):
        off = np.abs((yaw_deg - yaw + 180.0) % 360.0 - 180.0)
        assert np.count_nonzero(off < 2.0) > 100, yaw
    assert len(s.stretches) == 1
    assert s.rho == pytest.approx(1.18)
    assert (s.rho_source, s.accel_source) == ("logged", "vehicle_acceleration")
    assert s.autopilot_wind is None and s.wind_fusion is None
    # the body specific force is the drag, so the fast legs show up in f_xy
    assert np.abs(s.f_xy).max() > 3.0
    assert np.median(s.f_z) == pytest.approx(-9.8, abs=0.5)


def test_samples_drop_fast_rotation(flight, samples):
    rate = flight.topics[("vehicle_angular_velocity", 0)]
    norm = np.sqrt(sum(rate[f"xyz[{i}]"] ** 2 for i in range(3)))
    fast = rate["timestamp"][norm > 1.5]
    assert len(fast) > 0
    i = np.clip(np.searchsorted(samples.t, fast), 1, len(samples.t) - 1)
    nearest = np.minimum(np.abs(samples.t[i] - fast), np.abs(samples.t[i - 1] - fast))
    assert nearest.min() >= 0.45 / FIT_RATE_HZ  # no kept bin holds a fast sample


def test_gaps_are_not_bridged(flight, samples):
    topics = dict(flight.topics)
    pos = dict(topics[("vehicle_local_position", 0)])
    gap = (200.0, 202.0)
    vx = pos["vx"].copy()
    vx[(pos["timestamp"] >= gap[0]) & (pos["timestamp"] < gap[1])] = np.nan
    pos["vx"] = vx
    topics[("vehicle_local_position", 0)] = pos
    s, reason = prepare_samples(context(dataclasses.replace(flight, topics=topics)))
    assert s is not None, reason
    assert len(s.stretches) == len(samples.stretches) + 1
    assert any(t1 <= gap[0] for _, t1 in s.stretches)
    assert any(t0 >= gap[1] for t0, _ in s.stretches)
    assert not np.any((s.t > gap[0] - 0.25) & (s.t < gap[1] + 0.25))


def test_fallbacks(flight):
    s, reason = prepare_samples(context(without(flight, "vehicle_air_data")))
    assert s is not None, reason
    assert s.rho_source == "default"
    assert np.all(s.rho == 1.225)

    s, reason = prepare_samples(context(drag_flight_log(accel_topic="sensor_combined")))
    assert s is not None, reason
    assert s.accel_source == "sensor_combined"

    # without the measured rate, the rate comes from the attitude
    s, reason = prepare_samples(context(without(flight, "vehicle_angular_velocity")))
    assert s is not None, reason
    assert len(s.t) > 1000


def _with_specific_force(log):
    """The hover log plus a level 100 Hz vehicle_acceleration (it has none of its own)."""
    t = np.arange(int(log.duration_s * 100)) / 100.0
    topics = dict(log.topics)
    topics[("vehicle_acceleration", 0)] = {
        "timestamp": t, "xyz[0]": np.zeros(len(t)), "xyz[1]": np.zeros(len(t)),
        "xyz[2]": np.full(len(t), -9.80665),
    }
    return dataclasses.replace(log, topics=topics)


def test_hover_flight_gives_samples():
    # quad_hover_log climbs to about 10.5 m and flies no legs; speed is the grade's business
    s, reason = prepare_samples(context(_with_specific_force(quad_hover_log())))
    assert s is not None, reason
    assert len(s.stretches) == 1


def test_reasons():
    hover = _with_specific_force(quad_hover_log())
    assert prepare_samples(context(quad_hover_log())) == (None, "no specific force")
    assert prepare_samples(context(without(hover, "vehicle_attitude"))) == (None, "no attitude")
    # 2 propeller diameters: 12 m, above the hover's 10.5 m
    s, reason = prepare_samples(context(hover, VehicleData(prop_diameter_m=6.0)))
    assert s is None and reason.startswith("no in-air time above 12 m")
    # never less than 1 m
    s, reason = prepare_samples(context(hover, VehicleData(prop_diameter_m=0.1)))
    assert s is not None, reason
    never_flew = quad_hover_log(never_armed=True)
    s, reason = prepare_samples(context(_with_specific_force(never_flew)))
    assert s is None and reason.startswith(f"no in-air time above {MIN_HEIGHT_M:g} m")


def test_autopilot_wind():
    s, reason = prepare_samples(context(drag_flight_log(autopilot_wind="drag")))
    assert s is not None, reason
    assert s.wind_fusion == "drag"
    assert s.autopilot_wind.shape == (len(s.t), 2)
    assert s.autopilot_wind == pytest.approx(np.tile([3.0, -2.0], (len(s.t), 1)))

    log = drag_flight_log(autopilot_wind="airspeed")
    s, _ = prepare_samples(context(log))
    assert s.wind_fusion == "airspeed"
    # EKF2_ARSP_THR > 0 alone is not airspeed fusion: without airspeed data in the log, the
    # wind is not taken from it (nor from drag fusion, which is off here)
    assert log.params["EKF2_ARSP_THR"] > 0
    s, _ = prepare_samples(context(without(log, "airspeed_validated")))
    assert s.wind_fusion is None
    s, _ = prepare_samples(context(dataclasses.replace(
        without(log, "airspeed_validated"), params={**log.params, "EKF2_DRAG_CTRL": 1.0})))
    assert s.wind_fusion == "drag"
