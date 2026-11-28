import dataclasses

import numpy as np
import pytest

from spectra_flight.engine import segments
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import Segment
from spectra_flight.engine.segments import (
    ABNORMAL_END_WINDOW_S,
    FlightSegments,
    segment_flight,
)
from tests.synth import EVENTS, quad_hover_log

TOL = 0.1  # one sample period of the 10 Hz status topics


def _edit(log, topic, **fields):
    data = dict(log.topics[(topic, 0)])
    data.update(fields)
    return dataclasses.replace(log, topics={**log.topics, (topic, 0): data})


def _drop_field(log, topic, field):
    data = {k: v for k, v in log.topics[(topic, 0)].items() if k != field}
    return dataclasses.replace(log, topics={**log.topics, (topic, 0): data})


def _without(log, *keys):
    return dataclasses.replace(log, topics={k: v for k, v in log.topics.items() if k not in keys})


def test_synthetic_flight():
    seg = segment_flight(quad_hover_log())
    assert isinstance(seg, FlightSegments)
    assert len(seg.armed) == 1
    assert seg.armed[0].kind == "armed"
    assert seg.armed[0].t0 == pytest.approx(EVENTS["arm"], abs=TOL)
    assert seg.armed[0].t1 == pytest.approx(EVENTS["disarm"], abs=TOL)
    assert len(seg.in_air) == 1
    assert seg.in_air[0].kind == "in_air"
    assert seg.in_air[0].t0 == pytest.approx(EVENTS["takeoff"], abs=TOL)
    assert seg.in_air[0].t1 == pytest.approx(EVENTS["land"], abs=TOL)
    assert [m.name for m in seg.modes] == ["POSCTL", "AUTO_MISSION"]
    assert all(m.kind == "mode" for m in seg.modes)
    assert seg.modes[0].t0 == pytest.approx(EVENTS["arm"], abs=TOL)
    assert seg.modes[0].t1 == pytest.approx(EVENTS["mission"], abs=TOL)
    assert seg.modes[1].t0 == pytest.approx(EVENTS["mission"], abs=TOL)
    assert seg.modes[1].t1 == pytest.approx(EVENTS["disarm"], abs=TOL)
    assert seg.takeoff_t == pytest.approx(EVENTS["takeoff"], abs=TOL)
    assert seg.landing_t == pytest.approx(EVENTS["land"], abs=TOL)
    assert seg.abnormal_end is None


def test_all_is_flat_and_sorted_and_in_mode_filters():
    seg = segment_flight(quad_hover_log())
    flat = seg.all()
    assert len(flat) == 1 + 1 + 2
    assert [s.t0 for s in flat] == sorted(s.t0 for s in flat)
    assert [s.name for s in seg.in_mode("AUTO_MISSION")] == ["AUTO_MISSION"]
    assert seg.in_mode("ACRO") == []


def test_plain_python_floats():
    seg = segment_flight(quad_hover_log())
    for s in seg.all():
        assert type(s.t0) is float and type(s.t1) is float
    assert type(seg.takeoff_t) is float


def test_log_ends_in_air():
    log = quad_hover_log(end_in_air=True)
    seg = segment_flight(log)
    assert seg.landing_t is None
    assert seg.takeoff_t == pytest.approx(EVENTS["takeoff"], abs=TOL)
    ab = seg.abnormal_end
    assert isinstance(ab, Segment)
    assert ab.kind == "abnormal_end"
    assert ab.name == "log_ends_in_air"
    assert ab.t1 == pytest.approx(log.duration_s, abs=1.0)
    assert ab.t1 - ab.t0 == pytest.approx(ABNORMAL_END_WINDOW_S)
    assert ab in seg.all()


def test_log_ends_in_air_tolerates_small_eof_topic_skew():
    """Disarming or losing a topic within END_TOLERANCE_S of EOF while still not landed must
    still register log_ends_in_air (regression from public log e8a25ffb)."""
    log = quad_hover_log(end_in_air=True)
    # Disarm 0.3 s before the final sample (longer than MIN_SEGMENT_S=0.2, within END_TOLERANCE_S)
    st = dict(log.topics[("vehicle_status", 0)])
    t = st["timestamp"]
    arm = st["arming_state"].copy()
    arm[t >= log.duration_s - 0.3] = 1
    st["arming_state"] = arm
    skewed = dataclasses.replace(log, topics={**log.topics, ("vehicle_status", 0): st})
    seg = segment_flight(skewed)
    assert seg.abnormal_end is not None and seg.abnormal_end.name == "log_ends_in_air"
    assert seg.landing_t is None


def test_never_armed():
    seg = segment_flight(quad_hover_log(never_armed=True))
    assert seg.armed == [] and seg.in_air == [] and seg.modes == []
    assert seg.takeoff_t is None and seg.landing_t is None
    assert seg.abnormal_end is None
    assert seg.all() == []


def test_mode_flicker_shorter_than_min_is_merged():
    seg = segment_flight(quad_hover_log(mode_flicker=True))
    assert [m.name for m in seg.modes] == ["POSCTL", "AUTO_MISSION"]
    assert seg.modes[0].t1 == pytest.approx(EVENTS["mission"], abs=TOL)


def test_missing_land_detector_falls_back_to_armed():
    log = _without(quad_hover_log(), ("vehicle_land_detected", 0))
    seg = segment_flight(log)
    assert [(s.t0, s.t1) for s in seg.in_air] == [(s.t0, s.t1) for s in seg.armed]
    assert seg.takeoff_t == pytest.approx(EVENTS["arm"], abs=TOL)


def test_missing_nav_state_gives_no_modes():
    seg = segment_flight(_drop_field(quad_hover_log(), "vehicle_status", "nav_state"))
    assert seg.modes == []
    assert len(seg.armed) == 1


def test_failsafe_then_normal_landing_is_not_abnormal():
    log = quad_hover_log()
    t = log.topics[("vehicle_status", 0)]["timestamp"]
    failsafe = ((t >= 50.0) & (t < 55.0)).astype(np.int8)
    seg = segment_flight(_edit(log, "vehicle_status", failsafe=failsafe))
    assert seg.abnormal_end is None
    assert seg.landing_t == pytest.approx(EVENTS["land"], abs=TOL)


def test_attitude_failure_in_air_is_abnormal_end():
    seg = segment_flight(quad_hover_log(failure_roll_s=70.0))
    ab = seg.abnormal_end
    assert ab is not None and ab.name == "attitude_failure"
    assert ab.kind == "abnormal_end"
    assert ab.t1 == pytest.approx(70.0, abs=TOL)
    assert ab.t1 - ab.t0 == pytest.approx(ABNORMAL_END_WINDOW_S)


def test_pitch_bit_also_counts_and_other_bits_do_not():
    log = quad_hover_log()
    n = len(log.topics[("vehicle_status", 0)]["timestamp"])
    t = log.topics[("vehicle_status", 0)]["timestamp"]
    pitch = np.where(t >= 40.0, 2, 0).astype(np.uint16)
    assert segment_flight(
        _edit(log, "vehicle_status", failure_detector_status=pitch)
    ).abnormal_end.name == "attitude_failure"
    other = np.where(t >= 40.0, 4 | 8 | 128, 0).astype(np.uint16)  # ALT | EXT | MOTOR
    assert n == len(other)
    assert segment_flight(
        _edit(log, "vehicle_status", failure_detector_status=other)
    ).abnormal_end is None


def test_attitude_failure_takes_precedence_over_log_ends_in_air():
    log = quad_hover_log(end_in_air=True, failure_roll_s=70.0)
    ab = segment_flight(log).abnormal_end
    assert ab.name == "attitude_failure"
    assert ab.t1 == pytest.approx(70.0, abs=TOL)
    assert ab.t1 - ab.t0 == pytest.approx(ABNORMAL_END_WINDOW_S)


def test_failure_on_ground_is_not_abnormal():
    log = quad_hover_log()
    t = log.topics[("vehicle_status", 0)]["timestamp"]
    flag = ((t >= 6.0) & (t < 7.0)).astype(np.uint16)  # armed, still landed
    seg = segment_flight(_edit(log, "vehicle_status", failure_detector_status=flag))
    assert seg.abnormal_end is None


def test_abnormal_window_is_clipped_to_zero():
    ab = segment_flight(quad_hover_log(failure_roll_s=9.0)).abnormal_end
    assert ab.t0 == 0.0
    assert ab.t1 == pytest.approx(9.0, abs=TOL)


def test_missing_failure_detector_field_is_skipped_quietly():
    log = quad_hover_log(failure_roll_s=70.0)
    log = _drop_field(log, "vehicle_status", "failure_detector_status")
    assert segment_flight(log).abnormal_end is None


def test_short_failure_blip_is_ignored():
    log = quad_hover_log()
    flag = np.zeros_like(log.topics[("vehicle_status", 0)]["failure_detector_status"])
    flag[500] = 1  # a single 0.1 s sample at 50 s
    seg = segment_flight(_edit(log, "vehicle_status", failure_detector_status=flag))
    assert seg.abnormal_end is None


def test_required_topics_come_from_the_topic_map():
    assert {"vehicle_status", "vehicle_land_detected"} <= segments.REQUIRED_TOPICS


@pytest.mark.reallog
def test_real_quad_log(quad_log):
    seg = segment_flight(quad_log)
    assert len(seg.armed) >= 1
    assert len(seg.in_air) >= 1
    assert seg.takeoff_t is not None and seg.landing_t is not None
    assert seg.takeoff_t < seg.landing_t
    assert seg.modes
    assert all(s.t1 > s.t0 for s in seg.all())
    assert seg.abnormal_end is None  # an RTL failsafe and a normal landing are not an abnormal end


@pytest.mark.reallog
def test_real_octo_log(octo_log_path):
    log = load_ulog(octo_log_path, segments.REQUIRED_TOPICS)
    seg = segment_flight(log)
    assert len(seg.armed) >= 1
    assert len(seg.in_air) >= 1
    assert seg.takeoff_t is not None and seg.landing_t is not None
    assert seg.takeoff_t < seg.landing_t
