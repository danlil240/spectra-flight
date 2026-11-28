import dataclasses
import functools
import json
import math

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers import tuning
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.tuning import limits
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import EVENTS, quad_hover_log

AXES = ("roll", "pitch", "yaw")
HULL = (8.0, 110.0)
AIR_S = EVENTS["land"] - EVENTS["takeoff"]  # 102 s


def _run(log, segments=None):
    ctx = AnalysisContext(log, detect_vehicle(log), segments or segment_flight(log))
    return run_analyzers(ctx, [limits.ANALYZER])


def _finding(out, name):
    return next(f for f in out.findings if f.id == f"tuning.limits.{name}")


def _with_allocator(log, yaw_from_s=None, yaw_s=10.0):
    """The log with its control_allocator_status replaced by a 50 Hz one whose yaw torque is
    unallocated (0.1) for `yaw_s` seconds from `yaw_from_s`, every axis allocated otherwise."""
    t = np.arange(int(log.duration_s * 50)) / 50.0
    zero = np.zeros(len(t))
    yaw = zero.copy()
    if yaw_from_s is not None:
        yaw[(t >= yaw_from_s) & (t < yaw_from_s + yaw_s)] = 0.1
    topics = dict(log.topics)
    topics[("control_allocator_status", 0)] = {
        "timestamp": t, "unallocated_torque[0]": zero, "unallocated_torque[1]": zero.copy(),
        "unallocated_torque[2]": yaw,
    }
    return dataclasses.replace(log, topics=topics, logged_topics=sorted(topics))


@functools.cache
def _synth(**overrides):
    return _run(quad_hover_log(**overrides))


# --- the synthetic knobs -----------------------------------------------------------------------
def test_the_knobs_default_to_the_clean_flight():
    log = quad_hover_log()
    assert ("rate_ctrl_status", 0) not in log.topics
    allocator = log.topics[("control_allocator_status", 0)]
    assert all(np.all(allocator[f"unallocated_torque[{i}]"] == 0.0) for i in range(3))
    assert log.params["MC_RR_INT_LIM"] == 0.3
    controls = log.topics[("actuator_motors", 0)]["control[0]"]
    t = log.topics[("actuator_motors", 0)]["timestamp"]
    assert np.nanmax(controls[(t >= 8.0) & (t <= 110.0)]) < 0.99


def test_motor_saturation_knob_pins_motor_0_at_full():
    log = quad_hover_log(motor_saturation_s=5.0)
    motors = log.topics[("actuator_motors", 0)]
    t, c0 = motors["timestamp"], motors["control[0]"]
    assert np.all(c0[(t >= 30.0) & (t < 35.0)] == 1.0)
    assert np.all(c0[(t >= 36.0) & (t < 100.0)] < 0.99)


def test_integrator_windup_knob_adds_the_integrators():
    log = quad_hover_log(integrator_windup=True)
    status = log.topics[("rate_ctrl_status", 0)]
    t = status["timestamp"]
    assert np.median(np.diff(t)) == pytest.approx(1 / 50)
    inside = (t >= 30.0) & (t < 40.0)
    assert np.allclose(status["rollspeed_integ"][inside], 0.95 * 0.3)
    assert np.all(status["rollspeed_integ"][~inside] == 0.0)
    assert np.all(status["pitchspeed_integ"] == 0.0)
    assert np.all(status["yawspeed_integ"] == 0.0)


# --- motors ------------------------------------------------------------------------------------
def test_five_seconds_at_full_is_measured_as_a_fraction_of_air_time():
    out, _ = _synth(motor_saturation_s=5.0)
    f = _finding(out, "motors")
    assert f.value == pytest.approx(5.0 / AIR_S * 100.0, abs=1.0)
    assert f.unit == "%" and f.limit == 5.0 and f.limit_kind == "max"
    assert f.level == "pass"  # 4.9 % is not above the 5 % limit
    assert "motor 1" in f.detail.lower()
    assert "250 Hz" in f.detail
    w0, w1 = f.window
    assert 30.0 <= w0 and w1 <= 35.0 + 1e-9 and w1 - w0 == pytest.approx(5.0)
    assert out.measures["limits.motors.at_limit_fraction"] == pytest.approx(f.value / 100.0)


def test_ten_seconds_at_full_is_a_warning():
    out, _ = _synth(motor_saturation_s=10.0)
    f = _finding(out, "motors")
    assert f.value == pytest.approx(10.0 / AIR_S * 100.0, abs=1.0)
    assert f.level == "warning"
    w0, w1 = f.window
    assert 30.0 <= w0 and w1 <= 40.0 + 1e-9


def test_the_clean_flight_passes():
    out, na = _synth()
    f = _finding(out, "motors")
    assert f.level == "pass"
    assert f.value == 0.0
    assert f.window == HULL
    assert "no motor" in f.detail.lower()
    torque = _finding(out, "torque")
    assert torque.level == "pass" and torque.value == 0.0 and torque.window == HULL
    assert len(na) == 3 and all("integ" in r["reason"] for r in na)  # no rate_ctrl_status


def test_motor_plot_shows_every_motor_over_the_window():
    out, _ = _synth(motor_saturation_s=10.0)
    f = _finding(out, "motors")
    plot = next(p for p in out.plots if p.id == f.plot)
    assert plot.window == f.window
    assert plot.panels[0].signals == [f"actuator_motors.control[{i}]" for i in range(4)]


# --- integrators -------------------------------------------------------------------------------
def test_a_wound_up_roll_integrator_is_a_warning():
    out, na = _synth(integrator_windup=True)
    f = _finding(out, "integrator.roll")
    assert f.value == pytest.approx(10.0 / AIR_S * 100.0, abs=1.0)
    assert f.level == "warning"
    assert "MC_RR_INT_LIM" in f.detail
    w0, w1 = f.window
    assert 30.0 <= w0 and w1 <= 40.0 + 1e-9
    assert f.signals == ["rate_ctrl_status.rollspeed_integ"]
    for axis in ("pitch", "yaw"):
        g = _finding(out, f"integrator.{axis}")
        assert g.level == "pass" and g.value == 0.0 and g.window == HULL
    assert not any("integ" in r["reason"] for r in na)


def test_no_rate_ctrl_status_costs_only_the_integrators():
    out, na = _synth()
    assert {f.id for f in out.findings} == {"tuning.limits.motors", "tuning.limits.torque"}
    assert len(na) == 3
    for axis, r in zip(AXES, na, strict=True):
        assert r["analyzer"] == "limits"
        assert axis in r["reason"] and "integ" in r["reason"]


def test_a_missing_integrator_limit_costs_only_that_axis():
    log = quad_hover_log(integrator_windup=True)
    log = dataclasses.replace(
        log, params={k: v for k, v in log.params.items() if k != "MC_PR_INT_LIM"}
    )
    out, na = _run(log)
    ids = {f.id for f in out.findings}
    assert "tuning.limits.integrator.roll" in ids and "tuning.limits.integrator.yaw" in ids
    assert "tuning.limits.integrator.pitch" not in ids
    integ = [r["reason"] for r in na if "integ" in r["reason"] or "INT_LIM" in r["reason"]]
    assert len(integ) == 1 and "MC_PR_INT_LIM" in integ[0]


# --- unallocated torque ------------------------------------------------------------------------
def test_unallocated_yaw_torque_is_a_warning_and_named_per_axis():
    out, _ = _run(_with_allocator(quad_hover_log(), yaw_from_s=50.0))
    f = _finding(out, "torque")
    assert f.value == pytest.approx(10.0 / AIR_S * 100.0, abs=1.0)
    assert f.level == "warning"
    assert "yaw" in f.detail
    w0, w1 = f.window
    assert 50.0 <= w0 and w1 <= 60.0 + 1e-9
    assert f.signals == [f"control_allocator_status.unallocated_torque[{i}]" for i in range(3)]


# --- not applicable and the rest ---------------------------------------------------------------
def test_pwm_outputs_only_cost_the_motors():
    log = quad_hover_log(integrator_windup=True)
    topics = {k: v for k, v in log.topics.items() if k[0] != "actuator_motors"}
    t = log.topics[("actuator_motors", 0)]["timestamp"]
    topics[("actuator_outputs", 0)] = {
        "timestamp": t, **{f"output[{i}]": np.full(len(t), 1500.0) for i in range(4)}
    }
    out, na = _run(dataclasses.replace(log, topics=topics, logged_topics=sorted(topics)))
    assert "tuning.limits.motors" not in {f.id for f in out.findings}
    assert len(na) == 1 and "actuator_motors" in na[0]["reason"]


def test_no_allocator_status_costs_only_the_torque():
    log = quad_hover_log(integrator_windup=True)
    topics = {k: v for k, v in log.topics.items() if k[0] != "control_allocator_status"}
    out, na = _run(dataclasses.replace(log, topics=topics, logged_topics=sorted(topics)))
    assert "tuning.limits.torque" not in {f.id for f in out.findings}
    assert len(out.findings) == 4
    assert len(na) == 1 and "allocator.unallocated_torque" in na[0]["reason"]


def test_values_are_plain_python():
    out, _ = _run(_with_allocator(quad_hover_log(integrator_windup=True), yaw_from_s=50.0))
    assert len(out.findings) == 5
    for value in out.measures.values():
        assert type(value) is float and math.isfinite(value)
    for f in out.findings:
        assert type(f.value) is float and type(f.limit) is float
        assert all(type(w) is float for w in f.window)
    json.dumps([dataclasses.asdict(f) for f in out.findings])


def test_no_flight_is_not_applicable():
    out, na = _run(quad_hover_log(never_armed=True, integrator_windup=True))
    assert out.findings == []
    assert len(na) == 1 and "in-air" in na[0]["reason"]


def test_registered_for_multicopters_only():
    assert limits.ANALYZER in tuning.ANALYZERS
    assert limits.ANALYZER in analyzers.ALL
    assert limits.ANALYZER.name == "limits"
    assert limits.ANALYZER.job == "tuning"
    assert limits.ANALYZER.vehicle_classes == ("multicopter", "fixed_wing")


# --- public logs -------------------------------------------------------------------------------
def _real(path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    out, na = _run(load_ulog(path, topics))
    assert na == []
    return out


@pytest.mark.reallog
def test_unstable_quad_runs_its_motors_into_their_limits(fifo_unstable_path):
    out = _real(fifo_unstable_path)
    motors = _finding(out, "motors")
    assert motors.level == "warning"
    assert motors.value == pytest.approx(43.8, abs=3.0)
    assert "Motor 4" in motors.detail
    torque = _finding(out, "torque")
    assert torque.level == "warning" and torque.value == pytest.approx(62.5, abs=5.0)


@pytest.mark.reallog
def test_clean_quad_stays_inside_its_limits(fifo_clean_path):
    out = _real(fifo_clean_path)
    for name in ("motors", "torque", *(f"integrator.{a}" for a in AXES)):
        f = _finding(out, name)
        assert f.level == "pass" and f.value < 5.0, f.detail


@pytest.mark.reallog
def test_vibrating_quad_winds_up_its_roll_integrator(fifo_vibrating_path):
    out = _real(fifo_vibrating_path)
    roll = _finding(out, "integrator.roll")
    assert roll.level == "warning" and roll.value == pytest.approx(12.7, abs=2.0)
    assert "MC_RR_INT_LIM 0.30" in roll.detail
    pitch = _finding(out, "integrator.pitch")
    assert pitch.level == "pass" and pitch.value == pytest.approx(2.8, abs=1.0)
    assert _finding(out, "motors").level == "pass"
    assert _finding(out, "motors").value == pytest.approx(1.3, abs=0.5)
    assert _finding(out, "torque").value == 0.0


@pytest.mark.reallog
def test_octo_fifo_motors_at_zero_through_the_landing(fifo_octo_path):
    # Not an in-flight limit: from 31 s motors 2 and 5 sit at zero through the descent and
    # touchdown, and the land detector reports ground contact only at 37.5 s, when the log
    # ends. The in-air time includes those 6 s (the deferred land-detector item); pinned as is.
    out = _real(fifo_octo_path)
    motors = _finding(out, "motors")
    assert motors.level == "warning"
    assert motors.value == pytest.approx(17.6, abs=2.0)
    assert motors.detail.startswith(
        "Motor 5 is at a limit for 17.6 % of the air time (0.5 % at full, 17.1 % at zero)"
    )
    assert motors.window[0] >= 30.0
    torque = _finding(out, "torque")
    assert torque.level == "pass" and torque.value == pytest.approx(1.8, abs=0.5)


@pytest.mark.reallog
def test_octo_fifo_quiet_and_octo_logs_stay_inside_their_limits(
    fifo_octo_quiet_path, octo_log_path
):
    out = _real(fifo_octo_quiet_path)
    assert _finding(out, "motors").level == "pass"
    assert _finding(out, "motors").value == pytest.approx(0.9, abs=0.5)
    assert _finding(out, "torque").value == 0.0
    out = _real(octo_log_path)
    motors = _finding(out, "motors")
    assert motors.value == 0.0 and "No motor reaches a limit" in motors.detail
    assert "commands logged at 270 Hz" in motors.detail
    for name in ("torque", *(f"integrator.{a}" for a in AXES)):
        assert _finding(out, name).value == 0.0, name


@pytest.mark.reallog
def test_quad_log_motors_at_10_hz_are_counted_with_their_rate(quad_log_path):
    out = _real(quad_log_path)
    motors = _finding(out, "motors")
    assert motors.level == "pass" and motors.value == pytest.approx(0.16, abs=0.1)
    assert "commands logged at 10 Hz" in motors.detail
    assert _finding(out, "torque").value == 0.0
