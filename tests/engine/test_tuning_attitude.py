import dataclasses
import functools
import math

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.tuning import step, tracking
from spectra_flight.engine.analyzers.tuning.attitude import (
    attitude_error,
    attitude_signals,
    quat_to_euler,
)
from spectra_flight.engine.analyzers.tuning.loops import LOOPS, loop_pair
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import EVENTS, _euler_to_quaternion, other_reasons, quad_hover_log

AXES = ("roll", "pitch", "yaw")
ZETA = 0.6
OVERSHOOT = math.exp(-ZETA * math.pi / math.sqrt(1 - ZETA**2))  # 9.48 %


def _ctx(log):
    return AnalysisContext(log, detect_vehicle(log), segment_flight(log))


def _run(log, analyzer_list):
    return run_analyzers(_ctx(log), analyzer_list)


def _quat_mul(a, b):
    """Hamilton product of [w, x, y, z] quaternions, shape (4, n)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.stack([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def _yawed(log, yaw0):
    """The log with the vehicle and its setpoint both turned by yaw0 about NED down."""
    topics = dict(log.topics)
    turn = _euler_to_quaternion(np.zeros(1), np.zeros(1), np.full(1, yaw0))
    for topic, field in (("vehicle_attitude", "q"), ("vehicle_attitude_setpoint", "q_d")):
        data = dict(topics[(topic, 0)])
        q = np.stack([data[f"{field}[{i}]"] for i in range(4)])
        turned = _quat_mul(turn, q)
        for i in range(4):
            data[f"{field}[{i}]"] = turned[i]
        topics[(topic, 0)] = data
    return dataclasses.replace(log, topics=topics)


# --- quaternion helpers ------------------------------------------------------------------------
def test_quat_to_euler_round_trips():
    n = 2000
    rng = np.random.default_rng(3)
    roll = np.linspace(-3.0, 3.0, n) + rng.normal(0.0, 1e-3, n)
    pitch = np.linspace(-1.4, 1.4, n)[::-1]
    yaw = np.linspace(-3.0, 9.0, n)  # crosses +-pi twice: unwrapped back to the input
    angles = quat_to_euler(_euler_to_quaternion(roll, pitch, yaw))
    assert angles.shape == (3, n)
    np.testing.assert_allclose(angles[0], roll, atol=1e-9)
    np.testing.assert_allclose(angles[1], pitch, atol=1e-9)
    np.testing.assert_allclose(angles[2], yaw, atol=1e-9)


def test_quat_to_euler_ignores_the_quaternion_sign():
    q = _euler_to_quaternion(np.array([0.1]), np.array([-0.2]), np.array([2.5]))
    np.testing.assert_allclose(quat_to_euler(-q), quat_to_euler(q), atol=1e-12)


def test_yaw_wrap_gives_no_error_spike():
    zero = np.zeros(1)
    q_sp = _euler_to_quaternion(zero, zero, np.radians([179.0]))
    q = _euler_to_quaternion(zero, zero, np.radians([-179.0]))
    err = attitude_error(q_sp, q)
    assert err.shape == (3, 1)
    np.testing.assert_allclose(np.degrees(err[:, 0]), [0.0, 0.0, -2.0], atol=1e-9)
    # the sign of either quaternion does not matter
    np.testing.assert_allclose(attitude_error(-q_sp, q), err, atol=1e-12)


def test_small_errors_are_the_angle_differences():
    sp = (np.array([0.03]), np.array([-0.02]), np.array([0.01]))
    meas = (np.array([0.01]), np.array([0.01]), np.array([-0.01]))
    err = attitude_error(_euler_to_quaternion(*sp), _euler_to_quaternion(*meas))
    # to first order; the cross terms are products of the angles (under 1e-3 here)
    np.testing.assert_allclose(err[:, 0], [0.02, -0.03, 0.02], atol=1e-3)


def test_setpoint_is_held_then_normalised():
    t = np.arange(10) * 0.01
    t_sp = np.array([0.0, 0.045])
    zero = np.zeros(2)
    q_sp = _euler_to_quaternion(zero, zero, np.array([0.0, 0.2])) * 2.0  # not unit length
    q = _euler_to_quaternion(np.zeros(10), np.zeros(10), np.zeros(10))
    log = quad_hover_log()
    topics = dict(log.topics)
    topics[("vehicle_attitude", 0)] = {"timestamp": t, **{f"q[{i}]": q[i] for i in range(4)}}
    topics[("vehicle_attitude_setpoint", 0)] = {
        "timestamp": t_sp, **{f"q_d[{i}]": q_sp[i] for i in range(4)}
    }
    got = attitude_signals(dataclasses.replace(log, topics=topics), t)
    assert not isinstance(got, str), got
    setpoint, measured, error = got
    assert [s.name for s in setpoint] == [f"derived:attitude.{a}.setpoint" for a in AXES]
    assert [s.name for s in measured] == [f"derived:attitude.{a}.measured" for a in AXES]
    assert [s.name for s in error] == [f"derived:attitude.{a}.error" for a in AXES]
    assert all(s.unit == "rad" for s in (*setpoint, *measured, *error))
    np.testing.assert_allclose(setpoint[2].t, t)
    np.testing.assert_allclose(setpoint[2].y, [0.0] * 5 + [0.2] * 5, atol=1e-12)
    np.testing.assert_allclose(error[2].y, setpoint[2].y, atol=1e-12)
    np.testing.assert_allclose(setpoint[0].y, 0.0, atol=1e-12)


def test_setpoint_yaw_is_unwrapped_onto_the_measured_branch():
    log = _yawed(quad_hover_log(), math.pi - 0.01)  # yaw wanders across +-pi
    t = log.topics[("vehicle_attitude", 0)]["timestamp"]
    got = attitude_signals(log, t)
    assert not isinstance(got, str), got
    setpoint, measured, error = got
    assert (np.abs(np.diff(measured[2].y)) < 0.1).all()  # no 2 pi jump
    gap = setpoint[2].y - measured[2].y
    assert np.nanmax(np.abs(gap)) < 0.5  # never 2 pi apart
    assert np.nanmax(np.abs(error[2].y)) < 0.5


# --- the loop table and loop_pair --------------------------------------------------------------
def test_attitude_loop_row():
    att = LOOPS["attitude"]
    assert att.source == "attitude"
    assert att.axes == AXES
    assert (att.unit, att.window_s, att.response_s, att.min_input) == ("rad", 3.0, 1.0, 0.02)
    assert att.differenced  # angles are deconvolved on their changes
    assert LOOPS["rate"].source == "canonical" and not LOOPS["rate"].differenced


def test_loop_pair_hides_the_source():
    ctx = _ctx(quad_hover_log())
    sp, meas = loop_pair(ctx, LOOPS["rate"], "pitch")
    assert (sp.name, meas.name) == (
        "vehicle_rates_setpoint.pitch", "vehicle_angular_velocity.xyz[1]"
    )
    sp, meas = loop_pair(ctx, LOOPS["attitude"], "pitch")
    assert (sp.name, meas.name) == (
        "derived:attitude.pitch.setpoint", "derived:attitude.pitch.measured"
    )
    np.testing.assert_array_equal(sp.t, ctx.log.topics[("vehicle_attitude", 0)]["timestamp"])


def test_loop_pair_names_what_is_missing():
    log = quad_hover_log()
    log = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "vehicle_attitude_setpoint"}
    )
    reason = loop_pair(_ctx(log), LOOPS["attitude"], "roll")
    assert isinstance(reason, str)
    assert "attitude_setpoint.q0" in reason


# --- the analyzers on the synthetic flight -----------------------------------------------------
@functools.cache
def _synth(yaw0=0.0):
    log = quad_hover_log()
    if yaw0:
        log = _yawed(log, yaw0)
    out, na = _run(log, [tracking.ANALYZER, step.ANALYZER])
    assert other_reasons(na) == []
    return out


def test_attitude_tracking_findings():
    out = _synth()
    found = {f.id: f for f in out.findings if f.id.startswith("tuning.attitude.")}
    assert {i for i in found if i.endswith(".tracking")} == {
        f"tuning.attitude.{a}.tracking" for a in AXES
    }
    log = quad_hover_log()
    t = log.topics[("vehicle_attitude", 0)]["timestamp"]
    in_air = (t >= EVENTS["takeoff"]) & (t <= EVENTS["land"])
    q_d = np.stack([log.topics[("vehicle_attitude_setpoint", 0)][f"q_d[{k}]"] for k in range(4)])
    q = np.stack([log.topics[("vehicle_attitude", 0)][f"q[{k}]"] for k in range(4)])
    for i, axis in enumerate(AXES):
        f = found[f"tuning.attitude.{axis}.tracking"]
        assert f.unit == "rad"
        assert f.level == "info"
        assert f.limit is None and f.limit_kind is None
        assert f.title == f"{axis.capitalize()} attitude tracking"
        assert f.plot == f"tuning.attitude.{axis}"
        assert f.signals == [
            f"derived:attitude.{axis}.setpoint", f"derived:attitude.{axis}.measured",
            f"derived:attitude.{axis}.error",
        ]
        for kind in ("setpoint", "measured", "error"):
            assert out.derived[f"attitude.{axis}.{kind}"].unit == "rad"
        # small angles: the rotation error is the difference of the generator's angles
        diff = (quat_to_euler(q_d) - quat_to_euler(q))[i][in_air]
        expected = float(np.sqrt(np.mean(diff**2)))
        assert f.value == pytest.approx(expected, rel=0.05)
        assert out.measures[f"attitude.{axis}.tracking_error_rms"] == f.value
        plot = next(p for p in out.plots if p.id == f"tuning.attitude.{axis}")
        assert plot.panels[0].signals == f.signals[:2]
        assert plot.panels[1].signals == [f"derived:attitude.{axis}.error"]


def test_attitude_step_matches_the_rate_system():
    out = _synth()
    for axis in AXES:
        f = next(f for f in out.findings if f.id == f"tuning.attitude.{axis}.step")
        assert f.level == "info"  # attitude overshoot has no limit
        assert f.limit is None and f.limit_kind is None
        assert f.value is not None, f.detail
        assert f.title == f"{axis.capitalize()} attitude step response"
        assert out.measures[f"attitude.{axis}.delay_s"] == pytest.approx(0.020, abs=0.003)
        assert out.measures[f"attitude.{axis}.overshoot"] == pytest.approx(OVERSHOOT, abs=0.02)
        assert out.measures[f"attitude.{axis}.step_skill"] > 0.9
        assert f"attitude.{axis}.step_vaf" not in out.measures  # judged by skill alone
        plot = next(p for p in out.plots if p.id == f"tuning.attitude.{axis}.step")
        assert plot.panels[1].signals == [
            f"derived:attitude.{axis}.setpoint", f"derived:attitude.{axis}.measured",
        ]
        assert f"attitude.{axis}.setpoint" in out.derived


def test_heading_across_180_degrees_changes_nothing():
    plain, turned = _synth(), _synth(math.pi - 0.01)
    for axis in AXES:
        rms = f"attitude.{axis}.tracking_error_rms"
        assert turned.measures[rms] == pytest.approx(plain.measures[rms], rel=1e-6)
        for name in ("delay_s", "overshoot"):
            key = f"attitude.{axis}.{name}"
            assert turned.measures[key] == pytest.approx(plain.measures[key], abs=0.003), key


def test_missing_attitude_setpoint_costs_only_the_attitude_loop():
    log = quad_hover_log()
    log = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "vehicle_attitude_setpoint"}
    )
    out, na = _run(log, [tracking.ANALYZER, step.ANALYZER])
    assert not any(f.id.startswith("tuning.attitude.") for f in out.findings)
    assert {f.id for f in out.findings} >= {f"tuning.rate.{a}.tracking" for a in AXES}
    na = other_reasons(na)
    assert len(na) == 6
    assert {r["analyzer"] for r in na} == {"loop_tracking", "step_response"}
    for r in na:
        assert r["reason"].startswith("attitude ")
        assert "attitude_setpoint.q0" in r["reason"]


def _jittered(log, std, seed=5):
    """The log with white roll jitter of `std` rad on the measured attitude (estimator noise):
    small against the angles, large against their sample-to-sample changes."""
    topics = dict(log.topics)
    data = dict(topics[("vehicle_attitude", 0)])
    q = np.stack([data[f"q[{i}]"] for i in range(4)])
    rng = np.random.default_rng(seed)
    n = q.shape[1]
    jitter = _euler_to_quaternion(rng.normal(0.0, std, n), np.zeros(n), np.zeros(n))
    q = _quat_mul(q, jitter)
    for i in range(4):
        data[f"q[{i}]"] = q[i]
    topics[("vehicle_attitude", 0)] = data
    return dataclasses.replace(log, topics=topics)


def test_attitude_jitter_does_not_refuse_the_curve():
    # 0.0015 rad: the changes would be 33 % explained (refused), the angles 99.97 %
    out, na = _run(_jittered(quad_hover_log(), 0.0015), [step.ANALYZER])
    assert other_reasons(na) == []
    f = next(f for f in out.findings if f.id == "tuning.attitude.roll.step")
    assert f.value is not None, f.detail
    assert out.measures["attitude.roll.step_skill"] > 0.9  # judged on the angles
    assert out.measures["attitude.roll.delay_s"] == pytest.approx(0.020, abs=0.005)
    assert out.measures["attitude.roll.overshoot"] == pytest.approx(OVERSHOOT, abs=0.03)


def test_a_stale_setpoint_is_not_held():
    t = np.arange(11) * 0.1
    q = _euler_to_quaternion(np.zeros(11), np.zeros(11), np.zeros(11))
    q_sp = _euler_to_quaternion(np.zeros(2), np.zeros(2), np.array([0.1, 0.1]))
    log = quad_hover_log()
    topics = dict(log.topics)
    topics[("vehicle_attitude", 0)] = {"timestamp": t, **{f"q[{i}]": q[i] for i in range(4)}}
    topics[("vehicle_attitude_setpoint", 0)] = {
        "timestamp": np.array([0.05, 1.0]), **{f"q_d[{i}]": q_sp[i] for i in range(4)}
    }
    got = attitude_signals(dataclasses.replace(log, topics=topics), t)
    assert not isinstance(got, str), got
    setpoint, _, error = got
    # nothing before the first setpoint, held up to HOLD_MAX_S (0.5 s) after it, then nothing
    expected = [np.nan] + [0.1] * 5 + [np.nan] * 4 + [0.1]
    np.testing.assert_allclose(setpoint[2].y, expected, atol=1e-12)
    np.testing.assert_allclose(error[2].y, expected, atol=1e-12)


SKILL_REASON = (
    "follows its setpoint without measurable dynamics: a model with no response explains it as "
    "well (skill "
)


def _with_setpoint(log, q_d):
    topics = dict(log.topics)
    t = topics[("vehicle_attitude", 0)]["timestamp"]
    topics[("vehicle_attitude_setpoint", 0)] = {
        "timestamp": t, **{f"q_d[{i}]": q_d[i] for i in range(4)}
    }
    return dataclasses.replace(log, topics=topics)


def test_a_setpoint_made_from_the_attitude_is_refused():
    # PX4 regenerates the yaw setpoint from the heading while the pilot yaws: the setpoint is
    # then the measurement, and any curve read from it would look precise and not be.
    log = quad_hover_log()
    q = np.stack([log.topics[("vehicle_attitude", 0)][f"q[{i}]"] for i in range(4)])
    n = q.shape[1]
    rng = np.random.default_rng(11)
    noise = _euler_to_quaternion(*(rng.normal(0.0, 0.001, n) for _ in range(3)))
    out, na = _run(_with_setpoint(log, _quat_mul(q, noise)), [tracking.ANALYZER, step.ANALYZER])
    assert other_reasons(na) == []
    for axis in AXES:
        f = next(f for f in out.findings if f.id == f"tuning.attitude.{axis}.step")
        assert f.value is None and f.level == "info"
        assert f"the measured attitude {SKILL_REASON}" in f.detail
        assert f"attitude.{axis}.delay_s" not in out.measures
        assert out.measures[f"rate.{axis}.delay_s"] == pytest.approx(0.020, abs=0.003)


def test_a_setpoint_stale_throughout_the_flight_gives_findings_without_numbers():
    log = quad_hover_log()
    topics = dict(log.topics)
    sp = topics[("vehicle_attitude_setpoint", 0)]
    on_ground = sp["timestamp"] < 5.0  # Acro from takeoff on: no setpoint in flight
    topics[("vehicle_attitude_setpoint", 0)] = {k: v[on_ground] for k, v in sp.items()}
    out, na = _run(dataclasses.replace(log, topics=topics), [tracking.ANALYZER, step.ANALYZER])
    assert other_reasons(na) == []
    for axis in AXES:
        f = next(f for f in out.findings if f.id == f"tuning.attitude.{axis}.tracking")
        assert f.value is None and f.level == "info" and f.unit == "rad"
        assert f.detail.endswith(
            "not measured: no attitude setpoint in flight "
            "(likely not controlled in the modes flown)."
        )
        assert f.window == (8.0, 110.0)
        assert f.signals == [
            f"derived:attitude.{axis}.setpoint", f"derived:attitude.{axis}.measured",
        ]
        for name in f.signals:
            assert name.removeprefix("derived:") in out.derived
        assert next(
            f for f in out.findings if f.id == f"tuning.attitude.{axis}.step"
        ).value is None


# --- real logs ---------------------------------------------------------------------------------
def _real_step(path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    out, na = _run(load_ulog(path, topics), [step.ANALYZER])
    assert na == []
    return out


def _att_step(out, axis):
    return next(f for f in out.findings if f.id == f"tuning.attitude.{axis}.step")


@pytest.mark.reallog
def test_octo_log_attitude_step(octo_log_path):
    out = _real_step(octo_log_path)
    for axis in ("roll", "pitch"):
        f = _att_step(out, axis)
        assert f.value is not None, f.detail
        assert out.measures[f"attitude.{axis}.step_skill"] >= 0.5
    yaw = _att_step(out, "yaw")  # the yaw setpoint follows the heading: no dynamics to read
    assert yaw.value is None and yaw.level == "info"
    assert f"the measured attitude {SKILL_REASON}" in yaw.detail
    assert "attitude.yaw.delay_s" not in out.measures


@pytest.mark.reallog
def test_fifo_clean_log_attitude_step(fifo_clean_path):
    out = _real_step(fifo_clean_path)
    for axis in ("roll", "pitch"):
        f = _att_step(out, axis)
        assert f.value is not None, f.detail
        assert out.measures[f"attitude.{axis}.step_skill"] >= 0.5


@pytest.mark.reallog
def test_quad_log_roll_attitude_is_gated_by_stick_input(quad_log_path):
    # 21 min of gentle flight with one logging dropout: the roll setpoint never moves 0.02 rad
    # (standard deviation) over a 3 s window, so the input gate, not the log, refuses it
    roll = _att_step(_real_step(quad_log_path), "roll")
    assert roll.value is None and roll.level == "info"
    assert "only 0 windows of 3 s have enough setpoint input" in roll.detail


@pytest.mark.reallog
def test_vibrating_and_unstable_quad_attitude_steps(fifo_vibrating_path, fifo_unstable_path):
    # (rise s, overshoot fraction, delay s); 10 % / 3 points / 5 ms
    expected = {
        fifo_vibrating_path: {"pitch": (0.193, 0.143, 0.013)},
        fifo_unstable_path: {"pitch": (0.164, 0.300, 0.022)},
    }
    for path, axes in expected.items():
        out = _real_step(path)
        for axis, (rise, overshoot, delay) in axes.items():
            f = _att_step(out, axis)
            assert f.value is not None and f.level == "info", f.detail  # attitude has no level
            m = out.measures
            assert m[f"attitude.{axis}.rise_time_s"] == pytest.approx(rise, rel=0.10)
            assert m[f"attitude.{axis}.overshoot"] == pytest.approx(overshoot, abs=0.03)
            assert m[f"attitude.{axis}.delay_s"] == pytest.approx(delay, abs=0.005)
            assert m[f"attitude.{axis}.step_skill"] >= 0.85
        yaw = _att_step(out, "yaw")
        assert yaw.value is None and yaw.level == "info"
    # The vibrating quad's roll: rise 184 ± 8 ms, overshoot 6 ± 2 %, delay 3.0 ± 3.4 ms. The
    # delay's spread exceeds the delay but not one sample period (4 ms at 250 Hz), so the
    # numbers are published (final residual fix: the delay-spread floor).
    roll = _att_step(_real_step(fifo_vibrating_path), "roll")
    assert roll.value is not None and roll.level == "info", roll.detail
    out = _real_step(fifo_vibrating_path)
    m = out.measures
    assert m["attitude.roll.rise_time_s"] == pytest.approx(0.184, rel=0.10)
    assert m["attitude.roll.overshoot"] == pytest.approx(0.06, abs=0.03)
    assert m["attitude.roll.delay_s"] == pytest.approx(0.003, abs=0.005)
    assert m["attitude.roll.step_skill"] >= 0.85
    # The unstable quad's roll fitted (68 % overshoot, 112 ms delay) until the inverse-response
    # gate: its 42 Hz oscillation keeps the curve near -0.3 for 100 ms, -0.65 at its lowest
    # (-0.71 until stretches without a setpoint sample were cut out, final fix wave: after each
    # dropout the windows now start on the setpoint's first sample).
    # It flies ALTCTL, where the sticks drive the attitude setpoint: no mode cause is named.
    roll = _att_step(_real_step(fifo_unstable_path), "roll")
    assert roll.value is None
    assert (
        "first moves the wrong way (to -0.65 of its final value): the setpoint reacts to the "
        "measured motion, or an oscillation masks the response (closed loop)"
    ) in roll.detail
