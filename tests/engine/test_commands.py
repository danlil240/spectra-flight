"""The commands job on synthetic flights with known answers, then on the public logs."""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers import commands
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.commands import acks, limits, modes, offboard, response
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import EVENTS, quad_hover_log

TAKEOFF, MISSION, LAND = EVENTS["takeoff"], EVENTS["mission"], EVENTS["land"]
MPC = {
    "MPC_XY_VEL_MAX": 12.0, "MPC_TILTMAX_AIR": 45.0, "MPC_MAN_TILT_MAX": 35.0,
    "MPC_Z_VEL_MAX_UP": 3.0, "MPC_Z_VEL_MAX_DN": 1.5, "MPC_ACC_HOR_MAX": 5.0,
}


def _edit(log, topic, **fields):
    data = dict(log.topics.get((topic, 0), {}))
    data.update({k: np.asarray(v) for k, v in fields.items()})
    return dataclasses.replace(log, topics={**log.topics, (topic, 0): data})


def _run(log, analyzer):
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    return run_analyzers(ctx, [analyzer])


def _finding(out, fid):
    return next(f for f in out.findings if f.id == fid)


@pytest.fixture(scope="module")
def flight():
    return quad_hover_log(velocity_loop=True)


# --- commands and acknowledgements ------------------------------------------------------------
def _commanded(log, commands_, acks_):
    """commands_: (t, id); acks_: (t, id, result)."""
    log = _edit(
        log, "vehicle_command",
        timestamp=[float(t) for t, _ in commands_],
        command=np.array([c for _, c in commands_], dtype=np.uint32),
        from_external=np.ones(len(commands_), dtype=np.uint8),
    )
    return _edit(
        log, "vehicle_command_ack",
        timestamp=[float(t) for t, _, _ in acks_],
        command=np.array([c for _, c, _ in acks_], dtype=np.uint32),
        result=np.array([r for _, _, r in acks_], dtype=np.uint8),
    )


def test_accepted_commands_pass_and_their_answer_is_timed(flight):
    log = _commanded(flight, [(4.0, 400), (7.0, 22), (59.0, 176)],
                     [(4.01, 400, 0), (7.25, 22, 0), (59.0, 176, 0)])
    out, na = _run(log, acks.ANALYZER)
    assert na == []
    (f,) = out.findings
    assert (f.id, f.level, f.value, f.limit) == ("commands.acks", "pass", 0.0, 0.0)
    assert "3 flight commands" in f.detail and "none rejected" in f.detail
    assert "slowest answer 250 ms" in f.detail
    assert out.measures["commands.sent_count"] == 3
    assert out.measures["commands.unanswered_count"] == 0
    assert out.measures["commands.ack_delay_max_s"] == pytest.approx(0.25)
    assert [e["text"] for e in out.events] == [
        "Command arm or disarm: accepted", "Command takeoff: accepted",
        "Command set mode: accepted",
    ]


def test_a_refused_flight_command_is_a_warning(flight):
    log = _commanded(flight, [(4.0, 400), (59.0, 176)], [(4.0, 400, 0), (59.0, 176, 2)])
    out, _ = _run(log, acks.ANALYZER)
    f = _finding(out, "commands.acks")
    assert (f.level, f.value) == ("warning", 1.0)
    assert "1 rejected: set mode denied, first at 59.0 s" in f.detail
    assert f.window == (54.0, 64.0)
    assert "Command set mode: denied" in [e["text"] for e in out.events]


def test_a_refusal_whose_command_the_log_never_kept_still_counts(flight):
    """The logger drops commands: the public logs hold answers to commands they never held."""
    out, _ = _run(_commanded(flight, [], [(30.0, 21, 4)]), acks.ANALYZER)
    f = _finding(out, "commands.acks")
    assert (f.level, f.value) == ("warning", 1.0) and "land failed" in f.detail
    assert out.measures["commands.sent_count"] == 0
    assert [e["text"] for e in out.events] == ["Command land: failed"]


def test_refused_requests_for_information_are_not_counted(flight):
    log = _commanded(flight, [(10.0, 521)], [(11.0, 512, 2), (12.0, 512, 2), (13.0, 410, 2)])
    out, _ = _run(log, acks.ANALYZER)
    (f,) = out.findings
    assert (f.level, f.value) == ("pass", 0.0)
    assert "no command that changes what the vehicle does" in f.detail
    assert "3 were refused (2 x command 512 denied, command 410 denied)" in f.detail
    assert out.measures["commands.other_rejected_count"] == 3


def test_a_command_without_an_answer_is_reported_but_not_a_warning(flight):
    log = _commanded(flight, [(20.0, 192), (40.0, 192)], [(20.01, 192, 0), (42.0, 192, 0)])
    out, _ = _run(log, acks.ANALYZER)
    f = _finding(out, "commands.unanswered")
    assert (f.level, f.value) == ("info", 1.0)  # no built-in check: the log can drop an answer
    assert "reposition at 40.0 s" in f.detail and "may still have been answered" in f.detail
    assert out.measures["commands.unanswered_count"] == 1
    assert _finding(out, "commands.acks").level == "pass"


def test_messages_from_before_the_log_started_are_left_out(flight):
    log = _commanded(flight, [(-90.0, 176), (4.0, 400)], [(-90.0, 176, 2), (4.0, 400, 0)])
    out, _ = _run(log, acks.ANALYZER)
    assert out.measures["commands.sent_count"] == 1
    assert out.measures["commands.rejected_count"] == 0


def test_in_progress_counts_as_an_answer(flight):
    out, _ = _run(_commanded(flight, [(7.0, 22)], [(7.0, 22, 5)]), acks.ANALYZER)
    assert [f.id for f in out.findings] == ["commands.acks"]
    assert out.events[0]["text"] == "Command takeoff: in progress"


def test_a_log_without_command_topics_is_not_applicable(flight):
    out, na = _run(flight, acks.ANALYZER)
    assert out.findings == []
    assert na == [{"analyzer": "command_acks",
                   "reason": "the log has no vehicle_command and no vehicle_command_ack"}]


# --- requested mode against actual mode -------------------------------------------------------
def _with_intention(log, flown=None, asked=None):
    status = log.topics[("vehicle_status", 0)]
    nav = status["nav_state"].copy() if flown is None else flown(status)
    want = status["nav_state"].copy() if asked is None else asked(status)
    return _edit(log, "vehicle_status", nav_state=nav, nav_state_user_intention=want)


def test_the_requested_mode_flown_all_the_way_passes(flight):
    out, na = _run(_with_intention(flight), modes.ANALYZER)
    assert na == []
    (f,) = out.findings
    assert (f.id, f.level, f.value, f.limit) == ("commands.mode", "pass", 0.0, 0.0)
    assert f.window == (TAKEOFF, LAND)
    assert out.measures["commands.mode_mismatch_count"] == 0


def test_a_failsafe_return_is_time_out_of_the_requested_mode(flight):
    def flown(status):
        nav = status["nav_state"].copy()
        t = status["timestamp"]
        nav[(t >= 70.0) & (t < 75.0)] = 4  # hold
        nav[(t >= 75.0) & (t < 80.0)] = 5  # return
        return nav

    out, _ = _run(_with_intention(flight, flown=flown), modes.ANALYZER)
    (f,) = out.findings
    assert f.level == "warning" and f.value == pytest.approx(10.0, abs=0.11)
    assert out.measures["commands.mode_mismatch_count"] == 1
    assert "AUTO_MISSION was requested and AUTO_LOITER then AUTO_RTL flown" in f.detail
    assert f.window == pytest.approx((65.0, 75.0), abs=0.11)
    assert f.plot == "commands.mode" and out.plots[0].id == "commands.mode"


def test_a_mismatch_on_the_ground_does_not_count(flight):
    def asked(status):
        want = status["nav_state"].copy()
        want[status["timestamp"] < TAKEOFF - 1.0] = 3  # a mission requested before takeoff
        return want

    out, _ = _run(_with_intention(flight, asked=asked), modes.ANALYZER)
    assert out.findings[0].value == 0.0 and out.findings[0].level == "pass"


def test_two_stretches_are_counted_apart(flight):
    def asked(status):
        want = status["nav_state"].copy()
        t = status["timestamp"]
        want[(t >= 20.0) & (t < 22.0)] = 1
        want[(t >= 90.0) & (t < 93.0)] = 1
        return want

    out, _ = _run(_with_intention(flight, asked=asked), modes.ANALYZER)
    assert out.measures["commands.mode_mismatch_count"] == 2
    assert out.measures["commands.mode_mismatch_s"] == pytest.approx(5.0, abs=0.21)
    assert "ALTCTL was requested and POSCTL flown" in out.findings[0].detail


def test_a_log_without_the_requested_mode_is_not_applicable(flight):
    out, na = _run(flight, modes.ANALYZER)
    assert out.findings == [] and "does not record the requested mode" in na[0]["reason"]


# --- setpoints against response ---------------------------------------------------------------
def _offset_setpoint(log, dx=0.0, dz=0.0, until=None):
    """A position setpoint that is the measured position moved by (dx, 0, dz), at the
    measurement's own times (up to `until` s), with zero velocity error."""
    pos = log.topics[("vehicle_local_position", 0)]
    keep = slice(None) if until is None else pos["timestamp"] < until
    fields = {"timestamp": pos["timestamp"][keep]}
    for axis, d in (("x", dx), ("y", 0.0), ("z", dz)):
        fields[axis] = pos[axis][keep] + d
        fields[f"v{axis}"] = pos[f"v{axis}"][keep]
    return dataclasses.replace(
        log, topics={**log.topics, ("vehicle_local_position_setpoint", 0): fields}
    )


def test_a_constant_offset_is_the_error(flight):
    out, na = _run(_offset_setpoint(flight, dx=0.5, dz=-0.2), response.ANALYZER)
    assert na == []
    f = _finding(out, "commands.position.horizontal")
    assert f.value == pytest.approx(0.5) and f.unit == "m" and f.level == "info"
    assert out.measures["commands.position.horizontal_error_rms_m"] == pytest.approx(0.5)
    assert out.measures["commands.position.horizontal_error_max_m"] == pytest.approx(0.5)
    assert out.measures["commands.altitude_error_rms_m"] == pytest.approx(0.2)
    assert out.measures["commands.velocity.horizontal_error_rms_m_s"] == pytest.approx(0.0)
    assert "By mode: " in f.detail and "POSCTL 0.50 m" in f.detail
    assert f"over the {LAND - TAKEOFF:.0f} s in the air" in f.detail
    assert f.plot == f.id and "derived:commands.position.horizontal_error" in f.signals
    assert "commands.position.horizontal_error" in out.derived


def test_a_setpoint_that_stopped_is_not_held_for_ever(flight):
    out, _ = _run(_offset_setpoint(flight, dx=0.5, until=30.0), response.ANALYZER)
    f = _finding(out, "commands.position.horizontal")
    assert f.value == pytest.approx(0.5, abs=0.01)  # the drift after 30 s is not counted
    assert f"over the {30.0 - TAKEOFF:.0f} s in the air" in f.detail


def test_axes_without_a_setpoint_are_left_out(flight):
    log = _offset_setpoint(flight, dx=0.5)
    sp = dict(log.topics[("vehicle_local_position_setpoint", 0)])
    sp["x"] = np.full(len(sp["x"]), np.nan)  # PX4: NaN on an axis it does not control
    log = dataclasses.replace(
        log, topics={**log.topics, ("vehicle_local_position_setpoint", 0): sp}
    )
    out, na = _run(log, response.ANALYZER)
    assert "commands.position.horizontal" not in [f.id for f in out.findings]
    assert any("horizontal position error" in r["reason"] for r in na)
    assert "commands.altitude" in [f.id for f in out.findings]


def test_the_worst_moment_sets_the_window(flight):
    log = _offset_setpoint(flight)
    sp = dict(log.topics[("vehicle_local_position_setpoint", 0)])
    x = sp["x"].copy()
    x[np.argmin(np.abs(sp["timestamp"] - 40.0))] += 3.0
    sp["x"] = x
    log = dataclasses.replace(
        log, topics={**log.topics, ("vehicle_local_position_setpoint", 0): sp}
    )
    out, _ = _run(log, response.ANALYZER)
    f = _finding(out, "commands.position.horizontal")
    assert out.measures["commands.position.horizontal_error_max_m"] == pytest.approx(3.0)
    assert f.window == pytest.approx((35.0, 45.0), abs=0.05) and "at 40.0 s" in f.detail


def test_the_synthetic_velocity_loop_gives_every_error(flight):
    out, na = _run(flight, response.ANALYZER)
    assert na == []
    assert [f.id for f in out.findings] == [
        "commands.position.horizontal", "commands.altitude", "commands.velocity.horizontal",
        "commands.velocity.vertical",
    ]
    for f in out.findings:
        rms = out.measures[next(iter(f.measures))]
        assert 0.0 < rms == f.value and all(k == 1.0 for k in f.measures.values())


def test_no_setpoint_topic_is_not_applicable():
    out, na = _run(quad_hover_log(), response.ANALYZER)
    assert out.findings == [] and "the log has no position_setpoint" in na[0]["reason"]


# --- offboard ---------------------------------------------------------------------------------
def _offboard(log, t0=60.0, t1=100.0, rate=10.0, hole=None, jump_at=None):
    status = log.topics[("vehicle_status", 0)]
    nav = status["nav_state"].copy()
    nav[(status["timestamp"] >= t0) & (status["timestamp"] < t1)] = 14
    log = _edit(log, "vehicle_status", nav_state=nav)
    t = np.arange(t0 - 5.0, t1 + 5.0, 1.0 / rate)
    if hole is not None:
        t = t[(t <= hole[0]) | (t >= hole[1])]
    log = _edit(log, "offboard_control_mode", timestamp=t, position=np.ones(len(t), dtype=bool))
    x = 0.1 * (t - t[0])
    if jump_at is not None:
        x = x + 3.0 * (t >= jump_at)
    fields = {"timestamp": t, "position[0]": x, "position[1]": np.zeros(len(t)),
              "position[2]": np.full(len(t), -5.0)}
    return dataclasses.replace(log, topics={**log.topics, ("trajectory_setpoint", 0): fields})


def test_a_steady_offboard_stream_passes(flight):
    out, na = _run(_offboard(flight), offboard.ANALYZER)
    assert na == []
    (f,) = out.findings
    assert (f.id, f.level, f.limit) == ("commands.offboard", "pass", 0.5)
    assert f.value == pytest.approx(0.1, abs=0.01)
    assert out.measures["commands.offboard.rate_hz"] == pytest.approx(10.0, rel=0.01)
    assert out.measures["commands.offboard.time_s"] == pytest.approx(40.0, abs=0.11)
    assert out.measures["commands.offboard.setpoint_step_max_m"] == pytest.approx(0.01, abs=1e-6)
    assert "a lower bound" in f.detail


def test_a_hole_in_the_stream_is_a_warning(flight):
    out, _ = _run(_offboard(flight, hole=(80.0, 81.2)), offboard.ANALYZER)
    (f,) = out.findings
    assert f.level == "warning" and f.value == pytest.approx(1.2, abs=0.11)
    assert "ending at 81.2 s" in f.detail
    assert f.window == pytest.approx((76.2, 86.2), abs=0.11)
    interval = out.derived["commands.offboard.interval"]
    assert interval.y.max() == pytest.approx(f.value)


def test_a_stream_that_starts_late_counts_from_entering_the_mode(flight):
    out, _ = _run(_offboard(flight, hole=(55.0, 62.0)), offboard.ANALYZER)
    assert out.findings[0].value == pytest.approx(2.0, abs=0.11)


def test_a_setpoint_jump_is_measured(flight):
    out, _ = _run(_offboard(flight, jump_at=70.0), offboard.ANALYZER)
    assert out.measures["commands.offboard.setpoint_step_max_m"] == pytest.approx(3.01, abs=0.01)
    assert "moved at most 3.01 m" in out.findings[0].detail


def test_the_stream_is_timed_by_the_trajectory_setpoint_without_the_heartbeat(flight):
    log = _offboard(flight)
    log = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "offboard_control_mode"}
    )
    out, _ = _run(log, offboard.ANALYZER)
    assert out.findings[0].signals[0] == "trajectory_setpoint.position[0]"
    assert out.findings[0].value == pytest.approx(0.1, abs=0.01)


def test_no_offboard_time_is_not_applicable(flight):
    out, na = _run(flight, offboard.ANALYZER)
    assert out.findings == [] and na[0]["reason"] == "the vehicle was never in Offboard mode"


# --- limits -----------------------------------------------------------------------------------
def _limited(log, **params):
    return dataclasses.replace(log, params={**log.params, **MPC, **params})


def _peak(log, canonical_field, lo=TAKEOFF, hi=LAND):
    pos = log.topics[("vehicle_local_position", 0)]
    t = pos["timestamp"]
    mask = (t >= lo) & (t <= hi)
    return pos, t, mask, canonical_field


def test_ratios_are_the_peak_over_the_parameter(flight):
    out, na = _run(_limited(flight), limits.ANALYZER)
    pos = flight.topics[("vehicle_local_position", 0)]
    air = (pos["timestamp"] >= TAKEOFF) & (pos["timestamp"] <= LAND)
    speed = np.hypot(pos["vx"], pos["vy"])[air].max()
    assert out.measures["commands.limits.speed_ratio"] == pytest.approx(speed / 12.0)
    assert out.measures["commands.limits.climb_ratio"] == pytest.approx(-pos["vz"][air].min() / 3.0)
    assert out.measures["commands.limits.descent_ratio"] == pytest.approx(
        pos["vz"][air].max() / 1.5
    )
    f = _finding(out, "commands.limits.speed")
    assert f.value == pytest.approx(speed) and f.unit == "m/s"
    assert (f.level, f.limit) == ("pass", pytest.approx(1.1 * 12.0))
    assert "of the 12 m/s that MPC_XY_VEL_MAX allows" in f.detail
    # the synthetic flight logs no acceleration
    assert [r["reason"] for r in na] == [
        "horizontal acceleration against its limit: the log has no acceleration.x or "
        "acceleration.y"
    ]


def test_speed_over_its_limit_is_a_warning(flight):
    pos = flight.topics[("vehicle_local_position", 0)]
    air = (pos["timestamp"] >= TAKEOFF) & (pos["timestamp"] <= LAND)
    speed = float(np.hypot(pos["vx"], pos["vy"])[air].max())
    out, _ = _run(_limited(flight, MPC_XY_VEL_MAX=speed / 1.5), limits.ANALYZER)
    f = _finding(out, "commands.limits.speed")
    assert f.level == "warning" and out.measures["commands.limits.speed_ratio"] == (
        pytest.approx(1.5)
    )
    assert "150 % of the" in f.detail
    assert _finding(out, "commands.limits.climb").level == "pass"


def test_tilt_takes_the_limit_of_the_mode_flown(flight):
    def tilted(log, deg, t0, t1):
        att = dict(log.topics[("vehicle_attitude", 0)])
        t = att["timestamp"]
        half = np.radians(deg) / 2.0
        hit = (t >= t0) & (t < t1)
        q = [att[f"q[{i}]"].astype(np.float64).copy() for i in range(4)]
        q[0][hit], q[1][hit], q[2][hit], q[3][hit] = np.cos(half), np.sin(half), 0.0, 0.0
        att.update({f"q[{i}]": q[i] for i in range(4)})
        return dataclasses.replace(log, topics={**log.topics, ("vehicle_attitude", 0): att})

    # 30 degrees in POSCTL (limit 45) and in AUTO_MISSION (limit 45): 0.67
    out, _ = _run(_limited(tilted(flight, 30.0, 20.0, 21.0)), limits.ANALYZER)
    assert out.measures["commands.limits.tilt_ratio"] == pytest.approx(30.0 / 45.0, rel=1e-3)
    assert "MPC_TILTMAX_AIR" in _finding(out, "commands.limits.tilt").detail

    # the same tilt flown on the sticks in ALTCTL is held against MPC_MAN_TILT_MAX (35)
    status = flight.topics[("vehicle_status", 0)]
    nav = status["nav_state"].copy()
    nav[status["timestamp"] < MISSION] = 1
    sticks = _edit(tilted(flight, 30.0, 20.0, 21.0), "vehicle_status", nav_state=nav)
    out, _ = _run(_limited(sticks), limits.ANALYZER)
    f = _finding(out, "commands.limits.tilt")
    assert out.measures["commands.limits.tilt_ratio"] == pytest.approx(30.0 / 35.0, rel=1e-3)
    assert "MPC_MAN_TILT_MAX" in f.detail and f.value == pytest.approx(30.0, rel=1e-3)
    assert f.limit == pytest.approx(1.1 * 35.0)

    # in Acro no tilt limit applies: a 120 degree tilt there is not held against anything
    nav = status["nav_state"].copy()
    nav[status["timestamp"] < MISSION] = 10
    acro = _edit(tilted(flight, 120.0, 20.0, 21.0), "vehicle_status", nav_state=nav)
    out, _ = _run(_limited(acro), limits.ANALYZER)
    assert out.measures["commands.limits.tilt_ratio"] < 1.0


def test_acceleration_is_measured_but_not_judged(flight):
    pos = flight.topics[("vehicle_local_position", 0)]
    n = len(pos["timestamp"])
    log = _edit(flight, "vehicle_local_position", ax=np.full(n, 3.0), ay=np.full(n, 4.0))
    out, na = _run(_limited(log), limits.ANALYZER)
    f = _finding(out, "commands.limits.acceleration")
    assert na == [] and out.measures["commands.limits.acceleration_ratio"] == pytest.approx(1.0)
    assert (f.level, f.limit, f.value) == ("info", None, pytest.approx(5.0))


def test_a_missing_parameter_is_named(flight):
    params = {k: v for k, v in MPC.items() if k != "MPC_Z_VEL_MAX_UP"}
    log = dataclasses.replace(flight, params={**flight.params, **params})
    out, na = _run(log, limits.ANALYZER)
    assert "commands.limits.climb" not in [f.id for f in out.findings]
    assert any(
        r["reason"] == "climb rate against its limit: the log has no parameter MPC_Z_VEL_MAX_UP"
        for r in na
    )


# --- the job ----------------------------------------------------------------------------------
def test_the_job_is_registered_and_its_measures_declared():
    assert all(a in analyzers.ALL and a.job == "commands" for a in commands.ANALYZERS)
    known = analyzers.catalogue()
    assert sum(name.startswith("commands.") for name in known) == 24
    assert known["commands.limits.tilt_ratio"][1] == "commands"


def test_everything_together_publishes_only_declared_measures(flight):
    log = _limited(_offboard(_with_intention(_commanded(
        flight, [(4.0, 400)], [(4.0, 400, 0)]))))
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    out, _ = run_analyzers(ctx, commands.ANALYZERS)
    known = analyzers.catalogue()
    published = {name for name in out.measures if name.startswith("commands.")}
    assert published <= set(known) and len(published) >= 18
    for f in out.findings:
        assert f.job == "commands" and set(f.measures) <= set(known)


@pytest.mark.reallog
def test_quad_log_failsafes_show_as_time_out_of_the_requested_mode(quad_log):
    """The 21-minute quadrotor: three battery failsafes (hold, then return or land) near the
    end, each about 5 to 6 s with POSCTL still requested. Its log messages say the same."""
    out, _ = _run(quad_log, modes.ANALYZER)
    (f,) = out.findings
    assert f.level == "warning" and f.value == pytest.approx(17.5, abs=1.0)
    assert out.measures["commands.mode_mismatch_count"] == 3
    assert "at 1110.1 s" in f.detail and "POSCTL was requested" in f.detail
    failsafes = [m.t for m in quad_log.messages if "Failsafe activated: entering Hold" in m.text]
    assert failsafes == pytest.approx([1110.13, 1237.54, 1266.62], abs=0.05)


@pytest.mark.reallog
def test_quad_log_holds_its_position_and_stays_inside_its_limits(quad_log):
    ctx = AnalysisContext(quad_log, detect_vehicle(quad_log), segment_flight(quad_log))
    out, _ = run_analyzers(ctx, [response.ANALYZER, limits.ANALYZER, acks.ANALYZER])
    assert out.measures["commands.position.horizontal_error_rms_m"] == pytest.approx(0.04, abs=0.01)
    assert out.measures["commands.altitude_error_rms_m"] == pytest.approx(0.012, abs=0.005)
    ratios = {k.rsplit(".", 1)[-1]: v for k, v in out.measures.items() if "ratio" in k}
    assert ratios == pytest.approx(
        {"speed_ratio": 0.02, "tilt_ratio": 0.10, "climb_ratio": 0.18, "descent_ratio": 0.80,
         "acceleration_ratio": 0.46}, abs=0.02,
    )
    for key in ("speed", "tilt", "climb", "descent"):
        assert _finding(out, f"commands.limits.{key}").level == "pass"
    # the commands the logger kept are gimbal and request traffic: none changes the flight
    assert out.measures["commands.sent_count"] == 0
    assert _finding(out, "commands.acks").level == "pass"


def test_the_synthetic_commands_flight_passes_every_built_in_check():
    """quad_hover_log(commands=True): three accepted commands, the requested mode flown, 20 s
    of Offboard with setpoints at 10 Hz, and the vehicle inside its MPC limits."""
    log = quad_hover_log(commands=True, velocity_loop=True)
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    out, na = run_analyzers(ctx, commands.ANALYZERS)
    assert na == []
    levels = {f.id: f.level for f in out.findings}
    assert levels == {
        "commands.acks": "pass", "commands.mode": "pass", "commands.offboard": "pass",
        "commands.limits.speed": "pass", "commands.limits.tilt": "pass",
        "commands.limits.climb": "pass", "commands.limits.descent": "pass",
        "commands.limits.acceleration": "info",
        "commands.position.horizontal": "info", "commands.altitude": "info",
        "commands.velocity.horizontal": "info", "commands.velocity.vertical": "info",
    }
    assert out.measures["commands.sent_count"] == 3
    assert out.measures["commands.ack_delay_max_s"] == pytest.approx(0.01)
    assert out.measures["commands.offboard.time_s"] == pytest.approx(20.0, abs=0.11)
    assert out.measures["commands.offboard.max_gap_s"] == pytest.approx(0.1, abs=0.01)
    assert [e["text"] for e in out.events] == [
        "Command arm or disarm: accepted", "Command takeoff: accepted",
        "Command mission start: accepted",
    ]
