"""The replay plan: a log's attitude and thrust setpoint segments and its controller
parameters (engine/replay.py)."""

from __future__ import annotations

import dataclasses
import fnmatch
import json
import math

import numpy as np
import pytest

from spectra_flight import __version__
from spectra_flight.engine.pipeline import build_context
from spectra_flight.engine.replay import (
    ALLOW,
    IN_TARGET,
    MAX_S,
    MIN_SEGMENT_S,
    REPLAY_FORMAT,
    REPLAY_HZ,
    REPLAY_MIN_HEIGHT_M,
    REPLAY_VERSION,
    SEGMENT_S,
    Plan,
    ReplayError,
    controller_params,
    plan_replay,
    read_plan,
    span_text,
    write_plan,
)
from spectra_flight.engine.rotors import rotor_geometry
from tests.synth import model_flight_log, quad_hover_log

SHA = "ab" * 32
ANGLE_DOUBLETS = (0.15, 0.1, 0.3)  # rad: roll, pitch, yaw


@pytest.fixture(scope="module")
def model_log():
    return model_flight_log()


@pytest.fixture(scope="module")
def doublet_log():
    return model_flight_log(angle_doublets=ANGLE_DOUBLETS)


@pytest.fixture(scope="module")
def hover_log():
    return quad_hover_log()


def _plan(log, **kw) -> Plan:
    return plan_replay(build_context(log), "flight.ulg", SHA, "sih", **kw)


def _sig(x: float) -> float:
    return float(f"{x:.6g}") + 0.0


def _euler_deg(q: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = q / np.linalg.norm(q)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _activity(seg) -> float:
    yaw = np.degrees(np.unwrap(np.radians(seg.yaw_deg)))
    return float(np.var(seg.roll_deg) + np.var(seg.pitch_deg) + np.var(yaw))


@pytest.mark.parametrize("which", ["model_log", "hover_log"])
def test_segments_are_cut_from_the_setpoints(which, request):
    log = request.getfixturevalue(which)
    plan = _plan(log)
    assert plan.segments
    ctx = build_context(log)
    in_air = [(s.t0, s.t1) for s in ctx.segments.in_air]
    sp = log.topics[("vehicle_attitude_setpoint", 0)]
    t_sp = sp["timestamp"]
    q_d = np.stack([sp[f"q_d[{i}]"] for i in range(4)])
    full = int(round(SEGMENT_S * REPLAY_HZ))
    for seg in plan.segments:
        n = len(seg.roll_deg)
        assert len(seg.pitch_deg) == len(seg.yaw_deg) == len(seg.thrust) == n
        assert n == full or MIN_SEGMENT_S * REPLAY_HZ <= n < full
        assert seg.t1 == pytest.approx(seg.t0 + n / REPLAY_HZ, abs=1e-3)
        assert any(a <= seg.t0 and seg.t1 <= b for a, b in in_air), (seg.t0, seg.t1)
        assert all(0.0 <= u <= 1.0 for u in seg.thrust)
        for k in range(0, n, 7):
            i = np.searchsorted(t_sp, seg.t0 + k / REPLAY_HZ, side="right") - 1
            roll, pitch, yaw = _euler_deg(q_d[:, i])
            assert abs(seg.roll_deg[k] - _sig(roll)) <= 1e-6
            assert abs(seg.pitch_deg[k] - _sig(pitch)) <= 1e-6
            wrapped = _sig(yaw)
            assert abs(seg.yaw_deg[k] - (360.0 + wrapped if wrapped <= -180.0 else wrapped)) <= 1e-6
            assert seg.thrust[k] == _sig(min(max(-sp["thrust_body[2]"][i], 0.0), 1.0))
        assert all(-180.0 < y <= 180.0 for y in seg.yaw_deg)
    assert [s.t0 for s in plan.segments] == sorted(s.t0 for s in plan.segments)


def test_the_hover_flight_gives_six_full_segments_and_its_remnant(hover_log):
    """In the air from 8 to 110 s, above 1 m from 9.16 s (the climb: 0.75 m in its 1 s ramp,
    then 1.5 m/s) to 108.82 s (the descent from 10.5 m at 102 s, the same way down); the logged
    height is a 50 Hz running sum. Six 15 s segments and a 9.66 s remnant; the ground time and
    the first and last metre are skipped. The first and the last segment go under the fit's
    3 m and say so."""
    plan = _plan(hover_log)
    lengths = [len(s.roll_deg) / REPLAY_HZ for s in plan.segments]
    assert lengths == pytest.approx([15.0] * 6 + [9.66])
    assert plan.segments[0].t0 == pytest.approx(9.16, abs=0.03)
    assert plan.segments[-1].thrust[0] == pytest.approx(0.5)  # the hover throttle
    below = "below 1 m: taking off or landing"
    assert [s["reason"] for s in plan.skipped] == [
        "on the ground", below, below, "on the ground"]
    assert [t for s in plan.skipped for t in (s["t0"], s["t1"])] == pytest.approx(
        [5.0, 8.0, 8.0, 9.16, 108.82, 110.0, 110.0, 112.0])
    assert plan.notes == ["2 of 7 segments go under 3 m: their thrust is not judged"]
    assert [s.min_height_m for s in plan.segments] == pytest.approx(
        [1.005] + [10.5] * 5 + [1.005], abs=1e-3)
    heading = plan.segments[0].heading_deg
    att = hover_log.topics[("vehicle_attitude", 0)]
    i = np.searchsorted(att["timestamp"], plan.segments[0].t0, side="right") - 1
    assert heading == pytest.approx(
        _euler_deg(np.array([att[f"q[{k}]"][i] for k in range(4)]))[2], abs=1e-4)


def test_max_s_keeps_the_most_active(doublet_log):
    every = _plan(doublet_log)
    assert sum(len(s.roll_deg) for s in every.segments) / REPLAY_HZ <= MAX_S
    kept = _plan(doublet_log, max_s=45.0)
    assert len(kept.segments) == 3
    assert [s.t0 for s in kept.segments] == sorted(s.t0 for s in kept.segments)
    ranked = sorted(every.segments, key=_activity, reverse=True)
    assert {s.t0 for s in kept.segments} == {s.t0 for s in ranked[:3]}
    assert _activity(ranked[2]) > _activity(ranked[3])  # the choice is not a tie
    dropped = [s for s in kept.skipped if "activity" in s["reason"]]
    assert len(dropped) == len(every.segments) - 3


def test_the_angle_doublets_are_in_the_setpoints(doublet_log):
    plan = _plan(doublet_log)
    roll = np.concatenate([s.roll_deg for s in plan.segments])
    yaw = np.concatenate([s.yaw_deg for s in plan.segments])
    assert np.abs(roll).max() > 0.9 * math.degrees(ANGLE_DOUBLETS[0])
    assert np.abs(yaw).max() == pytest.approx(math.degrees(ANGLE_DOUBLETS[2]), rel=0.05)


def test_segment_and_max_s_options_are_checked(hover_log):
    with pytest.raises(ReplayError, match="segment"):
        _plan(hover_log, segment_s=2.0)
    with pytest.raises(ReplayError, match="max"):
        _plan(hover_log, max_s=0.0)
    with pytest.raises(ReplayError, match="max"):  # not even one segment would fit
        _plan(hover_log, max_s=10.0)
    # 99.66 s above 1 m (9.16 to 108.82 s): nine 10 s segments and a 9.66 s remnant
    short = _plan(hover_log, segment_s=10.0)
    assert [len(s.roll_deg) for s in short.segments] == [500] * 9 + [483]
    assert not [s for s in short.skipped if s["reason"] == "shorter than 4 s"]


def _params(**extra):
    params = dict(quad_hover_log().params)
    params.update(extra)
    return params


def test_controller_params_come_from_the_log(tmp_path, hover_log):
    params = _params(MC_BAT_SCALE_EN=1.0, MC_ROLLRATE_XYZ=3.0, SIH_MASS=1.2, SIM_GZ_EN=1.0,
                     THR_MDL_FAC=0.3, MC_AIRMODE=1.0)
    values, notes = controller_params(params, rotor_geometry(params, None), "sih")
    assert values["MC_ROLLRATE_P"] == 0.15
    assert values["MC_AIRMODE"] == 1.0
    assert not [n for n in values if n.startswith(("SIH_", "SIM_")) or n == "THR_MDL_FAC"]
    assert values["MC_BAT_SCALE_EN"] == 0.0
    assert any(n.startswith("MC_BAT_SCALE_EN") for n in notes)
    assert "MC_ROLLRATE_XYZ" not in values
    assert "MC_ROLLRATE_XYZ: not a parameter of PX4 v1.15.4" in notes
    # with the battery scaling off and no dynamic notch, nothing is said about them
    quiet = _params(MC_BAT_SCALE_EN=0.0, IMU_GYRO_DNF_EN=0.0)
    values, notes = controller_params(quiet, rotor_geometry(quiet, None), "sih")
    assert values["MC_BAT_SCALE_EN"] == 0.0 and values["IMU_GYRO_DNF_EN"] == 0.0
    assert not [n for n in notes if n.startswith(("MC_BAT_SCALE_EN", "IMU_GYRO_DNF_EN"))]
    notch = _params(IMU_GYRO_DNF_EN=3.0)
    values, notes = controller_params(notch, rotor_geometry(notch, None), "sih")
    assert values["IMU_GYRO_DNF_EN"] == 0.0
    assert any(n.startswith("IMU_GYRO_DNF_EN") for n in notes)

    values, notes = controller_params(params, rotor_geometry(params, None), "sih")
    write_plan(dataclasses.replace(_plan(hover_log), controller_notes=notes), values,
               tmp_path / "out")
    text = (tmp_path / "out" / "controller.params").read_text(encoding="utf-8")
    lines = text.splitlines()
    assert "MC_ROLLRATE_P 0.15" in lines
    comments = [line for line in lines if line.startswith("#")]
    assert lines[:len(comments)] == comments  # the notes are at the top
    assert all(f"# {note}" in comments for note in notes)
    assert not [line for line in lines if line.split()[0].startswith(("SIH_", "SIM_"))]
    assert b"\r" not in (tmp_path / "out" / "controller.params").read_bytes()


def test_the_allow_list_is_resolved_against_v1_15_4():
    """IN_TARGET is the allow-list resolved against the v1.15.4 build's parameter names (the
    names file is not in the repository; this pins the constant's shape)."""
    assert list(IN_TARGET) == sorted(set(IN_TARGET))
    for name in IN_TARGET:
        assert any(fnmatch.fnmatchcase(name, pattern) for pattern in ALLOW), name
    for pattern in ALLOW:
        assert any(fnmatch.fnmatchcase(name, pattern) for name in IN_TARGET), pattern
    for name in ("MC_ROLL_P", "MC_PITCH_P", "MC_YAW_P", "MC_YAW_WEIGHT", "MC_ROLLRATE_P",
                 "MC_ROLLRATE_K", "MC_YAWRATE_MAX", "MC_RR_INT_LIM", "MC_AIRMODE",
                 "IMU_GYRO_CUTOFF", "IMU_DGYRO_CUTOFF", "IMU_GYRO_NF0_FRQ", "IMU_GYRO_NF1_BW",
                 "MC_BAT_SCALE_EN", "IMU_GYRO_DNF_EN"):
        assert name in IN_TARGET, name
    assert not [n for n in IN_TARGET if n.startswith(("SIH_", "SIM_", "CA_"))]
    assert "THR_MDL_FAC" not in IN_TARGET


def _rotor_params(rotors):
    params = _params()
    for i, (x, y, km) in enumerate(rotors):
        params.update({f"CA_ROTOR{i}_PX": x, f"CA_ROTOR{i}_PY": y, f"CA_ROTOR{i}_KM": km})
    return params


def test_allocation_geometry_for_sih():
    # in an order other than SIH's: rear left, front left, rear right, front right
    params = _rotor_params([(-0.13, -0.22, 0.05), (0.13, -0.22, -0.05), (-0.13, 0.22, -0.05),
                            (0.13, 0.22, 0.05)])
    values, _ = controller_params(params, rotor_geometry(params, None), "sih")
    rotors = {k: v for k, v in values.items() if k.startswith("CA_")}
    assert rotors == {
        "CA_ROTOR0_PX": 0.13, "CA_ROTOR0_PY": 0.22, "CA_ROTOR1_PX": -0.13, "CA_ROTOR1_PY": -0.22,
        "CA_ROTOR2_PX": 0.13, "CA_ROTOR2_PY": -0.22, "CA_ROTOR3_PX": -0.13, "CA_ROTOR3_PY": 0.22,
    }
    assert list(rotors) == sorted(rotors)  # slot by slot
    # another target: the log's own order, with KM
    values, _ = controller_params(params, rotor_geometry(params, None), "gazebo")
    assert (values["CA_ROTOR0_PX"], values["CA_ROTOR0_PY"], values["CA_ROTOR0_KM"]) == (
        -0.13, -0.22, 0.05)
    assert values["CA_ROTOR3_KM"] == 0.05 and values["CA_ROTOR1_KM"] == -0.05


def test_a_plus_layout_cannot_go_to_sih():
    params = _rotor_params([(0.2, 0.0, 0.05), (-0.2, 0.0, 0.05), (0.0, 0.2, -0.05),
                            (0.0, -0.2, -0.05)])
    with pytest.raises(ReplayError, match="one rotor in each quadrant"):
        controller_params(params, rotor_geometry(params, None), "sih")
    values, _ = controller_params(params, rotor_geometry(params, None), "gazebo")
    assert values["CA_ROTOR2_PY"] == 0.2


def test_replay_plan_to_gazebo_writes_an_octorotor_in_the_logs_order(tmp_path, monkeypatch):
    """`replay-plan --to gazebo` of an 8-rotor log: CA_ROTOR_COUNT 8 and CA_ROTOR0 to 7 with
    the log's KM, in the log's own order (Gazebo's motors are numbered as the log's)."""
    from spectra_flight import cli
    from spectra_flight.engine import pipeline

    # a ring of eight, numbered out of order around it, the spins not alternating
    angles = [0.4 + k * math.pi / 4 for k in (0, 5, 2, 7, 4, 1, 6, 3)]
    positions = tuple((round(0.25 * math.cos(a), 4), round(0.25 * math.sin(a), 4))
                      for a in angles)
    spins = (1, 1, -1, -1, 1, -1, 1, -1)
    log = model_flight_log(positions=positions, spins=spins, mass_kg=2.0, duration_s=60.0)
    assert log.params["CA_ROTOR_COUNT"] == 8.0
    path = tmp_path / "octo.ulg"
    path.write_bytes(b"octo")
    monkeypatch.setattr(pipeline, "load_ulog",
                        lambda p, topics=None: dataclasses.replace(log, path=p))
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", str(path), "--to", "gazebo", "--out", str(out),
                     "--quiet"]) == 0
    lines = (out / "controller.params").read_text(encoding="utf-8").splitlines()
    data = [line.split() for line in lines if not line.startswith("#")]
    values = {name: float(value) for name, value in data}
    assert values["CA_ROTOR_COUNT"] == 8.0
    for i in range(8):
        assert values[f"CA_ROTOR{i}_PX"] == pytest.approx(log.params[f"CA_ROTOR{i}_PX"])
        assert values[f"CA_ROTOR{i}_PY"] == pytest.approx(log.params[f"CA_ROTOR{i}_PY"])
        assert values[f"CA_ROTOR{i}_KM"] == log.params[f"CA_ROTOR{i}_KM"]
    rotor_names = [name for name, _ in data if name.startswith("CA_ROTOR")]
    assert rotor_names == ["CA_ROTOR_COUNT"] + [f"CA_ROTOR{i}_{k}" for i in range(8)
                                                for k in ("PX", "PY", "KM")]
    assert "CA_ROTOR8_PX" not in values


def test_a_gazebo_plan_names_the_vehicle_it_flies_on(tmp_path, hover_log):
    """A Gazebo plan's allocation is the log's rotors in the log's order: it flies on a Gazebo
    export of the log's vehicle, and on the stock x500 only when the rotors are the x500's. Every
    `--to gazebo` plan says so in its controller notes (and so in controller.params); an SIH
    plan, whose rotors go to SIH's slots, does not."""
    params = _rotor_params([(0.2, 0.0, 0.05), (-0.2, 0.0, 0.05), (0.0, 0.2, -0.05),
                            (0.0, -0.2, -0.05)])
    _, notes = controller_params(params, rotor_geometry(params, None), "gazebo")
    said = [n for n in notes if "x500" in n]
    assert len(said) == 1, notes
    assert "Gazebo export of this log's vehicle" in said[0] and "EXPORT" in said[0]
    assert "only when the log's rotors are the x500's layout and order" in said[0]
    values, notes = controller_params(params, rotor_geometry(params, None), "gazebo")
    write_plan(dataclasses.replace(_plan(hover_log), target="gazebo", controller_notes=notes),
               values, tmp_path / "out")
    text = (tmp_path / "out" / "controller.params").read_text(encoding="utf-8")
    assert f"# {said[0]}" in text.splitlines()
    sih = _rotor_params([(0.13, 0.22, 0.05), (-0.13, -0.22, 0.05), (0.13, -0.22, -0.05),
                         (-0.13, 0.22, -0.05)])
    _, notes = controller_params(sih, rotor_geometry(sih, None), "sih")
    assert not [n for n in notes if "x500" in n]


def test_a_log_with_more_rotors_than_gazebo_has_outputs_cannot_go_to_gazebo(tmp_path,
                                                                           monkeypatch, capsys):
    """PX4 v1.15.4's Gazebo has 8 motor outputs (SIM_GZ_EC_FUNC1 to 8), as the Gazebo exporter
    says: `replay-plan --to gazebo` of a 10-rotor log exits 2 naming both counts, and writes
    nothing; 8 rotors still go."""
    from spectra_flight import cli
    from spectra_flight.engine import pipeline

    rotors = [(0.25 * math.cos(k * math.pi / 5 + 0.3), 0.25 * math.sin(k * math.pi / 5 + 0.3),
               0.05 * (-1) ** k) for k in range(10)]
    params = {**_rotor_params(rotors), "CA_ROTOR_COUNT": 10.0}
    with pytest.raises(ReplayError, match="the log has 10 rotors") as refused:
        controller_params(params, rotor_geometry(params, None), "gazebo")
    assert "8 motor outputs" in str(refused.value) and "PX4 v1.15.4" in str(refused.value)
    eight = {**_rotor_params(rotors[:8]), "CA_ROTOR_COUNT": 8.0}
    values, _ = controller_params(eight, rotor_geometry(eight, None), "gazebo")
    assert values["CA_ROTOR_COUNT"] == 8.0

    angles = [0.3 + k * math.pi / 5 for k in range(10)]
    log = model_flight_log(positions=tuple((round(0.25 * math.cos(a), 4),
                                            round(0.25 * math.sin(a), 4)) for a in angles),
                           spins=tuple((-1) ** k for k in range(10)), mass_kg=2.5,
                           duration_s=60.0)
    assert log.params["CA_ROTOR_COUNT"] == 10.0
    path = tmp_path / "deca.ulg"
    path.write_bytes(b"deca")
    monkeypatch.setattr(pipeline, "load_ulog",
                        lambda p, topics=None: dataclasses.replace(log, path=p))
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", str(path), "--to", "gazebo", "--out", str(out),
                     "--quiet"]) == 2
    err = capsys.readouterr().err
    assert "the log has 10 rotors" in err and "8 motor outputs" in err
    assert not out.exists()


PLAN_KEYS = ["format", "version", "engine_version", "log", "sha256", "target", "sample_hz",
             "fit_min_height_m", "segments", "skipped", "notes", "controller_notes"]
SEGMENT_KEYS = ["t0", "t1", "heading_deg", "min_height_m", "roll_deg", "pitch_deg", "yaw_deg",
                "yaw_rate_deg_s", "thrust"]


def test_plan_file_round_trip(tmp_path, hover_log):
    plan = dataclasses.replace(_plan(hover_log), controller_notes=["MC_BAT_SCALE_EN: written 0"])
    out = tmp_path / "plan"
    write_plan(plan, {"MC_ROLLRATE_P": 0.15}, out)
    path = out / "plan.json"
    assert read_plan(path) == plan
    assert (plan.sample_hz, plan.fit_min_height_m) == (REPLAY_HZ, 3.0)
    assert plan.engine_version == __version__
    raw = path.read_bytes()
    assert b"\r" not in raw
    data = json.loads(raw.decode("utf-8"))
    assert list(data) == PLAN_KEYS
    assert (data["format"], data["version"]) == (REPLAY_FORMAT, REPLAY_VERSION)
    assert REPLAY_VERSION == 2
    assert data["controller_notes"] == ["MC_BAT_SCALE_EN: written 0"]
    assert list(data["segments"][0]) == SEGMENT_KEYS
    assert "# MC_BAT_SCALE_EN: written 0" in (out / "controller.params").read_text("utf-8")
    for key, value in (("format", "spectra-flight-export"), ("version", 3)):
        bad = tmp_path / f"bad-{key}.json"
        bad.write_text(json.dumps({**data, key: value}), encoding="utf-8")
        with pytest.raises(ReplayError, match=key):
            read_plan(bad)
    # a second plan may go over the first; a folder of something else is refused
    write_plan(plan, {"MC_ROLLRATE_P": 0.15}, out)
    busy = tmp_path / "busy"
    busy.mkdir()
    (busy / "notes.txt").write_text("mine", encoding="utf-8")
    with pytest.raises(ReplayError, match="is not empty and holds no earlier replay plan"):
        write_plan(plan, {}, busy)
    assert [p.name for p in busy.iterdir()] == ["notes.txt"]


VERSION_1_PLAN = """{
  "format": "spectra-flight-replay",
  "version": 1,
  "log": "old.ulg",
  "sha256": "@SHA@",
  "target": "sih",
  "segments": [
    {"t0": 12.0, "t1": 12.08, "heading_deg": 5.0, "roll_deg": [0.0, 1.0, 2.0, 3.0],
     "pitch_deg": [0.0, -1.0, -2.0, -3.0], "yaw_deg": [5.0, 5.0, 5.0, 5.0],
     "thrust": [0.5, 0.5, 0.51, 0.52]}
  ],
  "skipped": [{"t0": 5.0, "t1": 12.0, "reason": "below 3 m: taking off or landing"}],
  "notes": ["a note"]
}
""".replace("@SHA@", SHA)


def test_a_version_1_plan_reads(tmp_path):
    """Review Focus 1: a version 1 plan has no yaw rate, runs at 50 Hz, and all its segments are
    above the fit's 3 m; a version 3 plan is refused naming its version."""
    path = tmp_path / "plan.json"
    path.write_text(VERSION_1_PLAN, encoding="utf-8")
    plan = read_plan(path)
    assert (plan.sample_hz, plan.fit_min_height_m) == (50.0, 3.0)
    assert (plan.engine_version, plan.controller_notes) == ("", [])
    assert plan.notes == ["a note"] and plan.log == "old.ulg"
    (segment,) = plan.segments
    assert segment.yaw_rate_deg_s == [0.0] * 4 and segment.min_height_m == 3.0
    assert segment.thrust == [0.5, 0.5, 0.51, 0.52] and segment.t0 == 12.0
    path.write_text(VERSION_1_PLAN.replace('"version": 1', '"version": 3'), encoding="utf-8")
    with pytest.raises(ReplayError, match=r"version is 3.*versions 1 and 2"):
        read_plan(path)
    path.write_text(VERSION_1_PLAN.replace('"version": 1', '"version": 2'), encoding="utf-8")
    with pytest.raises(ReplayError, match="not a replay plan"):  # version 2 states its keys
        read_plan(path)


@pytest.mark.parametrize("key", ["sample_hz", "fit_min_height_m"])
@pytest.mark.parametrize("value", [0.0, -50.0, math.nan, math.inf])
def test_a_plan_with_an_unusable_rate_or_height_is_refused(tmp_path, hover_log, key, value):
    """compare reads the plan's sample times at sample_hz, and judges thrust above
    fit_min_height_m: zero, negative, NaN or infinite is refused naming the key, as
    replay_lib.load_plan refuses it."""
    write_plan(_plan(hover_log), {}, tmp_path / "plan")
    path = tmp_path / "plan" / "plan.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    path.write_text(json.dumps({**data, key: value}), encoding="utf-8")  # NaN, Infinity
    with pytest.raises(ReplayError, match=f"{key} is .*not a positive number"):
        read_plan(path)


def _with_yaw_rate(log, spans, rate=0.3):
    """The log with vehicle_attitude_setpoint.yaw_sp_move_rate at rate (rad/s) over spans (log
    time, s) and NaN elsewhere."""
    key = ("vehicle_attitude_setpoint", 0)
    topic = log.topics[key]
    t = topic["timestamp"]
    ff = np.full(len(t), np.nan)
    for t0, t1 in spans:
        ff[(t >= t0) & (t < t1)] = rate
    return dataclasses.replace(log, topics={**log.topics, key: {**topic, "yaw_sp_move_rate": ff}})


def test_the_yaw_rate_is_the_logs_feed_forward(hover_log):
    plan = _plan(_with_yaw_rate(hover_log, [(12.0, 15.0)]))
    first = plan.segments[0]
    t = first.t0 + np.arange(len(first.thrust)) / REPLAY_HZ
    rate = np.array(first.yaw_rate_deg_s)
    inside = (t >= 12.0 + 0.02) & (t < 15.0 - 0.02)
    assert inside.any() and (t < 12.0 - 0.02).any() and (t > 15.0 + 0.02).any()
    assert rate[inside] == pytest.approx(17.1887, abs=1e-4)
    assert (rate[(t < 12.0 - 0.02) | (t > 15.0 + 0.02)] == 0.0).all()
    assert all(len(s.yaw_rate_deg_s) == len(s.thrust) for s in plan.segments)
    # a log without the field: zeros
    for segment in _plan(hover_log).segments:
        assert segment.yaw_rate_deg_s == [0.0] * len(segment.thrust)


def _at_height(log, peak_m):
    """The log with its heights scaled so that the hover is at peak_m above the takeoff point."""
    key = ("vehicle_local_position", 0)
    topic = log.topics[key]
    factor = peak_m / float((-topic["z"]).max())
    return dataclasses.replace(log, topics={
        **log.topics, key: {**topic, "z": topic["z"] * factor, "dist_bottom": topic["dist_bottom"]
                            * factor}})


def test_a_low_flight_is_replayable(hover_log):
    """Review Focus 3: a flight that hovers at 2 m has segments, each recording a lowest height
    between 1 and the fit's 3 m, and the plan says their thrust is not judged; at 0.8 m nothing
    is above the 1 m, and the error says so."""
    plan = _plan(_at_height(hover_log, 2.0))
    assert plan.segments and plan.fit_min_height_m == 3.0
    for segment in plan.segments:
        assert segment.min_height_m is not None and 1.0 <= segment.min_height_m < 3.0
    assert f"{len(plan.segments)} of {len(plan.segments)} segments go under 3 m" in " ".join(
        plan.notes)
    assert "their thrust is not judged" in plan.notes[-1]
    assert "below 1 m: taking off or landing" in {s["reason"] for s in plan.skipped}
    with pytest.raises(ReplayError, match="below 1 m"):
        _plan(_at_height(hover_log, 0.8))


def test_nothing_to_replay():
    """Review Focus 3: ACRO throughout gives no segment; the error names every reason."""
    with pytest.raises(ReplayError) as caught:
        _plan(quad_hover_log(acro=True))
    text = str(caught.value)
    assert "ACRO" in text and "on the ground" in text


def _without_setpoints(log, t0, t1):
    sp = log.topics[("vehicle_attitude_setpoint", 0)]
    keep = (sp["timestamp"] < t0) | (sp["timestamp"] >= t1)
    return dataclasses.replace(log, topics={
        **log.topics, ("vehicle_attitude_setpoint", 0): {k: v[keep] for k, v in sp.items()}})


def test_skipped_stretches_say_why(hover_log):
    gap = _plan(_without_setpoints(hover_log, 40.0, 43.2))
    reasons = {s["reason"] for s in gap.skipped}
    assert "no attitude setpoint for 3.2 s" in reasons
    assert not [s for s in gap.segments if s.t0 < 43.2 and s.t1 > 40.0]

    saturated = _plan(quad_hover_log(motor_saturation_s=2.0))
    found = [s for s in saturated.skipped if s["reason"] == "a motor was saturated"]
    assert len(found) == 1 and found[0]["t0"] == pytest.approx(30.0, abs=0.01)
    assert found[0]["t1"] == pytest.approx(32.0, abs=0.01)
    # 32 to 110 s: five segments and a 3 s remnant, too short to fly
    assert any(s["reason"] == "shorter than 4 s" for s in saturated.skipped)
    assert [s["t0"] for s in saturated.skipped] == sorted(s["t0"] for s in saturated.skipped)


def test_a_setpoint_without_thrust_is_not_replayable(hover_log):
    sp = hover_log.topics[("vehicle_attitude_setpoint", 0)]
    bare = dataclasses.replace(hover_log, topics={
        **hover_log.topics,
        ("vehicle_attitude_setpoint", 0): {k: v for k, v in sp.items()
                                           if not k.startswith("thrust_body")}})
    with pytest.raises(ReplayError, match="no thrust setpoint"):
        _plan(bare)
    nothing = dataclasses.replace(hover_log, topics={
        k: v for k, v in hover_log.topics.items() if k[0] != "vehicle_attitude_setpoint"})
    with pytest.raises(ReplayError, match="no attitude setpoint"):
        _plan(nothing)


def _height(log, t):
    """Height above the first takeoff, m, from the logged local position."""
    pos = log.topics[("vehicle_local_position", 0)]
    z0 = np.interp(build_context(log).segments.in_air[0].t0, pos["timestamp"], pos["z"])
    return -(np.interp(t, pos["timestamp"], pos["z"]) - z0)


@pytest.mark.parametrize("which", ["model_log", "hover_log"])
def test_segments_stay_above_the_minimum_height(which, request):
    """The land detector says "in the air" while the ground still holds the vehicle: a takeoff's
    thrust ramp and a touchdown are not replayed. No segment starts before the vehicle is above
    REPLAY_MIN_HEIGHT_M (1 m) or ends after it sinks below."""
    log = request.getfixturevalue(which)
    plan = _plan(log)
    for seg in plan.segments:
        t = seg.t0 + np.arange(len(seg.roll_deg) + 1) / REPLAY_HZ
        assert _height(log, t).min() >= REPLAY_MIN_HEIGHT_M - 1e-9, (seg.t0, seg.t1)
    below = [s for s in plan.skipped if s["reason"] == "below 1 m: taking off or landing"]
    assert len(below) == 2  # the climb and the descent
    # the first segment starts with the first height sample above the limit
    pos = log.topics[("vehicle_local_position", 0)]
    above = pos["timestamp"][_height(log, pos["timestamp"]) >= REPLAY_MIN_HEIGHT_M]
    first = above[above > build_context(log).segments.in_air[0].t0][0]
    assert plan.segments[0].t0 == pytest.approx(first, abs=1e-3)
    assert below[0]["t1"] == pytest.approx(first, abs=1e-3)


def test_without_a_height_the_in_air_rule_stands_and_is_noted(hover_log):
    bare = dataclasses.replace(hover_log, topics={
        k: v for k, v in hover_log.topics.items() if k[0] != "vehicle_local_position"})
    plan = _plan(bare)
    assert plan.segments[0].t0 == pytest.approx(8.0)  # the land detector's takeoff
    assert not [s for s in plan.skipped if s["reason"].startswith("below")]
    assert len(plan.notes) == 1 and "no height above takeoff" in plan.notes[0]
    assert "1 m" in plan.notes[0]


def test_without_normalised_motor_commands_the_saturation_rule_is_noted(hover_log):
    """Only actuator_motors says a motor was pinned at 0 or 1; a log with PWM outputs alone
    keeps its saturated stretches, and the plan says so."""
    motors = hover_log.topics[("actuator_motors", 0)]
    pwm = {("actuator_outputs", 0): {
        k.replace("control", "output"): (v if k == "timestamp" else 1000.0 + 1000.0 * v)
        for k, v in motors.items()}}
    log = dataclasses.replace(hover_log, topics={
        **{k: v for k, v in hover_log.topics.items() if k[0] != "actuator_motors"}, **pwm})
    plan = _plan(log)
    looked = [n for n in plan.notes if "saturated" in n]  # (not the notes on low segments)
    assert looked == ["the log's motor outputs are not normalised commands "
                      "(actuator_motors): a saturated motor was not looked for, and a "
                      "segment may hold one"], plan.notes
    bare = dataclasses.replace(hover_log, topics={
        k: v for k, v in hover_log.topics.items() if k[0] != "actuator_motors"})
    assert [n for n in _plan(bare).notes if "saturated" in n] == [
        "the log has no motor outputs: a saturated motor was not looked for, and a segment may "
        "hold one"]
    assert [n for n in _plan(hover_log).notes if "saturated" in n] == []


def test_a_remnant_under_one_sample_is_not_a_stretch(hover_log):
    """The 50 Hz grid leaves 16 ms between a segment's end and the setpoints' gap: not a stretch
    anyone could fly, and not listed as one ("50.0-50.0 s shorter than 4 s")."""
    plan = _plan(_without_setpoints(hover_log, 50.0, 53.0), segment_s=40.82)
    assert plan.segments[0].t1 == pytest.approx(49.98)
    assert all(s["t1"] - s["t0"] >= 1.0 / REPLAY_HZ for s in plan.skipped), plan.skipped
    assert "no attitude setpoint for 3.0 s" in {s["reason"] for s in plan.skipped}


def test_the_log_is_named_where_its_rotors_cannot_go_to_sih():
    rotors = [(0.2 * math.cos(k * math.pi / 4 + 0.3), 0.2 * math.sin(k * math.pi / 4 + 0.3),
               0.05 * (-1) ** k) for k in range(8)]
    params = {**_rotor_params(rotors), "CA_ROTOR_COUNT": 8.0}
    with pytest.raises(ReplayError, match="the log has 8 rotors"):
        controller_params(params, rotor_geometry(params, None), "sih")


def test_span_text_has_no_negative_zero():
    assert span_text(-0.005301, 4.73894) == "0.0-4.7 s"
    assert span_text(-0.1, 10.9) == "-0.1-10.9 s"


# The seven public logs' replay plans as Task 8 of plan 3 recorded them (2026-11-27; the record's
# "The public logs replayed"): per log and target, the exit code and the segment count (None for
# exit 2) with what the refusal names. An 8-rotor log has no SIH allocation (C-2); its plan is
# for Gazebo.
PUBLIC_PLANS = [
    ("fifo_unstable_path", "sih", 0, 1, None),  # 0e913883
    ("quad_log_path", "sih", 0, 20, None),  # 47d788e6
    ("fifo_clean_path", "sih", 0, 3, None),  # bf15f2d3
    ("fifo_vibrating_path", "sih", 0, 1, None),  # fe53b4ce
    ("fifo_octo_quiet_path", "sih", 2, None, "nothing to replay"),  # 5bb11f24
    ("fifo_octo_quiet_path", "gazebo", 2, None, "nothing to replay"),
    ("fifo_octo_path", "sih", 2, None, "the log has 8 rotors"),  # e8a25ffb
    ("fifo_octo_path", "gazebo", 0, 1, None),
    ("octo_log_path", "sih", 2, None, "the log has 8 rotors"),  # 34d336ff
    ("octo_log_path", "gazebo", 0, 20, None),
]


@pytest.mark.reallog
@pytest.mark.parametrize(("log_fixture", "target", "code", "segments", "refusal"), PUBLIC_PLANS)
def test_the_public_logs_plans(log_fixture, target, code, segments, refusal, request, tmp_path,
                               capsys):
    from spectra_flight import cli

    path = request.getfixturevalue(log_fixture)
    out = tmp_path / "plan"
    assert cli.main(["replay-plan", str(path), "--to", target, "--out", str(out),
                     "--quiet"]) == code
    if code:
        assert refusal in capsys.readouterr().err
        assert not (out / "plan.json").exists()
        return
    plan = read_plan(out / "plan.json")
    assert plan.target == target and len(plan.segments) == segments
