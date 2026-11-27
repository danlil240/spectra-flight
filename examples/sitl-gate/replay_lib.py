#!/usr/bin/env python3
"""The pure helpers of the replay pattern (`fly.py --pattern replay`) and of `run_sitl.sh`'s
`EXPORT` and `PLAN`: reading a replay plan (`spectra-flight replay-plan`), the setpoint held at
a time into a segment and its SET_ATTITUDE_TARGET, the command that enters Offboard, the height
band that ends a segment early, merging parameter files, the flight's time limit and a plan's
rotor count.

It runs inside the PX4 container beside fly.py, where spectra-flight is not installed, and on
the host for run_sitl.sh: the standard library only.

    replay_lib.py merge FILE [FILE ...]     # the merged NAME VALUE lines, a later file wins
    replay_lib.py flight-time PLAN.json     # the replay's flight time in s (fly.py's timeouts)
    replay_lib.py target PLAN.json          # the simulator the plan was written for
    replay_lib.py export-target DIR         # the simulator an export was written for
    replay_lib.py export-model DIR          # a Gazebo export's model: the one folder in model/
    replay_lib.py rotor-count PARAMS        # CA_ROTOR_COUNT of a plan's controller.params

Exit 0, or 2 with the reason on stderr when a file cannot be used.
"""

from __future__ import annotations

import json
import math
import os
import sys

REPLAY_ALTITUDE_M, BAND_M, SETTLE_S = 60.0, (15.0, 150.0), 3.0
# The plan's format and versions: replay.py's, which this file cannot import;
# tests/test_sitl_gate_scripts.py holds the two together. The sample rate is the plan's own
# (plan["sample_hz"]); a version 1 plan has none and ran at 50 Hz.
PLAN_FORMAT, PLAN_VERSIONS = "spectra-flight-replay", (1, 2)
SAMPLE_KEYS = ("roll_deg", "pitch_deg", "yaw_deg", "thrust", "yaw_rate_deg_s")
V1_HZ, V1_FIT_MIN_HEIGHT_M = 50.0, 3.0
# The replay's setpoints, sent through MAVSDK's mavlink_direct: SET_ATTITUDE_TARGET with the
# body roll and pitch rates ignored (bits 1 and 2; the attitude, the yaw rate and the thrust
# used), after OFFBOARD_PRIME_S of them MAV_CMD_DO_SET_MODE to PX4's Offboard main mode.
ATTITUDE_MASK = 3
DO_SET_MODE, PX4_OFFBOARD_MODE = 176, 6
OFFBOARD_PRIME_S = 0.5
# fly.py's time limits, which flight_time_s adds up: the climb to REPLAY_ALTITUDE_M, each
# reposition over the takeoff point (a segment flown at 8 m/s ends about 120 m away), and the
# return and landing.
TAKEOFF_S = 120.0
RETURN_S = 60.0
LAND_S = 210.0


def load_plan(path: str) -> dict:
    """The plan of plan.json, a version 1 plan with the defaults of version 2 (50 Hz, no yaw
    rate, segments above the fit's 3 m, no engine version or controller notes). ValueError naming
    what is wrong: not JSON, another format or version, no segments, a segment without a key
    fly.py uses, a sample rate that is not a positive number, or sample lists of unequal or no
    length. A key it does not use is not refused."""
    try:
        with open(path, encoding="utf-8") as f:
            plan = json.load(f)
    except (OSError, UnicodeDecodeError, ValueError) as exc:
        raise ValueError(f"{path}: cannot read the replay plan: {exc}") from None
    if not isinstance(plan, dict):
        raise ValueError(f"{path}: not a replay plan")
    if plan.get("format") != PLAN_FORMAT:
        raise ValueError(f"{path}: format is {plan.get('format')!r}, not {PLAN_FORMAT!r}")
    version = plan.get("version")
    if isinstance(version, bool) or version not in PLAN_VERSIONS:
        raise ValueError(f"{path}: version is {version!r}, not one of {list(PLAN_VERSIONS)}")
    if not isinstance(plan.get("target"), str):
        raise ValueError(f"{path}: no target")
    segments = plan.get("segments")
    if not isinstance(segments, list) or not segments:
        raise ValueError(f"{path}: no segments")
    if version == 1:
        plan.update(sample_hz=V1_HZ, fit_min_height_m=V1_FIT_MIN_HEIGHT_M, engine_version="",
                    controller_notes=[])
        for segment in segments:
            if isinstance(segment, dict) and isinstance(segment.get("thrust"), list):
                segment["yaw_rate_deg_s"] = [0.0] * len(segment["thrust"])
                segment["min_height_m"] = V1_FIT_MIN_HEIGHT_M
    hz = plan.get("sample_hz")
    if isinstance(hz, bool) or not isinstance(hz, (int, float)) or not 0.0 < hz < math.inf:
        raise ValueError(f"{path}: sample_hz is {hz!r}, not a positive number")
    for k, segment in enumerate(segments):
        if not isinstance(segment, dict):
            raise ValueError(f"{path}: segment {k} is not an object")
        if not isinstance(segment.get("heading_deg"), (int, float)):
            raise ValueError(f"{path}: segment {k} has no heading_deg")
        lengths = set()
        for key in SAMPLE_KEYS:
            values = segment.get(key)
            if not isinstance(values, list) or not all(
                    isinstance(v, (int, float)) for v in values):
                raise ValueError(f"{path}: segment {k} has no {key} samples")
            lengths.add(len(values))
        if len(lengths) != 1 or 0 in lengths:
            raise ValueError(f"{path}: segment {k}: the sample lists' length differs or is 0")
    return plan


def samples(segment: dict) -> int:
    return len(segment["thrust"])


def duration_s(segment: dict, hz: float) -> float:
    """The segment's length: its samples, each held 1/hz."""
    return samples(segment) / hz


def setpoint(segment: dict, t: float, hz: float) -> tuple[float, float, float, float, float]:
    """Roll, pitch, yaw (deg), thrust (0 to 1) and yaw rate (deg/s) at t seconds into the
    segment: the sample held at that time (sample k covers k/hz to (k+1)/hz), the last one past
    the end."""
    k = min(max(int(math.floor(t * hz + 1e-9)), 0), samples(segment) - 1)
    return tuple(float(segment[key][k]) for key in SAMPLE_KEYS)


def attitude_target(roll_deg: float, pitch_deg: float, yaw_deg: float, thrust: float,
                    yaw_rate_deg_s: float) -> dict:
    """SET_ATTITUDE_TARGET's fields for a sample: the attitude as the quaternion (w, x, y, z) of
    the ZYX Euler angles, the body yaw rate (rad/s; PX4 puts it in the attitude setpoint's
    yaw_sp_move_rate, its yaw feed-forward) and the thrust (0 to 1); type_mask ATTITUDE_MASK, so
    the roll and pitch rates are ignored. JSON as it is (mavlink_direct's fields)."""
    r, p, y = (math.radians(a) / 2.0 for a in (roll_deg, pitch_deg, yaw_deg))
    cr, cp, cy = math.cos(r), math.cos(p), math.cos(y)
    sr, sp, sy = math.sin(r), math.sin(p), math.sin(y)
    q = [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
         cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]
    return {"time_boot_ms": 0, "type_mask": ATTITUDE_MASK, "q": q, "body_roll_rate": 0.0,
            "body_pitch_rate": 0.0, "body_yaw_rate": math.radians(yaw_rate_deg_s),
            "thrust": float(thrust)}


def offboard_command() -> dict:
    """COMMAND_LONG's fields for MAV_CMD_DO_SET_MODE to PX4's Offboard: param1 1 (custom mode),
    param2 6 (PX4's Offboard main mode). JSON as it is (mavlink_direct's fields)."""
    return {"command": DO_SET_MODE, "confirmation": 0, "param1": 1.0,
            "param2": float(PX4_OFFBOARD_MODE), "param3": 0.0, "param4": 0.0, "param5": 0.0,
            "param6": 0.0, "param7": 0.0}


def outside_band(height_m: float) -> bool:
    """Whether a height above the takeoff point ends a segment early."""
    return not BAND_M[0] <= height_m <= BAND_M[1]


def merge_params(*texts: str) -> str:
    """NAME VALUE lines of parameter files, merged: a later file's value wins, each name in the
    order first seen, comments and blank lines dropped. ValueError naming a line that is not
    two words (whether they are a name and a number is run_sitl.sh's check)."""
    merged: dict[str, str] = {}
    for n, text in enumerate(texts, 1):
        for number, line in enumerate(text.splitlines(), 1):
            words = line.split("#", 1)[0].split()
            if not words:
                continue
            if len(words) != 2:
                raise ValueError(f"file {n}, line {number}: not NAME VALUE: {line.strip()!r}")
            merged[words[0]] = words[1]
    return "".join(f"{name} {value}\n" for name, value in merged.items())


def flight_time_s(plan: dict) -> float:
    """The replay's flight time at most, from fly.py's limits: the takeoff, each segment with
    its reposition and settle, the return over the takeoff point and the landing."""
    hz = plan["sample_hz"]
    each = sum(duration_s(s, hz) + RETURN_S + SETTLE_S for s in plan["segments"])
    return TAKEOFF_S + each + RETURN_S + LAND_S


def rotor_count(path: str) -> int:
    """CA_ROTOR_COUNT of a parameter file (a plan's controller.params, which allocates to the
    log's rotors). ValueError when the file has none, or one that is not a whole number."""
    for line in merge_params(_read(path)).splitlines():
        name, value = line.split()
        if name != "CA_ROTOR_COUNT":
            continue
        try:
            count = float(value)
        except ValueError:
            count = math.nan
        if not count.is_integer() or count < 0:
            raise ValueError(f"{path}: CA_ROTOR_COUNT {value} is not a whole number")
        return int(count)
    raise ValueError(f"{path} has no CA_ROTOR_COUNT")


EXPORT_FORMAT = "spectra-flight-export"  # the engine's export/__init__.py; the tests hold both


def export_target(export_dir: str) -> str:
    """The target of an export (`spectra-flight export`), from its manifest.json. ValueError
    when the folder holds no export manifest."""
    path = os.path.join(export_dir, "manifest.json")
    try:
        manifest = json.loads(_read(path))
    except (OSError, UnicodeDecodeError, ValueError) as exc:
        raise ValueError(f"cannot read {path}: {exc}") from None
    if not isinstance(manifest, dict) or manifest.get("format") != EXPORT_FORMAT:
        raise ValueError(f"{path} is not an export manifest (format {EXPORT_FORMAT})")
    if not isinstance(manifest.get("target"), str):
        raise ValueError(f"{path} names no target")
    return manifest["target"]


def export_model(export_dir: str) -> str:
    """The model of a Gazebo export: the name of the one folder under its model/. ValueError
    when there is not exactly one."""
    models = os.path.join(export_dir, "model")
    try:
        names = sorted(n for n in os.listdir(models) if os.path.isdir(os.path.join(models, n)))
    except OSError as exc:
        raise ValueError(f"no model folder in {export_dir}: {exc}") from None
    if len(names) != 1:
        raise ValueError(f"{models} holds {len(names)} model folders, not one: {names}")
    return names[0]


def _read(path: str) -> str:
    with open(path, encoding="utf-8") as f:
        return f.read()


def main(argv: list[str]) -> int:
    usage = ("usage: replay_lib.py merge FILE [FILE ...] | flight-time PLAN.json | "
             "target PLAN.json | export-target DIR | export-model DIR | rotor-count PARAMS")
    commands = ("merge", "flight-time", "target", "export-target", "export-model",
                "rotor-count")
    if len(argv) < 2 or argv[0] not in commands or (
            argv[0] != "merge" and len(argv) != 2):
        print(usage, file=sys.stderr)
        return 2
    sys.stdout.reconfigure(newline="\n")  # LF from a Windows Python too: sh compares the output
    try:
        if argv[0] == "merge":
            sys.stdout.write(merge_params(*(_read(p) for p in argv[1:])))
        elif argv[0] == "flight-time":
            print(math.ceil(flight_time_s(load_plan(argv[1]))))  # whole s, for sh arithmetic
        elif argv[0] == "export-target":
            print(export_target(argv[1]))
        elif argv[0] == "export-model":
            print(export_model(argv[1]))
        elif argv[0] == "rotor-count":
            print(rotor_count(argv[1]))
        else:
            print(load_plan(argv[1])["target"])
    except (OSError, UnicodeDecodeError, ValueError) as exc:
        print(f"replay_lib: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
