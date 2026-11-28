"""The SITL gate's scripts without Docker: the replay pattern's pure helpers
(`examples/sitl-gate/replay_lib.py`, loaded by path: `examples/` is not a package), and that
`fly.py` and `run_sitl.sh` parse."""

from __future__ import annotations

import ast
import importlib.util
import json
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

GATE = Path(__file__).resolve().parents[1] / "examples" / "sitl-gate"


def _replay_lib():
    spec = importlib.util.spec_from_file_location("replay_lib", GATE / "replay_lib.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _segment(n: int = 4) -> dict:
    return {"t0": 10.0, "t1": 10.0 + n / 50.0, "heading_deg": 30.0,
            "roll_deg": [float(k) for k in range(n)],
            "pitch_deg": [-float(k) for k in range(n)],
            "yaw_deg": [30.0 + k for k in range(n)],
            "thrust": [0.5 + 0.01 * k for k in range(n)],
            "yaw_rate_deg_s": [2.0 * k for k in range(n)], "min_height_m": 12.0}


def _plan(**changes) -> dict:
    plan = {"format": "spectra-flight-replay", "version": 2, "log": "flight.ulg",
            "sha256": "0" * 64, "target": "sih", "sample_hz": 50.0, "fit_min_height_m": 3.0,
            "segments": [_segment(), _segment(6)], "skipped": [], "notes": []}
    plan.update(changes)
    return plan


def test_setpoint_holds_the_last_sample():
    lib = _replay_lib()
    segment = _segment()
    assert lib.setpoint(segment, 0.0, 50.0) == (0.0, -0.0, 30.0, 0.5, 0.0)
    assert lib.setpoint(segment, 0.039, 50.0) == (1.0, -1.0, 31.0, 0.51, 2.0)
    assert lib.setpoint(segment, 5.0, 50.0) == (3.0, -3.0, 33.0, 0.53, 6.0)


def test_merge_params_later_wins():
    lib = _replay_lib()
    assert lib.merge_params("A 1\nB 2\n", "# c\nB 3\nC 4\n") == "A 1\nB 3\nC 4\n"


def test_merge_params_drops_trailing_comments_and_crs():
    lib = _replay_lib()
    assert lib.merge_params("A 1 # why\r\n\r\n", "B 2\r\n") == "A 1\nB 2\n"


def test_merge_params_refuses_a_line_that_is_not_name_value():
    lib = _replay_lib()
    with pytest.raises(ValueError, match="line 2"):
        lib.merge_params("A 1\nB\n")


def test_outside_band():
    lib = _replay_lib()
    assert lib.outside_band(14.9)
    assert lib.outside_band(150.1)
    assert not lib.outside_band(15.0)
    assert not lib.outside_band(150.0)
    assert not lib.outside_band(lib.REPLAY_ALTITUDE_M)


def test_load_plan_checks_the_format(tmp_path):
    lib = _replay_lib()
    path = tmp_path / "plan.json"
    path.write_text(json.dumps(_plan(extra="a key load_plan does not know")), encoding="utf-8")
    plan = lib.load_plan(str(path))
    assert len(plan["segments"]) == 2
    bad = {
        "format": _plan(format="something-else"),
        "version": _plan(version=3),
        "sample_hz": _plan(sample_hz=0.0),
        "yaw_rate_deg_s": _plan(segments=[{k: v for k, v in _segment().items()
                                           if k != "yaw_rate_deg_s"}]),
        "segments": _plan(segments=[]),
        "thrust": _plan(segments=[{k: v for k, v in _segment().items() if k != "thrust"}]),
        "length": _plan(segments=[dict(_segment(), thrust=[0.5])]),
    }
    for word, data in bad.items():
        path.write_text(json.dumps(data), encoding="utf-8")
        with pytest.raises(ValueError, match=word):
            lib.load_plan(str(path))
    path.write_text("not json", encoding="utf-8")
    with pytest.raises(ValueError, match="cannot read"):
        lib.load_plan(str(path))


def test_flight_time_counts_segments_settles_and_returns():
    lib = _replay_lib()
    plan = _plan()  # 4 and 6 samples at 50 Hz
    expected = (lib.TAKEOFF_S + (4 + 6) / 50.0 + 2 * (lib.RETURN_S + lib.SETTLE_S)
                + lib.RETURN_S + lib.LAND_S)
    assert lib.flight_time_s(plan) == pytest.approx(expected)
    slow = dict(plan, sample_hz=25.0)  # the rate is the plan's own
    assert lib.flight_time_s(slow) == pytest.approx(expected + (4 + 6) / 50.0)


def test_replay_lib_as_a_script(tmp_path):
    a, b = tmp_path / "a.params", tmp_path / "b.params"
    a.write_text("A 1\nB 2\n", encoding="utf-8")
    b.write_text("# c\nB 3\nC 4\n", encoding="utf-8")
    plan = tmp_path / "plan.json"
    plan.write_text(json.dumps(_plan()), encoding="utf-8")
    script = str(GATE / "replay_lib.py")

    def run(*args):  # bytes: run_sitl.sh reads the output as it is, LF line ends included
        return subprocess.run([sys.executable, script, *args], capture_output=True)

    merged = run("merge", str(a), str(b))
    assert merged.returncode == 0 and merged.stdout == b"A 1\nB 3\nC 4\n"
    seconds = run("flight-time", str(plan))
    assert seconds.returncode == 0
    assert seconds.stdout == f"{math.ceil(_replay_lib().flight_time_s(_plan()))}\n".encode()
    target = run("target", str(plan))
    assert target.returncode == 0 and target.stdout == b"sih\n"
    missing = run("merge", str(tmp_path / "none.params"))
    assert missing.returncode == 2 and b"none.params" in missing.stderr
    assert run("flight-time", str(a)).returncode == 2
    assert run("nonsense").returncode == 2


def test_attitude_target():
    from scipy.spatial.transform import Rotation

    lib = _replay_lib()
    assert lib.OFFBOARD_PRIME_S == 0.5
    message = lib.attitude_target(0.0, 0.0, 90.0, 0.6, 0.0)
    assert message["q"] == pytest.approx([0.707107, 0.0, 0.0, 0.707107], abs=1e-6)
    assert message["type_mask"] == 3
    assert (message["time_boot_ms"], message["body_roll_rate"], message["body_pitch_rate"]) == (
        0, 0.0, 0.0)
    assert message["thrust"] == 0.6
    x, y, z, w = Rotation.from_euler("ZYX", [30.0, -5.0, 10.0], degrees=True).as_quat()
    assert lib.attitude_target(10.0, -5.0, 30.0, 0.5, 0.0)["q"] == pytest.approx(
        [w, x, y, z], abs=1e-9)
    turning = lib.attitude_target(0.0, 0.0, 0.0, 0.5, 57.2958)
    assert turning["body_yaw_rate"] == pytest.approx(1.0, abs=1e-6)
    assert json.loads(json.dumps(turning)) == turning


def test_offboard_command():
    command = _replay_lib().offboard_command()
    assert (command["command"], command["param1"], command["param2"]) == (176, 1, 6)
    assert json.loads(json.dumps(command)) == command


def test_fly_py_parses():
    tree = ast.parse((GATE / "fly.py").read_text(encoding="utf-8"))
    patterns = next(node.value for node in ast.walk(tree)
                    if isinstance(node, ast.Assign)
                    and any(isinstance(t, ast.Name) and t.id == "PATTERNS" for t in node.targets))
    assert "replay" in {key.value for key in patterns.keys}
    # the replay sends its setpoints through mavlink_direct, never the Offboard plugin, which
    # re-sends its own last setpoint (without the yaw feed-forward)
    replay = {"reposition", "send_direct", "replay_segment", "track_mode", "track_acks",
              "fly_replay"}
    functions = {node.name: node for node in ast.walk(tree)
                 if isinstance(node, ast.AsyncFunctionDef | ast.FunctionDef)}
    assert replay <= set(functions)
    for name in replay:
        for node in ast.walk(functions[name]):
            assert not (isinstance(node, ast.Attribute) and node.attr == "offboard"), (
                name, ast.unparse(node))


def _fly_py(monkeypatch):
    """fly.py loaded by path with MAVSDK stubbed out (it is the container's, not this venv's)."""
    import types

    for name in ("mavsdk", "mavsdk.mavlink_direct", "mavsdk.mission", "mavsdk.offboard",
                 "mavsdk.telemetry"):
        module = types.ModuleType(name)
        module.__getattr__ = lambda attr: type(attr, (), {})
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location("fly", GATE / "fly.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_fly_py_model_pattern_step(monkeypatch, capsys):
    """--step sets the model pattern's vertical steps (Task 7's truth run, wider than 15 %):
    passed to the flight, 0.15 by default, refused outside (0, 0.5]."""
    fly = _fly_py(monkeypatch)
    flown = []

    async def fake_fly(address, pattern, plan=None, step=fly.MODEL_STEP):
        flown.append((pattern, step))

    monkeypatch.setattr(fly, "fly", fake_fly)
    assert fly.main(["fly.py", "--pattern", "model", "--step", "0.25"]) == 0
    assert fly.main(["fly.py", "--pattern", "model"]) == 0
    assert flown == [("model", 0.25), ("model", 0.15)]
    assert "steps of 25 %" in capsys.readouterr().out
    for bad in ("0", "-0.1", "0.6"):
        with pytest.raises(SystemExit) as exc:
            fly.main(["fly.py", "--pattern", "model", "--step", bad])
        assert exc.value.code == 2
    assert "--step" in capsys.readouterr().err


def test_fly_py_crash_pattern(monkeypatch, capsys):
    """--pattern crash forwards --failure to fly() and rejects unknown failure names."""
    fly = _fly_py(monkeypatch)
    flown = []

    async def fake_fly(address, pattern, plan=None, step=fly.MODEL_STEP, failure="motor"):
        flown.append((pattern, failure))

    monkeypatch.setattr(fly, "fly", fake_fly)
    assert fly.main(["fly.py", "--pattern", "crash", "--failure", "battery"]) == 0
    assert fly.main(["fly.py", "--pattern", "crash"]) == 0
    assert flown == [("crash", "battery"), ("crash", "motor")]
    assert "failure=battery" in capsys.readouterr().out
    with pytest.raises(SystemExit) as exc:
        fly.main(["fly.py", "--pattern", "crash", "--failure", "bogus"])
    assert exc.value.code == 2


@pytest.mark.skipif(shutil.which("sh") is None, reason="no sh on the PATH")
def test_run_sitl_syntax():
    result = subprocess.run(["sh", "-n", str(GATE / "run_sitl.sh")], capture_output=True,
                            text=True)
    assert result.returncode == 0, result.stderr


def _export_dir(root: Path, target: str, models: tuple[str, ...] = ()) -> Path:
    """An export folder as `spectra-flight export` writes it: manifest.json, vehicle.params and,
    for Gazebo, model/<name>/model.sdf."""
    root.mkdir(parents=True)
    (root / "manifest.json").write_text(json.dumps(
        {"format": "spectra-flight-export", "version": 2, "target": target}), encoding="utf-8")
    (root / "vehicle.params").write_text("CA_ROTOR_COUNT 4\n", encoding="utf-8")
    for name in models:
        (root / "model" / name).mkdir(parents=True)
        (root / "model" / name / "model.sdf").write_text("<sdf/>\n", encoding="utf-8")
    return root


def test_replay_lib_reads_an_exports_target(tmp_path):
    from spectra_flight.engine.export import EXPORT_FORMAT

    assert _replay_lib().EXPORT_FORMAT == EXPORT_FORMAT
    script = str(GATE / "replay_lib.py")

    def run(*args):
        return subprocess.run([sys.executable, script, *args], capture_output=True)

    gazebo = _export_dir(tmp_path / "gz", "gazebo", ("x500_fit",))
    target = run("export-target", str(gazebo))
    assert target.returncode == 0 and target.stdout == b"gazebo\n"
    model = run("export-model", str(gazebo))
    assert model.returncode == 0 and model.stdout == b"x500_fit\n"
    sih = _export_dir(tmp_path / "sih", "sih")
    assert run("export-target", str(sih)).stdout == b"sih\n"
    none = run("export-model", str(sih))  # no model/ folder
    assert none.returncode == 2 and b"model" in none.stderr
    two = _export_dir(tmp_path / "two", "gazebo", ("a", "b"))
    assert run("export-model", str(two)).returncode == 2
    missing = run("export-target", str(tmp_path / "nothing"))
    assert missing.returncode == 2 and b"manifest.json" in missing.stderr
    (tmp_path / "other").mkdir()
    (tmp_path / "other" / "manifest.json").write_text('{"format": "x", "target": "sih"}',
                                                      encoding="utf-8")
    assert run("export-target", str(tmp_path / "other")).returncode == 2


@pytest.mark.skipif(shutil.which("sh") is None, reason="no sh on the PATH")
def test_run_sitl_refuses_the_wrong_simulator(tmp_path):
    """Review Focus 5: an SIH plan or export under SIM=gz, or a Gazebo one under SIM=sih, exits
    2 naming both, before docker is called (here a stub that fails and leaves a mark)."""
    import os

    stub = tmp_path / "bin"
    stub.mkdir()
    mark = tmp_path / "docker-called"
    (stub / "docker").write_text(f'#!/bin/sh\necho "$@" >> "{mark.as_posix()}"\nexit 1\n',
                                 encoding="utf-8", newline="\n")
    (stub / "docker").chmod(0o755)
    env = dict(os.environ, PATH=str(stub) + os.pathsep + os.environ.get("PATH", ""),
               PYTHON=Path(sys.executable).as_posix(), SPECTRA_FLIGHT="false")
    for key in ("EXPORT", "PLAN", "FLY_ARGS", "VEHICLE", "SIM"):
        env.pop(key, None)
    sih_plan = tmp_path / "sih-plan"
    sih_plan.mkdir()
    (sih_plan / "plan.json").write_text(json.dumps(_plan()), encoding="utf-8")
    (sih_plan / "controller.params").write_text("MC_ROLLRATE_P 0.15\n", encoding="utf-8")
    gz_plan = tmp_path / "gz-plan"
    gz_plan.mkdir()
    (gz_plan / "plan.json").write_text(json.dumps(_plan(target="gazebo")), encoding="utf-8")
    (gz_plan / "controller.params").write_text("MC_ROLLRATE_P 0.15\n", encoding="utf-8")
    gz_export = _export_dir(tmp_path / "gz-export", "gazebo", ("x500_fit",))
    sih_export = _export_dir(tmp_path / "sih-export", "sih")
    params = (GATE / "params" / "stock.params").as_posix()
    cases = {
        "an SIH plan under gz": ({"SIM": "gz", "PLAN": sih_plan.as_posix()}, "sih"),
        "an SIH export under gz": ({"SIM": "gz", "EXPORT": sih_export.as_posix()}, "sih"),
        "a Gazebo export under sih": ({"SIM": "sih", "EXPORT": gz_export.as_posix()}, "gazebo"),
        "a Gazebo export by default": ({"EXPORT": gz_export.as_posix()}, "gazebo"),
        "a Gazebo plan under sih": ({"SIM": "sih", "PLAN": gz_plan.as_posix()}, "gazebo"),
    }
    for n, (what, (changes, theirs)) in enumerate(cases.items()):
        out = tmp_path / f"out{n}"
        result = subprocess.run(["sh", (GATE / "run_sitl.sh").as_posix(), params, out.as_posix()],
                                env=dict(env, **changes), capture_output=True, text=True)
        said = result.stdout + result.stderr
        assert result.returncode == 2, (what, said)
        simulator = changes.get("SIM", "sih")
        assert theirs in said and f"SIM={simulator}" in said, (what, said)
        assert not mark.exists(), (what, mark.read_text())
    unknown = subprocess.run(["sh", (GATE / "run_sitl.sh").as_posix(), params,
                              (tmp_path / "out-x").as_posix()],
                             env=dict(env, SIM="jmavsim"), capture_output=True, text=True)
    assert unknown.returncode == 2 and "jmavsim" in unknown.stdout + unknown.stderr
    assert not mark.exists()


def test_replay_lib_reads_a_plans_rotor_count(tmp_path):
    script = str(GATE / "replay_lib.py")

    def run(*args):
        return subprocess.run([sys.executable, script, *args], capture_output=True)

    params = tmp_path / "controller.params"
    params.write_text("# notes\nMC_ROLLRATE_P 0.15\nCA_ROTOR_COUNT 8\nCA_ROTOR0_PX 0.2\n",
                      encoding="utf-8")
    count = run("rotor-count", str(params))
    assert count.returncode == 0 and count.stdout == b"8\n"
    params.write_text("MC_ROLLRATE_P 0.15\n", encoding="utf-8")
    none = run("rotor-count", str(params))
    assert none.returncode == 2 and b"CA_ROTOR_COUNT" in none.stderr
    params.write_text("CA_ROTOR_COUNT 4.5\n", encoding="utf-8")
    assert run("rotor-count", str(params)).returncode == 2
    assert run("rotor-count", str(tmp_path / "none.params")).returncode == 2


@pytest.mark.skipif(shutil.which("sh") is None, reason="no sh on the PATH")
def test_run_sitl_refuses_a_gazebo_plan_the_x500_cannot_fly(tmp_path):
    """A Gazebo plan's allocation is the log's rotors in the log's order. Under SIM=gz with no
    EXPORT the stock x500 flies it, with its four motors: a plan whose CA_ROTOR_COUNT is not 4
    exits 2 naming the count and the x500, before docker is called (a stub that fails and
    leaves a mark). A plan of 4 rotors, or one flown on a Gazebo export, goes on to docker."""
    import os

    stub = tmp_path / "bin"
    stub.mkdir()
    mark = tmp_path / "docker-called"
    (stub / "docker").write_text(f'#!/bin/sh\necho "$@" >> "{mark.as_posix()}"\nexit 1\n',
                                 encoding="utf-8", newline="\n")
    (stub / "docker").chmod(0o755)
    env = dict(os.environ, PATH=str(stub) + os.pathsep + os.environ.get("PATH", ""),
               PYTHON=Path(sys.executable).as_posix(), SPECTRA_FLIGHT="false", SIM="gz")
    for key in ("EXPORT", "PLAN", "FLY_ARGS", "VEHICLE"):
        env.pop(key, None)
    params = (GATE / "params" / "stock.params").as_posix()

    def plan(name: str, rotors: int) -> Path:
        folder = tmp_path / name
        folder.mkdir()
        (folder / "plan.json").write_text(json.dumps(_plan(target="gazebo")), encoding="utf-8")
        (folder / "controller.params").write_text(
            f"# notes\nMC_ROLLRATE_P 0.15\nCA_ROTOR_COUNT {rotors}\n", encoding="utf-8")
        return folder

    def run(n: int, **changes) -> subprocess.CompletedProcess:
        out = tmp_path / f"out{n}"
        return subprocess.run(["sh", (GATE / "run_sitl.sh").as_posix(), params, out.as_posix()],
                              env=dict(env, **changes), capture_output=True, text=True)

    for n, rotors in enumerate((8, 6, 3)):
        result = run(n, PLAN=plan(f"plan{rotors}", rotors).as_posix())
        said = result.stdout + result.stderr
        assert result.returncode == 2, (rotors, said)
        assert f"{rotors} rotors" in said and "x500" in said, (rotors, said)
        assert not mark.exists(), (rotors, mark.read_text())
    quad = run(10, PLAN=plan("plan4", 4).as_posix())
    assert quad.returncode == 4, quad.stdout + quad.stderr  # docker's stub fails
    assert mark.exists()
    mark.unlink()
    gz_export = _export_dir(tmp_path / "gz-export", "gazebo", ("octo_fit",))
    exported = run(11, PLAN=(tmp_path / "plan8").as_posix(), EXPORT=gz_export.as_posix())
    assert exported.returncode == 4, exported.stdout + exported.stderr
    assert mark.exists()


# run_sitl.sh's rule for a parameter line (its awk, after "# ..." and a CR are dropped): a NAME
# of capitals, digits and _, and a VALUE that is a number. Stated once here; the script is the
# authority, and this test fails if the engine writes what it refuses.
_RUN_SITL_NAME = re.compile(r"^[A-Z][A-Z0-9_]*$")
_RUN_SITL_VALUE = re.compile(r"^[-+]?([0-9]+[.]?[0-9]*|[.][0-9]+)([eE][-+]?[0-9]+)?$")


def test_the_engine_and_the_gate_agree_on_the_plan_and_the_parameters(tmp_path):
    """The seam between spectra-flight and the gate, which cannot import it: a plan written by
    write_plan loads with replay_lib.load_plan, at the rate, format and version the engine
    writes, and setpoint gives the engine's samples; an SIH export's vehicle.params and a
    controller.params merge into lines run_sitl.sh accepts."""
    from dataclasses import replace as dc_replace

    from spectra_flight.engine import replay
    from spectra_flight.engine.export import ExportOptions
    from spectra_flight.engine.export.sih import export
    from spectra_flight.engine.pipeline import build_context
    from spectra_flight.engine.rotors import rotor_geometry
    from tests.engine.test_export_sih import _stock
    from tests.synth import quad_hover_log

    lib = _replay_lib()
    assert not hasattr(lib, "REPLAY_HZ")  # the rate is the plan's own
    assert lib.PLAN_FORMAT == replay.REPLAY_FORMAT
    assert lib.PLAN_VERSIONS == replay.READ_VERSIONS and replay.REPLAY_VERSION in lib.PLAN_VERSIONS
    assert lib.SAMPLE_KEYS == ("roll_deg", "pitch_deg", "yaw_deg", "thrust", "yaw_rate_deg_s")

    log = quad_hover_log()
    plan = replay.plan_replay(build_context(log), "flight.ulg", "ab" * 32, "sih")
    controller, notes = replay.controller_params(log.params, rotor_geometry(log.params, None),
                                                 "sih")
    replay.write_plan(dc_replace(plan, controller_notes=notes), controller, tmp_path / "plan")
    loaded = lib.load_plan(str(tmp_path / "plan" / replay.PLAN_FILE))
    assert loaded["target"] == "sih" and len(loaded["segments"]) == len(plan.segments)
    assert loaded["sample_hz"] == plan.sample_hz == 50.0
    for segment, theirs in zip(plan.segments, loaded["segments"], strict=True):
        assert lib.duration_s(theirs, loaded["sample_hz"]) == pytest.approx(
            len(segment.roll_deg) / replay.REPLAY_HZ)
        for k in (0, 1, len(segment.thrust) // 2, len(segment.thrust) - 1):
            t = (k + 0.5) / replay.REPLAY_HZ  # within the time sample k is held
            assert lib.setpoint(theirs, t, loaded["sample_hz"]) == (
                segment.roll_deg[k], segment.pitch_deg[k], segment.yaw_deg[k],
                segment.thrust[k], segment.yaw_rate_deg_s[k]), (segment.t0, k)

    # a version 1 plan loads with the defaults: 50 Hz, no yaw rate, above the fit's 3 m
    from tests.engine.test_replay import VERSION_1_PLAN

    old = tmp_path / "v1.json"
    old.write_text(VERSION_1_PLAN, encoding="utf-8")
    loaded = lib.load_plan(str(old))
    assert (loaded["sample_hz"], loaded["fit_min_height_m"]) == (50.0, 3.0)
    (segment,) = loaded["segments"]
    assert segment["yaw_rate_deg_s"] == [0.0] * 4 and segment["min_height_m"] == 3.0
    assert lib.setpoint(segment, 0.03, loaded["sample_hz"]) == (1.0, -1.0, 5.0, 0.5, 0.0)

    vehicle = export(_stock(), ExportOptions()).files["vehicle.params"]
    params = (tmp_path / "plan" / replay.PARAMS_FILE).read_text(encoding="utf-8")
    stock = (GATE / "params" / "stock.params").read_text(encoding="utf-8")
    merged = lib.merge_params(stock, vehicle, params)
    lines = merged.splitlines()
    assert lines and "CA_ROTOR0_PX" in merged and "SIH_T_MAX" in merged and "MC_YAWRATE_P" in merged
    for line in lines:
        name, value = line.split()
        assert _RUN_SITL_NAME.match(name) and _RUN_SITL_VALUE.match(value), line
