"""The SITL gate's scripts without Docker: the replay pattern's pure helpers
(`examples/sitl-gate/replay_lib.py`, loaded by path: `examples/` is not a package), and that
`fly.py` and `run_sitl.sh` parse."""

from __future__ import annotations

import ast
import importlib.util
import json
import math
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
            "thrust": [0.5 + 0.01 * k for k in range(n)]}


def _plan(**changes) -> dict:
    plan = {"format": "spectra-flight-replay", "version": 1, "log": "flight.ulg",
            "sha256": "0" * 64, "target": "sih", "segments": [_segment(), _segment(6)],
            "skipped": [], "notes": []}
    plan.update(changes)
    return plan


def test_setpoint_holds_the_last_sample():
    lib = _replay_lib()
    segment = _segment()
    assert lib.setpoint(segment, 0.0, 50.0) == (0.0, -0.0, 30.0, 0.5)
    assert lib.setpoint(segment, 0.039, 50.0) == (1.0, -1.0, 31.0, 0.51)
    assert lib.setpoint(segment, 5.0, 50.0) == (3.0, -3.0, 33.0, 0.53)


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
        "version": _plan(version=2),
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


def test_fly_py_parses():
    tree = ast.parse((GATE / "fly.py").read_text(encoding="utf-8"))
    patterns = next(node.value for node in ast.walk(tree)
                    if isinstance(node, ast.Assign)
                    and any(isinstance(t, ast.Name) and t.id == "PATTERNS" for t in node.targets))
    assert "replay" in {key.value for key in patterns.keys}


@pytest.mark.skipif(shutil.which("sh") is None, reason="no sh on the PATH")
def test_run_sitl_syntax():
    result = subprocess.run(["sh", "-n", str(GATE / "run_sitl.sh")], capture_output=True,
                            text=True)
    assert result.returncode == 0, result.stderr
