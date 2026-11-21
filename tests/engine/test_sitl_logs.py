"""The SITL gate of examples/sitl-gate on its own logs: its check file passes the stock flights
and stops the two bad parameter changes.

The logs come from `examples/sitl-gate/run_sitl.sh PARAM_FILE spike/sitl-logs/<run>` (PX4
v1.15.4 SIH, the scripted flight of fly.py): stock-1 to stock-3 with params/stock.params, and
bad_rate_gain and weak_position_gain with the files of those names. Put them in
SPECTRA_FLIGHT_SITL_LOGS (default spike/sitl-logs); the tests skip when they are absent.
"""

from __future__ import annotations

import contextlib
import io
import json

import pytest

from spectra_flight import cli
from tests.conftest import REPO_ROOT

pytestmark = pytest.mark.sitllog

CHECKS = REPO_ROOT / "examples" / "sitl-gate" / "checks.yaml"
STOCK = ("stock-1", "stock-2", "stock-3")
# (hover hold, mission tracking) in m to two decimals, from the runs that set the limits
VALUES = {
    "stock-1": (0.42, 0.97),
    "stock-2": (0.41, 1.02),
    "stock-3": (0.41, 0.97),
    "bad_rate_gain": (0.41, 0.96),
    "weak_position_gain": (0.84, 2.16),
}


@pytest.fixture(scope="module")
def gate(sitl_log, tmp_path_factory):
    """run -> (exit code, results, check rows by name), as run_sitl.sh's last step gives them."""
    done = {}

    def run(name):
        if name not in done:
            path = sitl_log(name)
            out = tmp_path_factory.mktemp(name)
            with contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["analyze", str(path), "--checks", str(CHECKS),
                                 "--out", str(out), "--quiet"])
            results = json.loads((out / f"{path.stem}.results.json").read_text(encoding="utf-8"))
            done[name] = (code, results, _rows(results))
        return done[name]

    return run


def _rows(results):
    """The rows of the example's own checks (the built-in ones are in the block too)."""
    names = {"Hover hold", "Mission tracking", "Roll rate overshoot", "Pitch rate overshoot",
             "Roll rate oscillation", "Pitch rate oscillation", "Every command answered"}
    return {r["name"]: r for r in results["checks"]["results"] if r["name"] in names}


def _failed(rows):
    return {name for name, r in rows.items() if r["outcome"] == "fail"}


@pytest.mark.parametrize("run", STOCK)
def test_the_stock_flights_pass(gate, run):
    code, _, rows = gate(run)
    assert code == 0
    assert len(rows) == 7
    assert _failed(rows) == set()
    assert rows["Hover hold"]["selected_s"] >= 15
    assert rows["Every command answered"]["value"] == 0


def test_tripled_rate_gains_fail_a_rate_check(gate):
    code, _, rows = gate("bad_rate_gain")
    assert code == 1
    assert _failed(rows) == {"Pitch rate overshoot"}
    assert round(rows["Pitch rate overshoot"]["value"], 2) == 0.34


def test_a_third_of_the_position_gain_fails_hover_hold_and_mission_tracking(gate):
    code, _, rows = gate("weak_position_gain")
    assert code == 1
    assert _failed(rows) == {"Hover hold", "Mission tracking"}


@pytest.mark.parametrize("run", sorted(VALUES))
def test_hover_hold_mission_tracking_and_offboard_rate(gate, run):
    _, results, rows = gate(run)
    hover, mission = VALUES[run]
    assert round(rows["Hover hold"]["value"], 2) == hover
    assert round(rows["Mission tracking"]["value"], 2) == mission
    # fly.py streams its setpoints through MAVSDK; the log holds them at 10 Hz
    assert round(results["measures"]["commands.offboard.rate_hz"], 2) == 10.0


def test_hover_selection_on_a_filtered_load(sitl_log):
    """speed_setpoint reads trajectory_setpoint.velocity, which the filtered load of the
    setpoint-response analyzer alone keeps: the stock hover is selected whole (0.2 m/s, as the
    check file says), not cut to the samples with a small position error."""
    from spectra_flight.engine import segments, vehicle
    from spectra_flight.engine.analyzers import required_topics
    from spectra_flight.engine.analyzers.base import AnalysisContext
    from spectra_flight.engine.analyzers.commands import response
    from spectra_flight.engine.check_selection import parse_when, selection_spans
    from spectra_flight.engine.reader import load_ulog

    topics = (required_topics([response.ANALYZER]) | vehicle.REQUIRED_TOPICS
              | segments.REQUIRED_TOPICS)
    log = load_ulog(sitl_log("stock-2"), topics)
    assert ("trajectory_setpoint", 0) in log.topics
    ctx = AnalysisContext(log, vehicle.detect_vehicle(log), segments.segment_flight(log))
    when = parse_when("mode == POSITION and speed_setpoint < 0.2")
    selected = sum(b - a for a, b in selection_spans(when, ctx, "sample"))
    whole = sum(b - a for a, b in selection_spans(parse_when("mode == POSITION"), ctx, "sample"))
    assert selected >= 15 and selected == pytest.approx(whole, abs=0.5)
