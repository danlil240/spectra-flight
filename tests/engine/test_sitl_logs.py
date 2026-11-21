"""The SITL gate of examples/sitl-gate on its own logs: its check file passes the stock flights
and stops the two bad parameter changes; the drag pattern's flights give SIH's drag back.

The logs come from `examples/sitl-gate/run_sitl.sh PARAM_FILE spike/sitl-logs/<run>` (PX4
v1.15.4 SIH, the scripted flight of fly.py): stock-1 to stock-3 with params/stock.params, and
bad_rate_gain and weak_position_gain with the files of those names; drag-kdv015 and
drag-kdv030 with `FLY_ARGS="--pattern drag"` and params/drag_kdv015.params and
params/drag_kdv030.params (drag-kdv015-first is an earlier flight with drag_kdv015.params, see
its test). Put them in SPECTRA_FLIGHT_SITL_LOGS (default spike/sitl-logs); the tests skip when
they are absent.
"""

from __future__ import annotations

import contextlib
import io
import json
import math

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


# --- run_sitl.sh's read-back of the parameters ------------------------------------------------
CHECK_PARAMS = REPO_ROOT / "examples" / "sitl-gate" / "check_params.py"
PARAMS = REPO_ROOT / "examples" / "sitl-gate" / "params"


def _check_params(params, log):
    import subprocess
    import sys

    done = subprocess.run([sys.executable, str(CHECK_PARAMS), str(params), str(log)],
                          capture_output=True, text=True, check=False)
    return done.returncode, done.stdout + done.stderr


@pytest.mark.parametrize(("run", "params"), [
    ("stock-1", "stock"), ("stock-2", "stock"), ("stock-3", "stock"),
    ("bad_rate_gain", "bad_rate_gain"), ("weak_position_gain", "weak_position_gain"),
    ("drag-kdv015", "drag_kdv015"), ("drag-kdv030", "drag_kdv030"),
    ("drag-kdv015-first", "drag_kdv015"),
])
def test_the_log_holds_the_parameters_it_was_flown_with(sitl_log, run, params):
    code, out = _check_params(PARAMS / f"{params}.params", sitl_log(run))
    assert code == 0, out


def test_a_log_flown_with_other_parameters_is_refused(sitl_log):
    code, out = _check_params(PARAMS / "weak_position_gain.params", sitl_log("stock-1"))
    assert code == 2
    assert "MPC_XY_P" in out and "0.32" in out and "0.95" in out


def test_a_parameter_the_log_does_not_have_is_refused(sitl_log, tmp_path):
    params = tmp_path / "typo.params"
    params.write_bytes(b"# a typo\r\nMPC_XY_PP 0.95\r\nMC_ROLLRATE_P 0.15\r\n")
    code, out = _check_params(params, sitl_log("stock-1"))
    assert code == 2 and "MPC_XY_PP" in out


def test_a_parameter_file_with_crlf_lines_still_matches(sitl_log, tmp_path):
    params = tmp_path / "crlf.params"
    params.write_bytes((PARAMS / "stock.params").read_bytes().replace(b"\r\n", b"\n")
                       .replace(b"\n", b"\r\n"))
    code, out = _check_params(params, sitl_log("stock-1"))
    assert code == 0, out


def test_a_value_that_is_not_a_number_is_refused(sitl_log, tmp_path):
    params = tmp_path / "bad.params"
    params.write_text("MPC_XY_P 0.95x\n", encoding="utf-8")
    code, out = _check_params(params, sitl_log("stock-1"))
    assert code == 2 and "0.95x" in out


# --- the drag pattern (fly.py --pattern drag) -------------------------------------------------
# SIH v1.15.4's drag is -SIH_KDV * v on the inertial velocity: no quadratic term and no wind.
# The fit's MCOEF is referred to sea level (a = -MCOEF * sqrt(rho / 1.225) * u), so SIH's
# SIH_KDV / SIH_MASS comes back as SIH_KDV / SIH_MASS / sqrt(mean rho / 1.225), and the body
# drag (BCOEF) is not resolved.
DRAG_RUNS = {"drag-kdv015": 0.15, "drag-kdv030": 0.30}  # run -> SIH_KDV of its file
RHO_SEA_LEVEL = 1.225


@pytest.fixture(scope="module")
def drag_run(sitl_log, tmp_path_factory):
    """run -> (exit code, results, drag findings by id, fit, the log's parameters, mean rho):
    the results as the CLI writes them, and the fit from prepare_samples and fit_drag on the
    loaded log, as the analyzer runs them (no measure holds the biases)."""
    from spectra_flight.engine import segments, vehicle
    from spectra_flight.engine.analyzers import drag, required_topics
    from spectra_flight.engine.analyzers.base import AnalysisContext
    from spectra_flight.engine.analyzers.drag.fit import fit_drag
    from spectra_flight.engine.analyzers.drag.samples import prepare_samples
    from spectra_flight.engine.reader import load_ulog

    done = {}

    def run(name):
        if name not in done:
            path = sitl_log(name)
            out = tmp_path_factory.mktemp(name)
            with contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["analyze", str(path), "--out", str(out), "--quiet"])
            results = json.loads((out / f"{path.stem}.results.json").read_text(encoding="utf-8"))
            findings = {f["id"]: f for f in results["findings"] if f["job"] == "drag"}
            topics = (required_topics([drag.ANALYZER]) | vehicle.REQUIRED_TOPICS
                      | segments.REQUIRED_TOPICS)
            log = load_ulog(path, topics)
            ctx = AnalysisContext(log, vehicle.detect_vehicle(log), segments.segment_flight(log))
            samples, reason = prepare_samples(ctx)
            assert samples is not None, reason
            rho = log.topics[("vehicle_air_data", 0)]["rho"]
            done[name] = (code, results, findings, fit_drag(samples), log.params,
                          float(rho[rho > 0].mean()))
        return done[name]

    return run


def _drag_measure(results, findings, name):
    """A drag measure; a failure names why the flight was not measured, when it was not."""
    why = findings.get("drag.not_measured", {}).get("detail", "")
    assert name in results["measures"], why
    return results["measures"][name]


@pytest.mark.parametrize("run", sorted(DRAG_RUNS))
def test_sih_drag_gives_mcoef_within_10_percent(drag_run, run):
    code, results, findings, fit, params, rho = drag_run(run)
    assert code in (0, 1)  # analysed; what the built-in checks say is not the point here
    assert params["SIH_KDV"] == pytest.approx(DRAG_RUNS[run])
    assert params["SIH_MASS"] == pytest.approx(1.0)
    expected = params["SIH_KDV"] / params["SIH_MASS"] / math.sqrt(rho / RHO_SEA_LEVEL)
    mcoef = _drag_measure(results, findings, "drag.mcoef")
    assert mcoef == pytest.approx(expected, rel=0.10)
    assert findings["drag.momentum"]["value"] == pytest.approx(mcoef)
    assert fit.mcoef == pytest.approx(mcoef, rel=1e-9)  # the fit below is the analyzer's


@pytest.mark.parametrize("run", sorted(DRAG_RUNS))
def test_sih_body_drag_is_not_resolved(drag_run, run):
    _, results, findings, fit, _, _ = drag_run(run)
    for axis in "xy":
        assert f"drag.body.{axis}" in findings, findings.get("drag.not_measured", {}).get("detail")
        body = findings[f"drag.body.{axis}"]
        assert body["value"] is None
        assert "not resolved" in body["detail"], body["detail"]
        assert f"drag.bcoef_{axis}" not in results["measures"]
    assert fit.resolved == {"k_x": False, "k_y": False}


@pytest.mark.parametrize("run", sorted(DRAG_RUNS))
def test_sih_has_no_wind_and_no_bias(drag_run, run):
    _, results, findings, fit, _, _ = drag_run(run)
    assert fit.wind_mode == "solved"
    assert _drag_measure(results, findings, "drag.wind_speed_ms") < 0.5
    assert fit.bias is not None
    assert abs(fit.bias[0]) < 0.1 and abs(fit.bias[1]) < 0.1


@pytest.mark.parametrize("run", sorted(DRAG_RUNS))
def test_sih_grade_is_a_or_b_with_a_proposal(drag_run, run):
    _, results, findings, _, _, _ = drag_run(run)
    assert "drag.not_measured" not in findings, findings["drag.not_measured"]["detail"]
    assert _drag_measure(results, findings, "drag.grade") >= 2
    assert findings["drag.fit"]["detail"].startswith(("Grade A", "Grade B"))
    assert "EKF2_MCOEF" in results["proposals"]


def test_the_first_kdv015_flight_is_not_measured(drag_run):
    """The first of two flights with drag_kdv015.params (kept as drag-kdv015-first; the
    acceptance above reads the second) is not measured: the speed-squared term along body y
    comes out "resolved", its 95 % interval just clear of 0, and so wide that the interval part
    of the grade is none. Its whole interval lies beyond PX4's largest EKF2_BCOEF_Y (200 kg/m²),
    and a fit with SIH's ground-truth velocity in place of the estimate does not resolve it: the
    term is the velocity estimate's error, not drag. MCOEF itself is within 10 %."""
    _, results, findings, fit, params, rho = drag_run("drag-kdv015-first")
    assert results["measures"]["drag.grade"] == 0
    assert "BCOEF_Y" in findings["drag.not_measured"]["detail"]
    assert fit.resolved == {"k_x": False, "k_y": True}
    assert 1.0 / fit.interval["k_y"][1] > 200.0
    expected = params["SIH_KDV"] / params["SIH_MASS"] / math.sqrt(rho / RHO_SEA_LEVEL)
    assert fit.mcoef == pytest.approx(expected, rel=0.10)


def test_the_gate_flight_gives_a_drag_result_or_not_measured(gate):
    """stock-2 (the gate's flight: a hover, a mission at 8 m/s, a slow offboard square): either
    graded or not measured, and analysed without an error."""
    code, results, _ = gate("stock-2")
    assert code == 0
    ids = {f["id"] for f in results["findings"] if f["job"] == "drag"}
    assert len(ids & {"drag.fit", "drag.not_measured"}) == 1, ids
    assert "drag.grade" in results["measures"]
