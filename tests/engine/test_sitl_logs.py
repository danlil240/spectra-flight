"""The SITL gate of examples/sitl-gate on its own logs: its check file passes the stock flights
and stops the two bad parameter changes; the drag pattern's flights give SIH's drag back; the
model pattern's flights are held to the vehicle model's acceptance against SIH's own physics.

The logs come from `examples/sitl-gate/run_sitl.sh PARAM_FILE spike/sitl-logs/<run>` (PX4
v1.15.4 SIH, the scripted flight of fly.py): stock-1 to stock-3 with params/stock.params, and
bad_rate_gain and weak_position_gain with the files of those names; drag-kdv015 and
drag-kdv030 with `FLY_ARGS="--pattern drag"` and params/drag_kdv015.params and
params/drag_kdv030.params, and drag-kdv015-first, an earlier flight with drag_kdv015.params;
model-stock and model-changed with `FLY_ARGS="--pattern model"`, params/stock.params and
params/model-changed.params (VEHICLE=vehicles/sih-stock.yaml and vehicles/sih-changed.yaml).
Put them in SPECTRA_FLIGHT_SITL_LOGS (default spike/sitl-logs); the tests skip when they are
absent.
"""

from __future__ import annotations

import contextlib
import io
import json
import math

import pytest

from spectra_flight import cli
from tests.conftest import REPO_ROOT, sitl_log_dir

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
# drag (BCOEF) is not resolved: either statistically, or beyond the largest EKF2_BCOEF (the
# velocity estimate's error can make a tiny speed-squared term come out, see the record).
# run -> SIH_KDV of its file; drag-kdv015-first and drag-kdv015 are two flights of one file
DRAG_RUNS = {"drag-kdv015-first": 0.15, "drag-kdv015": 0.15, "drag-kdv030": 0.30}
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
    from spectra_flight.engine.analyzers.drag.limits import body_resolved

    assert body_resolved(fit) == {"k_x": False, "k_y": False}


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


def test_the_gate_flight_gives_a_drag_result_or_not_measured(gate):
    """stock-2 (the gate's flight: a hover, a mission at 8 m/s, a slow offboard square, with
    SIH_KDV 1.0) is analysed without an error and not measured: the mission flies nose first,
    so body y was not flown (its airspeed p95 is 1.3 m/s, under grade C's 3 m/s). Before the
    speed was graded per body axis it graded none on a ±99 % BCOEF_X interval instead."""
    code, results, _ = gate("stock-2")
    assert code == 0
    found = {f["id"]: f for f in results["findings"] if f["job"] == "drag"}
    assert set(found) == {"drag.not_measured"}
    detail = found["drag.not_measured"]["detail"]
    assert "body y was not flown: the airspeed along it reached only 1.3 m/s" in detail
    assert results["measures"]["drag.grade"] == 0


# --- the model pattern (fly.py --pattern model) -----------------------------------------------
# PX4 v1.15.4 SIH's multicopter, from its own parameters (sih.cpp): thrust per motor
# SIH_T_MAX * u, roll and pitch moments SIH_L_ROLL * SIH_T_MAX and SIH_L_PITCH * SIH_T_MAX per
# unit command difference in the airframe's rotor order and signs, yaw SIH_Q_MAX per unit, a
# first-order motor lag SIH_T_TAU, drag -SIH_KDV * v, angular damping -SIH_KDW * w, inertia
# SIH_IXX/IYY/IZZ, mass SIH_MASS. With the vehicle file's rotor positions at +-SIH_L_ROLL,
# +-SIH_L_PITCH and torque_to_thrust_m = SIH_Q_MAX / SIH_T_MAX, the model's coefficients are
# sih_truth's. The numbers: docs/design/2026-11-22-vehicle-model-multicopter-
# record.md.
#
# SIH's step latency, in the model's convention: SIH applies the command logged at its step t_k
# from its next step on, which the model's lag already counts (the command held over the step).
# SIH's own equations replayed on the logged commands match its noise-free ground truth best
# with no delay beyond that (R² 0.9999 or more, the damping SIH_KDW / I to under 1 %;
# test_sih_step_latency_is_the_held_step). SIH's lag is a per-step Euler one,
# u += dt / SIH_T_TAU * (cmd - u), which is the model's exact held-step lag
# ub = e ub + (1 - e) x (fit.py) with e = 1 - dt / SIH_T_TAU, so its time constant in the model's
# convention is -dt / ln(1 - dt / SIH_T_TAU): 47.97 and 77.98 ms for 50 and 80 at dt = 4 ms,
# with no delay. dt is SIH's step, read from the log (actuator_motors is published every step).
SIH_STEP_LATENCY_S = 0.0
VEHICLES = REPO_ROOT / "examples" / "sitl-gate" / "vehicles"
# run -> (its parameter file, its vehicle file); stock-1 is the gate's flight (no doublets)
MODEL_RUNS = {"model-stock": ("stock", "sih-stock.yaml"),
              "model-changed": ("model-changed", "sih-changed.yaml")}
VEHICLE_OF = {"stock-1": "sih-stock.yaml", **{r: v for r, (_, v) in MODEL_RUNS.items()}}
# the spec's acceptance: the relative error allowed per coefficient
WITHIN = {"thrust_per_kg": 0.05, "eff_x": 0.05, "eff_y": 0.05, "eff_z": 0.05,
          "inertia_xx": 0.10, "inertia_yy": 0.10, "inertia_zz": 0.10,
          "damp_x": 0.30, "damp_y": 0.30, "damp_z": 0.30}
EFFECTIVENESS = ("thrust_per_kg", "eff_x", "eff_y", "eff_z")
INERTIA_AND_DAMPING = ("inertia_xx", "inertia_yy", "inertia_zz", "damp_x", "damp_y", "damp_z")
LAG_WITHIN_S = 0.010
INTERVAL_SLACK = 0.02  # the truth inside the interval or within 2 % of it
# R-8 and R-16 (the record): SIH's gyro noise (0.14, 0.07, 0.03 rad/s per sample) is fed back
# through PX4's rate loop into the motor commands, so the noise in the logged angular
# acceleration is correlated with the fit's torque regressor and least squares came out low on
# the effectiveness, the damping and the lag (22 of these cases were strict expected failures).
# The rotational axes are now fitted by instrumental variables on the rate setpoints, and every
# case passes at the spec's tolerances.
# stock-1, the gate's gentle flight with no doublets: what each part grades (analyze)
STOCK_1_GRADES = {"thrust_per_kg": "C", "lag_total": "B", "eff_x": "A", "eff_y": "A",
                  "eff_z": "B", "damp_x": "A", "damp_y": "A", "damp_z": "B"}
# Full-flight `analyze` (since commit 9794601) fits the entire 286.5 s flight including the
# 60 s quiet hover, keeping body z R^2 under 0.60 on both SIH model runs (~0.52 stock, ~0.53
# changed), so neither proposes MPC_THR_HOVER at full fit (fast 240 s fit reaches R^2 0.61 on
# model-changed).
HOVER_PROPOSED: set[str] = set()


def _cases(keys, runs=tuple(MODEL_RUNS)):
    return [(run, key) for run in runs for key in keys]


def sih_truth(params):
    """The model's coefficients for an SIH multicopter flown with these parameters (and
    "sih_step_s", SIH's step, from _sih_params)."""
    t_max, mass = params["SIH_T_MAX"], params["SIH_MASS"]
    ixx, iyy, izz = params["SIH_IXX"], params["SIH_IYY"], params["SIH_IZZ"]
    kdw = params["SIH_KDW"]
    return {
        "thrust_per_kg": t_max / mass,
        "eff_x": t_max / ixx,  # per metre of arm: the moment is SIH_L_ROLL * SIH_T_MAX * ...
        "eff_y": t_max / iyy,
        "eff_z": params["SIH_Q_MAX"] / izz,  # T_max kappa / I_zz, kappa = Q_MAX / T_MAX
        "inertia_xx": ixx, "inertia_yy": iyy, "inertia_zz": izz,
        "damp_x": kdw / ixx, "damp_y": kdw / iyy, "damp_z": kdw / izz,
        "mu_z": params["SIH_KDV"] / mass,
        "lag_total": sih_lag(params["SIH_T_TAU"], params["sih_step_s"]) + SIH_STEP_LATENCY_S,
    }


def sih_lag(tau, step):
    """SIH's per-step Euler lag (1 - step / tau per step) as the model's exact held-step lag's
    time constant."""
    return -step / math.log(1.0 - step / tau)


def _sih_params(log):
    """The log's parameters, with "sih_step_s": SIH's step, the median step of actuator_motors
    (which the log must hold)."""
    import numpy as np

    step = float(np.median(np.diff(log.topics[("actuator_motors", 0)]["timestamp"])))
    return {**log.params, "sih_step_s": step}


def _params(path):
    from spectra_flight.engine.reader import load_ulog

    return _sih_params(load_ulog(path, ["actuator_motors"]))


@pytest.fixture(scope="module")
def model_run(sitl_log, tmp_path_factory):
    """run -> (exit code, results, the results' model block, the log's parameters): `analyze`
    with the run's vehicle file, as run_sitl.sh's last step gives them."""
    done = {}

    def run(name):
        if name not in done:
            path = sitl_log(name)
            out = tmp_path_factory.mktemp(name)
            with contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["analyze", str(path), "--out", str(out), "--quiet",
                                 "--vehicle", str(VEHICLES / VEHICLE_OF[name])])
            results = json.loads((out / f"{path.stem}.results.json").read_text(encoding="utf-8"))
            done[name] = (code, results, results["model"], _params(path))
        return done[name]

    return run


def _value(block, key):
    entry = block[key]
    assert entry["value"] is not None, f"{key}: {entry['note']}"
    return entry["value"]


@pytest.mark.parametrize(("run", "params"), [(r, p) for r, (p, _) in MODEL_RUNS.items()])
def test_the_model_runs_hold_their_parameters(sitl_log, run, params):
    code, out = _check_params(PARAMS / f"{params}.params", sitl_log(run))
    assert code == 0, out


@pytest.mark.parametrize("run", sorted(MODEL_RUNS))
def test_the_vehicle_files_are_sih_s_physics(sitl_log, run):
    """The vehicle file's mass, arms (the airframe's rotor order and signs, at SIH's arm) and
    torque per thrust are the log's own SIH_* values."""
    from spectra_flight.engine.rotors import rotor_geometry
    from spectra_flight.engine.vehicle_file import load_vehicle_file

    params = _params(sitl_log(run))
    data = load_vehicle_file(VEHICLES / VEHICLE_OF[run])
    assert data.mass_kg == pytest.approx(params["SIH_MASS"])
    assert data.torque_to_thrust_m == pytest.approx(params["SIH_Q_MAX"] / params["SIH_T_MAX"],
                                                    rel=1e-5)
    allocation = rotor_geometry(params, None)  # CA_ROTORn_PX/PY, at +-1 m
    for (x, y), px, py in zip(data.rotor_positions_m, allocation.x, allocation.y, strict=True):
        assert x == pytest.approx(params["SIH_L_PITCH"] * px)
        assert y == pytest.approx(params["SIH_L_ROLL"] * py)


@pytest.mark.parametrize(("run", "key"), _cases(EFFECTIVENESS))
def test_sih_thrust_and_effectiveness_within_5_percent(model_run, run, key):
    """Thrust per kg and the roll, pitch and yaw effectiveness within 5 % of SIH's, with the
    truth inside the interval or within 2 % of it."""
    _, _, block, params = model_run(run)
    truth = sih_truth(params)[key]
    assert _value(block, key) == pytest.approx(truth, rel=WITHIN[key])
    lo, hi = block[key]["interval"]
    assert max(lo - truth, truth - hi, 0.0) <= INTERVAL_SLACK * truth, (truth, lo, hi)


@pytest.mark.parametrize(("run", "key"), _cases(INERTIA_AND_DAMPING))
def test_sih_inertia_within_10_percent_and_damping_within_30(model_run, run, key):
    _, _, block, params = model_run(run)
    assert _value(block, key) == pytest.approx(sih_truth(params)[key], rel=WITHIN[key])


@pytest.mark.parametrize(("run", "key"), _cases(["lag_total"]))
def test_sih_lag_plus_delay_is_sih_s_lag(model_run, run, key):
    """The delay plus lag within 10 ms of SIH's lag in the model's convention, sih_lag."""
    _, results, block, params = model_run(run)
    lag = _value(block, key)
    assert results["measures"]["model.lag_total_s"] == pytest.approx(lag)
    assert abs(lag - sih_truth(params)[key]) <= LAG_WITHIN_S


@pytest.mark.parametrize("run", sorted(MODEL_RUNS))
def test_sih_thrust_curve_is_held_and_the_voltage_ignored(model_run, run):
    """The spec's "a within 0.05 of 0" is NOT tested by these flights: their +-15 % thrust steps
    span about 0.8 of the summed command against the 1.6 needed, so a is held at the flown
    THR_MDL_FAC (0), not fitted; this pins that it is held, and says why. c held, or 0 inside
    its interval (SIH's thrust ignores the voltage)."""
    _, _, block, params = model_run(run)
    assert params["THR_MDL_FAC"] == 0.0
    a, c = block["a"], block["c"]
    assert a["source"] == "held", a  # the model file writes it as source log_parameter
    assert a["value"] == 0.0 and a["grade"] == "none", a
    assert "held at the autopilot's value (THR_MDL_FAC 0)" in a["note"], a
    if c["source"] != "held":
        lo, hi = c["interval"] or (c["value"], c["value"])
        assert lo <= 0.0 <= hi, c


@pytest.mark.parametrize("key", list(WITHIN))
def test_the_changed_run_moves_with_its_parameters(model_run, key):
    """Each coefficient of the changed run over the stock run's is SIH's ratio, within the
    coefficient's tolerance: the fit follows the physics, it does not stay at stock."""
    _, _, stock, p_stock = model_run("model-stock")
    _, _, changed, p_changed = model_run("model-changed")
    expected = sih_truth(p_changed)[key] / sih_truth(p_stock)[key]
    got = _value(changed, key) / _value(stock, key)
    assert got == pytest.approx(expected, rel=WITHIN[key]), (got, expected)


def test_the_changed_run_moves_the_lag(model_run):
    _, _, stock, p_stock = model_run("model-stock")
    _, _, changed, p_changed = model_run("model-changed")
    expected = sih_truth(p_changed)["lag_total"] - sih_truth(p_stock)["lag_total"]
    got = _value(changed, "lag_total") - _value(stock, "lag_total")
    assert abs(got - expected) <= LAG_WITHIN_S, (got, expected)


@pytest.mark.parametrize("run", sorted(MODEL_RUNS))
def test_sih_hover_command_and_check(model_run, run):
    """The model's hover command is SIH's, g / (4 SIH_T_MAX / SIH_MASS), within 1 % (THR_MDL_FAC
    0: the thrust demand is the command), and PX4's hover estimate agrees within 10 % (info).
    With full-flight analyze, body z R² stays under 0.60 on both SIH runs (from SIH's
    accelerometer noise logged at 20 Hz plus the quiet hover portion): MPC_THR_HOVER is not
    proposed, and the note says so."""
    from spectra_flight.engine.analyzers.model.grade import G

    _, results, block, params = model_run(run)
    hover = G / (4 * sih_truth(params)["thrust_per_kg"])
    assert results["measures"]["model.hover_command"] == pytest.approx(hover, rel=0.01)
    check = {f["id"]: f for f in results["findings"]}["model.hover_check"]
    assert check["level"] == "info", check["detail"]
    assert abs(results["measures"]["model.hover_error_pct"]) < 10.0
    if run in HOVER_PROPOSED:
        assert block["thrust_per_kg"]["grade"] == "B"
        assert results["proposals"]["MPC_THR_HOVER"] == pytest.approx(hover, abs=0.01)
        return
    assert block["thrust_per_kg"]["grade"] == "C"
    assert "MPC_THR_HOVER" not in results["proposals"]
    assert any("MPC_THR_HOVER not proposed" in n and "graded C" in n
               for n in results["proposal_notes"])


def test_stock_1_gives_the_thrust_and_grades_the_rest(model_run):
    """stock-1, the gate's gentle flight (no doublets), with the stock vehicle file: thrust per
    kg within 5 %; the rotational parts grade what that flight supports (pinned)."""
    _, _, block, params = model_run("stock-1")
    truth = sih_truth(params)
    assert _value(block, "thrust_per_kg") == pytest.approx(truth["thrust_per_kg"], rel=0.05)
    assert {key: block[key]["grade"] for key in STOCK_1_GRADES} == STOCK_1_GRADES


@pytest.fixture(scope="module")
def stock_model_file(sitl_log, tmp_path_factory):
    """spectra-flight model on the stock run alone: (exit code, the model file, the truth)."""
    from spectra_flight.engine.model_file import read_model_file

    path = sitl_log("model-stock")
    out = tmp_path_factory.mktemp("model-file") / "sih-stock.model.yaml"
    with contextlib.redirect_stdout(io.StringIO()):
        code = cli.main(["model", str(path), "--vehicle", str(VEHICLES / "sih-stock.yaml"),
                         "--out", str(out), "--quiet"])
    return code, read_model_file(out), sih_truth(_params(path))


@pytest.mark.parametrize("key", list(WITHIN))
def test_the_model_command_on_the_stock_run(stock_model_file, key):
    """The model file from all the samples at the full fit rate: each value within the same
    tolerance as `analyze`'s (the intervals: the next test)."""
    code, model, truth = stock_model_file
    assert code == 0
    coefficient = model.coefficients[key]
    assert coefficient.value is not None, coefficient.note
    assert coefficient.value == pytest.approx(truth[key], rel=WITHIN[key])


@pytest.mark.parametrize("key", EFFECTIVENESS)
def test_the_model_command_intervals_on_the_stock_run(stock_model_file, key):
    """The thrust's and the effectiveness' truth inside the model file's interval or within 2 %
    of it."""
    _, model, truth = stock_model_file
    lo, hi = model.coefficients[key].interval
    assert max(lo - truth[key], truth[key] - hi, 0.0) <= INTERVAL_SLACK * truth[key], (lo, hi)


def test_the_model_command_lag_and_held_curve_on_the_stock_run(stock_model_file):
    _, model, truth = stock_model_file
    assert abs(model.coefficients["lag_total"].value - truth["lag_total"]) <= LAG_WITHIN_S
    a = model.coefficients["a"]
    assert a.source == "log_parameter" and a.value == 0.0, a  # held, not fitted


def _sih_replay(log, latency_s, band_hz=8.0):
    """SIH's own rotational equations (sih.cpp: an Euler lag per step on the command it reads,
    its moments, damping and inertia, Euler integration) driven by actuator_motors, the command
    logged at t_k first acting at SIH's step t_k + dt and shifted `latency_s` beyond that,
    against the ground-truth body rate's change over each logged interval (noise-free), both
    band-limited at band_hz. Per axis: (R², the damping a least squares gives with the moments
    held at SIH's)."""
    import numpy as np
    from scipy.signal import butter, sosfiltfilt

    p = log.params
    t_max, arm, q_max, tau = p["SIH_T_MAX"], p["SIH_L_ROLL"], p["SIH_Q_MAX"], p["SIH_T_TAU"]
    inertia = np.array([p["SIH_IXX"], p["SIH_IYY"], p["SIH_IZZ"]])
    motors = log.topics[("actuator_motors", 0)]
    tm = motors["timestamp"]
    u = np.clip(np.nan_to_num(np.stack([motors[f"control[{i}]"] for i in range(4)], axis=1)),
                0.0, 1.0)
    truth = log.topics[("vehicle_angular_velocity_groundtruth", 0)]
    tg = truth["timestamp"]
    w = np.stack([truth[f"xyz[{i}]"] for i in range(3)], axis=1)
    dt = float(np.median(np.diff(tm)))  # SIH's step: actuator_motors is published every step
    flying = tm[u.sum(axis=1) > 1.2]
    t0, t1 = flying[0] + 10.0, flying[-1] - 10.0
    steps = t0 + dt * np.arange(int((t1 - t0) / dt))
    inside = (tg > steps[0] + 1.0) & (tg < steps[-1] - 1.0)
    tg, w = tg[inside], w[inside]
    cmd = np.stack([np.interp(steps - dt - latency_s, tm, u[:, i]) for i in range(4)], axis=1)
    ub = np.empty_like(cmd)
    ub[0] = cmd[0]
    for k in range(1, len(steps)):
        ub[k] = ub[k - 1] + dt / tau * (cmd[k] - ub[k - 1])
    moment = np.stack([arm * t_max * (-ub[:, 0] + ub[:, 1] + ub[:, 2] - ub[:, 3]),
                       arm * t_max * (ub[:, 0] - ub[:, 1] + ub[:, 2] - ub[:, 3]),
                       q_max * (ub[:, 0] + ub[:, 1] - ub[:, 2] - ub[:, 3])], axis=1) / inertia
    applied = np.concatenate([np.zeros((1, 3)), np.cumsum(moment * dt, axis=0)])
    k = np.round((tg - steps[0]) / dt).astype(int) + 1
    driven = np.diff(applied[k], axis=0)  # the moments' share of each logged change
    span = np.diff(tg)[:, None]
    w_mid = 0.5 * (w[1:] + w[:-1])
    change = np.diff(w, axis=0) + np.cross(w_mid, inertia * w_mid) / inertia * span
    sos = butter(2, band_hz, fs=1.0 / float(np.median(np.diff(tg))), output="sos")
    y, x, d = (sosfiltfilt(sos, v, axis=0) for v in (change - driven, driven, w_mid * span))
    out = []
    for i in range(3):
        damping = -float(d[:, i] @ y[:, i] / (d[:, i] @ d[:, i]))
        residual = y[:, i] + damping * d[:, i]
        out.append((1.0 - residual.var() / (x[:, i] + y[:, i]).var(), damping))
    return out


@pytest.mark.parametrize("run", sorted(MODEL_RUNS))
def test_sih_step_latency_is_the_held_step(sitl_log, run):
    """The evidence for SIH_STEP_LATENCY_S: SIH's own equations on the logged commands explain
    its ground truth best with no delay beyond the step each command is held over, and then
    give SIH_KDW / I as the damping; 2 ms either way does worse."""
    from spectra_flight.engine.reader import load_ulog

    log = load_ulog(sitl_log(run), ["actuator_motors", "vehicle_angular_velocity_groundtruth"])
    truth = sih_truth(_sih_params(log))
    at = {lat: _sih_replay(log, lat) for lat in (-0.002, SIH_STEP_LATENCY_S, 0.002)}
    for i, axis in enumerate("xyz"):
        r2, damping = at[SIH_STEP_LATENCY_S][i]
        assert r2 > 0.9999, (axis, r2)
        assert damping == pytest.approx(truth[f"damp_{axis}"], rel=0.01), axis
        assert r2 > max(at[-0.002][i][0], at[0.002][i][0]), axis


@pytest.fixture(scope="module")
def truth_swaps(sitl_log):
    """run -> (the model samples, their rotor geometry, the parameters, the ground-truth body
    rates and their derivative on the samples' times): for fitting the same samples with the
    logged signals swapped for SIH's noise-free ground truth."""
    import numpy as np

    from spectra_flight.engine import pipeline, segments, vehicle
    from spectra_flight.engine.analyzers import model as model_job
    from spectra_flight.engine.analyzers import required_topics
    from spectra_flight.engine.analyzers.model.samples import model_samples
    from spectra_flight.engine.rotors import rotor_geometry
    from spectra_flight.engine.vehicle_file import load_vehicle_file

    done = {}

    def get(run):
        if run not in done:
            data = load_vehicle_file(VEHICLES / VEHICLE_OF[run])
            topics = (required_topics([model_job.ANALYZER]) | vehicle.REQUIRED_TOPICS
                      | segments.REQUIRED_TOPICS | {"vehicle_angular_velocity_groundtruth"})
            log = pipeline.load_ulog(sitl_log(run), topics)
            s = model_samples(pipeline.build_context(log, data))
            gt = log.topics[("vehicle_angular_velocity_groundtruth", 0)]
            tg = gt["timestamp"]
            wg = np.stack([gt[f"xyz[{i}]"] for i in range(3)], axis=1)
            mid = 0.5 * (tg[1:] + tg[:-1])
            rate = np.diff(wg, axis=0) / np.diff(tg)[:, None]
            w = np.stack([np.interp(s.t, tg, wg[:, i]) for i in range(3)], axis=1)
            wdot = np.stack([np.interp(s.t, mid, rate[:, i]) for i in range(3)], axis=1)
            done[run] = (s, rotor_geometry(log.params, data), _sih_params(log), w, wdot)
        return done[run]

    return get


# R-8's evidence, and the baseline a closed-loop fix starts from: the same samples refitted with
# the logged body rates and/or angular acceleration swapped for SIH's ground truth (its
# differences over each logged interval: no derivative filter to match).
#   swap -> (which signals are ground truth, relative tolerance on the effectiveness, on the
#   damping, on the delay plus lag in s); None: the bias stays (checked below instead)
TRUTH_SWAPS = {
    "rates and derivative": (("w", "wdot"), 0.02, 0.03, 0.005),
    "derivative only": (("wdot",), 0.04, 0.03, 0.005),
    "rates only": (("w",), None, None, None),
}


@pytest.mark.parametrize("swap", list(TRUTH_SWAPS))
@pytest.mark.parametrize("run", sorted(MODEL_RUNS))
def test_sih_ground_truth_swaps(truth_swaps, run, swap, monkeypatch):
    """Least squares (the fit before instruments, R-8's evidence). With the ground-truth
    derivative (whatever the rates) the fit is within the acceptance and tighter: so the model
    and the code are right for SIH, and the bias is the gyro noise in the logged angular
    acceleration. With ground-truth rates but the logged derivative the bias stays (pitch
    effectiveness over 8 % low, roll damping under 70 % of SIH's): the noise that biases the fit
    is in the measured acceleration, correlated with the regressor (fed back)."""
    import dataclasses

    from spectra_flight.engine.analyzers.model import fit as fit_module
    from spectra_flight.engine.analyzers.model.fit import fit_model

    monkeypatch.setattr(fit_module, "INSTRUMENTS", False)
    s, geometry, params, w, wdot = truth_swaps(run)
    swapped, eff_tol, damp_tol, lag_tol = TRUTH_SWAPS[swap]
    changes = {}
    if "w" in swapped:
        changes["w"] = w
    if "wdot" in swapped:
        changes.update(wdot=wdot, dgyro_cutoff_hz=None)
    # SIH has no moment from the air velocity; the full fit finds that from its resamples
    # (test_sih_has_no_speed_stability), which this one does without
    fit = fit_model([(dataclasses.replace(s, v_xy=None, **changes), geometry)], bootstrap=0)
    truth = sih_truth(params)
    assert fit.values["thrust_per_kg"] == pytest.approx(truth["thrust_per_kg"], rel=0.01)
    if eff_tol is None:
        assert fit.values["eff_y"] < 0.92 * truth["eff_y"], fit.values["eff_y"]
        assert fit.values["damp_x"] < 0.7 * truth["damp_x"], fit.values["damp_x"]
        return
    for key in ("eff_x", "eff_y", "eff_z"):
        assert fit.values[key] == pytest.approx(truth[key], rel=eff_tol), key
    for key in ("damp_x", "damp_y", "damp_z"):
        assert fit.values[key] == pytest.approx(truth[key], rel=damp_tol), key
    assert abs(fit.values["lag_total"] - truth["lag_total"]) <= lag_tol
    assert min(fit.r2[ch] for ch in ("x", "y", "yaw")) > 0.99


@pytest.mark.parametrize("run", sorted(MODEL_RUNS))
def test_sih_has_no_speed_stability(truth_swaps, run):
    """The simulator's truth is 0, and the fit leaves the term out."""
    from spectra_flight.engine.analyzers.model.fit import fit_model

    s, geometry, *_ = truth_swaps(run)
    fit = fit_model([(s, geometry)])
    for key in ("speed_x", "speed_y"):
        assert key in fit.held and fit.values[key] == 0.0, (fit.values[key], fit.held)


# R-16 (the record): instrumental variables on the logged rate setpoints, on the logged rates
# and angular acceleration, agree with least squares on SIH's ground truth (R-8's "rates and
# derivative" swap), where least squares on the logged signals does not; and the instruments
# must start past the band's window (IV_DELAYS_S), or the setpoint's own noise biases the damping.
@pytest.mark.parametrize("run", sorted(MODEL_RUNS))
def test_sih_instruments_agree_with_the_ground_truth(truth_swaps, run, monkeypatch):
    import dataclasses

    from spectra_flight.engine.analyzers.model import fit as fit_module
    from spectra_flight.engine.analyzers.model.fit import fit_model

    s, geometry, params, w, wdot = truth_swaps(run)
    truth = sih_truth(params)
    iv = fit_model([(s, geometry)], bootstrap=0)
    assert iv.method == {"x": "instruments", "y": "instruments", "yaw": "instruments"}
    assert min(iv.first_stage_f.values()) > 100.0
    monkeypatch.setattr(fit_module, "INSTRUMENTS", False)
    plain = fit_model([(s, geometry)], bootstrap=0)
    ground = fit_model([(dataclasses.replace(s, w=w, wdot=wdot, dgyro_cutoff_hz=None),
                         geometry)], bootstrap=0)
    for key, within in (("eff_x", 0.04), ("eff_y", 0.04), ("eff_z", 0.04),
                        ("damp_x", 0.10), ("damp_y", 0.10), ("damp_z", 0.10)):
        assert abs(iv.values[key] - ground.values[key]) <= within * truth[key], key
        assert iv.values[key] == pytest.approx(truth[key], rel=WITHIN[key]), key
    assert abs(iv.values["lag_total"] - ground.values["lag_total"]) <= 0.006
    assert plain.values["eff_y"] < 0.92 * truth["eff_y"]  # least squares on the same samples


def test_sih_instruments_without_the_delay_bias_the_damping(truth_swaps, monkeypatch):
    """The changed run with the setpoint at 0, 50 and 100 ms: its damping comes out 30 to 36 %
    low (fly.py's hold loop computes the setpoint from the noisy attitude estimate, so the
    setpoint near the sample carries the noise); from 100 ms on (IV_DELAYS_S) it is within 5 %
    (test_sih_instruments_agree_with_the_ground_truth)."""
    from spectra_flight.engine.analyzers.model import fit as fit_module
    from spectra_flight.engine.analyzers.model.fit import fit_model

    s, geometry, params, _, _ = truth_swaps("model-changed")
    truth = sih_truth(params)
    monkeypatch.setattr(fit_module, "IV_DELAYS_S", (0.0, 0.05, 0.1))
    early = fit_model([(s, geometry)], bootstrap=0)
    for axis in "xyz":
        assert early.values[f"damp_{axis}"] < 0.8 * truth[f"damp_{axis}"], axis


# --- validation on SIH (docs/design/2026-11-25-validation-export-multicopter-record.md) --------
#
# The model of the vehicle that flew (model-stock) and of the changed vehicle (model-changed),
# each fitted with a hold-out, scored with `spectra-flight validate` on its own hold-out and on
# the five gate flights of the stock vehicle (each with the stock vehicle file: the vehicle file
# is the flight's). model-stock is fitted with --holdout-every 5, not 4: at 4 the bootstrap of
# its delay reaches the search's edge and the lag comes out not determined (the record's R-10),
# and a model with no lag gives a floor of the missing lag, not of the method.
# model -> (its run, its vehicle file, --holdout-every)
SIH_MODELS = {"stock": ("model-stock", "sih-stock.yaml", "5"),
              "changed": ("model-changed", "sih-changed.yaml", "4")}
GATE_FLIGHTS = ("stock-1", "stock-2", "stock-3", "bad_rate_gain", "weak_position_gain")
VALIDATED = ("roll", "pitch", "yaw", "thrust")
GRADE_ORDER = ("A", "B", "C", "none")
# the stock model on the gate flights, over all windows, under the record's R-11 and R-12 (its
# table: roll 0.145 to 0.151, B; pitch 0.085 to 0.106; yaw 0.041 to 0.060, A; the tripled rate
# gains' roll and pitch 0.262 and 0.259, C; the thrust bias +1.50 to +2.34 %, B over 2 % on
# stock-1 and stock-2: the model's mu_z is 0.871 against SIH's 1.0). stock-1's +2.03 % and
# stock-3's +1.95 % sit on the 2 % limit: pinned by value (STOCK_THRUST_ON_THE_LINE), not grade
STOCK_ON_GATE = {
    "stock-1": {"roll": "B", "pitch": "A", "yaw": "A"},
    "stock-2": {"roll": "B", "pitch": "A", "yaw": "A", "thrust": "B"},
    "stock-3": {"roll": "B", "pitch": "A", "yaw": "A"},
    "bad_rate_gain": {"roll": "C", "pitch": "C", "yaw": "A", "thrust": "A"},
    "weak_position_gain": {"roll": "B", "pitch": "B", "yaw": "A", "thrust": "A"},
}
# each model's own hold-out (the stock model's roll is pinned by its value: R-13)
HOLDOUT_GRADES = {"stock": {"pitch": "A", "yaw": "A", "thrust": "A"},
                  "changed": {"roll": "C", "pitch": "A", "yaw": "A", "thrust": "B"}}
# the changed model's one all-window axis on the C limit (0.3): stock-1's roll, 0.2998
ON_THE_LINE = {("stock-1", "roll"): (0.295, 0.305)}
STOCK_THRUST_BIAS_PCT = (1.0, 3.0)
STOCK_THRUST_ON_THE_LINE = {"stock-1": (1.98, 2.08), "stock-3": (1.90, 2.00)}
CHANGED_THRUST_BIAS_PCT = (40.0, 50.0)  # measured +43.8 to +45.4 %: 7 N against 5 N per rotor


@pytest.fixture(scope="module")
def sih_validation(sitl_log, tmp_path_factory):
    """(model, run) -> the validation file of that model on that log alone; .model_file(model)
    -> the model file's path. The model files are fitted here, in a temporary folder."""
    out = tmp_path_factory.mktemp("validation")
    done = {}

    def model_file(name):
        key = f"model:{name}"
        if key not in done:
            run, vehicle, every = SIH_MODELS[name]
            path = out / f"{name}.model.yaml"
            with contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["model", str(sitl_log(run)), "--vehicle", str(VEHICLES / vehicle),
                                 "--holdout-every", every, "--out", str(path), "--quiet"])
            assert code == 0
            done[key] = path
        return done[key]

    def get(name, run):
        if (name, run) not in done:
            vehicle = SIH_MODELS[name][1] if run == SIH_MODELS[name][0] else "sih-stock.yaml"
            path = out / f"{name}__{run}.json"
            with contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["validate", str(model_file(name)), str(sitl_log(run)),
                                 "--vehicle", str(VEHICLES / vehicle), "--out", str(path),
                                 "--quiet"])
            assert code == 0
            done[(name, run)] = json.loads(path.read_text(encoding="utf-8"))
        return done[(name, run)]

    get.model_file = model_file
    return get


def _graded(score):
    return score["windows"] >= 10 and not score["note"].startswith(
        ("not excited", "too few windows", "not scored"))


def _sets(report):
    """(set name, axis -> score): all windows, then each regime."""
    return [("all", report["axes"]), *report["regimes"].items()]


@pytest.mark.parametrize("name", sorted(SIH_MODELS))
def test_the_model_validates_on_its_holdout(sih_validation, name):
    """Each model on its own run's hold-out spans: every scored axis C or better, as pinned,
    except the stock model's roll. Its hold-out spans hold little roll (the rate's RMS about its
    window start 0.082 rad/s against SIH's roll gyro noise of 0.033 rad/s through the fit's
    band), so the right model's level 2 error is the noise's, 0.442 (0.053 with SIH's
    noise-free rates in its place): a limit of the method the record states (R-13), not hidden
    by a threshold."""
    from spectra_flight.engine.model_file import read_model_file

    lag = read_model_file(sih_validation.model_file(name)).coefficients["lag_total"]
    assert lag.value is not None, lag.note  # the floors rest on a model with its lag (R-10)
    report = sih_validation(name, SIH_MODELS[name][0])
    assert report["logs"][0]["scope"] == "holdout" and report["scope"] == "holdout"
    for axis in VALIDATED:
        score = report["axes"][axis]
        assert score["windows"] >= 97, (axis, score)
        if name == "stock" and axis == "roll":
            assert score["grade"] == "none" and 0.35 < score["error"] < 0.55, score
            continue
        assert _graded(score), (axis, score)
        assert score["grade"] == HOLDOUT_GRADES[name][axis], (axis, score)


@pytest.mark.parametrize("run", GATE_FLIGHTS)
def test_the_stock_model_validates_on_the_stock_flights(sih_validation, run):
    """The model of the vehicle that flew, on a flight it never saw: the grades of the record's
    table (R-11, R-12), and the thrust bias in its band (positive: the model's mu_z is 13 % under
    SIH's, so it predicts too little drag in fast windows)."""
    report = sih_validation("stock", run)
    assert report["logs"][0]["scope"] == "new_flight"
    pinned = STOCK_ON_GATE[run]
    assert {axis: report["axes"][axis]["grade"] for axis in pinned} == pinned
    low, high = STOCK_THRUST_ON_THE_LINE.get(run, STOCK_THRUST_BIAS_PCT)
    assert low < report["axes"]["thrust"]["bias_pct"] < high, report["axes"]["thrust"]
    assert report["axes"]["drag"]["note"] == "not scored: the model has no drag"


@pytest.mark.parametrize("run", GATE_FLIGHTS)
def test_the_changed_model_does_not_validate_on_the_stock_flights(sih_validation, run):
    """The changed vehicle's model on the stock flights: the thrust graded none (+44 %), and
    roll, pitch and yaw none over all windows but stock-1's roll, which sits on the C limit and
    is pinned by its value. In every set where both models are graded the
    changed one's error is the larger, and a grade lower wherever the stock model has a grade to
    lose; where the stock model already grades none (roll climbing or descending, roll and pitch
    hovering on the tripled rate gains) the two overlap: the record's R-11. In some regimes the
    changed model still gets a grade (C): the record's "Where the changed model still gets a
    grade"."""
    stock, wrong = sih_validation("stock", run), sih_validation("changed", run)
    thrust = wrong["axes"]["thrust"]
    assert thrust["grade"] == "none"
    low, high = CHANGED_THRUST_BIAS_PCT
    assert low < thrust["bias_pct"] < high, thrust
    for axis in ("roll", "pitch", "yaw"):
        score = wrong["axes"][axis]
        if (run, axis) in ON_THE_LINE:
            low, high = ON_THE_LINE[(run, axis)]
            assert low < score["error"] < high, score
            continue
        assert score["grade"] == "none", (axis, score)
    compared = 0
    for (name, right), (_, changed) in zip(_sets(stock), _sets(wrong), strict=True):
        for axis in ("roll", "pitch", "yaw"):
            a, b = right[axis], changed[axis]
            if not (_graded(a) and _graded(b)):
                continue
            compared += 1
            assert b["error"] > a["error"], (name, axis, a, b)
            if a["grade"] != "none":
                assert GRADE_ORDER.index(b["grade"]) > GRADE_ORDER.index(a["grade"]), (
                    name, axis, a, b)
    assert compared >= 12


def test_validation_stays_in_budget(sih_validation, sitl_log, tmp_path):
    """`analyze stock-1 --model` takes under 5 s more than `analyze stock-1` (measured: 0.1 to
    0.25 s more, of about 10 s)."""
    import time

    path, vehicle = sitl_log("stock-1"), str(VEHICLES / "sih-stock.yaml")
    model = str(sih_validation.model_file("stock"))
    took = {}
    for label, extra in (("without", []), ("with", ["--model", model])):
        start = time.perf_counter()
        with contextlib.redirect_stdout(io.StringIO()):
            code = cli.main(["analyze", str(path), "--vehicle", vehicle, "--out",
                             str(tmp_path / label), "--quiet", *extra])
        took[label] = time.perf_counter() - start
        assert code == 0
    results = json.loads((tmp_path / "with" / f"{path.stem}.results.json").read_text("utf-8"))
    assert results["validation"] is not None
    assert took["with"] - took["without"] < 5.0, took


# --- export, replay and compare on SIH (the record's "The SIH replays", R-30 to R-39, and
# "Yaw, Gazebo and real flights", R-40 on) ----------------------------------------------------
#
# stock-1's plan (replay-plan stock-1 --to sih, format version 2: 10 segments, 44.3 to 191.5 s,
# above 1 m, segments 0 and 9 under 3 m and out of the thrust fit; the yaw feed-forward in every
# sample) flown by run_sitl.sh with PLAN into spike/sitl-logs/<run> (spike/sitl-logs/
# replay-batch.sh; fly.py sends SET_ATTITUDE_TARGET with the yaw rate): stock physics three times
# (replay-smoke, replay-same-1, replay-same-2), params/inertia-changed.params (replay-inertia),
# params/model-changed.params (replay-changed), and with EXPORT the SIH exports of the stock and
# changed models (replay-export-stock, replay-export-changed). The plan, the exports and the
# comparisons are made here, in a temporary folder, from the kept logs. Plan 2's runs of its
# version 1 plan (above 3 m, no yaw rate sent) are kept in spike/sitl-logs/replay-v1/ and
# plans-v1/.
SAME_VEHICLE = ("replay-smoke", "replay-same-1", "replay-same-2")
# The same vehicle, pooled, as measured (R-40): roll 0.0708 to 0.0764, pitch 0.0279 to 0.0299,
# yaw 0.0499 to 0.0535, roll rate 0.238 to 0.250, pitch rate 0.142 to 0.151, yaw rate 0.123 to
# 0.130; yaw and yaw rate compared whole (the feed-forward replayed, nothing left out). Each
# bound is a tenth or more over the largest measured
FLOOR_AT_MOST = {"roll": 0.085, "pitch": 0.033, "yaw": 0.059, "roll_rate": 0.28,
                 "pitch_rate": 0.17, "yaw_rate": 0.145}
# replay-inertia (inertia 0.04, 0.05, 0.06 against 0.025, 0.025, 0.03): roll rate 0.538, pitch
# rate 0.703, yaw 0.461 and yaw rate 0.780 differ (each bound a tenth or more under); its pitch,
# 0.142, agrees; its roll, 0.439, differs, but through its yaw error (5 to 6 deg RMS in segments
# 4 to 6, flown at 31 deg of pitch) read in the Euler angles: its tilt error there is 0.43 to
# 0.47 deg (R-41)
INERTIA_AT_LEAST = {"roll_rate": 0.48, "pitch_rate": 0.63, "yaw": 0.41, "yaw_rate": 0.70}
COMPARED_S = 127.2  # nine segments of 15 s and one of 12.2, each from SKIP_S (2 s)
# The vertical, one fit over the eight segments above 3 m (R-31, C-1), with the real vehicle's
# own drag in the forcing (C-5, kept: R-42): the same vehicle +0.17 to +0.20 % (drag 0.40 to
# 0.43), replay-inertia +0.16 %, replay-export-stock +0.39 %; 7 N against 5 N per rotor (+40 %)
# +44.1 % (drag 1.09; segments +41.7 to +47.3), its export (+39.1 %: 6.957 N) +43.6 % (drag
# 1.04; segments +40.6 to +47.0). Without the drag term: +46.5 and +44.9 %. The same vehicle's
# band leaves a tenth of it over the largest (+0.39 %); the changed runs' bands are a tenth of
# the value either side
SAME_THRUST_PCT = (0.0, 0.5)
CHANGED_THRUST_PCT = {"replay-changed": (39.7, 48.5), "replay-export-changed": (39.2, 48.0)}
# The exports of the two fits against the truth (Step 1): thrust and yaw torque within 0.6 %,
# inertia within 2.6 % (SIH_IYY -2.52 %), the lag 4.2 and 1.3 %, the damping 4.2 and 3.1 % low;
# SIH_KDV from mu_z 12.9 and 6.5 % low (the model record's "mu_z 6 to 14 % low"); each bound a
# quarter or more over the largest measured, and inside the model milestone's acceptance (5 %,
# 10 %)
EXPORT_WITHIN = {"SIH_T_MAX": 0.01, "SIH_Q_MAX": 0.01, "SIH_IXX": 0.04, "SIH_IYY": 0.04,
                 "SIH_IZZ": 0.04, "SIH_T_TAU": 0.06, "SIH_KDW": 0.06}
EXPORT_KDV = {"stock": (0.86, 0.88), "changed": (0.93, 0.94)}
TRUTH_RUN = {"stock": "stock-1", "changed": "model-changed"}


def _compare(real, sim, plan, out):
    with contextlib.redirect_stdout(io.StringIO()):
        code = cli.main(["compare", str(real), str(sim), "--plan", str(plan), "--out", str(out),
                         "--quiet"])
    assert code == 0
    return json.loads(out.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def replays(sitl_log, tmp_path_factory):
    """run -> the comparison file of compare stock-1 RUN --plan (the plan written here, the one
    the runs flew: above 1 m, with the yaw rate)."""
    out = tmp_path_factory.mktemp("replays")
    plan = out / "plan"
    with contextlib.redirect_stdout(io.StringIO()):
        code = cli.main(["replay-plan", str(sitl_log("stock-1")), "--to", "sih", "--out",
                         str(plan)])
    assert code == 0
    done = {}

    def get(run):
        if run not in done:
            done[run] = _compare(sitl_log("stock-1"), sitl_log(run), plan / "plan.json",
                                 out / f"{run}.comparison.json")
        return done[run]

    return get


def _flown_in_full(c):
    """Every segment flown in full, none cut, the yaw feed-forward carried and nothing left out
    of yaw; the two segments under 3 m out of the thrust fit."""
    assert [s["note"] for s in c["segments"]] == [""] * 10, c["segments"]
    assert c["compared_s"] == pytest.approx(COMPARED_S, abs=0.2)
    assert c["yaw_feed_forward"]["replayed"] is True, c["yaw_feed_forward"]
    for name in ("yaw", "yaw_rate"):
        assert "left out" not in c["signals"][name]["note"], c["signals"][name]
    assert [x["index"] for x in c["vertical"]["left_out"]] == [0, 9], c["vertical"]


@pytest.mark.parametrize("run", SAME_VEHICLE)
def test_the_same_vehicle_is_the_floor(replays, run):
    """Three flights of the stock vehicle against the real one: every segment flown in full,
    the feed-forward carried, every signal agrees under the bounds measured, yaw and yaw rate
    included; the thrust within its band."""
    c = replays(run)
    _flown_in_full(c)
    for name, at_most in FLOOR_AT_MOST.items():
        s = c["signals"][name]
        assert s["verdict"] == "agrees" and s["normalised"] <= at_most, (name, s)
    low, high = SAME_THRUST_PCT
    assert low <= c["vertical"]["thrust_pct"] <= high, c["vertical"]


def test_a_changed_vehicle_is_caught(replays):
    """replay-inertia differs on roll rate, pitch rate, yaw and yaw rate with every segment flown
    in full, each at least twice the largest the same vehicle's three runs give; its pitch still
    agrees, and its roll differs only through its yaw error (R-41). replay-changed (+40 % thrust)
    and its export are flown in full too, none cut (the simulated drag holds the climb near
    4 m/s: R-32), their thrust within their bands and their rates differing."""
    c = replays("replay-inertia")
    _flown_in_full(c)
    for name, at_least in INERTIA_AT_LEAST.items():
        s = c["signals"][name]
        floor = max(replays(run)["signals"][name]["normalised"] for run in SAME_VEHICLE)
        assert s["verdict"] == "differs" and s["normalised"] >= at_least, (name, s)
        assert s["normalised"] >= 2.0 * floor, (name, s, floor)
    assert c["signals"]["pitch"]["verdict"] == "agrees", c["signals"]["pitch"]
    assert 0.0 <= c["vertical"]["thrust_pct"] <= SAME_THRUST_PCT[1], c["vertical"]
    for run, (low, high) in CHANGED_THRUST_PCT.items():
        c = replays(run)
        _flown_in_full(c)
        assert low <= c["vertical"]["thrust_pct"] <= high, (run, c["vertical"])
        assert 0.9 <= c["vertical"]["drag_1_s"] <= 1.3, (run, c["vertical"])  # truth 1.0
        for name in ("roll_rate", "pitch_rate", "yaw_rate"):
            assert c["signals"][name]["verdict"] == "differs", (run, name, c["signals"][name])


def test_the_exported_fit_flies_like_the_vehicle(replays):
    """The round trip: the export of the stock fit, flown, agrees on every signal, yaw and yaw
    rate included, within 0.03 of the floor's range, and its thrust within the floor's band."""
    c = replays("replay-export-stock")
    _flown_in_full(c)
    floors = [replays(run)["signals"] for run in SAME_VEHICLE]
    for name in FLOOR_AT_MOST:
        s = c["signals"][name]
        values = [f[name]["normalised"] for f in floors]
        assert s["verdict"] == "agrees", (name, s)
        assert min(values) - 0.03 <= s["normalised"] <= max(values) + 0.03, (name, s, values)
    low, high = SAME_THRUST_PCT
    assert low <= c["vertical"]["thrust_pct"] <= high, c["vertical"]


def test_a_replay_flown_before_still_compares(sitl_log, tmp_path):
    """Review Focus 1: plan 2's replay-same-1 with plan 2's version 1 plan (both kept, in
    replay-v1/ and plans-v1/) compares as it did: yaw and yaw rate "not compared", "22 % of the
    samples left out" for the feed-forward it did not carry, roll, pitch and their rates as
    plan 2 recorded them (0.132, 0.052, 0.250, 0.193)."""
    plan = sitl_log_dir() / "plans-v1" / "stock-1" / "plan.json"
    if not plan.is_file():
        pytest.skip(f"plan 2's plan not found: {plan}")
    c = _compare(sitl_log("stock-1"), sitl_log("replay-v1/replay-same-1"), plan,
                 tmp_path / "v1.comparison.json")
    assert c["yaw_feed_forward"]["replayed"] is False
    assert c["compared_s"] == pytest.approx(121.6, abs=0.2)
    for name in ("yaw", "yaw_rate"):
        s = c["signals"][name]
        assert s["verdict"] == "not compared" and s["normalised"] is None, s
        assert s["note"].startswith("too little motion"), s
        assert "; 22 % of the samples left out" in s["note"], s
        assert "does not hold" not in s["note"], s  # a version 1 plan carries no yaw rate
    for name, value in {"roll": 0.1324, "pitch": 0.0524, "roll_rate": 0.2495,
                        "pitch_rate": 0.1930}.items():
        assert c["signals"][name]["normalised"] == pytest.approx(value, abs=0.001), name
    assert c["signals"]["yaw"]["rms_diff"] == pytest.approx(0.2985, abs=0.001)


@pytest.fixture(scope="module")
def sih_exports(sih_validation, tmp_path_factory):
    """model -> the vehicle.params of export MODEL --to sih, as {name: value}."""
    out = tmp_path_factory.mktemp("exports")
    done = {}

    def get(name):
        if name not in done:
            folder = out / name
            with contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["export", str(sih_validation.model_file(name)), "--to", "sih",
                                 "--out", str(folder)])
            assert code == 0
            values = {}
            for line in (folder / "vehicle.params").read_text(encoding="utf-8").splitlines():
                parts = line.split("#")[0].split()
                if len(parts) == 2:
                    values[parts[0]] = float(parts[1])
            done[name] = values
        return done[name]

    return get


@pytest.mark.parametrize("name", sorted(TRUTH_RUN))
def test_the_exported_parameters_are_near_the_truth(sih_exports, sitl_log, name):
    """Each fit exported to SIH against the parameters its run was flown with: within the model
    milestone's acceptance (5 % thrust, 10 % inertia) and closer, as measured; SIH_KDV from
    mu_z low, as the model record says."""
    exported, truth = sih_exports(name), _params(sitl_log(TRUTH_RUN[name]))
    for key in ("SIH_MASS", "SIH_L_ROLL", "SIH_L_PITCH"):
        assert exported[key] == pytest.approx(truth[key], rel=1e-6), key
    for key, within in EXPORT_WITHIN.items():
        assert exported[key] == pytest.approx(truth[key], rel=within), (key, exported[key])
    low, high = EXPORT_KDV[name]
    assert low <= exported["SIH_KDV"] <= high and truth["SIH_KDV"] == 1.0
    assert exported["THR_MDL_FAC"] == 0.0


# --- Gazebo, closed loop (the record's "Gazebo, closed loop", R-46 on) --------------------------
#
# Two real flights give a plan (replay-plan --to gazebo, made here; the log's own CA_ROTOR
# geometry): gz-stock-1 (the gate's flight on the x500, params/stock.params: its own curve,
# (0.15 + 0.85 u)^2) and gz-truth-gate (the same flight on params/gz-truth.params: u^2, the
# curve the truth run was fitted on). run_sitl.sh with SIM=gz and PLAN flew each on the vehicle
# that flew it (gz-replay-same, gz-replay-truth-same: the floors) and with
# EXPORT=exports/gz-step-2, the export of gz-step.model.yaml (gz-replay-export,
# gz-replay-truth-export: the round trips). The truth run is gz-model-step
# (FLY_ARGS="--pattern model --step 0.2", params/gz-truth.params, VEHICLE=vehicles/gz-x500.yaml);
# gz-export-model is the same pattern flown on the export.
GZ_PLANS = {"gz-replay-same": "gz-stock-1", "gz-replay-export": "gz-stock-1",
            "gz-replay-truth-same": "gz-truth-gate", "gz-replay-truth-export": "gz-truth-gate"}
# Each signal's bound, a tenth or more over the run's own pooled value. The floors (R-49):
# gz-replay-same roll 0.0634, pitch 0.0363, yaw 0.0115, roll rate 0.169, pitch rate 0.118, yaw
# rate 0.0468; gz-replay-truth-same 0.0215, 0.0210, 0.0066, 0.0634, 0.0589, 0.0274; all under
# AGREE and SIH's floor but gz-replay-same's pitch (SIH 0.028 to 0.030). The round trip on
# gz-truth-gate's plan (R-50): 0.0432, 0.0253, 0.0153, 0.0817, 0.0476, 0.0711 (yaw rate 2.6
# times its floor: the export has no rotor drag)
GZ_AT_MOST = {
    "gz-replay-same": {"roll": 0.07, "pitch": 0.04, "yaw": 0.013, "roll_rate": 0.19,
                       "pitch_rate": 0.13, "yaw_rate": 0.052},
    "gz-replay-truth-same": {"roll": 0.024, "pitch": 0.024, "yaw": 0.0075, "roll_rate": 0.07,
                             "pitch_rate": 0.065, "yaw_rate": 0.031},
    "gz-replay-truth-export": {"roll": 0.048, "pitch": 0.028, "yaw": 0.017, "roll_rate": 0.09,
                               "pitch_rate": 0.053, "yaw_rate": 0.079},
}
# nine segments of 15 s and the last of 5.24 s (gz-stock-1) or 7.04 s, each from SKIP_S (2 s)
GZ_COMPARED_S = {"gz-stock-1": 120.2, "gz-truth-gate": 122.0}
# The vertical: gz-replay-same -0.22 % (fitted drag 0.044 1/s), gz-replay-truth-same -0.16 %
# (0.42), gz-replay-truth-export -0.06 % (0.000): Gazebo has no vertical drag; the band leaves a
# tenth of the largest
GZ_SAME_THRUST_PCT = (-0.25, 0.0)
# gz-replay-export: the export flies the truth run's curve (u^2), the plan's x500 its own: on
# the plan's demands the export gives 9.8 % less thrust, so it sinks out of the band in every
# segment but the last (9.2 to 9.9 s flown); it reads -10.88 % (segments -10.1 to -11.7); the
# band is a tenth of it either side
GZ_EXPORT_THRUST_PCT = (-11.97, -9.79)
GZ_EXPORT_COMPARED_S = 71.6
# The truth (the record's Task 5: the x500's SDF, the whole model about its centre)
X500_TRUTH = {"thrust_per_kg": 4.14114, "eff_x": 357.8, "eff_y": 357.8, "eff_z": 3.1086,
              "inertia_xx": 0.023891, "inertia_yy": 0.023891, "inertia_zz": 0.044000,
              "damp_z": 0.342}
# The export of gz-step.model.yaml (exports/gz-step-2: its model.sdf, base plus rotor links), the
# truth gz-export-model flew; it has no rotor drag (mcoef not determined), so no yaw damping
EXPORT_TRUTH = {"thrust_per_kg": 4.12959, "eff_x": 370.333, "eff_y": 371.975,
                "eff_z": 3.08999, "inertia_xx": 0.0230191, "inertia_yy": 0.0229175,
                "inertia_zz": 0.0441413}
GZ_FITS = {"gz-model-step": X500_TRUTH, "gz-export-model": EXPORT_TRUTH}
# R-45 (re-read in R-48): the relative error allowed per coefficient, `a` within 0.03 of 1
GZ_WITHIN = {"thrust_per_kg": 0.01, "eff_x": 0.15, "eff_y": 0.15, "eff_z": 0.05,
             "inertia_xx": 0.15, "inertia_yy": 0.15, "inertia_zz": 0.05, "damp_z": 0.30}
# R-48: the lag, one value for Gazebo's 12.5 ms up and 25 ms down, between the two
GZ_LAG_S = (0.0125, 0.025)
# R-45's hold-out bounds (R-48): the truth run's fit on its own hold-out, thrust bias within 1 %
# and yaw graded A (gz-model-step: +0.16 %, A; yaw 0.039, A)
GZ_HOLDOUT_THRUST_BIAS_PCT = 1.0
# R-45's drag bound (R-48): gz-drag (the drag pattern, params/gz-truth.params), mcoef at the
# flight's air density within 5 % of the rotor drag's 4 * 769.4 * 8.06428e-05 / 2.064308 =
# 0.12023 1/s. The fit refers its mcoef to sea level through PX4's logged density, 0.628 kg/m^3
# on Gazebo (its barometer's 288.15 K logged as degrees C); Gazebo's rotor drag does not depend
# on the density, so the drag the fit found is mcoef * sqrt(rho / 1.225): 0.1169 (-2.8 %)
GZ_MCOEF = 0.12023
GZ_MCOEF_WITHIN = 0.05


@pytest.fixture(scope="module")
def gz_replays(sitl_log, tmp_path_factory):
    """run -> the comparison file of compare REAL RUN --plan (REAL's plan, written here)."""
    out = tmp_path_factory.mktemp("gz-replays")
    plans, done = {}, {}

    def get(run):
        real = GZ_PLANS[run]
        if real not in plans:
            plans[real] = out / real
            with contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["replay-plan", str(sitl_log(real)), "--to", "gazebo",
                                 "--out", str(plans[real])])
            assert code == 0
        if run not in done:
            done[run] = _compare(sitl_log(real), sitl_log(run), plans[real] / "plan.json",
                                 out / f"{run}.comparison.json")
        return done[run]

    return get


def _gz_flown_in_full(c, real):
    assert [s["note"] for s in c["segments"]] == [""] * 10, c["segments"]
    assert c["compared_s"] == pytest.approx(GZ_COMPARED_S[real], abs=0.2)
    assert c["yaw_feed_forward"]["replayed"] is True
    assert [x["index"] for x in c["vertical"]["left_out"]] == [0, 9], c["vertical"]


def _gz_agrees_under(c, bounds):
    for name, at_most in bounds.items():
        s = c["signals"][name]
        assert s["verdict"] == "agrees" and s["normalised"] <= at_most, (name, s)
        assert "left out" not in s["note"], s


@pytest.mark.parametrize("run", ["gz-replay-same", "gz-replay-truth-same"])
def test_gazebo_same_vehicle(gz_replays, run):
    """Each x500 flight replayed on the vehicle that flew it: every segment flown in full, the
    feed-forward carried, every signal agrees under the bounds measured (all under AGREE), the
    thrust within its band."""
    c = gz_replays(run)
    _gz_flown_in_full(c, GZ_PLANS[run])
    _gz_agrees_under(c, GZ_AT_MOST[run])
    low, high = GZ_SAME_THRUST_PCT
    assert low <= c["vertical"]["thrust_pct"] <= high, c["vertical"]


def test_gazebo_export_flies_like_the_x500(gz_replays):
    """The round trip. On gz-truth-gate's plan (the curve the fit was made on) the export of the
    truth run's fit flies in full, agrees on every signal under the bounds measured, and its
    thrust is in the floor's band; its yaw rate is the farthest from the floor (no rotor drag,
    so no yaw damping). On gz-stock-1's plan (the x500's own curve) it agrees on every signal
    and reads the curve it flies: -10.9 %, every segment but the last cut short by the sink."""
    c = gz_replays("gz-replay-truth-export")
    _gz_flown_in_full(c, "gz-truth-gate")
    _gz_agrees_under(c, GZ_AT_MOST["gz-replay-truth-export"])
    low, high = GZ_SAME_THRUST_PCT
    assert low <= c["vertical"]["thrust_pct"] <= high, c["vertical"]
    floor = gz_replays("gz-replay-truth-same")["signals"]
    assert c["signals"]["yaw_rate"]["normalised"] >= 2.0 * floor["yaw_rate"]["normalised"]

    c = gz_replays("gz-replay-export")
    notes = [s["note"] for s in c["segments"]]
    assert all(n.startswith("cut short") for n in notes[:9]) and notes[9] == "", notes
    assert c["compared_s"] == pytest.approx(GZ_EXPORT_COMPARED_S, abs=0.2)
    for name in GZ_AT_MOST["gz-replay-same"]:
        assert c["signals"][name]["verdict"] == "agrees", (name, c["signals"][name])
    low, high = GZ_EXPORT_THRUST_PCT
    assert low <= c["vertical"]["thrust_pct"] <= high, c["vertical"]
    per_segment = [p["thrust_pct"] for p in c["vertical"]["per_segment"]
                   if p["thrust_pct"] is not None]
    assert len(per_segment) == 8 and max(per_segment) < 0.0, per_segment


# The x500's speed stability: its rotors' drag at hover, 4 * 769.4 rad/s * 8.06428e-05 =
# 0.2482 N per m/s, 58.1 mm above the centre of mass, over an inertia of 0.0239 kg m^2
# (spike/sitl-logs/gz-x500-truth.py)
GZ_SPEED_STABILITY = 0.604  # rad/s^2 per m/s: negative in roll, positive in pitch


@pytest.mark.parametrize("key, sign", [("speed_x", -1.0), ("speed_y", 1.0)])
def test_gazebo_speed_stability_is_the_rotor_drag_above_the_centre_of_mass(gz_fit, key, sign):
    c = gz_fit("gz-model-step").coefficients[key]
    assert c.grade in ("A", "B"), c
    assert c.value == pytest.approx(sign * GZ_SPEED_STABILITY, rel=0.15), c


@pytest.mark.parametrize("key", ("speed_x", "speed_y"))
def test_gazebo_without_rotor_drag_has_no_speed_stability(gz_fit, key):
    """gz-export-model's vehicle has none, so no moment."""
    assert not gz_fit("gz-export-model").coefficients[key].value


@pytest.fixture(scope="module")
def gz_fit(sitl_log, tmp_path_factory):
    """run -> spectra-flight model on it, as the record made gz-step.model.yaml (gz-model-step)
    and gz-export.model.yaml (gz-export-model)."""
    from spectra_flight.engine.model_file import read_model_file

    done, paths = {}, {}

    def get(run):
        if run not in done:
            out = tmp_path_factory.mktemp("gz-fit") / f"{run}.model.yaml"
            with contextlib.redirect_stdout(io.StringIO()):
                code = cli.main(["model", str(sitl_log(run)), "--vehicle",
                                 str(VEHICLES / "gz-x500.yaml"), "--holdout-every", "5",
                                 "--out", str(out), "--quiet"])
            assert code == 0
            done[run], paths[run] = read_model_file(out), out
        return done[run]

    def path(run):
        get(run)
        return paths[run]

    get.path = path
    return get


@pytest.mark.parametrize(("run", "key"), [(r, k) for r, truth in GZ_FITS.items()
                                          for k in GZ_WITHIN if k in truth])
def test_gazebo_fit_is_near_the_sdf(gz_fit, run, key):
    """The truth run's fit against the x500's SDF, and the export's model-pattern flight's fit
    against the export's SDF, within R-45's acceptance (as re-read in R-48)."""
    coefficient = gz_fit(run).coefficients[key]
    assert coefficient.value is not None, coefficient.note
    assert coefficient.value == pytest.approx(GZ_FITS[run][key], rel=GZ_WITHIN[key])


def test_gazebo_fit_lag_and_curve(gz_fit):
    """The truth run's fit has a lag (the one gz.model.yaml lacked) between the motor's up and
    down time constants, and `a` within 0.03 of the u^2 curve's 1 on both runs; the export's
    flight, of a vehicle with no yaw damping, finds none."""
    for run in GZ_FITS:
        assert abs(gz_fit(run).coefficients["a"].value - 1.0) <= 0.03, run
    assert gz_fit("gz-export-model").coefficients["damp_z"].value is None
    lag = gz_fit("gz-model-step").coefficients["lag_total"]
    assert lag.value is not None, lag.note
    assert GZ_LAG_S[0] <= lag.value <= GZ_LAG_S[1], lag


def test_gazebo_fit_holds_its_holdout(gz_fit, sitl_log, tmp_path):
    """R-45's hold-out bounds (R-48): the truth run's fit, validated on its own hold-out, has a
    thrust bias within 1 % graded A and its yaw graded A."""
    out = tmp_path / "gz-step__gz-model-step.json"
    with contextlib.redirect_stdout(io.StringIO()):
        code = cli.main(["validate", str(gz_fit.path("gz-model-step")),
                         str(sitl_log("gz-model-step")), "--vehicle",
                         str(VEHICLES / "gz-x500.yaml"), "--out", str(out), "--quiet"])
    assert code == 0
    report = json.loads(out.read_text(encoding="utf-8"))
    assert report["scope"] == "holdout" and report["logs"][0]["scope"] == "holdout"
    thrust, yaw = report["axes"]["thrust"], report["axes"]["yaw"]
    assert _graded(thrust) and _graded(yaw), (thrust, yaw)
    assert abs(thrust["bias_pct"]) <= GZ_HOLDOUT_THRUST_BIAS_PCT and thrust["grade"] == "A", thrust
    assert yaw["grade"] == "A", yaw


def test_gazebo_drag_gives_mcoef_at_the_flights_density(drag_run):
    """R-45's drag bound (R-48): gz-drag's mcoef, at the air density PX4 logged on the flight
    (0.628 kg/m^3), within 5 % of the x500's rotor drag over its mass, 0.1202 1/s."""
    code, results, findings, _, params, rho = drag_run("gz-drag")
    assert code in (0, 1)
    assert params["SIM_GZ_EC_MIN1"] == 0.0  # flown on params/gz-truth.params
    assert rho == pytest.approx(0.628, abs=0.002)  # 288.15 K read as degrees C
    mcoef = _drag_measure(results, findings, "drag.mcoef")
    at_flight = mcoef * math.sqrt(rho / RHO_SEA_LEVEL)
    assert at_flight == pytest.approx(GZ_MCOEF, rel=GZ_MCOEF_WITHIN), (mcoef, at_flight)


def test_model_stock_every_4_determines_the_lag(sitl_log, tmp_path):
    """After fixing _bootstrap's floating-point early exit, model-stock --holdout-every 4
    determines lag_total within 10 ms of SIH's lag with no stencil-edge caveat."""
    from spectra_flight.engine.model_file import read_model_file

    path = sitl_log("model-stock")
    out = tmp_path / "stock-every4.model.yaml"
    with contextlib.redirect_stdout(io.StringIO()):
        code = cli.main(["model", str(path), "--vehicle", str(VEHICLES / "sih-stock.yaml"),
                         "--holdout-every", "4", "--out", str(out), "--quiet"])
    assert code == 0
    lag = read_model_file(out).coefficients["lag_total"]
    assert lag.value is not None and lag.grade in ("A", "B", "C"), lag
    assert "edge" not in (lag.note or ""), lag
    assert abs(lag.value - sih_truth(_params(path))["lag_total"]) <= LAG_WITHIN_S, lag


def test_gazebo_model_runs_determine_the_lag(gz_fit, sitl_log, tmp_path):
    """Both gz-model-2 (escaping the tau_m = 0 boundary) and gz-export-model determine
    lag_total with no stencil-edge caveat."""
    from spectra_flight.engine.model_file import read_model_file

    out = tmp_path / "gz-model-2.model.yaml"
    with contextlib.redirect_stdout(io.StringIO()):
        code = cli.main(["model", str(sitl_log("gz-model-2")), "--vehicle",
                         str(VEHICLES / "gz-x500.yaml"), "--out", str(out), "--quiet"])
    assert code == 0
    lag_2 = read_model_file(out).coefficients["lag_total"]
    assert lag_2.value is not None and "edge" not in (lag_2.note or ""), lag_2
    assert 0.012 <= lag_2.value <= 0.030, lag_2

    lag_exp = gz_fit("gz-export-model").coefficients["lag_total"]
    assert lag_exp.value is not None and "edge" not in (lag_exp.note or ""), lag_exp
    assert abs(lag_exp.value - 0.02315) <= LAG_WITHIN_S, lag_exp
