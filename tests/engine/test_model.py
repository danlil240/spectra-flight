"""The model job: the vehicle model analyzer's findings, measures, plots, proposals and results
block, on synthetic flights whose dynamics are the model with known coefficients."""

import dataclasses
import math
import re
import time

import numpy as np
import pytest

from spectra_flight.engine import analyzers, segments, vehicle
from spectra_flight.engine.analyzers import model
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.model.grade import WHAT_TO_FLY, hover_command, thrust_demand
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import JOBS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth import MODEL_KNOBS, model_flight_log, quad_hover_log

FINDINGS = ("model.thrust", "model.motor", "model.roll", "model.pitch", "model.yaw",
            "model.hover_check")
INERTIA = dict(zip(("xx", "yy", "zz"), MODEL_KNOBS["inertia"], strict=True))
TRUE_HOVER = hover_command(MODEL_KNOBS["t_max_n"] / MODEL_KNOBS["mass_kg"], MODEL_KNOBS["a"], 4)
TRUE_DEMAND = 9.80665 * MODEL_KNOBS["mass_kg"] / (4 * MODEL_KNOBS["t_max_n"])  # f_a(TRUE_HOVER)


def vehicle_data(**kw) -> VehicleData:
    base = dict(mass_kg=1.0, mass_source="file", rotor_positions_m=MODEL_KNOBS["positions"],
                torque_to_thrust_m=MODEL_KNOBS["kappa"])
    return VehicleData(**{**base, **kw})


def by_id(results) -> dict:
    return {f.id: f for f in results.findings}


@pytest.fixture(scope="module")
def default_log():
    # the analyzer's plumbing on the flight without its gyro noise fed back (whose command
    # jitter moves analyze's 240 s selection, and with it the thrust per kg's V_ref, by 1 %);
    # the closed-loop flight: test_the_closed_loop_flight_is_fitted_by_instruments
    return model_flight_log(gyro_feedback_noise=0.0)


@pytest.fixture(scope="module")
def with_file(default_log):
    return analyze_log(default_log, vehicle_data=vehicle_data())


@pytest.fixture(scope="module")
def without_file(default_log):
    return analyze_log(default_log)


def test_jobs_have_model_after_drag():
    assert JOBS.index("model") == JOBS.index("drag") + 1
    assert model.ANALYZER in analyzers.ALL
    assert analyzers.ALL.index(model.ANALYZER) == (
        analyzers.ALL.index(analyzers.drag.ANALYZERS[-1]) + 1
    )
    assert model.ANALYZER.name == "vehicle_model" and model.ANALYZER.job == "model"
    assert model.ANALYZER.vehicle_classes == ("multicopter",)
    assert all(info.selection == "flight" for info in model.MEASURES)


def test_findings_are_info_in_job_model(with_file):
    results, _ = with_file
    found = {f.id: f for f in results.findings if f.job == "model"}
    assert set(FINDINGS) <= set(found)
    assert all(f.level == "info" for f in found.values()), {i: f.level for i, f in found.items()}
    assert not [r for r in results.not_applicable if r["analyzer"] == "vehicle_model"]


def test_thrust_finding_has_two_significant_figures_and_newtons(with_file, without_file):
    results, _ = with_file
    value = results.measures["model.thrust_per_kg"]
    detail = by_id(results)["model.thrust"].detail
    assert f"{value:.1f} m/s²" in detail  # 5.0: two significant figures
    assert f"{value * 1.0:.1f} N" in detail
    bare = by_id(without_file[0])["model.thrust"].detail
    assert f"{value:.1f} m/s²" in bare and " N " not in bare and "mass" in bare


def test_results_block(with_file):
    results, _ = with_file
    block = results.model
    assert block["eff_x"]["grade"] == "A"
    assert block["eff_x"]["source"] == "identified"
    for entry in block.values():
        assert set(entry) == {"value", "interval", "grade", "source", "unit", "note"}
    assert block["thrust_max"]["value"] == pytest.approx(MODEL_KNOBS["t_max_n"], rel=0.05)
    assert block["thrust_max"]["unit"] == "N"
    assert block["a"]["source"] == "identified"


def test_measures_within_five_percent(with_file, without_file):
    measures = with_file[0].measures
    assert measures["model.thrust_per_kg"] == pytest.approx(5.0, rel=0.05)
    assert measures["model.thrust_max_n"] == pytest.approx(5.0, rel=0.05)
    for axis, truth in INERTIA.items():
        assert measures[f"model.inertia_{axis}"] == pytest.approx(truth, rel=0.05), axis
    assert measures["model.hover_command"] == pytest.approx(TRUE_HOVER, rel=0.03)
    bare = without_file[0].measures
    assert "model.thrust_per_kg" in bare
    assert not {"model.thrust_max_n", "model.inertia_xx", "model.inertia_yy",
                "model.inertia_zz"} & set(bare)
    known = {info.name for info in model.MEASURES}
    assert {m for m in measures if m.startswith("model.")} <= known


def test_the_rotational_findings_name_the_geometry_used(with_file, without_file):
    """Also without a mass, when no inertia follows to carry the positions' caveat."""
    for fid in ("model.roll", "model.pitch", "model.yaw"):
        filed = by_id(with_file[0])[fid].detail
        assert "Rotor positions from the vehicle file (rotor_positions_m)" in filed, fid
        bare = by_id(without_file[0])[fid].detail
        assert "Rotor positions from the log's allocation parameters (CA_ROTORn_PX/PY)" in (
            bare), fid
    assert "spins from CA_ROTORn_KM" in by_id(without_file[0])["model.yaw"].detail


def test_findings_say_how_the_inertia_follows(with_file, without_file):
    roll = by_id(with_file[0])["model.roll"].detail
    assert "I_xx" in roll and "allocation parameters" not in roll  # positions from the file
    bare = by_id(without_file[0])["model.roll"].detail
    assert "mass" in bare
    logged = analyze_log(model_flight_log(), analyzers=[model.ANALYZER],
                         vehicle_data=VehicleData(mass_kg=1.0, mass_source="override"))[0]
    assert "allocation parameters" in by_id(logged)["model.roll"].detail


def test_proposals(with_file):
    results, _ = with_file
    fac = results.proposals["THR_MDL_FAC"]
    assert fac == pytest.approx(0.3, abs=0.05)
    # MPC_THR_HOVER is a thrust demand: the hover ESC command through the proposed THR_MDL_FAC,
    # which with the true curve is g / (N thrust_per_kg)
    hover = results.measures["model.hover_command"]
    assert results.proposals["MPC_THR_HOVER"] == pytest.approx(
        thrust_demand(hover, fac), abs=0.01)
    assert results.proposals["MPC_THR_HOVER"] == pytest.approx(TRUE_DEMAND, abs=0.01)
    notes = results.proposal_notes
    assert notes[0].startswith("From the vehicle model: THR_MDL_FAC (a grade A)")
    assert not [n for n in notes if n.startswith(("THR_MDL_FAC:", "MPC_THR_HOVER:"))]  # as flown


def test_the_thrust_curve_is_found_whatever_thr_mdl_fac_was_flown(with_file):
    # PX4 applies THR_MDL_FAC after actuator_motors: flown at 0, the log shows the ESC command
    results, _ = analyze_log(model_flight_log(thr_mdl_fac_param=0.0, gyro_feedback_noise=0.0),
                             analyzers=[model.ANALYZER])
    flown_03 = with_file[0]
    for r in (results, flown_03):
        assert r.measures["model.thrust_curve_a"] == pytest.approx(MODEL_KNOBS["a"], rel=0.05)
        assert r.proposals["THR_MDL_FAC"] == pytest.approx(MODEL_KNOBS["a"], abs=0.05)
        assert r.proposals["MPC_THR_HOVER"] == pytest.approx(TRUE_DEMAND, abs=0.01)
    (note,) = [n for n in results.proposal_notes if n.startswith("THR_MDL_FAC:")]
    assert "the log flew 0," in note
    assert not [n for n in flown_03.proposal_notes if n.startswith("THR_MDL_FAC:")]
    # the hover check compares the demand with PX4's estimate whatever was flown
    assert abs(results.measures["model.hover_error_pct"]) < 3.0


def test_a_linear_vehicle_proposes_thr_mdl_fac_0():
    """a = 0 fits about 0.0005 (90 %: 0 to 0.005): graded on its absolute half-width, A, so
    THR_MDL_FAC is proposed (a width relative to a value near 0 graded it none)."""
    results, _ = analyze_log(model_flight_log(a=0.0, gyro_feedback_noise=0.0),
                             analyzers=[model.ANALYZER])
    assert results.model["a"]["grade"] in ("A", "B")
    assert results.model["a"]["value"] == pytest.approx(0.0, abs=0.01)
    assert results.proposals["THR_MDL_FAC"] == pytest.approx(0.0, abs=0.01)
    assert results.measures["model.thrust_curve_a"] == pytest.approx(0.0, abs=0.01)


def test_mpc_thr_hover_flown_far_from_the_proposal_has_a_note(default_log):
    log = dataclasses.replace(default_log, params={**default_log.params, "MPC_THR_HOVER": 0.3})
    results, _ = analyze_log(log, analyzers=[model.ANALYZER])
    (note,) = [n for n in results.proposal_notes if n.startswith("MPC_THR_HOVER:")]
    assert "the log flew 0.3," in note and "%" in note


def test_no_thrust_curve_proposal_without_steps_or_doublets():
    # (without the gyro noise fed back, which excites every axis by itself)
    results, _ = analyze_log(model_flight_log(doublets=False, vertical_steps=False,
                                              gyro_feedback_noise=0.0),
                             analyzers=[model.ANALYZER])
    assert "THR_MDL_FAC" not in results.proposals
    (fac,) = [n for n in results.proposal_notes if n.startswith("THR_MDL_FAC")]
    assert fac.startswith("THR_MDL_FAC not proposed") and "held at the autopilot's value" in fac
    # M4.0d: with thrust curve a held (not fitted), thrust_per_kg is capped at grade C because
    # its value depends on the assumed curve, so MPC_THR_HOVER is withheld too.
    assert results.model["thrust_per_kg"]["grade"] == "C"
    assert "MPC_THR_HOVER" not in results.proposals
    (hover_note,) = [n for n in results.proposal_notes if n.startswith("MPC_THR_HOVER")]
    assert "thrust curve a is held" in hover_note
    # the thrust finding's span and the held a's are one number, said the same way
    said = re.search(r"the summed command spanned (\d\.\d\d) of its range per rotor \(1st to "
                     r"99th percentile\)", by_id(results)["model.thrust"].detail, re.IGNORECASE)
    held = re.search(r"the summed command spans (\d\.\d\d) of its range per rotor \(1st to "
                     r"99th percentile\), 0\.40 needed", results.model["a"]["note"])
    assert said and held and said[1] == held[1]


def test_mpc_thr_hover_withheld_when_thrust_grades_c():
    # High specific-force noise lowers z-channel R^2 below B's 0.6 floor -> grade C -> withheld
    results, _ = analyze_log(model_flight_log(doublets=False, vertical_steps=False,
                                              gyro_feedback_noise=0.0, fz_noise=2.0),
                             analyzers=[model.ANALYZER])
    assert results.model["thrust_per_kg"]["grade"] == "C"
    assert "MPC_THR_HOVER" not in results.proposals
    (hover,) = [n for n in results.proposal_notes if n.startswith("MPC_THR_HOVER")]
    assert hover.startswith("MPC_THR_HOVER not proposed (only at grade A or B): the thrust per "
                            "kg is graded C")


def test_no_doublets_says_what_to_fly_and_where_the_lag_comes_from():
    results, _ = analyze_log(model_flight_log(doublets=False, gyro_feedback_noise=0.0),
                             analyzers=[model.ANALYZER])
    found = by_id(results)
    for fid in ("model.roll", "model.pitch", "model.yaw"):
        assert WHAT_TO_FLY["roll"] in found[fid].detail, fid
        assert found[fid].value is None, fid
    assert "vertical steps only" in found["model.motor"].detail
    assert not {"model.roll_effectiveness", "model.inertia_xx"} & set(results.measures)


def test_the_closed_loop_flight_is_fitted_by_instruments():
    """The default synthetic flight feeds its gyro noise back through the rate loop: the roll,
    pitch and yaw findings say they are fitted by instrumental variables, and their
    effectiveness and the inertia come back within 5 %, which least squares does not give
    (test_model_fit)."""
    results, _ = analyze_log(model_flight_log(), analyzers=[model.ANALYZER],
                             vehicle_data=vehicle_data())
    found = by_id(results)
    for fid in ("model.roll", "model.pitch", "model.yaw"):
        assert "fitted by instrumental variables on the rate setpoint" in (
            found[fid].detail.lower()), fid
        assert "closed-loop bias possible" not in found[fid].detail, fid
    t_max = MODEL_KNOBS["t_max_n"]
    for name, axis, truth in (("roll", "xx", t_max / INERTIA["xx"]),
                              ("pitch", "yy", t_max / INERTIA["yy"])):
        assert results.measures[f"model.{name}_effectiveness"] == pytest.approx(truth, rel=0.05)
        assert results.measures[f"model.inertia_{axis}"] == pytest.approx(INERTIA[axis],
                                                                          rel=0.05)
    for axis in "xy":
        assert results.model[f"damp_{axis}"]["value"] == pytest.approx(
            MODEL_KNOBS["damping"]["xy".index(axis)], rel=0.05)


def test_without_setpoints_the_findings_say_closed_loop_bias_is_possible(default_log):
    log = dataclasses.replace(default_log, topics={
        k: v for k, v in default_log.topics.items() if k[0] != "vehicle_rates_setpoint"})
    results, _ = analyze_log(log, analyzers=[model.ANALYZER])
    found = by_id(results)
    for fid, key in (("model.roll", "eff_x"), ("model.pitch", "eff_y"), ("model.yaw", "eff_z")):
        assert "closed-loop bias possible: no setpoints to use as instruments" in (
            found[fid].detail), fid
        assert "instrumental variables" not in found[fid].detail, fid
        assert results.model[key]["grade"] in ("C", "none"), key
    assert "closed-loop bias possible" in results.model["lag_total"]["note"]


MIRRORED = tuple((x, -y) for x, y in MODEL_KNOBS["positions"])


def test_mirrored_rotor_positions_warn_and_identify_nothing_of_the_roll(default_log):
    """Rotor positions that do not match the motors (here the y positions mirrored, as a wrong
    rotor order gives) fit a negative roll effectiveness with a narrow interval: graded none
    with the reason, kept out of the measures, the block and the inertia, and a warning."""
    results, _ = analyze_log(default_log, analyzers=[model.ANALYZER],
                             vehicle_data=vehicle_data(rotor_positions_m=MIRRORED))
    found = by_id(results)
    check = found["model.rotor_check"]
    assert check.level == "warning" and check.job == "model"
    assert "roll effectiveness" in check.detail and "negative" in check.detail
    assert "rotor positions from the vehicle file" in check.detail.lower()
    assert "pitch" not in check.detail and "yaw" not in check.detail
    assert "model.roll_effectiveness" not in results.measures
    assert "model.inertia_xx" not in results.measures
    assert "model.pitch_effectiveness" in results.measures
    entry = results.model["eff_x"]
    assert entry["source"] == "not_determined" and entry["value"] is None
    assert entry["note"].startswith("the effectiveness is negative: the rotor positions or "
                                    "their order do not match the motors")
    assert results.model["inertia_xx"]["note"].startswith("eff_x is negative: the rotor "
                                                          "positions")
    assert "not determined: the effectiveness is negative" in found["model.roll"].detail
    good = by_id(analyze_log(default_log, analyzers=[model.ANALYZER],
                             vehicle_data=vehicle_data())[0])
    assert "model.rotor_check" not in good


def test_hover_check_warns_when_px4_disagrees():
    results, _ = analyze_log(model_flight_log(hover_thrust_error=0.2), analyzers=[model.ANALYZER])
    finding = by_id(results)["model.hover_check"]
    assert finding.level == "warning"
    assert finding.value == pytest.approx(20.0, abs=3.0)
    assert "disagree" in finding.detail
    assert results.measures["model.hover_error_pct"] == pytest.approx(finding.value)


def test_hover_check_says_when_the_model_cannot_hover():
    weak = 9.80665 / (4 * 1.5)  # full command on 4 rotors lifts 1/1.5 of the weight
    finding, measures = model.hover_finding(weak, 0.0, 4, 0.5, None)
    assert finding.level == "warning" and "cannot hover" in finding.detail
    assert "150" not in finding.detail and finding.value is None
    assert measures == {}
    finding, measures = model.hover_finding(5.0, 0.3, 4, None, None)
    assert finding.level == "info" and "not in the log" in finding.detail
    assert measures == {"model.hover_command": pytest.approx(TRUE_HOVER)}


def test_inertia_check_warns_on_a_wrong_measured_inertia(default_log, with_file):
    good = by_id(analyze_log(default_log, analyzers=[model.ANALYZER], vehicle_data=vehicle_data(
        inertia_xx_kg_m2=INERTIA["xx"] * 1.02))[0])["model.inertia_check"]
    assert good.level == "info"
    wrong = by_id(analyze_log(default_log, analyzers=[model.ANALYZER], vehicle_data=vehicle_data(
        inertia_xx_kg_m2=INERTIA["xx"] * 1.3))[0])["model.inertia_check"]
    assert wrong.level == "warning"
    assert "I_xx" in wrong.detail
    assert "model.inertia_check" not in by_id(with_file[0])  # nothing measured to check


def test_three_rotor_positions_is_not_applicable_and_the_rest_runs(default_log):
    results, _ = analyze_log(default_log, vehicle_data=vehicle_data(
        rotor_positions_m=MODEL_KNOBS["positions"][:3]))
    reasons = [r["reason"] for r in results.not_applicable if r["analyzer"] == "vehicle_model"]
    assert reasons and "rotor_positions_m" in reasons[0]
    jobs = {f.job for f in results.findings}
    assert {"drag", "tuning"} <= jobs and "model" not in jobs
    assert results.model is None


def test_an_unusable_fit_is_not_applicable(default_log, monkeypatch):
    def broken(*args, **kwargs):
        raise ValueError("no stretch of at least 1 s to fit")

    monkeypatch.setattr(model, "fit_model", broken)
    ctx = AnalysisContext(default_log, detect_vehicle(default_log), segment_flight(default_log))
    out, not_applicable = run_analyzers(ctx, [model.ANALYZER])
    assert out.findings == []
    assert not_applicable == [{"analyzer": "vehicle_model",
                               "reason": "the model could not be fitted: no stretch of at "
                                         "least 1 s to fit"}]


def test_fixed_wing_is_not_applicable():
    results, _ = analyze_log(quad_hover_log(vehicle_type=2), analyzers=[model.ANALYZER])
    (entry,) = results.not_applicable
    assert entry["analyzer"] == "vehicle_model" and "multicopter" in entry["reason"]


def test_a_log_without_specific_force_is_not_applicable():
    # quad_hover_log logs no vehicle_acceleration: the hover test of the brief runs on
    # model_flight_log(doublets=False) above
    results, _ = analyze_log(quad_hover_log(), analyzers=[model.ANALYZER])
    (entry,) = results.not_applicable
    assert "specific force" in entry["reason"]


def test_plots_and_derived_signals(with_file):
    results, derived = with_file
    plots = {p.id: p for p in results.plots if p.job == "model"}
    assert set(plots) == {"model.rates", "model.thrust"}
    assert len(plots["model.rates"].panels) == 3
    assert len(plots["model.thrust"].panels) == 2
    for plot in plots.values():
        for panel in plot.panels:
            for ref in panel.signals:
                assert ref.removeprefix("derived:") in derived, ref
    for channel in ("x", "y", "yaw", "z"):
        assert f"model.{channel}.measured" in derived
        assert f"model.{channel}.predicted" in derived
    # the fit runs on every sample of the log's 250 Hz
    step = np.median(np.diff(derived["model.z.measured"].t))
    assert step == pytest.approx(1.0 / MODEL_KNOBS["rate_hz"], rel=0.01)
    found = by_id(results)
    assert found["model.roll"].plot == "model.rates"
    assert found["model.thrust"].plot == "model.thrust"


def test_a_finding_value_is_its_measure(with_file):
    results, _ = with_file
    for f in results.findings:
        if f.job != "model" or f.value is None or not f.measures:
            continue
        shown = [results.measures[m] * k for m, k in f.measures.items() if m in results.measures]
        assert any(v == pytest.approx(f.value) for v in shown), f.id


def test_fit_notes_reach_the_findings_and_the_block(default_log, monkeypatch):
    real = model.fit_model

    def noted(*args, **kwargs):
        fit = real(*args, **kwargs)
        return dataclasses.replace(fit, notes={"eff_y": "widened to the parameter's bound"})

    monkeypatch.setattr(model, "fit_model", noted)
    results, _ = analyze_log(default_log, analyzers=[model.ANALYZER],
                             vehicle_data=vehicle_data())
    assert "widened to the parameter's bound" in by_id(results)["model.pitch"].detail
    assert results.model["eff_y"]["note"] == "widened to the parameter's bound"
    # the inertia that follows from eff_y carries its caveat
    assert results.model["inertia_yy"]["note"].endswith("; widened to the parameter's bound")
    assert "widened to the parameter's bound)" in by_id(results)["model.pitch"].detail
    assert "widened" not in results.model["inertia_xx"]["note"]


def test_a_fit_without_a_thrust_curve_has_no_thrust_plot(default_log, monkeypatch):
    """ModelFit.curves leaves out a channel whose coefficient is nan: without "z" there is no
    thrust plot, and the thrust finding has no plot and no signals."""
    real = model.fit_model

    def no_z(*args, **kwargs):
        fit = real(*args, **kwargs)
        return dataclasses.replace(fit, curves={ch: c for ch, c in fit.curves.items()
                                                if ch != "z"})

    monkeypatch.setattr(model, "fit_model", no_z)
    results, _ = analyze_log(default_log, analyzers=[model.ANALYZER])
    assert not any(f.id == "engine.vehicle_model.error" for f in results.findings)
    thrust = by_id(results)["model.thrust"]
    assert thrust.plot is None and thrust.signals == []
    assert [p.id for p in results.plots if p.job == "model"] == ["model.rates"]


def test_a_coefficient_at_its_bound_says_so(default_log, monkeypatch):
    real = model.fit_model
    note = "at its bound (0) in the fit and in every resample"

    def pinned(*args, **kwargs):
        fit = real(*args, **kwargs)
        return dataclasses.replace(
            fit, values={**fit.values, "c": 0.0}, intervals={**fit.intervals, "c": (0.0, 0.0)},
            at_bound={"c": note})

    monkeypatch.setattr(model, "fit_model", pinned)
    results, _ = analyze_log(default_log, analyzers=[model.ANALYZER])
    assert note in by_id(results)["model.thrust"].detail
    assert results.model["c"]["note"] == note and results.model["c"]["grade"] == "A"


def test_the_fast_fit_is_coarser_shorter_and_says_so(default_log, with_file, monkeypatch):
    monkeypatch.setattr(model, "FAST_MAX_FIT_S", 60.0)
    results, derived = analyze_log(default_log, analyzers=[model.ANALYZER],
                                   vehicle_data=vehicle_data(), fit="fast")
    # at FAST_FIT_RATE_HZ or the next rate up: every 2nd sample of 250 Hz
    step = np.median(np.diff(derived["model.z.measured"].t))
    assert step == pytest.approx(2.0 / MODEL_KNOBS["rate_hz"], rel=0.01)
    assert len(derived["model.z.measured"].t) < 60.0 * 125 + 1
    detail = by_id(results)["model.thrust"].detail
    assert "fast fit" in detail and "with the most motor activity" in detail
    full = by_id(with_file[0])["model.thrust"].detail
    assert "fast fit" not in full and "most motor activity" not in full


def test_an_unknown_fit_is_refused(default_log):
    with pytest.raises(ValueError, match="fit must be one of accurate, fast"):
        analyze_log(default_log, analyzers=[model.ANALYZER], fit="quick")


def test_long_flights_fit_their_most_active_part():
    from spectra_flight.engine.analyzers.model.samples import model_samples

    log = model_flight_log()
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    samples = model_samples(ctx)
    kept, fitted_s, total_s = model.limited(samples, max_s=60.0)
    # at most max_s; a window is one to two FAST_WINDOW_S (a stretch's remnant joins one)
    assert 60.0 - 2 * model.FAST_WINDOW_S < fitted_s <= 60.0
    assert total_s > 200.0
    assert len(kept.t) < len(samples.t)
    assert (kept.t[1:] > kept.t[:-1]).all()
    assert kept.stretch[0] == 0 and set(range(kept.stretch.max() + 1)) == set(kept.stretch)
    same, fitted, total = model.limited(samples, max_s=1e6)
    assert same is samples and fitted == total


# --- the public logs --------------------------------------------------------------------------
@pytest.mark.reallog
@pytest.mark.parametrize("fit", ["fast", "accurate"])
def test_public_logs_run_in_the_time_budget(
    fit,
    quad_log_path, octo_log_path, fifo_clean_path, fifo_vibrating_path, fifo_unstable_path,
    fifo_octo_path, fifo_octo_quiet_path,
):
    from spectra_flight.engine.reader import load_ulog

    topics = (analyzers.required_topics([model.ANALYZER]) | vehicle.REQUIRED_TOPICS
              | segments.REQUIRED_TOPICS)
    for path in (quad_log_path, octo_log_path, fifo_clean_path, fifo_vibrating_path,
                 fifo_unstable_path, fifo_octo_path, fifo_octo_quiet_path):
        log = load_ulog(path, topics)
        ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log), fit=fit)
        start = time.perf_counter()
        out, not_applicable = run_analyzers(ctx, [model.ANALYZER])
        # 4.4 and 45 s on a quiet i9-12900K; only the fast fit is there for its time
        assert fit == "accurate" or time.perf_counter() - start < 10.0, path.name
        assert not [f for f in out.findings if f.id.startswith("engine.")], path.name
        assert out.findings or not_applicable, path.name
        for f in out.findings:
            assert f.level == "info" or f.id in ("model.hover_check", "model.inertia_check")
            assert "nan" not in f.detail and "inf" not in f.detail.replace("info", ""), (
                path.name, f.id)
        for value in out.measures.values():
            assert math.isfinite(value), path.name


@pytest.mark.reallog
def test_the_second_search_is_not_held_at_the_first_ones_optimum(octo_log_path):
    """With the speed stability the octorotor's delay is 35.8 ms, and 32.1 without it. The cost
    has kinks in between: a search started at 32.1 with small steps stays there."""
    from spectra_flight.engine.analyzers.model import fit as fit_module
    from spectra_flight.engine.analyzers.model.samples import model_samples
    from spectra_flight.engine.reader import load_ulog
    from spectra_flight.engine.rotors import rotor_geometry

    topics = (analyzers.required_topics([model.ANALYZER]) | vehicle.REQUIRED_TOPICS
              | segments.REQUIRED_TOPICS)
    log = load_ulog(octo_log_path, topics)
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    samples = model.limited(model_samples(ctx), max_s=240.0)[0]
    p = fit_module._Problem([(samples, rotor_geometry(log.params, None))], 250.0)
    near = fit_module._without_speed(p, samples.thr_mdl_fac)
    setup = fit_module._set_up(p, samples.thr_mdl_fac)
    grid = fit_module._outer_fit(p, setup.x0, setup.free)
    found = fit_module._outer_fit(p, setup.x0, setup.free, [near])
    assert abs(grid[0] - near[0]) > 0.003  # the case it is here for
    assert p.cost(p.solve(found)) == pytest.approx(p.cost(p.solve(grid)), abs=1e-4)


@pytest.mark.reallog
def test_public_octorotor_lag_lies_inside_its_interval(octo_log_path):
    """On the public octorotor 34d336ff (whose fitted tau_m sits at 0), every finite coefficient
    with an interval must hold its own point value (never a fabricated positive lower bound)."""
    from spectra_flight.engine.analyzers.model.build import build_model

    model_file, _ = build_model([octo_log_path], None)
    for name, coeff in model_file.coefficients.items():
        if coeff.value is not None and coeff.interval is not None:
            lo, hi = coeff.interval
            assert lo - 1e-12 <= coeff.value <= hi + 1e-12, (name, coeff.value, (lo, hi))
    lag = model_file.coefficients["lag_total"]
    assert lag.value is not None and lag.interval is not None
    assert lag.interval[0] - 1e-12 <= lag.value <= lag.interval[1] + 1e-12
