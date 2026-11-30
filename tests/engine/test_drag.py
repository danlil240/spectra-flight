"""The drag job: the drag_fit analyzer's findings, measures and plots, on synthetic drag flights
with known coefficients and wind, then on the public logs."""

from __future__ import annotations

import math
import time
from dataclasses import replace

import numpy as np
import pytest

from spectra_flight.engine import analyzers, segments, vehicle
from spectra_flight.engine.analyzers import drag
from spectra_flight.engine.analyzers.base import (
    AnalysisContext,
    AnalyzerOutput,
    _merge,
    run_analyzers,
)
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from spectra_flight.engine.vehicle_file import VehicleData, with_mass
from tests.synth import drag_flight_log

MEASURES = {
    "drag.bcoef_x", "drag.bcoef_y", "drag.mcoef", "drag.cda_x_m2", "drag.cda_y_m2",
    "drag.cd_x", "drag.cd_y", "drag.wind_speed_ms", "drag.wind_north_ms", "drag.wind_east_ms",
    "drag.airspeed_max_ms", "drag.fit_rms_ms2", "drag.grade",
    "drag.power_hover_w", "drag.speed_best_endurance_ms", "drag.power_best_endurance_w",
    "drag.speed_best_range_ms", "drag.energy_best_range_wh_km",
    "drag.bcoef_z", "drag.mu_z", "drag.cda_z_m2", "drag.cd_z", "drag.vertical_grade",
}


def _run(log, vehicle_data=None):
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log),
                          vehicle_data=vehicle_data)
    return run_analyzers(ctx, [drag.ANALYZER])


def _finding(out, fid):
    return next(f for f in out.findings if f.id == fid)


def _drag_measures(out):
    return {name for name in out.measures if name.startswith("drag.")}


@pytest.fixture(scope="module")
def default_log():
    return drag_flight_log()


@pytest.fixture(scope="module")
def default_out(default_log):
    out, na = _run(default_log)
    assert na == []
    return out


# --- the job ----------------------------------------------------------------------------------
def test_registered_for_multicopters_only():
    assert drag.ANALYZER in drag.ANALYZERS
    assert drag.fixed_wing.ANALYZER in drag.ANALYZERS
    assert drag.ANALYZER.name == "drag_fit" and drag.ANALYZER.job == "drag"
    assert drag.ANALYZER.vehicle_classes == ("multicopter",)
    assert drag.fixed_wing.ANALYZER.vehicle_classes == ("fixed_wing",)


def test_the_job_is_registered_and_its_measures_declared():
    assert all(a in analyzers.ALL and a.job == "drag" for a in drag.ANALYZERS)
    known = analyzers.catalogue()
    mc_drag = {
        name for name in known if name.startswith("drag.") and not name.startswith("drag.fw.")
    }
    assert mc_drag == MEASURES
    assert known["drag.bcoef_x"][1] == "drag"
    assert all(known[name][0].selection == "flight" for name in MEASURES)
    assert known["drag.bcoef_x"][0].unit == "kg/m^2"
    assert known["drag.mcoef"][0].unit == "1/s"


# --- the default flight -----------------------------------------------------------------------
def test_default_flight(default_out):
    out = default_out
    ids = {f.id for f in out.findings}
    assert ids == {"drag.fit", "drag.body.x", "drag.body.y", "drag.momentum", "drag.ekf2",
                   "drag.tilt_check"}
    fit = _finding(out, "drag.fit")
    assert fit.value == 3 and fit.unit == ""
    # the default wind is (3, -2) m/s north, east: 3.6 m/s blowing toward 326 deg, so it comes
    # from 146 deg (south-east)
    assert "3.6 m/s" in fit.detail and "from 146°" in fit.detail
    assert "solved" in fit.detail
    assert "SENS_BOARD" not in fit.detail
    body_x = _finding(out, "drag.body.x")
    assert body_x.value == pytest.approx(40.0, rel=0.10) and body_x.unit == "kg/m²"
    assert "95 %" in body_x.detail
    assert _finding(out, "drag.body.y").value == pytest.approx(50.0, rel=0.10)
    momentum = _finding(out, "drag.momentum")
    assert momentum.value == pytest.approx(0.15, rel=0.10) and momentum.unit == "1/s"
    assert "95 %" in momentum.detail and "density" in momentum.detail
    assert {f.level for f in out.findings} == {"info"}
    known = analyzers.catalogue()
    assert set(out.measures) <= set(known)
    for f in out.findings:
        assert set(f.measures) <= set(known)
    assert out.measures["drag.grade"] == 3
    assert out.measures["drag.bcoef_x"] == pytest.approx(body_x.value)
    assert out.measures["drag.wind_speed_ms"] == pytest.approx(np.hypot(3.0, -2.0), abs=0.2)
    assert out.measures["drag.wind_north_ms"] == pytest.approx(3.0, abs=0.2)
    assert out.measures["drag.wind_east_ms"] == pytest.approx(-2.0, abs=0.2)
    assert out.measures["drag.airspeed_max_ms"] > 8.0
    # no mass, no areas: no CdA, no Cd
    assert _drag_measures(out) == {
        "drag.bcoef_x", "drag.bcoef_y", "drag.mcoef", "drag.wind_speed_ms", "drag.wind_north_ms",
        "drag.wind_east_ms", "drag.airspeed_max_ms", "drag.fit_rms_ms2", "drag.grade",
    }


def test_outputs_follow_vehicle_data(default_log):
    out, _ = _run(default_log, VehicleData(mass_kg=2.0, area_front_m2=0.05))
    bcoef_x = out.measures["drag.bcoef_x"]
    assert out.measures["drag.cda_x_m2"] == pytest.approx(2.0 / bcoef_x)
    assert out.measures["drag.cda_x_m2"] == pytest.approx(2.0 / 40.0, rel=0.10)
    assert out.measures["drag.cd_x"] == pytest.approx((2.0 / bcoef_x) / 0.05)
    assert out.measures["drag.cd_x"] == pytest.approx((2.0 / 40.0) / 0.05, rel=0.10)
    assert "drag.cda_y_m2" in out.measures and "drag.cd_y" not in out.measures
    body_x = _finding(out, "drag.body.x").detail
    assert "CdA" in body_x and "at 5 m/s" in body_x and "at 10 m/s" in body_x and "Cd " in body_x
    assert "reference_area_m2.side" in _finding(out, "drag.body.y").detail

    out, _ = _run(default_log, with_mass(None, 2.0))
    assert {"drag.cda_x_m2", "drag.cda_y_m2"} <= set(out.measures)
    assert not {"drag.cd_x", "drag.cd_y"} & set(out.measures)


def test_large_bias_names_board_alignment(default_out):
    out, _ = _run(drag_flight_log(board_tilt_deg=1.0))
    assert "SENS_BOARD" in _finding(out, "drag.fit").detail
    assert "SENS_BOARD" not in _finding(default_out, "drag.fit").detail


def test_unresolved_body_drag():
    out, _ = _run(drag_flight_log(bcoef=(1e9, 1e9)))
    body_x = _finding(out, "drag.body.x")
    assert "not resolved at the speeds flown (above" in body_x.detail
    assert body_x.value is None
    assert "drag.bcoef_x" not in out.measures and "drag.bcoef_y" not in out.measures
    assert "drag.mcoef" in out.measures


def test_body_drag_beyond_ekf2s_range_is_not_resolved():
    """A weak body drag (BCOEF 1000 kg/m², noisy) the fit resolves statistically, but whose whole
    interval lies above the largest EKF2_BCOEF (200): not resolved for the grade, the measures
    and the proposal, and the finding says why. In calm air: EKF2's blend weighs k_y by the side
    air of an x leg, so a side wind lets the 20 times larger k_y swamp this weak k_x."""
    from spectra_flight.engine.analyzers.drag import limits
    from spectra_flight.engine.analyzers.drag.fit import fit_drag
    from spectra_flight.engine.analyzers.drag.grade import grade
    from spectra_flight.engine.analyzers.drag.samples import prepare_samples

    log = drag_flight_log(bcoef=(1000.0, 50.0), noise=1.0, wind_ne=(0.0, 0.0))
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    s, _ = prepare_samples(ctx)
    fit = fit_drag(s)
    lo, hi = fit.interval["k_x"]
    assert fit.resolved["k_x"] and lo > 0.0  # statistically resolved
    assert 1.0 / hi > limits.EKF2_LIMITS["EKF2_BCOEF_X"][1] == 200.0
    assert limits.beyond_ekf2(fit, "x") and not limits.beyond_ekf2(fit, "y")
    assert limits.body_resolved(fit) == {"k_x": False, "k_y": True}
    # counted, its interval (more than ±30 %) would set the grade; it does not
    assert (hi - lo) / 2.0 / fit.k[0] > 0.30
    g = grade(fit, s)
    assert g.parts["interval"] == "A" and g.letter == "A"

    data = VehicleData(mass_kg=2.0, area_front_m2=0.05, area_side_m2=0.04)
    out, _ = _run(log, data)
    assert out.measures["drag.grade"] == 3
    body_x = _finding(out, "drag.body.x")
    assert body_x.value is None
    assert "not resolved" in body_x.detail
    assert "below what EKF2_BCOEF_X can represent" in body_x.detail
    assert f"{1.0 / hi:.0f} to {1.0 / lo:.0f} kg/m²" in body_x.detail
    assert "200 kg/m²" in body_x.detail
    assert not {"drag.bcoef_x", "drag.cda_x_m2", "drag.cd_x"} & set(out.measures)
    assert {"drag.bcoef_y", "drag.cda_y_m2", "drag.cd_y"} <= set(out.measures)
    assert out.proposals["EKF2_BCOEF_X"] == 200.0
    assert "below what it can represent" in _finding(out, "drag.ekf2").detail


def test_the_share_explained_reads_the_same_everywhere(default_log, default_out):
    """R² as a percentage is written one way, by grade.explained, in the grade's reason and in
    the drag.fit detail."""
    from spectra_flight.engine.analyzers.drag.fit import fit_drag
    from spectra_flight.engine.analyzers.drag.grade import explained, grade
    from spectra_flight.engine.analyzers.drag.samples import prepare_samples

    ctx = AnalysisContext(default_log, detect_vehicle(default_log), segment_flight(default_log))
    s, _ = prepare_samples(ctx)
    fit = fit_drag(s, bootstrap=0)
    share = explained(fit)
    assert share == f"{math.floor(fit.r2 * 100)} %"
    assert f"the fit explains {share} of the drag signal" in grade(fit, s).reasons["residual"]
    assert f"the fit explains {share} of the body x, y" in _finding(default_out, "drag.fit").detail


def test_slow_flight_says_what_to_fly():
    # calm air: the airspeed is the ground speed, 2 m/s at most
    out, na = _run(drag_flight_log(speeds=(1, 2), wind_ne=(0, 0)))
    assert na == []
    (f,) = out.findings
    assert (f.id, f.level, f.value) == ("drag.not_measured", "info", None)
    assert "airspeed" in f.detail
    assert "two perpendicular lines" in f.detail and "both body axes" in f.detail
    assert "nose first" not in f.detail
    # no drag numbers: the grade (0 = none) is the only measure
    assert out.measures["drag.grade"] == 0
    assert _drag_measures(out) == {"drag.grade"}
    assert out.proposals == {}  # no drag.ekf2 either: not measured says it all


def test_plots(default_out):
    out = default_out
    plots = {p.id: p for p in out.plots}
    fit = plots[_finding(out, "drag.fit").plot]
    refs = [ref for panel in fit.panels for ref in panel.signals]
    assert all(panel.x == "time" for panel in fit.panels)
    for name in ("drag.f_x.measured", "drag.f_x.predicted", "drag.f_y.measured",
                 "drag.f_y.predicted", "drag.airspeed"):
        assert f"derived:{name}" in refs
        assert name in out.derived
    assert out.derived["drag.airspeed"].t[0] >= fit.window[0]
    for axis in "xy":
        body = plots[_finding(out, f"drag.body.{axis}").plot]
        (panel,) = body.panels
        assert panel.x == "airspeed"
        assert panel.signals == [f"derived:drag.curve_{axis}.binned",
                                 f"derived:drag.curve_{axis}.fitted"]
        for ref in panel.signals:
            curve = out.derived[ref.removeprefix("derived:")]
            assert len(curve.t) > 10 and np.all(np.diff(curve.t) > 0)
            assert curve.t[0] < 0.0 < curve.t[-1]  # signed: out and back
    # the fitted curve follows the binned measurement
    binned, fitted = out.derived["drag.curve_x.binned"], out.derived["drag.curve_x.fitted"]
    assert np.abs(binned.y - fitted.y).max() < 0.3


# --- the EKF2 proposal ------------------------------------------------------------------------
PROPOSED = ["EKF2_BCOEF_X", "EKF2_BCOEF_Y", "EKF2_MCOEF", "EKF2_DRAG_CTRL"]


def _flown(log, **params):
    """The log with these parameters as flown."""
    return replace(log, params={**log.params, **{k: float(v) for k, v in params.items()}})


def _mismatch(detail):
    """The sentence of a drag.ekf2 detail that names the parameters too far from the
    proposal."""
    return detail.split("from the proposal: ", 1)[1].split(". Such", 1)[0]


@pytest.fixture(scope="module")
def linear_log():
    """Momentum drag only: the body drag is not resolved."""
    return drag_flight_log(bcoef=(1e9, 1e9))


def test_limits_are_px4s():
    # PX4 v1.15.4, src/modules/ekf2/module.yaml
    assert drag.EKF2_LIMITS == {
        "EKF2_BCOEF_X": (0.0, 200.0), "EKF2_BCOEF_Y": (0.0, 200.0), "EKF2_MCOEF": (0.0, 1.0),
        "EKF2_DRAG_CTRL": (0.0, 1.0),
    }


def test_proposal_at_a_or_b(default_out):
    out = default_out
    p = out.proposals
    assert list(p) == PROPOSED
    # BCOEF to 3 significant figures, MCOEF to 2
    assert p["EKF2_BCOEF_X"] == float(f"{out.measures['drag.bcoef_x']:.3g}") == 40.0
    assert p["EKF2_BCOEF_Y"] == float(f"{out.measures['drag.bcoef_y']:.3g}")
    assert p["EKF2_BCOEF_Y"] == pytest.approx(50.0, abs=0.15)
    assert p["EKF2_MCOEF"] == float(f"{out.measures['drag.mcoef']:.2g}") == 0.15
    assert p["EKF2_DRAG_CTRL"] == 1
    for name, value in p.items():
        lo, hi = drag.EKF2_LIMITS[name]
        assert lo <= value <= hi
    ekf2 = _finding(out, "drag.ekf2")
    assert (ekf2.job, ekf2.level, ekf2.value, ekf2.measures) == ("drag", "info", None, {})
    assert "EKF2_BCOEF_X 40" in ekf2.detail and "EKF2_MCOEF 0.15" in ekf2.detail
    assert "not in the log" in ekf2.detail  # the synthetic log has no BCOEF or MCOEF

    # a BCOEF whose whole interval is above the parameter's range is not resolved for EKF2: the
    # upper limit is proposed, and the detail says why
    out, _ = _run(drag_flight_log(bcoef=(300.0, 50.0)))
    assert "drag.bcoef_x" not in out.measures
    assert out.proposals["EKF2_BCOEF_X"] == drag.EKF2_LIMITS["EKF2_BCOEF_X"][1]
    detail = _finding(out, "drag.ekf2").detail
    assert "upper limit" in detail and "below what it can represent" in detail


def test_no_proposal_below_b():
    out, _ = _run(drag_flight_log(yaws_deg=(0,)))
    assert out.measures["drag.grade"] == 1  # C: one heading, the wind not separated
    assert out.proposals == {}
    ekf2 = _finding(out, "drag.ekf2")
    assert ekf2.level == "info"
    assert "grade C" in ekf2.detail and "only at grade A or B" in ekf2.detail
    assert "param set" not in ekf2.detail


def test_unresolved_proposes_the_upper_limit(linear_log):
    out, _ = _run(linear_log)
    assert out.measures["drag.grade"] >= 2
    upper = drag.EKF2_LIMITS["EKF2_BCOEF_X"][1]
    assert out.proposals["EKF2_BCOEF_X"] == upper
    assert out.proposals["EKF2_BCOEF_Y"] == drag.EKF2_LIMITS["EKF2_BCOEF_Y"][1]
    assert out.proposals["EKF2_MCOEF"] == 0.15
    detail = _finding(out, "drag.ekf2").detail
    assert "upper limit" in detail and "not resolved" in detail


def test_mismatch_warns_only_with_drag_fusion_on(default_log):
    flown = {"EKF2_BCOEF_X": 100, "EKF2_BCOEF_Y": 100, "EKF2_MCOEF": 0.15}
    out, _ = _run(_flown(default_log, EKF2_DRAG_CTRL=1, **flown))
    ekf2 = _finding(out, "drag.ekf2")
    assert ekf2.level == "warning"
    # 100 / 40 = 2.5 is more than a factor of 2; 100 / 50 = 2.0 is not
    mismatch = _mismatch(ekf2.detail)
    assert "EKF2_BCOEF_X" in mismatch and "2.5 times" in mismatch
    assert "EKF2_BCOEF_Y" not in mismatch and "EKF2_MCOEF" not in mismatch
    assert out.proposals["EKF2_BCOEF_X"] == 40.0  # the proposal does not follow the log

    out, _ = _run(_flown(default_log, EKF2_DRAG_CTRL=0, **flown))
    assert _finding(out, "drag.ekf2").level == "info"
    assert "Drag fusion was off" in _finding(out, "drag.ekf2").detail

    # a flown MCOEF a third of the proposal warns too
    out, _ = _run(_flown(default_log, EKF2_DRAG_CTRL=1, EKF2_BCOEF_X=40, EKF2_BCOEF_Y=50,
                         EKF2_MCOEF=0.05))
    ekf2 = _finding(out, "drag.ekf2")
    assert ekf2.level == "warning"
    mismatch = _mismatch(ekf2.detail)
    assert "EKF2_MCOEF" in mismatch and "3.0 times" in mismatch and "EKF2_BCOEF" not in mismatch


def test_mismatch_only_at_a_or_b():
    log = drag_flight_log(yaws_deg=(0,), params={"EKF2_DRAG_CTRL": 1, "EKF2_BCOEF_X": 100,
                                                 "EKF2_BCOEF_Y": 100, "EKF2_MCOEF": 0.15})
    out, _ = _run(log)
    assert _finding(out, "drag.ekf2").level == "info"


def test_unresolved_mismatch_compares_with_the_bound(linear_log):
    # the flight shows BCOEF far above the parameter's range, so the bound is its upper limit
    upper = drag.EKF2_LIMITS["EKF2_BCOEF_X"][1]
    base = {"EKF2_DRAG_CTRL": 1, "EKF2_BCOEF_Y": upper, "EKF2_MCOEF": 0.15}
    out, _ = _run(_flown(linear_log, EKF2_BCOEF_X=0.4 * upper, **base))
    ekf2 = _finding(out, "drag.ekf2")
    assert ekf2.level == "warning"
    mismatch = _mismatch(ekf2.detail)
    assert "EKF2_BCOEF_X" in mismatch and "under half" in mismatch
    assert "EKF2_BCOEF_Y" not in mismatch
    for flown in (upper, 1.2 * upper, 0.6 * upper, 0.0):  # 0 turns the body drag model off
        out, _ = _run(_flown(linear_log, EKF2_BCOEF_X=flown, **base))
        assert _finding(out, "drag.ekf2").level == "info", flown


def test_autopilot_wind_shown_with_drag_fusion(default_out):
    out, _ = _run(drag_flight_log(autopilot_wind="drag"))
    detail = _finding(out, "drag.fit").detail
    # the synthetic autopilot's wind is the true one, so both read the same
    assert detail.count("3.6 m/s from 146°") == 2
    assert "solved with the drag" in detail and "autopilot" in detail
    assert "autopilot" not in _finding(default_out, "drag.fit").detail


def test_merge_refuses_a_repeated_proposal():
    into = AnalyzerOutput(proposals={"EKF2_MCOEF": 0.15})
    with pytest.raises(ValueError, match="EKF2_MCOEF"):
        _merge(into, AnalyzerOutput(proposals={"EKF2_MCOEF": 0.2}))


# --- the public logs --------------------------------------------------------------------------
@pytest.mark.reallog
def test_public_logs_are_not_measured(
    quad_log_path, octo_log_path, fifo_clean_path, fifo_vibrating_path, fifo_unstable_path,
    fifo_octo_path, fifo_octo_quiet_path,
):
    from spectra_flight.engine.reader import load_ulog

    topics = (analyzers.required_topics([drag.ANALYZER]) | vehicle.REQUIRED_TOPICS
              | segments.REQUIRED_TOPICS)
    for path in (quad_log_path, octo_log_path, fifo_clean_path, fifo_vibrating_path,
                 fifo_unstable_path, fifo_octo_path, fifo_octo_quiet_path):
        log = load_ulog(path, topics)
        ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
        start = time.perf_counter()
        drag.ANALYZER.run(ctx)
        assert time.perf_counter() - start < 2.0, path.name
        out, _ = run_analyzers(ctx, [drag.ANALYZER])
        found = [(f.id, f.level) for f in out.findings if f.id.startswith("drag.")]
        assert found == [("drag.not_measured", "info")], path.name
        assert "inf" not in out.findings[0].detail, path.name  # an unbounded interval says so
        assert out.measures["drag.grade"] == 0, path.name
        assert _drag_measures(out) == {"drag.grade"}, path.name


# --- the tilt cross-check ---------------------------------------------------------------------
def test_tilt_check_agrees(default_out):
    # the fit's drag projected on the attitude's, -g R[2, :2]: the synthetic flight's drag is
    # exactly the model, so they agree to a fraction of a percent
    f = _finding(default_out, "drag.tilt_check")
    assert f.level == "info" and f.unit == "%"
    assert abs(f.value) < 1.0
    assert "steady level flight" in f.detail and "95 %" in f.detail
    assert "g·sin(tilt)" in f.detail and "tan" not in f.detail


def test_tilt_check_flags_a_scaled_accelerometer():
    # the tilt sees the true drag, the fit sees 1.5 times it
    out, _ = _run(drag_flight_log(accel_scale=1.5))
    f = _finding(out, "drag.tilt_check")
    assert f.level == "warning"
    assert 35.0 < f.value < 60.0


def test_tilt_check_absent_without_steady_level_flight(monkeypatch):
    import tests.synth as synth

    monkeypatch.setattr(synth, "_DRAG_STEADY_S", 2.0)
    out, na = _run(drag_flight_log(speeds=(3,)))
    assert na == []
    assert all(f.id != "drag.tilt_check" for f in out.findings)


def test_tilt_check_needs_enough_steady_samples(default_log):
    from spectra_flight.engine.analyzers.drag import tilt
    from spectra_flight.engine.analyzers.drag.fit import fit_drag
    from spectra_flight.engine.analyzers.drag.samples import prepare_samples

    ctx = AnalysisContext(default_log, detect_vehicle(default_log), segment_flight(default_log))
    s, _ = prepare_samples(ctx)
    fit = fit_drag(s, bootstrap=0)
    check = tilt.tilt_check(s, fit)
    assert check is not None and check.samples >= tilt.MIN_SAMPLES
    short = replace(s, t=s.t[:40], v_ned=s.v_ned[:40], r_bn=s.r_bn[:40], tilt=s.tilt[:40])
    assert tilt.tilt_check(short, replace(fit, predicted=fit.predicted[:40])) is None


def test_tilt_check_warns_only_beyond_20_percent_with_an_interval_off_0(default_log):
    from spectra_flight.engine.analyzers.drag.samples import prepare_samples
    from spectra_flight.engine.analyzers.drag.tilt import TiltCheck

    ctx = AnalysisContext(default_log, detect_vehicle(default_log), segment_flight(default_log))
    s, _ = prepare_samples(ctx)
    for agreement, interval, level in (
        (25.0, (-5.0, 50.0), "info"),  # beyond 20 %, but the interval includes 0
        (-30.0, (-60.0, 2.0), "info"),
        (10.0, (5.0, 15.0), "info"),  # the interval excludes 0, but within 20 %
        (-15.0, (-19.0, -11.0), "info"),
        (25.0, (12.0, 38.0), "warning"),  # both
        (-25.0, (-40.0, -10.0), "warning"),
    ):
        f = drag._tilt_finding(TiltCheck(agreement, interval, 1000), s)
        assert f.level == level, (agreement, interval)
        assert ("They should agree" in f.detail) == (level == "warning")


# --- the body axes flown ----------------------------------------------------------------------
@pytest.mark.parametrize("wind_ne", [(0.0, 0.0), (0.3, -0.2)])  # calm, and 0.36 m/s
def test_a_nose_first_flight_is_not_graded(wind_ne):
    """Yaw following the track puts the air on body x only: body y was not flown, so its drag
    cannot be read, however a small side wind seems to resolve it. No grade, no proposal, and
    no mismatch warning on the BCOEF_Y the log flew with."""
    flown = {"EKF2_DRAG_CTRL": 1, "EKF2_BCOEF_X": 40, "EKF2_BCOEF_Y": 50, "EKF2_MCOEF": 0.15}
    out, na = _run(drag_flight_log(nose_first=True, wind_ne=wind_ne, params=flown))
    assert na == []
    assert out.measures["drag.grade"] < 2
    assert out.proposals == {} and out.proposal_notes == []
    assert {f.level for f in out.findings} == {"info"}
    (f,) = out.findings
    assert f.id == "drag.not_measured"
    assert "body y was not flown" in f.detail and "both body axes" in f.detail


def test_an_axis_not_flown_is_not_read(default_log):
    """The rule behind it, on the default fit with body y's airspeed made 0.4 m/s: not
    resolved, no BCOEF_Y read from it, its proposal says why, and no mismatch on it."""
    from spectra_flight.engine.analyzers.drag.fit import fit_drag
    from spectra_flight.engine.analyzers.drag.limits import body_resolved, flown
    from spectra_flight.engine.analyzers.drag.samples import prepare_samples

    ctx = AnalysisContext(default_log, detect_vehicle(default_log), segment_flight(default_log))
    s, _ = prepare_samples(ctx)
    fit = fit_drag(s, bootstrap=20)
    assert body_resolved(fit) == {"k_x": True, "k_y": True}
    nose = replace(fit, airspeed_p95=np.array([fit.airspeed_p95[0], 0.4]))
    assert flown(nose, "x") and not flown(nose, "y")
    assert body_resolved(nose) == {"k_x": True, "k_y": False}
    text = drag._unresolved(nose, "y")
    assert text.startswith("BCOEF_Y not measured: body y was not flown")
    proposals, notes = drag._proposals(nose)
    assert proposals["EKF2_BCOEF_Y"] == 200.0
    assert any("EKF2_BCOEF_Y" in note and "not flown" in note for note in notes)
    assert drag._mismatches(nose, proposals, {"EKF2_BCOEF_Y": 50.0, "EKF2_DRAG_CTRL": 1.0}) == []
    # flown, the same BCOEF_Y 50 is compared (and matches the fit's 50)
    assert drag._mismatches(fit, drag._proposals(fit)[0], {"EKF2_BCOEF_Y": 50.0}) == []
    assert drag._mismatches(fit, drag._proposals(fit)[0], {"EKF2_BCOEF_Y": 10.0}) != []


# --- proposal details -------------------------------------------------------------------------
def test_proposal_clamps_and_rounding(default_log):
    """A BCOEF above 200 whose interval reaches 200 or below is resolved for EKF2 and held at
    its upper limit; MCOEF has 2 significant figures, so a small one is never 0.00."""
    from spectra_flight.engine.analyzers.drag.fit import fit_drag
    from spectra_flight.engine.analyzers.drag.limits import beyond_ekf2, body_resolved
    from spectra_flight.engine.analyzers.drag.samples import prepare_samples

    ctx = AnalysisContext(default_log, detect_vehicle(default_log), segment_flight(default_log))
    s, _ = prepare_samples(ctx)
    fit = fit_drag(s, bootstrap=20)
    weak = replace(fit, k=np.array([1.0 / 250.0, fit.k[1]]),
                   interval={**fit.interval, "k_x": (1.0 / 400.0, 1.0 / 150.0)},
                   resolved={"k_x": True, "k_y": True})
    assert not beyond_ekf2(weak, "x") and body_resolved(weak)["k_x"]
    proposals, notes = drag._proposals(weak)
    assert proposals["EKF2_BCOEF_X"] == 200.0
    assert "EKF2_BCOEF_X is held at its upper limit, 200: the fit gives 250 kg/m²." in notes

    for mcoef, proposed in ((0.004237, 0.0042), (0.1537, 0.15), (0.0461, 0.046)):
        assert drag._proposals(replace(fit, mcoef=mcoef))[0]["EKF2_MCOEF"] == proposed


def test_low_yaw_spread_says_not_separated_never_assumed_calm(default_out):
    out, _ = _run(drag_flight_log(yaws_deg=(0,)))
    assert "Wind not separated from sensor bias" in _finding(out, "drag.fit").detail
    assert "not separated from sensor bias" in _finding(out, "drag.ekf2").detail  # the grade's
    for found in (out, default_out):
        texts = [t for f in found.findings for t in (f.title, f.detail)]
        assert not any("assumed calm" in t for t in [*texts, *found.proposal_notes])


def test_proposal_notes(default_out, linear_log):
    assert default_out.proposal_notes == ["From the drag fit, grade A."]
    out, _ = _run(linear_log)
    first, *rest = out.proposal_notes
    assert first.startswith("From the drag fit, grade ")
    assert [note.split(" ", 1)[0] for note in rest] == ["EKF2_BCOEF_X", "EKF2_BCOEF_Y"]
    assert all("upper limit" in note and note in _finding(out, "drag.ekf2").detail
               for note in rest)
