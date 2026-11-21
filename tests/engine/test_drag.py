"""The drag job: the drag_fit analyzer's findings, measures and plots, on synthetic drag flights
with known coefficients and wind, then on the public logs."""

from __future__ import annotations

import time

import numpy as np
import pytest

from spectra_flight.engine import analyzers, segments, vehicle
from spectra_flight.engine.analyzers import drag
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from spectra_flight.engine.vehicle_file import VehicleData, with_mass
from tests.synth import drag_flight_log

MEASURES = {
    "drag.bcoef_x", "drag.bcoef_y", "drag.mcoef", "drag.cda_x_m2", "drag.cda_y_m2",
    "drag.cd_x", "drag.cd_y", "drag.wind_speed_ms", "drag.airspeed_max_ms",
    "drag.fit_rms_ms2", "drag.grade",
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
    assert drag.ANALYZERS == [drag.ANALYZER]
    assert drag.ANALYZER.name == "drag_fit" and drag.ANALYZER.job == "drag"
    assert drag.ANALYZER.vehicle_classes == ("multicopter",)


def test_the_job_is_registered_and_its_measures_declared():
    assert all(a in analyzers.ALL and a.job == "drag" for a in drag.ANALYZERS)
    known = analyzers.catalogue()
    assert {name for name in known if name.startswith("drag.")} == MEASURES
    assert known["drag.bcoef_x"][1] == "drag"
    assert all(known[name][0].selection == "flight" for name in MEASURES)
    assert known["drag.bcoef_x"][0].unit == "kg/m^2"
    assert known["drag.mcoef"][0].unit == "1/s"


# --- the default flight -----------------------------------------------------------------------
def test_default_flight(default_out):
    out = default_out
    ids = {f.id for f in out.findings}
    assert ids == {"drag.fit", "drag.body.x", "drag.body.y", "drag.momentum"}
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
    assert out.measures["drag.airspeed_max_ms"] > 8.0
    # no mass, no areas: no CdA, no Cd
    assert _drag_measures(out) == {
        "drag.bcoef_x", "drag.bcoef_y", "drag.mcoef", "drag.wind_speed_ms",
        "drag.airspeed_max_ms", "drag.fit_rms_ms2", "drag.grade",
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


def test_slow_flight_says_what_to_fly():
    # calm air: the airspeed is the ground speed, 2 m/s at most
    out, na = _run(drag_flight_log(speeds=(1, 2), wind_ne=(0, 0)))
    assert na == []
    (f,) = out.findings
    assert (f.id, f.level, f.value) == ("drag.not_measured", "info", None)
    assert "airspeed" in f.detail
    assert "nose first" in f.detail and "two perpendicular lines" in f.detail
    # no drag numbers: the grade (0 = none) is the only measure
    assert out.measures["drag.grade"] == 0
    assert _drag_measures(out) == {"drag.grade"}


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
