import json

import numpy as np
import pytest

from spectra_flight.engine.results import (
    SCHEMA_VERSION,
    Finding,
    PlotPanel,
    PlotSpec,
    Results,
    Segment,
    read_derived,
    read_results,
    write_results,
)
from spectra_flight.engine.signals import Signal


def full_results() -> Results:
    return Results(
        log={"path": "x.ulg", "duration_s": 12.5, "start_time_utc": "2026-01-01T00:00:00Z"},
        vehicle={"class": "multicopter", "n_motors": 4},
        segments=[Segment("armed", "armed", 1.0, 11.0), Segment("mode", "Position", 2.0, 9.0)],
        findings=[
            Finding(
                id="tuning.rate.roll.tracking",
                job="tuning",
                level="warning",
                title="Roll rate tracking",
                detail="RMS error is high.",
                value=0.12,
                unit="rad/s",
                limit=0.1,
                limit_kind="max",
                window=(2.0, 9.0),
                signals=["vehicle_angular_velocity.xyz[0]", "derived:roll_err"],
                plot="rate.roll",
            ),
            Finding(id="summary.fw", job="summary", level="info", title="Firmware"),
            Finding(id="crash.a", job="crash", level="fail", title="Crash"),
        ],
        plots=[
            PlotSpec(
                id="rate.roll",
                job="tuning",
                title="Roll rate",
                panels=[
                    PlotPanel("rad/s", ["a.x", "a.y"], ["measured", "setpoint"]),
                    PlotPanel("rad/s", ["derived:roll_err"]),
                ],
                window=(2.0, 9.0),
            )
        ],
        measures={"rate.roll.tracking_error_rms": 0.12},
        summary={"duration": {"label": "Duration", "value": 12.5, "unit": "s"}},
        not_applicable=[{"analyzer": "drag", "reason": "no airspeed"}],
        events=[
            {"t": 1.0, "kind": "event", "text": "Armed"},
            {"t": 3.0, "kind": "message", "text": "NTRIP: timeout", "level": "warning",
             "count": 4, "t_last": 9.5},
            {"t": 4.0, "kind": "message", "text": "Kill switch", "level": "error"},
        ],
        derived_file="x.results.derived.npz",
        engine_version="0.1.0",
    )


def edit_json(path, fn):
    data = json.loads(path.read_text(encoding="utf-8"))
    fn(data)
    path.write_text(json.dumps(data), encoding="utf-8")


def test_round_trip_every_field(tmp_path):
    r = full_results()
    p = tmp_path / "x.results.json"
    write_results(r, p)
    back = read_results(p)
    assert back == r
    assert isinstance(back.findings[0].window, tuple)
    assert isinstance(back.plots[0].window, tuple)
    assert back.schema_version == SCHEMA_VERSION


def test_worst_level():
    r = full_results()
    assert r.worst_level() == "fail"
    r.findings = [f for f in r.findings if f.level != "fail"]
    assert r.worst_level() == "warning"
    r.findings = []
    assert r.worst_level() == "pass"


def test_nan_and_inf_written_as_null(tmp_path):
    r = full_results()
    r.measures = {"a": float("nan"), "b": float("inf"), "c": -float("inf")}
    r.findings[0].value = float("nan")
    p = tmp_path / "r.json"
    write_results(r, p)
    text = p.read_text(encoding="utf-8")
    assert "NaN" not in text and "Infinity" not in text
    data = json.loads(text)
    assert data["measures"] == {"a": None, "b": None, "c": None}
    assert data["findings"][0]["value"] is None
    assert read_results(p).findings[0].value is None


def test_newer_schema_rejected(tmp_path):
    p = tmp_path / "r.json"
    write_results(full_results(), p)
    edit_json(p, lambda d: d.update(schema_version=SCHEMA_VERSION + 1))
    with pytest.raises(ValueError) as e:
        read_results(p)
    assert str(SCHEMA_VERSION + 1) in str(e.value) and str(SCHEMA_VERSION) in str(e.value)


@pytest.mark.parametrize("key", ["level", "job"])
def test_invalid_finding_values_rejected(tmp_path, key):
    p = tmp_path / "r.json"
    write_results(full_results(), p)
    edit_json(p, lambda d: d["findings"][0].update({key: "bogus"}))
    with pytest.raises(ValueError, match="bogus"):
        read_results(p)


def test_invalid_plot_job_rejected(tmp_path):
    p = tmp_path / "r.json"
    write_results(full_results(), p)
    edit_json(p, lambda d: d["plots"][0].update(job="bogus"))
    with pytest.raises(ValueError, match="bogus"):
        read_results(p)


def test_derived_round_trip(tmp_path):
    t = np.linspace(0.0, 1.0, 7) ** 1.5
    y = np.sin(t * 3.3) + 1e-12
    derived = {
        "roll_err": Signal("roll_err", t, y, "rad/s"),
        "x/y.z": Signal("x/y.z", t[:3], y[:3], ""),
    }
    r = full_results()
    r.derived_file = None
    p = tmp_path / "log.results.json"
    write_results(r, p, derived)
    assert (tmp_path / "log.results.derived.npz").exists()
    assert read_results(p).derived_file == "log.results.derived.npz"
    got = read_derived(p)
    assert set(got) == {"derived:roll_err", "derived:x/y.z"}
    s = got["derived:roll_err"]
    assert s.name == "derived:roll_err"
    np.testing.assert_array_equal(s.t, t)
    np.testing.assert_array_equal(s.y, y)
    assert s.unit == "rad/s"
    s2 = got["derived:x/y.z"]
    np.testing.assert_array_equal(s2.y, y[:3])
    assert s2.unit == ""


def test_no_derived_file(tmp_path):
    r = full_results()
    r.derived_file = None
    p = tmp_path / "log.results.json"
    write_results(r, p)
    assert not list(tmp_path.glob("*.npz"))
    assert read_results(p).derived_file is None
    assert read_derived(p) == {}
