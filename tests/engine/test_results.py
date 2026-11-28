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
    referenced_topics,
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
                measures={"rate.roll.tracking_error_ratio": 0.15},
                check="Roll rate tracking",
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
        checks={
            "file": "default",
            "vehicle": "",
            "results": [{
                "name": "Roll rate tracking", "measure": "rate.roll.tracking_error_ratio",
                "value": 1.2, "outcome": "warning", "finding": "tuning.rate.roll.tracking",
            }],
        },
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


def test_shared_time_vectors_are_stored_once(tmp_path):
    t = np.linspace(0.0, 10.0, 1001)
    derived = {
        f"attitude.{axis}.{kind}": Signal(f"derived:attitude.{axis}.{kind}", t.copy(),
                                          np.full(len(t), float(i)), "rad")
        for i, (axis, kind) in enumerate(
            (a, k) for a in ("roll", "pitch", "yaw") for k in ("setpoint", "measured", "error")
        )
    }
    derived["step"] = Signal("derived:step", t[:50] / 100, np.ones(50), "")
    derived["step_hi"] = Signal("derived:step_hi", t[:50] / 100, np.ones(50) * 2, "")
    derived["other"] = Signal("derived:other", t + 1e-9, np.zeros(len(t)), "")  # not identical
    r = full_results()
    p = tmp_path / "log.results.json"
    write_results(r, p, derived)
    with np.load(tmp_path / "log.results.derived.npz") as npz:
        stored_t = [k for k in npz.files if k.endswith("/t")]
    assert len(stored_t) == 3  # one per distinct time vector
    got = read_derived(p)
    assert set(got) == {f"derived:{name}" for name in derived}
    for name, sig in derived.items():
        back = got[f"derived:{name}"]
        np.testing.assert_array_equal(back.t, sig.t)
        np.testing.assert_array_equal(back.y, sig.y)
        assert back.unit == sig.unit


def test_a_derived_file_without_time_references_still_reads(tmp_path):
    # files written before time vectors were shared hold one "<name>/t" per signal
    r = full_results()
    r.derived_file = "old.npz"
    p = tmp_path / "log.results.json"
    write_results(r, p)
    t = np.arange(4.0)
    np.savez_compressed(
        tmp_path / "old.npz",
        **{"a/t": t, "a/y": t * 2, "b/t": t, "b/y": t * 3},
        __units__=np.array([json.dumps({"a": "m", "b": "s"})]),
    )
    got = read_derived(p)
    np.testing.assert_array_equal(got["derived:b"].t, t)
    np.testing.assert_array_equal(got["derived:b"].y, t * 3)
    assert got["derived:a"].unit == "m"


def test_no_derived_file(tmp_path):
    r = full_results()
    r.derived_file = None
    p = tmp_path / "log.results.json"
    write_results(r, p)
    assert not list(tmp_path.glob("*.npz"))
    assert read_results(p).derived_file is None
    assert read_derived(p) == {}


def test_unknown_keys_from_a_newer_engine_are_ignored(tmp_path):
    # Optional additions keep SCHEMA_VERSION, so an older reader must accept them.
    p = tmp_path / "r.json"
    write_results(full_results(), p)

    def add_keys(d):
        d["future_top"] = 1
        d["findings"][0]["future_finding"] = "x"
        d["plots"][0]["future_plot"] = [1]
        d["plots"][0]["panels"][0]["future_panel"] = None
        d["segments"][0]["future_segment"] = 2.0

    edit_json(p, add_keys)
    r = read_results(p)
    assert r.findings[0].id == "tuning.rate.roll.tracking"
    assert r.plots[0].panels[0].signals == ["a.x", "a.y"]
    assert r.segments[0] == Segment("armed", "armed", 1.0, 11.0)


@pytest.mark.parametrize(
    "corrupt",
    [
        lambda d: d.pop("findings"),
        lambda d: d["findings"][0].pop("title"),
        lambda d: d["findings"].append(5),
        lambda d: d["plots"][0].update(panels=None),
        lambda d: d["segments"][0].pop("t0"),
        lambda d: d.update(log=None) or d.pop("vehicle"),
    ],
    ids=["no-findings", "finding-no-title", "finding-not-object", "panels-null",
         "segment-no-t0", "no-vehicle"],
)
def test_a_malformed_file_raises_value_error_naming_the_file(tmp_path, corrupt):
    p = tmp_path / "r.json"
    write_results(full_results(), p)
    edit_json(p, corrupt)
    with pytest.raises(ValueError, match="r.json"):
        read_results(p)


def test_a_file_that_is_not_an_object_raises_value_error(tmp_path):
    p = tmp_path / "r.json"
    p.write_text("[1, 2]", encoding="utf-8")
    with pytest.raises(ValueError, match="r.json"):
        read_results(p)


def test_referenced_topics_are_the_log_topics_of_findings_and_plots():
    r = full_results()
    r.findings[1].signals = ["battery_status#1.voltage_v", "bad ref"]
    assert referenced_topics(r) == {"vehicle_angular_velocity", "a", "battery_status"}


def test_panel_x_round_trips_and_defaults_to_time(tmp_path):
    r = full_results()
    r.plots[0].panels = [
        PlotPanel("m", ["derived:step"], x="lag"),
        PlotPanel("rad/s", ["a.x"]),
    ]
    p = tmp_path / "r.json"
    write_results(r, p)
    back = read_results(p)
    assert [panel.x for panel in back.plots[0].panels] == ["lag", "time"]

    def drop_x(d):
        for plot in d["plots"]:
            for panel in plot["panels"]:
                panel.pop("x", None)

    edit_json(p, drop_x)
    assert {panel.x for plot in read_results(p).plots for panel in plot.panels} == {"time"}


def test_invalid_panel_x_rejected(tmp_path):
    p = tmp_path / "r.json"
    write_results(full_results(), p)
    edit_json(p, lambda d: d["plots"][0]["panels"][0].update(x="bogus"))
    with pytest.raises(ValueError, match="bogus"):
        read_results(p)


def test_a_file_from_before_checks_reads_with_the_new_fields_empty(tmp_path):
    r = full_results()
    p = tmp_path / "x.results.json"
    write_results(r, p)
    data = json.loads(p.read_text())
    del data["checks"]
    for f in data["findings"]:
        del f["measures"], f["check"]
    p.write_text(json.dumps(data))
    back = read_results(p)
    assert back.checks is None
    assert all(f.measures == {} and f.check is None for f in back.findings)


def test_a_model_block_round_trips(tmp_path):
    r = full_results()
    r.model = {
        "eff_x": {"value": 200.0, "interval": [195.0, 205.0], "grade": "A",
                  "source": "identified", "unit": "rad/s^2/m", "note": None},
        "inertia_zz": {"value": None, "interval": None, "grade": "none",
                       "source": "not_determined", "unit": "kg m^2",
                       "note": "needs the vehicle file's torque_to_thrust_m"},
    }
    p = tmp_path / "x.results.json"
    write_results(r, p)
    assert read_results(p) == r


def test_a_file_without_a_model_block_reads_with_none(tmp_path):
    p = tmp_path / "x.results.json"
    write_results(full_results(), p)
    edit_json(p, lambda d: d.pop("model"))
    assert read_results(p).model is None


def test_a_model_block_that_is_not_a_mapping_is_rejected(tmp_path):
    p = tmp_path / "r.json"
    write_results(full_results(), p)
    edit_json(p, lambda d: d.update(model=[1, 2]))
    with pytest.raises(ValueError, match="r.json"):
        read_results(p)


def _validation_block() -> dict:
    axis = {"windows": 120, "accel_error": 0.31, "error": 0.05, "bias_pct": None, "grade": "A",
            "note": ""}
    return {
        "model_sha256": "ab" * 32, "scope": "holdout",
        "scope_note": "Scored the held-out spans (2, 40 s) of a flight in the model.",
        "scored_s": 38.5, "spans": [[60.0, 80.0], [100.0, 120.0]], "trim": [0.3, None, -0.1],
        "trim_source": "model file", "axes": {"roll": axis},
        "regimes": {"hover": {"roll": {**axis, "windows": 3, "grade": "none",
                                       "note": "too few windows (3)"}}},
    }


def test_a_validation_block_round_trips(tmp_path):
    r = full_results()
    r.validation = _validation_block()
    p = tmp_path / "x.results.json"
    write_results(r, p)
    assert read_results(p) == r


def test_a_file_without_a_validation_block_reads_with_none(tmp_path):
    p = tmp_path / "x.results.json"
    write_results(full_results(), p)
    edit_json(p, lambda d: d.pop("validation"))
    assert read_results(p).validation is None


def test_a_validation_block_that_is_not_a_mapping_is_rejected(tmp_path):
    p = tmp_path / "r.json"
    write_results(full_results(), p)
    edit_json(p, lambda d: d.update(validation=[1, 2]))
    with pytest.raises(ValueError, match="r.json"):
        read_results(p)


def test_a_validation_finding_reads():
    from spectra_flight.engine.results import JOBS

    assert JOBS == ("summary", "tuning", "crash", "commands", "drag", "model", "validation")


def test_a_crash_block_round_trips_and_defaults_to_none(tmp_path):
    r = full_results()
    r.crash = {
        "detected": True,
        "severity": "crash",
        "t_onset": 42.3,
        "t_event": 43.1,
        "window": [32.3, 46.1],
        "triggers": [{"kind": "attitude_failure", "t": 43.1, "detail": "Roll failure"}],
        "timeline": [{"t": 42.0, "dt_onset": -0.3, "category": "hardware", "text": "Motor pin"}],
        "suspects": [{"key": "motor_failure", "status": "strong", "rank": 1}],
    }
    p = tmp_path / "x.results.json"
    write_results(r, p)
    assert read_results(p) == r

    edit_json(p, lambda d: d.pop("crash"))
    assert read_results(p).crash is None

    edit_json(p, lambda d: d.update(crash=[1, 2]))
    with pytest.raises(ValueError, match="x.results.json"):
        read_results(p)
