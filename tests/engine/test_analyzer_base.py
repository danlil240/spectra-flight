import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers.base import (
    AnalysisContext,
    Analyzer,
    AnalyzerOutput,
    NotApplicable,
    run_analyzers,
)
from spectra_flight.engine.results import Finding, PlotPanel, PlotSpec
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.signals import Signal
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import quad_hover_log


@pytest.fixture(scope="module")
def ctx():
    log = quad_hover_log()
    return AnalysisContext(log, detect_vehicle(log), segment_flight(log))


def _analyzer(name, run, classes=("*",), job="summary", canonicals=()):
    return Analyzer(name, job, classes, canonicals, run)


def _finding(fid, job="summary"):
    return Finding(id=fid, job=job, level="info", title=fid)


def test_outputs_are_merged(ctx):
    sig = Signal("derived:x", np.arange(3.0), np.zeros(3))

    def first(_):
        return AnalyzerOutput(
            findings=[_finding("a.one")],
            plots=[PlotSpec("a.plot", "summary", "A", [PlotPanel("y", ["s"])])],
            measures={"a.m": 1.0},
            summary={"k": {"label": "K", "value": 1, "unit": ""}},
            events=[{"t": 1.0, "kind": "event", "text": "x"}],
            derived={"x": sig},
        )

    def second(_):
        return AnalyzerOutput(findings=[_finding("b.one")], measures={"b.m": 2.0})

    out, not_applicable = run_analyzers(ctx, [_analyzer("a", first), _analyzer("b", second)])
    assert [f.id for f in out.findings] == ["a.one", "b.one"]
    assert [p.id for p in out.plots] == ["a.plot"]
    assert out.measures == {"a.m": 1.0, "b.m": 2.0}
    assert "k" in out.summary
    assert out.events == [{"t": 1.0, "kind": "event", "text": "x"}]
    assert out.derived == {"x": sig}
    assert not_applicable == []


def test_vehicle_class_filtering(ctx):
    ran = []

    def run(_):
        ran.append(1)
        return AnalyzerOutput()

    out, not_applicable = run_analyzers(
        ctx,
        [
            _analyzer("mc", run, ("multicopter",)),
            _analyzer("fw", run, ("fixed_wing", "vtol")),
            _analyzer("any", run),
        ],
    )
    assert len(ran) == 2
    assert [n["analyzer"] for n in not_applicable] == ["fw"]
    assert "multicopter" in not_applicable[0]["reason"]
    assert "fixed_wing" in not_applicable[0]["reason"]


def test_not_applicable_is_reported_with_its_reason(ctx):
    def run(_):
        raise NotApplicable("no rate setpoint in the log")

    out, not_applicable = run_analyzers(ctx, [_analyzer("rates", run)])
    assert not_applicable == [{"analyzer": "rates", "reason": "no rate setpoint in the log"}]
    assert out.findings == []


def test_exception_becomes_a_warning_and_the_rest_still_run(ctx):
    def broken(_):
        raise KeyError("boom")

    def fine(_):
        return AnalyzerOutput(findings=[_finding("ok.one")], measures={"ok.m": 3.0})

    out, not_applicable = run_analyzers(
        ctx, [_analyzer("bad", broken, job="tuning"), _analyzer("good", fine)]
    )
    error = out.findings[0]
    assert error.id == "engine.bad.error"
    assert error.level == "warning"
    assert error.job == "tuning"
    assert error.title == "Analyzer bad failed"
    assert error.detail.startswith("KeyError")
    assert "boom" in error.detail
    assert [f.id for f in out.findings] == ["engine.bad.error", "ok.one"]
    assert out.measures == {"ok.m": 3.0}
    assert not_applicable == []


@pytest.mark.parametrize(
    "first, second",
    [
        (AnalyzerOutput(findings=[_finding("dup")]), AnalyzerOutput(findings=[_finding("dup")])),
        (
            AnalyzerOutput(plots=[PlotSpec("p", "summary", "P", [])]),
            AnalyzerOutput(plots=[PlotSpec("p", "summary", "P", [])]),
        ),
        (AnalyzerOutput(measures={"m": 1.0}), AnalyzerOutput(measures={"m": 2.0})),
    ],
    ids=["finding", "plot", "measure"],
)
def test_duplicates_across_analyzers_raise(ctx, first, second):
    with pytest.raises(ValueError, match="dup|'p'|'m'"):
        run_analyzers(
            ctx, [_analyzer("a", lambda _: first), _analyzer("b", lambda _: second)]
        )


def test_registry_lists_the_summary_analyzer_and_its_topics():
    assert [a.name for a in analyzers.ALL][0] == "summary"
    topics = analyzers.required_topics(analyzers.ALL)
    assert {"vehicle_imu_status", "battery_status", "vehicle_local_position"} <= topics
    assert analyzers.required_topics([]) == set()
    assert analyzers.required_topics(
        [_analyzer("x", lambda _: AnalyzerOutput(), canonicals=("battery.voltage",))]
    ) == {"battery_status"}


def test_partial_not_applicable_reasons_join_the_list_beside_the_output(ctx):
    def run(_):
        out = AnalyzerOutput(findings=[_finding("a.one")])
        out.not_applicable.append("axis two: no data")
        return out

    merged, na = run_analyzers(ctx, [_analyzer("partial", run)])
    assert [f.id for f in merged.findings] == ["a.one"]
    assert na == [{"analyzer": "partial", "reason": "axis two: no data"}]
