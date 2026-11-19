from __future__ import annotations

import json

import pytest

from spectra_flight import __version__
from spectra_flight.app import worker as worker_module
from spectra_flight.app.worker import (
    AnalysisWorker,
    BackgroundTask,
    cache_dir_for,
    cached_results,
)
from spectra_flight.engine.results import SCHEMA_VERSION, read_results


def collect(w: AnalysisWorker):
    events: dict[str, list] = {"progress": [], "finished": [], "failed": []}
    w.progress.connect(lambda s, f: events["progress"].append((s, f)))
    w.finished.connect(lambda p: events["finished"].append(p))
    w.failed.connect(lambda t: events["failed"].append(t))
    return events


def test_missing_file_emits_failed(qtbot, tmp_path):
    w = AnalysisWorker(tmp_path / "cache")
    events = collect(w)
    with qtbot.waitSignal(w.failed, timeout=5000):
        w.start(tmp_path / "nope.ulg")
    assert events["finished"] == []
    assert "nope.ulg" in events["failed"][0]


def test_unparsable_file_emits_failed_with_stderr_and_code(qtbot, tmp_path):
    bad = tmp_path / "bad.ulg"
    bad.write_bytes(b"this is not a ulog")
    w = AnalysisWorker(tmp_path / "cache")
    events = collect(w)
    with qtbot.waitSignal(w.failed, timeout=30000):
        w.start(bad)
    assert events["finished"] == []
    text = events["failed"][0]
    assert "bad.ulg" in text
    assert "exit code 2" in text


def test_cancel_emits_nothing(qtbot, tmp_path):
    bad = tmp_path / "bad.ulg"
    bad.write_bytes(b"this is not a ulog")
    w = AnalysisWorker(tmp_path / "cache")
    events = collect(w)
    w.start(bad)
    w.cancel()
    qtbot.wait(300)
    assert events == {"progress": [], "finished": [], "failed": []}
    assert not w.is_running()


def test_cache_dir_changes_with_the_file(tmp_path):
    log = tmp_path / "a.ulg"
    log.write_bytes(b"1234")
    first = cache_dir_for(log, tmp_path / "c")
    log.write_bytes(b"12345")
    assert cache_dir_for(log, tmp_path / "c") != first
    assert first.parent == tmp_path / "c" / "results"
    assert first.name.startswith("a-4-")


def write_cached(directory, **overrides):
    directory.mkdir(parents=True)
    data = {"schema_version": SCHEMA_VERSION, "engine_version": __version__, **overrides}
    path = directory / "a.results.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def test_cached_results_requires_current_schema_and_engine(tmp_path):
    ok = write_cached(tmp_path / "ok")
    assert cached_results(ok.parent, "a") == ok
    old = write_cached(tmp_path / "old", schema_version=0)
    assert cached_results(old.parent, "a") is None
    other_engine = write_cached(tmp_path / "eng", engine_version="0.0.0")
    assert cached_results(other_engine.parent, "a") is None
    no_derived = write_cached(tmp_path / "miss", derived_file="x.npz")
    assert cached_results(no_derived.parent, "a") is None
    assert cached_results(tmp_path / "empty", "a") is None
    broken = tmp_path / "broken"
    broken.mkdir()
    (broken / "a.results.json").write_text("{not json", encoding="utf-8")
    assert cached_results(broken, "a") is None


def test_cache_hit_emits_finished_without_a_process(qtbot, tmp_path):
    log = tmp_path / "a.ulg"
    log.write_bytes(b"1234")
    cached = write_cached(cache_dir_for(log, tmp_path / "cache"))
    w = AnalysisWorker(tmp_path / "cache")
    events = collect(w)
    w.start(log)
    assert events["finished"] == [cached]
    assert events["progress"] == [] and not w.is_running()


def test_default_cache_root_is_used_when_none_given(qtbot):
    w = AnalysisWorker()
    assert w._cache_root == worker_module.default_cache_root()


def test_background_task_reports_result_and_error(qtbot):
    ok = BackgroundTask(lambda: 41 + 1, tag="t")
    with qtbot.waitSignal(ok.signals.done, timeout=5000) as blocker:
        ok.start()
    assert blocker.args == ["t", 42]

    def boom():
        raise RuntimeError("no")

    bad = BackgroundTask(boom, tag="u")
    with qtbot.waitSignal(bad.signals.failed, timeout=5000) as blocker:
        bad.start()
    assert blocker.args == ["u", "RuntimeError: no"]


@pytest.mark.reallog
def test_real_cli_run_then_cache_reuse(qtbot, quad_log_path, tmp_path):
    cache = tmp_path / "cache"
    w = AnalysisWorker(cache)
    events = collect(w)
    with qtbot.waitSignal(w.finished, timeout=120000):
        w.start(quad_log_path)
    assert events["failed"] == []
    assert events["progress"], "expected progress before finished"
    fractions = [f for _, f in events["progress"]]
    assert fractions == sorted(fractions) and 0.0 <= fractions[0] and fractions[-1] <= 1.0
    (path,) = events["finished"]
    assert path.parent.parent == cache / "results"
    assert read_results(path).findings

    second = AnalysisWorker(cache)
    again = collect(second)
    second.start(quad_log_path)
    assert again["finished"] == [path]
    assert again["progress"] == []
