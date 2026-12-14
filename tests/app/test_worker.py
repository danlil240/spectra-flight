from __future__ import annotations

import json
import sys
import time

import pytest

from spectra_flight import __version__
from spectra_flight.app import worker as worker_module
from spectra_flight.app.worker import (
    AnalysisWorker,
    BackgroundTask,
    cache_dir_for,
    cached_results,
    cli_command,
)
from spectra_flight.engine.results import SCHEMA_VERSION, read_results


def collect(w: AnalysisWorker):
    events: dict[str, list] = {"progress": [], "finished": [], "failed": []}
    w.progress.connect(lambda s, f: events["progress"].append((s, f)))
    w.finished.connect(lambda p: events["finished"].append(p))
    w.failed.connect(lambda t: events["failed"].append(t))
    return events


# A fake analysis command: argv = [script, LOG, OUT]; the body runs with `out`, `emit`, `write`.
_PRELUDE = f"""
import json, sys, time, pathlib
out = pathlib.Path(sys.argv[2])
def emit(o):
    print(json.dumps(o) if not isinstance(o, str) else o, flush=True)
def write(name="a.results.json"):
    p = out / name
    meta = {{"schema_version": {SCHEMA_VERSION}, "engine_version": "{__version__}"}}
    p.write_text(json.dumps(meta))
    return p
"""


def fake(body: str):
    def command(log, out):
        return sys.executable, ["-c", _PRELUDE + body, str(log), str(out)]

    return command


@pytest.fixture
def log(tmp_path):
    path = tmp_path / "a.ulg"
    path.write_bytes(b"1234")
    return path


def run(qtbot, w, log, signal):
    with qtbot.waitSignal(signal, timeout=30000):
        w.start(log)


def test_exit_3_emits_failed_with_stderr(qtbot, tmp_path, log):
    body = "sys.stderr.write('boom happened')\nsys.exit(3)"
    w = AnalysisWorker(tmp_path / "c", command=fake(body))
    events = collect(w)
    run(qtbot, w, log, w.failed)
    assert events["finished"] == []
    assert "boom happened" in events["failed"][0] and "exit code 3" in events["failed"][0]
    assert not list((tmp_path / "c" / "results").glob("*"))  # no half-written cache left


def test_exit_1_with_done_line_is_a_finished_analysis(qtbot, tmp_path, log):
    body = "emit({'stage': 'x', 'fraction': 0.5})\np = write()\nemit({'done': str(p)})\nsys.exit(1)"
    w = AnalysisWorker(tmp_path / "c", command=fake(body))
    events = collect(w)
    run(qtbot, w, log, w.finished)
    assert events["failed"] == []
    assert events["progress"] == [("x", 0.5)]
    (path,) = events["finished"]
    assert path == cache_dir_for(log, tmp_path / "c") / "a.results.json" and path.is_file()
    assert list(path.parent.parent.glob("*.tmp*")) == []  # the temporary folder moved
    assert cached_results(path.parent, "a") == path  # a later open reuses it


def test_malformed_lines_are_ignored_and_the_run_completes(qtbot, tmp_path, log):
    body = "\n".join(
        [
            "emit('not json at all')",
            "emit('[1, 2]')",
            "emit({'stage': 's', 'fraction': 'abc'})",
            "emit({'stage': 's', 'fraction': None})",
            "emit({'stage': 'ok', 'fraction': 0.25})",
            "p = write()",
            "emit({'done': str(p)})",
        ]
    )
    w = AnalysisWorker(tmp_path / "c", command=fake(body))
    events = collect(w)
    run(qtbot, w, log, w.finished)
    assert events["progress"] == [("ok", 0.25)]
    assert events["failed"] == []


@pytest.mark.parametrize("done", ["str(out / 'missing.json')", "5", "['x']"])
def test_a_bad_done_path_emits_failed(qtbot, tmp_path, log, done):
    w = AnalysisWorker(tmp_path / "c", command=fake(f"emit({{'done': {done}}})"))
    events = collect(w)
    run(qtbot, w, log, w.failed)
    assert events["finished"] == []
    assert events["failed"]


def test_cancel_kills_a_long_running_process_and_emits_nothing(qtbot, tmp_path, log):
    marker = tmp_path / "survived"
    body = "\n".join(
        [
            "emit({'stage': 'x', 'fraction': 0.1})",
            "time.sleep(2)",
            f"open({str(marker)!r}, 'w').close()",
            "p = write()",
            "emit({'done': str(p)})",
        ]
    )
    w = AnalysisWorker(tmp_path / "c", command=fake(body))
    events = collect(w)
    w.start(log)
    qtbot.waitUntil(lambda: bool(events["progress"]), timeout=30000)  # it is really running
    started = time.monotonic()
    w.cancel()
    assert time.monotonic() - started < 1.0  # does not wait for the process
    assert not w.is_running()
    qtbot.wait(3500)  # longer than the process would have needed to finish
    assert not marker.exists(), "the process was not killed"
    assert events["finished"] == [] and events["failed"] == []
    assert list((tmp_path / "c" / "results").glob("*")) == []  # no cache, no temp folder
    assert cached_results(cache_dir_for(log, tmp_path / "c"), "a") is None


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


# --- development cache invalidation ------------------------------------------------------------
def test_engine_fingerprint_is_stable_and_only_for_dev_versions(monkeypatch):
    monkeypatch.setattr(worker_module, "__version__", "0.1.0.dev0")
    worker_module.engine_fingerprint.cache_clear()
    try:
        first = worker_module.engine_fingerprint()
        assert first == worker_module.engine_fingerprint()
        assert len(first) == 12 and int(first, 16) >= 0
        monkeypatch.setattr(worker_module, "__version__", "0.1.0")
        worker_module.engine_fingerprint.cache_clear()
        assert worker_module.engine_fingerprint() == ""
    finally:
        monkeypatch.undo()
        worker_module.engine_fingerprint.cache_clear()


def test_a_changed_fingerprint_gives_another_cache_folder_and_misses(
    qtbot, tmp_path, log, monkeypatch
):
    monkeypatch.setattr(worker_module, "engine_fingerprint", lambda: "aaaa")
    old = cache_dir_for(log, tmp_path / "c")
    write_cached(old)
    assert cached_results(old, "a") is not None
    monkeypatch.setattr(worker_module, "engine_fingerprint", lambda: "bbbb")
    new = cache_dir_for(log, tmp_path / "c")
    assert new != old and new.name.endswith("-bbbb")
    body = "p = write()\nemit({'done': str(p)})"
    w = AnalysisWorker(tmp_path / "c", command=fake(body))
    events = collect(w)
    run(qtbot, w, log, w.finished)  # the engine ran: the old entry was not served
    assert events["finished"] == [new / "a.results.json"]


def test_start_without_the_cache_runs_the_analysis_even_with_a_valid_entry(qtbot, tmp_path, log):
    write_cached(cache_dir_for(log, tmp_path / "c"))
    body = "emit({'stage': 'again', 'fraction': 0.5})\np = write()\nemit({'done': str(p)})"
    w = AnalysisWorker(tmp_path / "c", command=fake(body))
    events = collect(w)
    with qtbot.waitSignal(w.finished, timeout=30000):
        w.start(log, use_cache=False)
    assert events["progress"] == [("again", 0.5)]


def test_reopening_right_after_cancel_does_not_collide_with_the_dying_run(qtbot, tmp_path, log):
    # The first run holds a file open in its output folder (on Windows the folder cannot be
    # removed until the killed process is really gone); a new run must start at once anyway.
    slow = "\n".join(
        [
            "h = open(out / 'held.bin', 'wb')",
            "h.write(b'x' * 1000); h.flush()",
            "emit({'stage': 'holding', 'fraction': 0.1})",
            "time.sleep(30)",
        ]
    )
    first = AnalysisWorker(tmp_path / "c", command=fake(slow))
    first_events = collect(first)
    first.start(log)
    qtbot.waitUntil(lambda: bool(first_events["progress"]), timeout=30000)
    first.cancel()

    quick = "p = write()\nemit({'done': str(p)})"
    second = AnalysisWorker(tmp_path / "c", command=fake(quick))
    events = collect(second)
    with qtbot.waitSignal(second.finished, timeout=30000):
        second.start(log)
    assert events["failed"] == []
    assert cached_results(cache_dir_for(log, tmp_path / "c"), "a") is not None
    # once the killed process has ended, nothing but the cache folder is left
    results = tmp_path / "c" / "results"
    qtbot.waitUntil(lambda: len(list(results.iterdir())) == 1, timeout=10000)


def test_cache_dir_changes_with_the_check_file(tmp_path):
    log = tmp_path / "a.ulg"
    log.write_bytes(b"1234")
    checks = tmp_path / "checks.yaml"
    checks.write_text("checks: []\n")
    plain = cache_dir_for(log, tmp_path / "c")
    with_checks = cache_dir_for(log, tmp_path / "c", checks)
    assert with_checks != plain and with_checks.name.startswith(plain.name + "-c")
    assert cache_dir_for(log, tmp_path / "c", checks) == with_checks
    checks.write_text("checks: []\n# edited\n")
    assert cache_dir_for(log, tmp_path / "c", checks) != with_checks
    # a check file that is not there still gets a folder: the analysis runs and says so
    assert cache_dir_for(log, tmp_path / "c", tmp_path / "no.yaml") != plain


def test_the_cli_command_carries_the_check_file(tmp_path):
    program, args = cli_command(tmp_path / "a.ulg", tmp_path / "out", tmp_path / "checks.yaml")
    assert args[args.index("--checks") + 1] == str(tmp_path / "checks.yaml")
    assert "--checks" not in cli_command(tmp_path / "a.ulg", tmp_path / "out")[1]


def test_a_worker_with_a_check_file_caches_apart_from_one_without(qtbot, tmp_path, log):
    checks = tmp_path / "checks.yaml"
    checks.write_text("checks: []\n")
    body = "emit({'done': str(write())})"
    w = AnalysisWorker(tmp_path / "c", command=fake(body), checks=checks)
    events = collect(w)
    run(qtbot, w, log, w.finished)
    (path,) = events["finished"]
    assert path.parent == cache_dir_for(log, tmp_path / "c", checks)
    assert cached_results(cache_dir_for(log, tmp_path / "c"), "a") is None


def test_the_fast_fit_has_its_own_results_and_reaches_the_cli(tmp_path):
    log = tmp_path / "a.ulg"
    log.write_bytes(b"1234")
    plain = cache_dir_for(log, tmp_path / "c")
    assert cache_dir_for(log, tmp_path / "c", fast_fit=True).name == plain.name + "-fast"
    args = AnalysisWorker(tmp_path / "c", fast_fit=True)._command(log, tmp_path / "out")[1]
    assert args[args.index("--fit") + 1] == "fast"
    assert "--fit" not in AnalysisWorker(tmp_path / "c")._command(log, tmp_path / "out")[1]


def test_a_fast_result_is_stored_apart_from_the_accurate_one(qtbot, tmp_path):
    log = tmp_path / "a.ulg"
    log.write_bytes(b"1234")
    w = AnalysisWorker(tmp_path / "c", command=fake("emit({'done': str(write())})"),
                       fast_fit=True)
    with qtbot.waitSignal(w.finished, timeout=10000):
        w.start(log)
    assert cached_results(cache_dir_for(log, tmp_path / "c", fast_fit=True), "a") is not None
    assert cached_results(cache_dir_for(log, tmp_path / "c"), "a") is None


def test_cache_dir_changes_with_the_vehicle_file_and_the_mass(tmp_path):
    log = tmp_path / "a.ulg"
    log.write_bytes(b"1234")
    vehicle = tmp_path / "quad.yaml"
    vehicle.write_text("mass_kg: 2.1\n")
    root = tmp_path / "c"
    plain = cache_dir_for(log, root)
    with_vehicle = cache_dir_for(log, root, vehicle=vehicle)
    assert with_vehicle != plain and with_vehicle.name.startswith(plain.name + "-v")
    assert cache_dir_for(log, root, vehicle=vehicle) == with_vehicle
    vehicle.write_text("mass_kg: 2.3\n")  # an edited vehicle file is a new analysis
    assert cache_dir_for(log, root, vehicle=vehicle) != with_vehicle
    heavy = cache_dir_for(log, root, mass_kg=2.5)
    assert heavy != plain and heavy.name.startswith(plain.name + "-m")
    assert cache_dir_for(log, root, mass_kg=2.5) == heavy
    assert cache_dir_for(log, root, mass_kg=2.6) != heavy
    # the check file and the vehicle file are told apart even when they are the same path
    assert cache_dir_for(log, root, vehicle) != cache_dir_for(log, root, vehicle=vehicle)


def test_the_cli_command_carries_the_vehicle_file_and_the_mass(tmp_path):
    _, args = cli_command(
        tmp_path / "a.ulg", tmp_path / "out", vehicle=tmp_path / "quad.yaml", mass_kg=0.1 + 0.2
    )
    assert args[args.index("--vehicle") + 1] == str(tmp_path / "quad.yaml")
    assert float(args[args.index("--mass-kg") + 1]) == 0.1 + 0.2  # exactly, no rounding
    plain = cli_command(tmp_path / "a.ulg", tmp_path / "out")[1]
    assert "--vehicle" not in plain and "--mass-kg" not in plain


def test_a_worker_passes_the_vehicle_file_and_the_mass_on(qtbot, tmp_path, log):
    vehicle = tmp_path / "quad.yaml"
    vehicle.write_text("mass_kg: 2.1\n")
    w = AnalysisWorker(tmp_path / "c", vehicle=vehicle, mass_kg=2.4)
    program, args = w._command(log, tmp_path / "out")
    assert args[args.index("--vehicle") + 1] == str(vehicle)
    assert float(args[args.index("--mass-kg") + 1]) == 2.4
    body = "emit({'done': str(write())})"
    w = AnalysisWorker(tmp_path / "c", command=fake(body), vehicle=vehicle, mass_kg=2.4)
    events = collect(w)
    run(qtbot, w, log, w.finished)
    (path,) = events["finished"]
    assert path.parent == cache_dir_for(log, tmp_path / "c", vehicle=vehicle, mass_kg=2.4)


def test_an_edit_of_the_same_size_and_mtime_is_a_new_cache_dir(tmp_path):
    import os

    log = tmp_path / "a.ulg"
    log.write_bytes(b"1234")
    for role in ("checks", "vehicle"):
        path = tmp_path / f"{role}.yaml"
        path.write_text("mass_kg: 2.1\n")
        stat = path.stat()
        before = cache_dir_for(log, tmp_path / "c", **{role: path})
        path.write_text("mass_kg: 2.3\n")
        os.utime(path, ns=(stat.st_atime_ns, stat.st_mtime_ns))  # one file-time tick
        assert cache_dir_for(log, tmp_path / "c", **{role: path}) != before


def test_cli_command_with_a_model(tmp_path):
    _, args = cli_command(tmp_path / "a.ulg", tmp_path / "out", model=tmp_path / "m.yaml")
    assert args[args.index("--model") + 1] == str(tmp_path / "m.yaml")
    assert "--model" not in cli_command(tmp_path / "a.ulg", tmp_path / "out")[1]


def test_the_cache_follows_the_model_file(tmp_path):
    log = tmp_path / "a.ulg"
    log.write_bytes(b"1234")
    model = tmp_path / "m.yaml"
    model.write_text("a: 1\n")
    root = tmp_path / "c"
    plain = cache_dir_for(log, root)
    with_model = cache_dir_for(log, root, model=model)
    assert with_model != plain and with_model.name.startswith(plain.name + "-d")
    assert cache_dir_for(log, root, model=model) == with_model
    other = tmp_path / "other.yaml"
    other.write_text("a: 1\n")
    assert cache_dir_for(log, root, model=other) != with_model  # another file
    model.write_text("a: 2\n")  # the same path, other content
    assert cache_dir_for(log, root, model=model) != with_model
    assert cache_dir_for(log, root, model=None) == plain
    # told apart from the other file roles even for one path
    assert cache_dir_for(log, root, vehicle=model) != cache_dir_for(log, root, model=model)


def test_a_worker_passes_the_model_file_on(qtbot, tmp_path, log):
    model = tmp_path / "m.yaml"
    model.write_text("a: 1\n")
    w = AnalysisWorker(tmp_path / "c", model=model)
    _, args = w._command(log, tmp_path / "out")
    assert args[args.index("--model") + 1] == str(model)
    w = AnalysisWorker(tmp_path / "c", command=fake("emit({'done': str(write())})"), model=model)
    events = collect(w)
    run(qtbot, w, log, w.finished)
    (path,) = events["finished"]
    assert path.parent == cache_dir_for(log, tmp_path / "c", model=model)
