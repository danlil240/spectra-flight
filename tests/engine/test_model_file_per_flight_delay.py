"""Per-flight transport delays in the model file (review finding H).

When the fit adopts a transport delay per flight (the logs' logging or transport delays differ),
the model file must keep each fitted flight's delay, read it back, and validation must predict a
flight of the model with its own delay. A new flight is predicted with the model's tau_d.
"""

from __future__ import annotations

import dataclasses
from pathlib import Path

import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers.model.build import build_model
from spectra_flight.engine.model_file import (
    ModelFileError,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.validation import score_log
from tests import synth

_DELAYS = (0.004, 0.020)


def _log(seed: int, tau_d: float):
    return synth.model_flight_log(seed=seed, duration_s=90.0, rate_hz=250.0,
                                  motor_rate_hz=250.0, tau_d=tau_d, tau_m=0.040,
                                  gyro_feedback_noise=0.0)


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("delays")
    logs, paths = {}, []
    for i, (seed, tau_d) in enumerate(zip((5, 6), _DELAYS, strict=True)):
        p = tmp / f"flight{i}.ulg"
        p.write_bytes(f"flight {i}".encode())
        logs[p.name] = _log(seed, tau_d)
        paths.append(p)
    mp = pytest.MonkeyPatch()
    try:
        mp.setattr(pipeline, "load_ulog", lambda path, topics=None: logs[Path(path).name])
        model, _ = build_model(paths, None)
    finally:
        mp.undo()
    return model, logs, tmp


def test_each_fitted_flight_keeps_its_transport_delay(built):
    model, _, _ = built
    delays = [f.get("tau_d_s") for f in model.flights]
    assert all(d is not None for d in delays), model.flights
    for got, want in zip(delays, _DELAYS, strict=True):
        assert got == pytest.approx(want, abs=0.004), delays


def test_the_delays_survive_writing_and_reading(built):
    model, _, tmp = built
    path = tmp / "m.model.yaml"
    write_model_file(model, path)
    back = read_model_file(path)
    assert [f.get("tau_d_s") for f in back.flights] == pytest.approx(
        [f["tau_d_s"] for f in model.flights])


def test_a_flight_of_the_model_is_predicted_with_its_own_delay(built):
    model, logs, _ = built
    ctx = pipeline.build_context(logs["flight1.ulg"])
    sha = model.flights[1]["sha256"]

    own = score_log(ctx, model, sha, mode="strict")
    flights = [dict(f) for f in model.flights]
    flights[1].pop("tau_d_s")
    shared = score_log(ctx, dataclasses.replace(model, flights=flights), sha, mode="strict")

    assert own.nuisance["tau_d"] == {"value": pytest.approx(model.flights[1]["tau_d_s"]),
                                     "source": "model file (this flight)",
                                     "refitted_on_scored": False}
    assert shared.nuisance["tau_d"]["source"] == "model"
    assert shared.nuisance["tau_d"]["value"] == pytest.approx(
        model.coefficients["tau_d"].value)
    for axis in ("roll", "pitch"):
        assert own.axes[axis].error < shared.axes[axis].error, axis


def test_a_new_flight_takes_the_models_delay(built):
    model, _, _ = built
    ctx = pipeline.build_context(_log(9, 0.012))
    new = score_log(ctx, model, None, mode="strict")
    assert new.nuisance["tau_d"]["source"] == "model"


@pytest.mark.parametrize("bad", [-0.001, 0.5, "fast", [0.01]])
def test_a_bad_delay_is_refused(built, bad):
    model, _, tmp = built
    path = tmp / "bad.model.yaml"
    flights = [dict(f) for f in model.flights]
    flights[0]["tau_d_s"] = bad
    with pytest.raises(ModelFileError, match="tau_d_s"):  # (the write reads its file back)
        write_model_file(dataclasses.replace(model, flights=flights), path)
        read_model_file(path)
