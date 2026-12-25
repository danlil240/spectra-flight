"""Strict validation integrity for fixed-wing and VTOL models (review finding A).

Strict mode must score an unseen flight with frozen model parameters: no rotational trim, V_ref,
drag wind or accelerometer bias estimated on the scored data, explicit wind honoured on every
path, and the nuisance provenance reported like the multicopter path does.
"""

from __future__ import annotations

import dataclasses
from pathlib import Path

import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers.model.build import build_model
from spectra_flight.engine.validation import score_log
from tests.engine.test_fw_validation import _fw_vehicle
from tests.engine.test_vtol_validation import _vtol_vehicle
from tests.synth_fw import fw_model_log
from tests.synth_vtol import vtol_model_log


def _build(monkeypatch, tmp_path: Path, log_obj, vehicle):
    p = tmp_path / "train.ulg"
    p.write_bytes(b"train")
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log_obj)
    model, _ = build_model([p], vehicle)
    return model


@pytest.fixture(scope="module")
def fw_model(tmp_path_factory):
    mp = pytest.MonkeyPatch()
    try:
        return _build(mp, tmp_path_factory.mktemp("fw"), fw_model_log(seed=1), _fw_vehicle())
    finally:
        mp.undo()


@pytest.fixture(scope="module")
def vtol_model(tmp_path_factory):
    mp = pytest.MonkeyPatch()
    try:
        return _build(mp, tmp_path_factory.mktemp("vtol"),
                      vtol_model_log(vtol_type="standard", seed=20), _vtol_vehicle())
    finally:
        mp.undo()


def test_fw_strict_freezes_trims_on_unseen_flight(fw_model):
    log = fw_model_log(seed=2, trim_per_pa=(-0.001, -0.002, 0.0005))
    ctx = pipeline.build_context(log, _fw_vehicle())

    cond = score_log(ctx, fw_model, "unseen_sha", mode="conditional")
    strict = score_log(ctx, fw_model, "unseen_sha", mode="strict")

    assert cond.nuisance["trim_roll"]["refitted_on_scored"] is True
    assert strict.mode == "strict"
    assert strict.trim_source == "model file (median)"
    for axis in ("roll", "pitch", "yaw"):
        assert strict.nuisance[f"trim_{axis}"]["refitted_on_scored"] is False
        assert strict.nuisance[f"trim_{axis}"]["source"] == "model file (median)"
    assert strict.nuisance["v_ref"]["refitted_on_scored"] is False
    # the unseen flight has other trims than the training flight: frozen trims must cost accuracy
    assert strict.axes["pitch"].error > cond.axes["pitch"].error


def test_fw_strict_preserves_nonzero_aerodynamic_trim_on_unseen_flight(monkeypatch, tmp_path):
    """A fixed-wing aircraft's fitted zero-deflection moment (C_m0 / rigging trim) must carry
    over to unseen flights in strict mode without refitting on the scored flight."""
    trim_pa = (0.04, 0.08, -0.01)
    model = _build(monkeypatch, tmp_path, fw_model_log(seed=10, trim_per_pa=trim_pa), _fw_vehicle())
    ctx = pipeline.build_context(fw_model_log(seed=11, trim_per_pa=trim_pa), _fw_vehicle())

    strict = score_log(ctx, model, "unseen_sha", mode="strict")
    cond = score_log(ctx, model, "unseen_sha", mode="conditional")

    assert strict.trim_source == "model file (median)"
    for axis in ("roll", "pitch", "yaw"):
        assert strict.nuisance[f"trim_{axis}"]["refitted_on_scored"] is False
    assert strict.axes["roll"].error < 0.15
    assert strict.axes["pitch"].error < 0.15
    assert strict.axes["pitch"].error == pytest.approx(cond.axes["pitch"].error, abs=0.05)


def test_fw_strict_falls_back_to_zero_when_model_has_no_trims(fw_model):
    no_trims = dataclasses.replace(
        fw_model, flights=[{**f, "trim_rad_s2": [None, None, None]} for f in fw_model.flights]
    )
    ctx = pipeline.build_context(fw_model_log(seed=2), _fw_vehicle())
    strict = score_log(ctx, no_trims, "unseen_sha", mode="strict")
    assert strict.trim == (0.0, 0.0, 0.0)
    assert strict.trim_source == "zero (strict)"


def test_vtol_strict_freezes_hover_and_cruise_trims(vtol_model):
    ctx = pipeline.build_context(vtol_model_log(vtol_type="standard", seed=21), _vtol_vehicle())

    cond = score_log(ctx, vtol_model, "unseen_sha", mode="conditional")
    strict = score_log(ctx, vtol_model, "unseen_sha", mode="strict")

    assert cond.nuisance["trim_roll"]["refitted_on_scored"] is True
    assert strict.mode == "strict"
    assert strict.trim == (0.0, 0.0, 0.0)
    for axis in ("roll", "pitch", "yaw"):
        assert strict.nuisance[f"trim_{axis}"]["refitted_on_scored"] is False
        assert strict.nuisance[f"cruise_trim_{axis}"]["refitted_on_scored"] is False
    assert strict.nuisance["v_ref"]["refitted_on_scored"] is False
    for key, entry in strict.nuisance.items():
        assert entry["refitted_on_scored"] is False, key


def test_vtol_validation_honours_explicit_wind(vtol_model, monkeypatch):
    """An explicit wind reaches every VTOL scoring path: the hover model samples, the hover drag
    and the cruise samples get it, and the score reports it. (The synthetic VTOL flight has no
    term the wind changes, no hover speed stability and an airspeed sensor in cruise, so this
    checks the wiring, not a change of error.)"""
    from spectra_flight.engine import validation
    from spectra_flight.engine.analyzers.model import fixed_wing

    seen: dict[str, list] = {"hover": [], "cruise": [], "drag": []}
    hover_samples, cruise_samples = validation.model_samples, fixed_wing.fw_model_samples
    drag_score = validation._drag_score

    def spy_hover(ctx, wind_ne=None):
        seen["hover"].append(wind_ne)
        return hover_samples(ctx, wind_ne)

    def spy_cruise(ctx, **kw):
        seen["cruise"].append(kw.get("wind_ne"))
        return cruise_samples(ctx, **kw)

    def spy_drag(*args, **kw):
        seen["drag"].append((kw.get("mode"), kw.get("wind_ne")))
        return drag_score(*args, **kw)

    monkeypatch.setattr(validation, "model_samples", spy_hover)
    monkeypatch.setattr(fixed_wing, "fw_model_samples", spy_cruise)
    monkeypatch.setattr(validation, "_drag_score", spy_drag)
    wind = (3.0, -3.0)
    ctx = pipeline.build_context(vtol_model_log(vtol_type="standard", seed=21), _vtol_vehicle())

    sc = score_log(ctx, vtol_model, "unseen_sha", mode="strict", wind_ne=wind)

    assert seen["hover"] and all(tuple(w) == wind for w in seen["hover"])
    assert seen["cruise"] and all(tuple(w) == wind for w in seen["cruise"])
    assert seen["drag"] == [("strict", wind)]
    assert sc.wind_source == "explicit"
    assert sc.wind_ne == pytest.approx(wind)
    assert sc.nuisance["wind_ne"]["source"] == "explicit"


def test_mc_strict_without_model_v_ref_does_not_use_the_scored_voltage():
    """A model whose flights carry no V_ref: strict mode must not normalise the voltage by the
    scored flight's own median. It switches the voltage compensation off instead, so the score
    equals that of the same model with c = 0."""
    from tests.engine.test_validation import changed, true_model
    from tests.synth import model_flight_log

    model = true_model(duration_s=100.0)
    assert model.coefficients["c"].value not in (None, 0.0)
    no_v_ref = dataclasses.replace(model, flights=[{**f, "v_ref": None} for f in model.flights])
    ctx = pipeline.build_context(model_flight_log(seed=3, duration_s=100.0,
                                                  gyro_feedback_noise=0.0))

    strict = score_log(ctx, no_v_ref, "unseen_sha", mode="strict")
    strict_c0 = score_log(ctx, changed(no_v_ref, c=0.0), "unseen_sha", mode="strict")

    assert strict.nuisance["v_ref"]["value"] is None
    assert strict.nuisance["v_ref"]["refitted_on_scored"] is False
    assert strict.axes["thrust"].error == pytest.approx(strict_c0.axes["thrust"].error)
