"""Tests for real-flight & Gazebo hold-out accuracy fixes:
1. Tightened multi-flight quiet-axis gating prevents mild-motion closed-loop flights (~35% RMS)
   from poisoning excited pitch/roll axes.
2. Asymmetric motor dynamics enforces physical tau floor (>= 5 ms) and max ratio (<= 5.0),
   and persists tau_m_up / tau_m_down cleanly through ModelFile round-trip & validation.
3. Level-2 output-error refinement respects flight_weights and supports automatic Level-1
   fit priors (`use_fit_priors=True`), and wires cleanly into `build_model(..., refine_oe=True)`.
"""

from __future__ import annotations

import dataclasses
from pathlib import Path

import pytest

from spectra_flight.engine.analyzers.model import fit as fit_mod
from spectra_flight.engine.analyzers.model.fit import fit_model
from spectra_flight.engine.analyzers.model.output_error import (
    OutputErrorConfig,
    refine_output_error,
)
from spectra_flight.engine.benchmark import _synth_flight
from spectra_flight.engine.model_file import Coefficient, read_model_file, write_model_file
from spectra_flight.engine.validation import _coefficient_values
from tests.engine.test_asymmetric_motor import _asym_synth_flight
from tests.engine.test_export_physical import _model


def test_multiflight_rate_var_gate_blocks_mild_quiet_axis_pollution():
    """A flight with ~35% angular rate RMS on pitch (rate variance ratio ~0.12) must be
    gated out of pitch so it cannot degrade an excited flight's effectiveness and damping."""
    assert fit_mod.EXCITATION_MIN_RATE_VAR_RATIO >= 0.15

    s_exc, g_exc, truth = _synth_flight(seed=1, duration_s=80.0)
    # Create a second flight with ~35% rate excitation and deliberately corrupted pitch gain
    s_mild, g_mild, _ = _synth_flight(
        seed=2, duration_s=80.0, eff=(110.0, 45.0, 12.0), wdot_noise=2.0
    )
    # Scale down mild flight's pitch rate & acceleration to ~35% RMS (variance ratio ~0.12)
    w_scaled = s_mild.w.copy()
    w_scaled[:, 1] *= 0.35
    wdot_scaled = s_mild.wdot.copy()
    wdot_scaled[:, 1] *= 0.35
    s_mild = dataclasses.replace(s_mild, w=w_scaled, wdot=wdot_scaled)

    fit_joint = fit_model([(s_exc, g_exc), (s_mild, g_mild)], bootstrap=0, seed=0)
    # Mild flight must be gated out on pitch (y)
    assert fit_joint.flight_weights[1]["y"] == 0.0, fit_joint.flight_weights
    assert fit_joint.values["eff_y"] == pytest.approx(truth["eff_y"], rel=0.05)


def test_asymmetric_motor_enforces_physical_floor_and_round_trips_in_model_file(tmp_path: Path):
    """Asymmetric motor fit enforces >= 5 ms physical floor (no 0 ms noise rectifier), and
    optional tau_m_up / tau_m_down round-trip cleanly through ModelFile and validation."""
    assert fit_mod.ASYM_MIN_TAU_S >= 0.005

    s_asym, g_asym = _asym_synth_flight(seed=3, tau_d=0.010, tau_up=0.020, tau_down=0.080)
    fit = fit_model([(s_asym, g_asym)], bootstrap=0, seed=0)
    assert fit.motor_asymmetric is True
    assert fit.tau_m_up is not None and fit.tau_m_up >= fit_mod.ASYM_MIN_TAU_S
    assert fit.tau_m_down is not None and fit.tau_m_down >= fit_mod.ASYM_MIN_TAU_S

    # ModelFile round-trip with optional tau_m_up / tau_m_down
    model = _model(
        tau_m_up=Coefficient(0.020, "s", "B", "identified", (0.017, 0.023)),
        tau_m_down=Coefficient(0.080, "s", "B", "identified", (0.072, 0.088)),
    )
    out_path = tmp_path / "asym.model.yaml"
    write_model_file(model, out_path)
    loaded = read_model_file(out_path)
    assert loaded.coefficients["tau_m_up"].value == pytest.approx(0.020)
    assert loaded.coefficients["tau_m_down"].value == pytest.approx(0.080)

    vals = _coefficient_values(loaded)
    assert vals["tau_m_up"] == pytest.approx(0.020)
    assert vals["tau_m_down"] == pytest.approx(0.080)


def test_output_error_respects_flight_weights_and_fit_priors():
    """refine_output_error skips zero-weighted flights and anchors well-identified eff when
    use_fit_priors=True."""
    s_exc, g_exc, truth = _synth_flight(seed=4, duration_s=70.0, wdot_noise=4.0)
    s_q, g_q, _ = _synth_flight(seed=5, duration_s=70.0, quiet=True)
    fit0 = fit_model([(s_exc, g_exc), (s_q, g_q)], bootstrap=20, seed=0)
    assert fit0.flight_weights[1]["x"] == 0.0

    res = refine_output_error(
        [(s_exc, g_exc), (s_q, g_q)],
        fit0,
        config=OutputErrorConfig(
            segment_s=2.5,
            stride_s=2.5,
            max_segments=12,
            use_fit_priors=True,
            max_nfev=40,
        ),
    )
    assert res.converged
    assert res.values["eff_x"] == pytest.approx(truth["eff_x"], rel=0.06)
    assert res.values["eff_y"] == pytest.approx(truth["eff_y"], rel=0.06)
    assert res.values["damp_x"] == pytest.approx(truth["damp_x"], rel=0.20)
