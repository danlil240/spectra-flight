"""Tests for the multicopter vertical drag analyzer (drag.vertical)."""

from __future__ import annotations

import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers import drag
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.drag import vertical
from spectra_flight.engine.analyzers.vtol.runner import HOVER_ANALYZERS
from spectra_flight.engine.model_file import Coefficient, ModelFile
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth import drag_flight_log, quad_hover_log, vertical_drag_log


def _run(log, vehicle_data=None, model=None):
    ctx = AnalysisContext(
        log,
        detect_vehicle(log),
        segment_flight(log),
        vehicle_data=vehicle_data,
        model=model,
    )
    return run_analyzers(ctx, [vertical.ANALYZER])


def _dummy_model(thrust_per_kg: float = 6.0, a: float = 0.3) -> ModelFile:
    return ModelFile(
        vehicle="synth_quad",
        type="multicopter",
        engine_version="0.1.0",
        created="2026-11-30T00:00:00Z",
        flights=[],
        geometry={"source": "log", "rotor_count": 4, "rotors": []},
        coefficients={
            "thrust_per_kg": Coefficient(thrust_per_kg, "m/s^2", "A", "identified"),
            "a": Coefficient(a, "", "A", "identified"),
        },
        not_modelled=[],
        excitation={},
    )


def test_registered_and_measures_in_catalogue_and_vtol_hover():
    assert vertical.ANALYZER in drag.ANALYZERS
    assert vertical.ANALYZER in analyzers.ALL
    assert "vertical_drag" in HOVER_ANALYZERS
    assert "power_curve" in HOVER_ANALYZERS
    known = analyzers.catalogue()
    for info in vertical.MEASURES:
        assert info.name in known
        assert known[info.name][1] == "drag"
        assert known[info.name][0].selection == "flight"
        assert f"hover.{info.name}" in known


def test_tier1_model_file_recovers_bcoef_mu_cda_cd_at_grade_b():
    log = vertical_drag_log(bcoef_z=18.0, mu_z=0.25, mass_kg=2.0, t_max_n=12.0, a=0.3)
    vd = VehicleData(mass_kg=2.0, area_top_m2=0.10)
    model = _dummy_model(thrust_per_kg=6.0, a=0.3)

    out, na = _run(log, vehicle_data=vd, model=model)
    assert na == []
    assert len(out.findings) == 1
    f = out.findings[0]
    assert f.id == "drag.vertical"
    assert f.job == "drag"
    assert f.level == "info"
    assert f.unit == "kg/m²"
    assert f.plot == "drag.vertical"
    assert "Grade B" in f.detail
    assert "vehicle model" in f.detail

    assert out.measures["drag.vertical_grade"] == 2.0  # capped at B, never A
    assert out.measures["drag.bcoef_z"] == pytest.approx(18.0, rel=0.12)
    assert out.measures["drag.mu_z"] == pytest.approx(0.25, rel=0.20)
    assert out.measures["drag.cda_z_m2"] == pytest.approx(2.0 / 18.0, rel=0.12)
    assert out.measures["drag.cd_z"] == pytest.approx((2.0 / 18.0) / 0.10, rel=0.12)

    assert len(out.plots) == 1
    assert out.plots[0].panels[0].x == "airspeed"
    assert "drag.vertical.binned" in out.derived and "drag.vertical.fitted" in out.derived


def test_tier2_thrust_curve_recovers_vertical_drag_at_grade_b():
    # Dense bench curve matching f(c) = 12 * ((1 - 0.3) * c + 0.3 * c^2)
    curve = tuple((c / 20.0, 12.0 * (0.7 * (c / 20.0) + 0.3 * (c / 20.0) ** 2)) for c in range(21))
    vd = VehicleData(mass_kg=2.0, area_top_m2=0.12, thrust_curve=curve)
    log = vertical_drag_log(bcoef_z=16.0, mu_z=0.30, mass_kg=2.0, t_max_n=12.0, a=0.3)

    out, na = _run(log, vehicle_data=vd)
    assert na == []
    f = out.findings[0]
    assert "Grade B" in f.detail
    assert "thrust_curve" in f.detail
    assert out.measures["drag.vertical_grade"] == 2.0
    assert out.measures["drag.bcoef_z"] == pytest.approx(16.0, rel=0.12)
    assert out.measures["drag.mu_z"] == pytest.approx(0.30, rel=0.20)
    assert out.measures["drag.cd_z"] == pytest.approx((2.0 / 16.0) / 0.12, rel=0.12)


def test_tier3_self_fit_fallback_caps_grade_at_c():
    log = vertical_drag_log(bcoef_z=15.0, mu_z=0.30, mass_kg=2.0, t_max_n=12.0, a=0.3)
    out, na = _run(log)
    assert na == []
    f = out.findings[0]
    assert "Grade C" in f.detail
    assert "jointly" in f.detail
    assert out.measures["drag.vertical_grade"] == 1.0  # C
    assert out.measures["drag.bcoef_z"] == pytest.approx(15.0, rel=0.15)
    assert out.measures["drag.mu_z"] == pytest.approx(0.30, rel=0.25)


def test_purely_linear_vertical_drag_leaves_bcoef_z_unresolved():
    log = vertical_drag_log(bcoef_z=None, mu_z=0.50, mass_kg=2.0, t_max_n=12.0, a=0.3)
    out, na = _run(log, model=_dummy_model(6.0, 0.3))
    assert na == []
    f = out.findings[0]
    assert f.value is None
    assert "drag.bcoef_z" not in out.measures
    assert "BCOEF_Z not resolved" in f.detail
    assert out.measures["drag.mu_z"] == pytest.approx(0.50, rel=0.10)


def test_purely_quadratic_vertical_drag_resolves_bcoef_z():
    log = vertical_drag_log(bcoef_z=12.0, mu_z=0.0, mass_kg=2.0, t_max_n=12.0, a=0.3)
    out, na = _run(log, model=_dummy_model(6.0, 0.3))
    assert na == []
    assert out.measures["drag.bcoef_z"] == pytest.approx(12.0, rel=0.10)
    assert "drag.mu_z" not in out.measures


def test_vortex_ring_descent_and_static_offset_noted():
    log = vertical_drag_log(
        bcoef_z=15.0, mu_z=0.20, vz_amplitudes=(3.0, 5.0), static_offset_ms2=1.4
    )
    out, na = _run(log, model=_dummy_model(6.0, 0.3))
    assert na == []
    detail = out.findings[0].detail
    assert "vortex-ring" in detail
    assert "Static thrust/accel offset" in detail
    # Free offset keeps BCOEF_Z accurate despite static mismatch
    assert out.measures["drag.bcoef_z"] == pytest.approx(15.0, rel=0.15)


def test_level_flights_without_climbs_are_not_applicable():
    for log in (quad_hover_log(), drag_flight_log()):
        out, na = _run(log)
        assert out.findings == []
        assert len(na) == 1
