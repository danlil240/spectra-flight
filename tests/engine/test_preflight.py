"""Mission 10 tests: pre-flight vehicle model assembly from hardware catalog & vehicle YAML
before any flight log exists, including full round-trip, simulator exports, unified dynamics
simulation, Bayesian priors, and CLI support.
"""

from __future__ import annotations

import contextlib
import io
from pathlib import Path

import numpy as np
import pytest

from spectra_flight import cli
from spectra_flight.engine.dynamics import (
    MulticopterDynamics,
    check_matlab_consistency,
    dynamics_from_model,
    simulate,
)
from spectra_flight.engine.export import ExportOptions, gazebo, matlab, sih
from spectra_flight.engine.model_file import read_model_file, write_model_file
from spectra_flight.engine.preflight import assemble_preflight_model
from spectra_flight.engine.vehicle_file import load_vehicle_file


def _write_quad_vehicle_yaml(path: Path, *, include_inertia: bool = False) -> Path:
    inertia_block = (
        "inertia_kg_m2: {xx: 0.024, yy: 0.025, zz: 0.044}\n" if include_inertia else ""
    )
    text = (
        "vehicle: holybro_x500_preflight\n"
        "type: multicopter\n"
        "mass_kg: 2.0\n"
        "propulsion:\n"
        "  rotor_count: 4\n"
        "  components:\n"
        "    motor: holybro_2216_kv920\n"
        "    esc: holybro_blheli_s_20a\n"
        "    propeller: holybro_1045\n"
        "    battery_cells: 4\n"
        "  rotor_positions_m:\n"
        "    - [0.175, 0.175]\n"
        "    - [-0.175, -0.175]\n"
        "    - [0.175, -0.175]\n"
        "    - [-0.175, 0.175]\n"
        f"{inertia_block}"
    )
    path.write_text(text, encoding="utf-8")
    return path


def test_preflight_assembly_from_catalog_exports_and_simulates(tmp_path: Path):
    """Assemble a complete multicopter ModelFile purely from vehicle YAML + catalog,
    round-trip YAML, export to SIH/Gazebo/MATLAB, and verify hover in unified dynamics."""
    vpath = _write_quad_vehicle_yaml(tmp_path / "vehicle.yaml", include_inertia=False)
    vdata = load_vehicle_file(vpath)
    asm = assemble_preflight_model(vdata)

    assert asm.twr > 2.0
    assert 0.30 < asm.hover_throttle < 0.65
    co = asm.model.coefficients
    assert co["thrust_max"].value == pytest.approx(12.26, rel=0.08)
    assert co["thrust_per_kg"].value == pytest.approx(12.26 / 2.0, rel=0.08)
    assert co["a"].value is not None and 0.0 <= co["a"].value <= 1.0
    assert co["inertia_xx"].value is not None and co["inertia_xx"].value > 0.0
    assert co["eff_x"].value is not None and co["eff_x"].value > 0.0
    assert co["lag_total"].value is not None and 0.01 <= co["lag_total"].value <= 0.15

    # Round-trip through strict ModelFile schema writer & reader
    mpath = tmp_path / "preflight.model.yaml"
    write_model_file(asm.model, mpath)
    reloaded = read_model_file(mpath)
    assert reloaded.vehicle == "holybro_x500_preflight"

    # Exports to SIH, Gazebo, and MATLAB all succeed without a single flight log
    exp_sih = sih.export(reloaded, ExportOptions())
    exp_gz = gazebo.export(reloaded, ExportOptions())
    exp_ml = matlab.export(reloaded, ExportOptions())
    assert "vehicle.params" in exp_sih.files
    assert any(k.endswith("model.sdf") for k in exp_gz.files)
    assert any(k.endswith("_dynamics.m") for k in exp_ml.files)

    # Unified dynamics engine hover simulation + MATLAB consistency
    dyn = dynamics_from_model(reloaded)
    assert isinstance(dyn, MulticopterDynamics)
    trace = simulate(dyn, dyn.hover_state(), dyn.hover_command(), duration_s=2.0, dt=0.01)
    assert np.allclose(trace.x[-1, 0:3], [0.0, 0.0, -10.0], atol=1e-3)
    assert check_matlab_consistency(reloaded).ok

    # Priors dictionary ready for Level-2 output-error refinement
    for k in ("eff_x", "eff_y", "eff_z", "lag_total"):
        assert k in asm.priors
        mu, sd = asm.priors[k]
        assert mu > 0.0 and sd > 0.0


def test_preflight_respects_measured_inertia_from_vehicle_file(tmp_path: Path):
    """Explicit inertia_kg_m2 in vehicle YAML is preserved verbatim with source=vehicle_file."""
    vpath = _write_quad_vehicle_yaml(tmp_path / "measured.yaml", include_inertia=True)
    asm = assemble_preflight_model(load_vehicle_file(vpath))
    co = asm.model.coefficients
    assert co["inertia_xx"].value == pytest.approx(0.024)
    assert co["inertia_yy"].value == pytest.approx(0.025)
    assert co["inertia_zz"].value == pytest.approx(0.044)
    assert co["inertia_xx"].source == "vehicle_file"


def test_cli_preflight_command_writes_valid_model_file(tmp_path: Path):
    """spectra-flight preflight VEHICLE.yaml --out MODEL.yaml writes a valid model YAML."""
    vpath = _write_quad_vehicle_yaml(tmp_path / "veh.yaml", include_inertia=False)
    out = tmp_path / "pre.model.yaml"
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        code = cli.main(["preflight", str(vpath), "--out", str(out)])
    assert code == 0, buf.getvalue()
    assert out.is_file()
    loaded = read_model_file(out)
    assert loaded.vehicle == "holybro_x500_preflight"
    assert "TWR" in buf.getvalue()
