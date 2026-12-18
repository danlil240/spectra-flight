"""M6.1 & M6.2 tests: dynamic APC C_T(J)/C_Q(J) import, airspeed-dependent propulsion solver,
and airspeed-dependent fixed-wing / VTOL pusher thrust."""

from __future__ import annotations

import dataclasses
import json
import math
from pathlib import Path

import numpy as np
import pytest

from spectra_flight import cli
from spectra_flight.engine.catalog import (
    PropulsionSpec,
    dump_catalog_entries,
    import_apc_dat,
    load_catalog,
    propeller_coeffs_at_j,
    solve_propulsion,
)
from spectra_flight.engine.catalog.schema import PropellerSpec, parse_catalog_file
from spectra_flight.engine.dynamics import FixedWingDynamics, dynamics_from_model
from spectra_flight.engine.export import ExportOptions, matlab
from spectra_flight.engine.model_file import read_model_file, write_model_file
from tests.engine.test_export_matlab import _fw_model


def _apc_dynamic_dat(tmp_path: Path) -> Path:
    dat = tmp_path / "PER3_11x7E.dat"
    dat.write_text(
        """
    11x7E (11x7E)

    PROP RPM =    2000
      V       J      Pe       Ct       Cp      PWR     Torque   Thrust
     0.0     0.00   0.0000   0.1050   0.0520   0.001   0.020   0.040
     4.0     0.20   0.4000   0.0820   0.0490   0.001   0.019   0.030

    PROP RPM =    6000
      V       J      Pe       Ct       Cp      PWR     Torque   Thrust
     0.0     0.00   0.0000   0.1120   0.0550   0.040   0.200   0.500
     8.0     0.15   0.3800   0.0980   0.0540   0.039   0.195   0.440
    16.0     0.30   0.6100   0.0780   0.0500   0.036   0.180   0.350
    24.0     0.45   0.7400   0.0510   0.0420   0.030   0.150   0.230
    32.0     0.60   0.7200   0.0200   0.0290   0.021   0.105   0.090
    38.0     0.70   0.0000  -0.0050   0.0150   0.011   0.055  -0.020

    PROP RPM =    9000
      V       J      Pe       Ct       Cp      PWR     Torque   Thrust
     0.0     0.00   0.0000   0.1140   0.0560   0.130   0.460   1.150
    12.0     0.15   0.3900   0.1000   0.0550   0.128   0.450   1.000
    24.0     0.30   0.6200   0.0800   0.0510   0.118   0.415   0.800
    36.0     0.45   0.7500   0.0530   0.0430   0.100   0.350   0.530
    48.0     0.60   0.7300   0.0220   0.0300   0.070   0.245   0.220
    56.0     0.70   0.0000  -0.0040   0.0160   0.037   0.130  -0.040
""",
        encoding="utf-8",
    )
    return dat


def test_import_apc_dat_preserves_dynamic_advance_curve(tmp_path: Path):
    entry = import_apc_dat(_apc_dynamic_dat(tmp_path))
    assert entry["coeff_source"] == "apc_dynamic"
    assert "advance_curve" in entry
    assert len(entry["advance_curve"]) >= 6
    assert entry["advance_curve"][0]["j"] == 0.0

    parsed = parse_catalog_file(dump_catalog_entries([entry]), "prop.yaml")
    prop = parsed[0]
    assert isinstance(prop, PropellerSpec)
    assert prop.ct0 == pytest.approx(0.113, rel=1e-3)
    assert prop.cq0 == pytest.approx(0.0555 / (2.0 * math.pi), rel=1e-3)
    # Zero-thrust advance ratio lies cleanly between J=0.60 (ct>0) and J=0.70 (ct<0)
    assert 0.65 < prop.j_zero_thrust < 0.70

    ct_0, cq_0 = propeller_coeffs_at_j(prop, 0.0)
    ct_mid, cq_mid = propeller_coeffs_at_j(prop, 0.30)
    ct_hi, _ = propeller_coeffs_at_j(prop, 0.75)
    assert ct_0 > ct_mid > ct_hi >= 0.0
    assert cq_0 > cq_mid > 0.0


def test_dynamic_propulsion_solver_and_cli_airspeed(tmp_path: Path, capsys):
    entry = import_apc_dat(_apc_dynamic_dat(tmp_path))
    prop_yaml = tmp_path / "apc_11x7e.yaml"
    prop_yaml.write_text(dump_catalog_entries([entry]), encoding="utf-8")
    cat = load_catalog([prop_yaml], include_bundled=True, include_user=False, include_env=False)

    sol_static = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="tmotor_mn3508_kv580",
            propeller_id=entry["id"],
            battery_cells=4,
            physics_only=True,
            airspeed_m_s=0.0,
        ),
    )
    sol_cruise = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="tmotor_mn3508_kv580",
            propeller_id=entry["id"],
            battery_cells=4,
            physics_only=True,
            airspeed_m_s=15.0,
        ),
    )
    assert sol_static.v_zero_thrust_m_s is not None and sol_static.v_zero_thrust_m_s > 15.0
    assert sol_static.max_thrust_per_rotor_n is not None
    assert sol_cruise.max_thrust_per_rotor_n is not None
    # Forward airspeed reduces thrust and unloads propeller (higher RPM, lower current)
    assert sol_cruise.max_thrust_per_rotor_n < sol_static.max_thrust_per_rotor_n
    assert sol_cruise.points[-1].rpm > sol_static.points[-1].rpm
    assert sol_cruise.points[-1].current_a < sol_static.points[-1].current_a

    # CLI catalog solve --airspeed --json reports v_zero_thrust_m_s and airspeed_m_s
    rc = cli.main([
        "catalog", "solve",
        "--motor", "tmotor_mn3508_kv580",
        "--propeller", entry["id"],
        "--cells", "4",
        "--physics-only",
        "--airspeed", "15",
        "--catalog", str(prop_yaml),
        "--json",
    ])
    assert rc == 0
    data = json.loads(capsys.readouterr().out)
    assert data["airspeed_m_s"] == pytest.approx(15.0)
    assert data["v_zero_thrust_m_s"] == pytest.approx(sol_cruise.v_zero_thrust_m_s)


def test_fixed_wing_pusher_thrust_decays_with_airspeed_and_exports(tmp_path: Path):
    base = _fw_model()
    geom = {**base.geometry, "pusher_t_max_n": 20.0, "pusher_v_zero_m_s": 40.0}
    model = dataclasses.replace(base, geometry=geom)
    mpath = tmp_path / "fw_prop.model.yaml"
    write_model_file(model, mpath)
    reloaded = read_model_file(mpath)
    assert reloaded.geometry["pusher_t_max_n"] == pytest.approx(20.0)
    assert reloaded.geometry["pusher_v_zero_m_s"] == pytest.approx(40.0)

    dyn = dynamics_from_model(reloaded)
    assert isinstance(dyn, FixedWingDynamics)
    assert dyn.t_max_n == pytest.approx(20.0)
    assert dyn.v_zero_thrust_m_s == pytest.approx(40.0)

    # At V=0 -> full 20 N; at V=20 m/s -> 10 N (plus aero drag); at V>=40 m/s -> 0 thrust
    f0, _ = dyn.aero_wrench(np.array([0.0, 0.0, 0.0]), np.zeros(3), np.array([0, 0, 0, 1.0]))
    f20_on, _ = dyn.aero_wrench(np.array([20.0, 0.0, 0.0]), np.zeros(3), np.array([0, 0, 0, 1.0]))
    f20_off, _ = dyn.aero_wrench(np.array([20.0, 0.0, 0.0]), np.zeros(3), np.array([0, 0, 0, 0.0]))
    f45_on, _ = dyn.aero_wrench(np.array([45.0, 0.0, 0.0]), np.zeros(3), np.array([0, 0, 0, 1.0]))
    f45_off, _ = dyn.aero_wrench(np.array([45.0, 0.0, 0.0]), np.zeros(3), np.array([0, 0, 0, 0.0]))
    assert f0[0] == pytest.approx(20.0)
    assert (f20_on[0] - f20_off[0]) == pytest.approx(10.0)
    assert (f45_on[0] - f45_off[0]) == pytest.approx(0.0)

    exp = matlab.export(reloaded, ExportOptions(name="fw_prop"))
    assert "v_zero_thrust_m_s', 40" in exp.files["fw_prop_params.m"]
    assert "p.propulsion.v_zero_thrust_m_s" in exp.files["fw_prop_dynamics.m"]
