"""Integration tests for propulsion catalog in vehicle files, model ID, drag, export & reports."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.drag.fixed_wing import _extract_glides
from spectra_flight.engine.analyzers.drag.samples import DragSamples
from spectra_flight.engine.analyzers.drag.vertical import (
    _grade_vertical,
    _select_thrust_source,
    fit_vertical_drag,
)
from spectra_flight.engine.analyzers.model import coefficient_block, identified_inertia
from spectra_flight.engine.analyzers.model.build import _kappa
from spectra_flight.engine.analyzers.model.fit import KEYS, ModelFit
from spectra_flight.engine.analyzers.model.grade import CoefficientGrade
from spectra_flight.engine.analyzers.vtol.runner import _cruise_vehicle_data
from spectra_flight.engine.export import ExportOptions
from spectra_flight.engine.export.physical import physical
from spectra_flight.engine.export.sih import export as export_sih
from spectra_flight.engine.model_file import (
    COEFFICIENTS,
    GRADES_BY_SOURCE,
    SOURCES,
    Coefficient,
    ModelFile,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.report import render_html
from spectra_flight.engine.results import Results
from spectra_flight.engine.rotors import RotorGeometry
from spectra_flight.engine.segments import FlightSegments, Segment
from spectra_flight.engine.signals import FlightLog
from spectra_flight.engine.vehicle import VehicleInfo
from spectra_flight.engine.vehicle_file import (
    VehicleFileError,
    as_results_block,
    load_vehicle_file,
    parse_vehicle_file,
)


def test_vehicle_file_resolves_components_and_explicit_always_wins():
    yaml_text = """
vehicle: quad_mn3508
type: multicopter
mass_kg: 3.2
propulsion:
  rotor_count: 4
  components:
    motor: tmotor_mn3508_kv580
    esc: holybro_tekko32_f4_45a
    propeller: apc_15x5.5_mr
    battery_cells: 6
  torque_to_thrust_m: 0.0195
"""
    vd = parse_vehicle_file(yaml_text, "quad.yaml")
    assert vd.prop_diameter_m == pytest.approx(15.0 * 0.0254)
    assert len(vd.thrust_curve) >= 5
    assert vd.torque_to_thrust_m == pytest.approx(0.0195)
    assert vd.field_sources["prop_diameter_m"] == "catalog_derived"
    assert vd.field_sources["thrust_curve"] == "catalog_derived"
    assert vd.field_sources["torque_to_thrust_m"] == "vehicle_file"
    assert vd.propulsion_solution is not None
    block = as_results_block(vd)
    assert block["components"]["motor"] == "tmotor_mn3508_kv580"
    assert block["field_sources"]["torque_to_thrust_m"] == "vehicle_file"


def test_vehicle_file_relative_catalog_files_and_cli_extra_override(tmp_path: Path):
    local_cat = tmp_path / "team_parts.yaml"
    local_cat.write_text(
        """
format: spectra-flight-catalog
version: 1
entries:
  - id: team_prop_12
    category: propeller
    brand: Team
    model: 12x5 Custom
    diameter_in: 12.0
    pitch_in: 5.0
    blades: 2
    ct0: 0.110
    cq0: 0.0070
    coeff_source: bench_torque
    source_note: Team thrust stand
""",
        encoding="utf-8",
    )
    cli_cat = tmp_path / "cli_override.yaml"
    cli_cat.write_text(
        """
format: spectra-flight-catalog
version: 1
entries:
  - id: team_prop_12
    category: propeller
    brand: Team
    model: 12x5 Override
    diameter_in: 12.5
    pitch_in: 5.0
    blades: 2
    ct0: 0.110
    cq0: 0.0070
    coeff_source: bench_torque
    source_note: CLI override
""",
        encoding="utf-8",
    )
    veh_path = tmp_path / "veh.yaml"
    veh_path.write_text(
        """
vehicle: team_quad
catalog_files:
  - ./team_parts.yaml
propulsion:
  rotor_count: 4
  components:
    propeller: team_prop_12
""",
        encoding="utf-8",
    )
    vd_local = load_vehicle_file(veh_path)
    assert vd_local.prop_diameter_m == pytest.approx(12.0 * 0.0254)
    vd_cli = load_vehicle_file(veh_path, extra_catalogs=[cli_cat])
    assert vd_cli.prop_diameter_m == pytest.approx(12.5 * 0.0254)


def test_vehicle_file_component_validation_errors():
    with pytest.raises(VehicleFileError, match="did you mean|unknown"):
        parse_vehicle_file(
            "propulsion:\n  components:\n    motor: tmotor_mn3508_kv999\n", "v.yaml"
        )
    with pytest.raises(VehicleFileError, match="category"):
        parse_vehicle_file(
            "propulsion:\n  components:\n    motor: holybro_tekko32_f4_45a\n", "v.yaml"
        )
    with pytest.raises(VehicleFileError, match="battery_cells"):
        parse_vehicle_file(
            "propulsion:\n  components:\n    battery: tattu_6s_5000mah_25c\n"
            "    battery_cells: 4\n",
            "v.yaml",
        )


def test_derived_sources_preserves_catalog_provenance_and_model_roundtrip(tmp_path: Path):
    assert "catalog_bench" in SOURCES and "catalog_derived" in SOURCES
    assert GRADES_BY_SOURCE["catalog_bench"] == ("n/a",)
    assert GRADES_BY_SOURCE["catalog_derived"] == ("n/a",)

    vd_frozen = parse_vehicle_file(
        """
propulsion:
  torque_to_thrust_m: 0.022
  derived_sources:
    torque_to_thrust_m: catalog_derived
""",
        "frozen.yaml",
    )
    k = _kappa(vd_frozen)
    assert k.source == "catalog_derived"
    assert k.grade == "n/a"

    # ModelFile write/read round-trip with catalog_derived torque_to_thrust
    coeffs = {
        name: Coefficient(1.0, "", "A", "identified")
        for name in COEFFICIENTS
    }
    coeffs["mass"] = Coefficient(2.1, "kg", "n/a", "vehicle_file")
    coeffs["torque_to_thrust"] = Coefficient(0.022, "m", "n/a", "catalog_derived", None, "prop")
    coeffs["inertia_zz"] = Coefficient(0.04, "kg m^2", "C", "identified")
    mf = ModelFile(
        vehicle="quad_x500",
        type="multicopter",
        engine_version="0.2.1",
        created="2026-12-03T10:00:00Z",
        flights=[
            {
                "log": "a.ulg",
                "sha256": "a" * 64,
                "duration_s": 60.0,
                "mass_kg": 2.1,
                "mass_source": "file",
                "trim_rad_s2": [0.0, 0.0, 0.0],
                "v_ref": 14.8,
                "w_z_source": "ground velocity",
                "thr_mdl_fac": 0.0,
                "holdout_s": [],
                "fitted": True,
            }
        ],
        geometry={
            "source": "vehicle_file",
            "rotor_count": 4,
            "rotors": [
                {"x": 0.18, "y": 0.18, "spin": 1},
                {"x": -0.18, "y": -0.18, "spin": 1},
                {"x": 0.18, "y": -0.18, "spin": -1},
                {"x": -0.18, "y": 0.18, "spin": -1},
            ],
        },
        coefficients=coeffs,
        not_modelled=[],
    )
    mpath = tmp_path / "m.yaml"
    write_model_file(mf, mpath)
    loaded = read_model_file(mpath)
    assert loaded.coefficients["torque_to_thrust"].source == "catalog_derived"

    # Export physical + SIH keeps Exported.source token format & adds provenance Note
    phys, exported, notes = physical(loaded)
    assert phys.kappa_m == pytest.approx(0.022)
    assert any(
        n.what == "torque to thrust" and "catalog_derived" in n.text for n in notes
    )
    exp = export_sih(loaded, ExportOptions())
    assert any("catalog_derived" in n.text for n in exp.assumed)


def test_inertia_zz_grade_capped_by_catalog_kappa_provenance():
    values = {k: 1.0 for k in KEYS}
    values["thrust_per_kg"] = 5.0
    values["eff_x"] = 200.0
    values["eff_y"] = 200.0
    values["eff_z"] = 10.0
    intervals = {k: (v * 0.98, v * 1.02) for k, v in values.items()}
    fit = ModelFit(
        values=values,
        intervals=intervals,
        r2={"z": 0.95, "x": 0.95, "y": 0.95, "yaw": 0.95},
        residual_rms={"z": 0.1, "x": 0.1, "y": 0.1, "yaw": 0.1},
        held={},
        trims=[np.zeros(3)],
        v_ref=[14.8],
        lag_split=False,
        curves={},
    )
    grades = {k: CoefficientGrade("A", "") for k in KEYS}
    geo = RotorGeometry(
        x=np.array([0.2, -0.2, 0.2, -0.2]),
        y=np.array([0.2, -0.2, -0.2, 0.2]),
        spin=np.array([1, 1, -1, -1]),
        source="vehicle_file",
    )

    vd_derived = parse_vehicle_file(
        """
mass_kg: 2.0
propulsion:
  rotor_count: 4
  components:
    propeller: apc_10x4.5_mr
""",
        "v_der.yaml",
    )
    ident_d = identified_inertia(
        fit, grades, vd_derived.mass_kg, geo, vd_derived.torque_to_thrust_m
    )
    block_d = coefficient_block(vd_derived, fit, grades, ident_d, {})
    assert block_d["inertia_zz"]["grade"] == "C"
    assert "catalog" in (block_d["inertia_zz"]["note"] or "").lower()
    assert block_d["inertia_xx"]["grade"] == "A"

    vd_bench = parse_vehicle_file(
        """
mass_kg: 2.0
propulsion:
  rotor_count: 4
  torque_to_thrust_m: 0.016
  derived_sources:
    torque_to_thrust_m: catalog_bench
""",
        "v_bench.yaml",
    )
    ident_b = identified_inertia(fit, grades, vd_bench.mass_kg, geo, vd_bench.torque_to_thrust_m)
    block_b = coefficient_block(vd_bench, fit, grades, ident_b, {})
    assert block_b["inertia_zz"]["grade"] == "B"


def _bare_log(path: str, duration_s: float, topics: dict | None = None) -> FlightLog:
    tmap = topics or {}
    return FlightLog(
        path=Path(path),
        duration_s=duration_s,
        start_time_utc=None,
        topics=tmap,
        logged_topics=list(tmap.keys()),
        params={},
        default_params={},
        changed_params=[],
        messages=[],
        info={},
        dropouts=[],
    )


def test_vertical_drag_grade_cap_for_catalog_derived_thrust_curve():
    vd_der = parse_vehicle_file(
        """
mass_kg: 3.0
propulsion:
  rotor_count: 4
  components:
    motor: tmotor_mn3508_kv580
    propeller: apc_15x5.5_mr
    battery_cells: 6
""",
        "v_der.yaml",
    )
    log = _bare_log("x.ulg", 10.0)
    ctx = AnalysisContext(
        log=log,
        vehicle=VehicleInfo(
            vehicle_class="multicopter", is_vtol=False, airframe_id=None, rotor_count=4
        ),
        segments=FlightSegments(in_air=[Segment("in_air", "in_air", 0.0, 10.0)]),
        vehicle_data=vd_der,
    )
    t = np.linspace(0.0, 10.0, 50)
    c = np.full((50, 4), 0.5)
    src, a_thrust, note = _select_thrust_source(ctx, c, c, np.full(50, 1.225), t, 0.0)
    assert src == "catalog_derived"
    assert a_thrust is not None
    assert "catalog" in note.lower()
    letter, _ = _grade_vertical(
        src, 4.0, 0.85, 0.05, (0.045, 0.055), True, 0.0, (0.0, 0.0), False
    )
    assert letter == "C"

    # End-to-end fit_vertical_drag must use the catalog_derived thrust curve (not self_fit!)
    n = 200
    t2 = np.linspace(0.0, 20.0, n)
    w_z = 3.0 * np.sin(2.0 * np.pi * t2 / 8.0)  # axial climb/descent +-3 m/s
    u_cmd = np.full((n, 4), 0.55)
    t_curve_pts = sorted(vd_der.thrust_curve, key=lambda p: p[0])
    thr_at_055 = float(
        np.interp(0.55, [p[0] for p in t_curve_pts], [p[1] for p in t_curve_pts])
    )
    a_thr_true = 4.0 * thr_at_055 / 3.0
    k_z_true = 0.04
    mu_z_true = 0.15
    f_z = -a_thr_true - 0.5 * 1.225 * k_z_true * w_z * np.abs(w_z) - mu_z_true * w_z
    motor_topics = {
        ("actuator_motors", 0): {
            "timestamp": t2,
            **{f"control[{i}]": u_cmd[:, i] for i in range(4)},
        }
    }
    log2 = _bare_log("vert.ulg", 20.0, motor_topics)
    log2.params.update(
        {
            "CA_ROTOR_COUNT": 4.0,
            "CA_ROTOR0_PX": 0.2,
            "CA_ROTOR0_PY": 0.2,
            "CA_ROTOR0_KM": 0.05,
            "CA_ROTOR1_PX": -0.2,
            "CA_ROTOR1_PY": -0.2,
            "CA_ROTOR1_KM": 0.05,
            "CA_ROTOR2_PX": 0.2,
            "CA_ROTOR2_PY": -0.2,
            "CA_ROTOR2_KM": -0.05,
            "CA_ROTOR3_PX": -0.2,
            "CA_ROTOR3_PY": 0.2,
            "CA_ROTOR3_KM": -0.05,
        }
    )
    ctx2 = AnalysisContext(
        log=log2,
        vehicle=VehicleInfo(
            vehicle_class="multicopter", is_vtol=False, airframe_id=None, rotor_count=4
        ),
        segments=FlightSegments(in_air=[Segment("in_air", "in_air", 0.0, 20.0)]),
        vehicle_data=vd_der,
    )
    r_bn = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
    v_ned = np.column_stack([np.zeros(n), np.zeros(n), w_z])
    drag_s = DragSamples(
        t=t2,
        v_ned=v_ned,
        r_bn=r_bn,
        yaw=np.zeros(n),
        f_xy=np.zeros((n, 2)),
        f_z=f_z,
        rho=np.full(n, 1.225),
        tilt=np.zeros(n),
        rho_source="default",
        accel_source="vehicle_acceleration",
        stretches=[(0.0, 20.0)],
        autopilot_wind=None,
        wind_fusion=None,
    )
    vfit = fit_vertical_drag(ctx2, drag_s, bootstrap=20)
    assert vfit.thrust_source == "catalog_derived"
    assert vfit.tau_per_kg is None
    assert vfit.offset_ms2 is not None
    assert vfit.grade == "C"
    assert vfit.k_z == pytest.approx(k_z_true, rel=0.1)


def test_vtol_pusher_own_cells_and_unreferenced_catalog_files_validated(tmp_path: Path):
    # VTOL with 6S hover battery and 4S pusher battery_cells must NOT conflict
    vd = parse_vehicle_file(
        """
type: vtol
mass_kg: 4.5
propulsion:
  rotor_count: 4
  components:
    motor: tmotor_mn4014_kv330
    propeller: tmotor_p16x5.4_cf
    battery: tattu_6s_5000mah_25c
  pusher:
    motor: tmotor_at2820_kv1050
    propeller: apc_11x7_e
    battery_cells: 4
    count: 1
""",
        "vtol_dual.yaml",
    )
    assert vd.pusher_solution is not None
    assert vd.pusher_solution.cells_s == 4

    # Broken catalog_files path must raise VehicleFileError even without components
    with pytest.raises(VehicleFileError, match="not found|catalog"):
        parse_vehicle_file(
            "catalog_files:\n  - ./does_not_exist.yaml\n", "bad_cat.yaml", base_dir=tmp_path
        )


def test_static_catalog_curve_blocked_in_fixed_wing_and_vtol_cruise():
    # Powered steady cruise log (no throttle-off glides)
    t = np.linspace(0.0, 20.0, 201)
    v18 = np.full_like(t, 18.0)
    topics = {
        ("airspeed_validated", 0): {
            "timestamp": t,
            "true_airspeed_m_s": v18,
            "indicated_airspeed_m_s": v18,
            "equivalent_airspeed_m_s": v18,
        },
        ("vehicle_local_position", 0): {
            "timestamp": t,
            "vz": np.zeros_like(t),
            "z": np.full_like(t, -50.0),
            "vx": v18,
            "vy": np.zeros_like(t),
        },
        ("vehicle_attitude", 0): {
            "timestamp": t,
            "q[0]": np.ones_like(t),
            "q[1]": np.zeros_like(t),
            "q[2]": np.zeros_like(t),
            "q[3]": np.zeros_like(t),
        },
        ("actuator_motors", 0): {
            "timestamp": t,
            "control[0]": np.full_like(t, 0.55),
        },
    }
    log = _bare_log("fw.ulg", 20.0, topics)
    vd_cat = parse_vehicle_file(
        """
type: fixed_wing
mass_kg: 2.5
propulsion:
  rotor_count: 1
  components:
    motor: tmotor_at2820_kv1050
    propeller: apc_11x7_e
    battery_cells: 4
""",
        "fw_cat.yaml",
    )
    ctx_cat = AnalysisContext(
        log=log,
        vehicle=VehicleInfo(
            vehicle_class="fixed_wing", is_vtol=False, airframe_id=None, rotor_count=1
        ),
        segments=FlightSegments(in_air=[Segment("in_air", "in_air", 0.0, 20.0)]),
        vehicle_data=vd_cat,
    )
    # Must NOT use static catalog curve for powered cruise polar
    res_cat = _extract_glides(ctx_cat)
    assert isinstance(res_cat, str)

    # VTOL cruise helper must strip hover lift-rotor thrust_curve
    vd_vtol = parse_vehicle_file(
        """
type: vtol
mass_kg: 4.0
propulsion:
  rotor_count: 4
  thrust_curve:
    - {throttle: 0.0, thrust_n: 0.0}
    - {throttle: 1.0, thrust_n: 20.0}
  pusher:
    motor: tmotor_at2820_kv1050
    propeller: apc_11x7_e
    count: 1
    battery_cells: 4
""",
        "vtol.yaml",
    )
    assert vd_vtol.pusher_solution is not None
    cruise_vd = _cruise_vehicle_data(vd_vtol)
    assert cruise_vd is not None and cruise_vd.thrust_curve == ()


def test_html_report_renders_propulsion_components_and_warnings():
    vd = parse_vehicle_file(
        """
vehicle: quad_warn
type: multicopter
mass_kg: 12.0
propulsion:
  rotor_count: 4
  components:
    motor: holybro_2216_kv920
    esc: holybro_blheli_s_20a
    propeller: holybro_1045
    battery_cells: 4
""",
        "quad_warn.yaml",
    )
    res = Results(
        log={"path": "flight.ulg", "duration_s": 30.0},
        vehicle={"vehicle_class": "multicopter"},
        segments=[],
        findings=[],
        plots=[],
        measures={},
        summary={},
        not_applicable=[],
        vehicle_file=as_results_block(vd),
    )
    html = render_html(res, include_plots=False)
    assert "holybro_2216_kv920" in html
    assert "holybro_1045" in html
    assert "TWR" in html or "thrust-to-weight" in html.lower()
