"""Tests for the MATLAB & Simulink exporter (--to matlab) across multicopter, fixed-wing, and
VTOL models."""

from __future__ import annotations

import dataclasses
import json
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from spectra_flight import cli
from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers.model.build import build_model
from spectra_flight.engine.export import (
    EXPORT_FORMAT,
    ExportError,
    ExportOptions,
    exporters,
    write_export,
)
from spectra_flight.engine.export.matlab import _hover_esc_command, _matlab_ident
from spectra_flight.engine.model_file import (
    FW_COEFFICIENTS,
    Coefficient,
    ModelFile,
    write_model_file,
)
from spectra_flight.engine.vehicle_file import VehicleData
from tests.engine.test_export_physical import _ident
from tests.engine.test_export_physical import _model as _mc_model
from tests.synth_vtol import VTOL_MODEL_KNOBS, vtol_model_log


def _assert_matlab_balanced(code: str) -> None:
    """Basic structural check: balanced brackets/parens and matching function/if/try -> end."""
    cleaned_lines = []
    for line in code.splitlines():
        # Strip single-quoted MATLAB string literals first so '%' inside fprintf isn't a comment.
        # (Transpose operators like `q.'` or `R.'` follow an identifier/bracket, not a string.)
        no_str = re.sub(r"(?<![A-Za-z0-9_.)\]])'(?:''|[^'])*'", "''", line)
        cleaned_lines.append(no_str.split("%", 1)[0])
    stripped = "\n".join(cleaned_lines)
    assert stripped.count("(") == stripped.count(")")
    assert stripped.count("[") == stripped.count("]")
    openers = len(re.findall(r"\b(?:function|if|for|while|switch|try)\b", stripped))
    closers = len(re.findall(r"\bend\b", stripped))
    assert openers == closers, f"unbalanced MATLAB blocks: {openers} openers vs {closers} end"


def _eval_statement(code: str, target: str, **names):
    """Evaluate the generated MATLAB statement `target = ...;` with numpy values for its names."""
    joined = re.sub(r"\.\.\.[^\n]*\n", " ", code)
    found = re.search(rf"^{target} = (.*);$", joined, re.MULTILINE)
    assert found, f"no statement assigns {target}"
    expr = found.group(1).replace("(:)", "").replace(".*", "*")
    expr = re.sub(r"\[([^\]]*)\]", lambda m: f"array([{m[1].replace(';', ',')}])", expr)
    return eval(expr, {"__builtins__": {}, "array": np.array}, names)


def _fw_model() -> ModelFile:
    co = {
        k: Coefficient(None, "", "none", "not_determined", None, f"not determined ({k})")
        for k in FW_COEFFICIENTS
    }
    co.update({
        "mass": Coefficient(2.4, "kg", "n/a", "vehicle_file"),
        "inertia_xx": Coefficient(0.08, "kg m^2", "n/a", "measured"),
        "inertia_yy": Coefficient(0.10, "kg m^2", "n/a", "measured"),
        "inertia_zz": Coefficient(0.16, "kg m^2", "n/a", "measured"),
        "cd0": Coefficient(0.035, "", "A", "identified"),
        "induced_k": Coefficient(0.055, "", "A", "identified"),
        "oswald_e": Coefficient(0.78, "", "A", "identified"),
        "cl_0": Coefficient(0.22, "", "A", "identified"),
        "cl_alpha": Coefficient(4.8, "1/rad", "A", "identified"),
        "roll_ctrl_eff": Coefficient(0.12, "rad/s^2/Pa", "A", "identified"),
        "pitch_ctrl_eff": Coefficient(0.09, "rad/s^2/Pa", "A", "identified"),
        "yaw_ctrl_eff": Coefficient(0.03, "rad/s^2/Pa", "B", "identified"),
        "roll_damp": Coefficient(0.04, "m/(Pa s^2)", "B", "identified"),
        "pitch_damp": Coefficient(0.05, "m/(Pa s^2)", "B", "identified"),
        "yaw_damp": Coefficient(0.02, "m/(Pa s^2)", "B", "identified"),
        "pitch_alpha": Coefficient(-0.08, "rad/s^2/(Pa rad)", "B", "identified"),
        "cl_da": Coefficient(0.15, "", "A", "identified"),
        "cm_de": Coefficient(0.65, "", "A", "identified"),
        "cn_dr": Coefficient(0.07, "", "B", "identified"),
    })
    return ModelFile(
        vehicle="skywalker-x8",
        type="fixed_wing",
        engine_version="0.1.0",
        created="2026-11-30T00:00:00Z",
        flights=[{"log": "fw.ulg", "sha256": "ab" * 32, "fitted": True, "v_ref": 17.5}],
        geometry={
            "source": "vehicle_file",
            "wing_area_m2": 0.45,
            "wing_span_m": 1.85,
            "mean_chord_m": 0.243,
            "aspect_ratio": 7.6,
            "airspd_trim_m_s": 17.5,
        },
        coefficients=co,
        not_modelled=[],
        excitation={},
    )


def test_registry_and_identifier_sanitization():
    reg = exporters()
    assert "matlab" in reg
    assert _matlab_ident("quad_x500") == "quad_x500"
    assert _matlab_ident("skywalker-x8 v2!") == "skywalker_x8_v2"
    assert _matlab_ident("123-frame") == "v_123_frame"
    assert _matlab_ident("") == "vehicle"
    assert len(_matlab_ident("a" * 80)) == 40


def test_hover_esc_command_satisfies_force_balance():
    for a in (0.0, 0.3, 0.7, 1.0):
        u = _hover_esc_command(t_max_n=8.0, a=a, mass_kg=1.6, n_rotors=4)
        thrust = 4.0 * 8.0 * ((1.0 - a) * u + a * u * u)
        assert thrust == pytest.approx(1.6 * 9.80665, rel=1e-6)


def test_multicopter_matlab_export_files_math_and_manifest(tmp_path: Path):
    model = dataclasses.replace(
        _mc_model(
            mass=Coefficient(2.0, "kg", "n/a", "vehicle_file"),
            thrust_per_kg=_ident(10.0, "m/s^2"),
            a=_ident(0.35),
            tau_d=_ident(0.012, "s"),
            tau_m=_ident(0.038, "s"),
            lag_total=_ident(0.050, "s"),
            c=_ident(1.1),
            bcoef_x=_ident(40.0, "kg/m^2"),
            bcoef_y=_ident(50.0, "kg/m^2"),
            mcoef=_ident(0.18, "1/s"),
            mu_z=_ident(0.30, "1/s"),
        ),
        vehicle="quad-x500",
    )
    model_path = tmp_path / "quad.model.yaml"
    write_model_file(model, model_path)
    out_dir = tmp_path / "export_matlab_mc"

    res = write_export(model, model_path, "matlab", ExportOptions(), out_dir)
    assert res.target_version == "MATLAB / Simulink (R2020b+)"

    expected = {
        "quad_x500_params.m",
        "quad_x500_dynamics.m",
        "build_quad_x500_simulink.m",
        "simulate_quad_x500.m",
        "README.md",
    }
    assert set(res.files) == expected
    for fname in (*expected, "manifest.json", "MANIFEST.md"):
        assert (out_dir / fname).exists()

    params_m = (out_dir / "quad_x500_params.m").read_text(encoding="utf-8")
    dyn_m = (out_dir / "quad_x500_dynamics.m").read_text(encoding="utf-8")
    sim_m = (out_dir / "build_quad_x500_simulink.m").read_text(encoding="utf-8")
    smoke_m = (out_dir / "simulate_quad_x500.m").read_text(encoding="utf-8")

    _assert_matlab_balanced(params_m)
    _assert_matlab_balanced(dyn_m)
    _assert_matlab_balanced(sim_m)

    assert "p.type = 'multicopter';" in params_m
    assert "p.mass = 2;" in params_m
    assert "p.t_max = 20;" in params_m
    assert "p.a = 0.35;" in params_m
    assert "p.drag.bcoef_x = 40;" in params_m
    assert "p.drag.bcoef_y = 50;" in params_m
    assert "p.drag.mcoef = 0.18;" in params_m
    assert "p.drag.mu_z = 0.3;" in params_m
    assert "p.voltage = struct('exponent', 1.1);" in params_m
    assert "p.linear.A = [" in params_m and "p.linear.B = [" in params_m
    assert "p.linear.A_body = [" in params_m and "p.linear.B_body = [" in params_m
    assert "-p.rotors.y;" in params_m and "p.rotors.x;" in params_m

    assert "%#codegen" in dyn_m
    assert "function [xdot, accel_body, omega_dot] = quad_x500_dynamics(" in dyn_m
    assert "Stateflow.EMChart" in sim_m and "save_system(mdl);" in sim_m
    assert "ode45" in smoke_m

    manifest = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["format"] == EXPORT_FORMAT
    assert manifest["target"] == "matlab"
    dropped_whats = {n["what"] for n in manifest["dropped"]}
    assert "transport delay" in dropped_whats
    assert "battery voltage sag" in dropped_whats


def test_the_speed_moment_acts_against_the_motion(tmp_path: Path):
    """Moving right (+y) rolls the vehicle left and moving forward pitches it up, by the air's
    velocity: what the fit's signs say of rotors above the centre of mass."""
    model = _mc_model(speed_x=_ident(-2.6), speed_y=_ident(2.0))
    model_path = tmp_path / "quad.model.yaml"
    write_model_file(model, model_path)
    write_export(model, model_path, "matlab", ExportOptions(), tmp_path / "out")
    params = (tmp_path / "out" / "v_params.m").read_text(encoding="utf-8")
    dyn = (tmp_path / "out" / "v_dynamics.m").read_text(encoding="utf-8")
    found = re.search(r"^p\.speed_moment = \[([^\]]*)\];", params, re.MULTILINE)
    moment = [float(x) for x in re.split(r"[,\s]+", found[1].strip())]
    assert moment == pytest.approx([-0.065, 0.05], rel=1e-4)
    p = SimpleNamespace(speed_moment=lambda i: moment[i - 1], damping=np.array([0.1, 0.2, 0.3]))
    tau_speed = _eval_statement(dyn, "tau_speed", p=p, ux=3.0, uy=4.0)
    assert tau_speed == pytest.approx([-0.26, 0.15, 0.0], rel=1e-4)
    total = _eval_statement(dyn, "tau_total", p=p, tau_rot=np.array([1.0, 1.0, 1.0]),
                            tau_speed=tau_speed, omega=np.array([1.0, 1.0, 1.0]))
    assert total == pytest.approx([0.64, 0.95, 0.7], rel=1e-4)
    assert dyn.index("v_air = ") < dyn.index("tau_speed = ")  # the air's velocity, not the ground's


def test_multicopter_options_mass_and_name_override(tmp_path: Path):
    model = _mc_model(mass=None, bcoef_x=None, bcoef_y=None)
    model_path = tmp_path / "m.yaml"
    write_model_file(model, model_path)
    out_dir = tmp_path / "out"
    res = write_export(
        model, model_path, "matlab", ExportOptions(mass_kg=3.5, name="my-custom-quad"), out_dir
    )
    assert "my_custom_quad_params.m" in res.files
    params_m = (out_dir / "my_custom_quad_params.m").read_text(encoding="utf-8")
    assert "p.mass = 3.5;" in params_m
    assert "p.drag.bcoef_x = Inf;" in params_m
    assert "p.drag.k_x = 0;" in params_m
    assert any(n.what == "body quadratic drag" for n in res.dropped)


def test_fixed_wing_matlab_export(tmp_path: Path):
    model = _fw_model()
    model_path = tmp_path / "fw.model.yaml"
    write_model_file(model, model_path)
    out_dir = tmp_path / "export_matlab_fw"

    res = write_export(model, model_path, "matlab", ExportOptions(), out_dir)
    assert set(res.files) == {
        "skywalker_x8_params.m",
        "skywalker_x8_dynamics.m",
        "build_skywalker_x8_simulink.m",
        "simulate_skywalker_x8.m",
        "README.md",
    }

    params_m = (out_dir / "skywalker_x8_params.m").read_text(encoding="utf-8")
    dyn_m = (out_dir / "skywalker_x8_dynamics.m").read_text(encoding="utf-8")
    sim_m = (out_dir / "build_skywalker_x8_simulink.m").read_text(encoding="utf-8")

    _assert_matlab_balanced(params_m)
    _assert_matlab_balanced(dyn_m)
    _assert_matlab_balanced(sim_m)

    assert "p.type = 'fixed_wing';" in params_m
    assert "p.wing.area = 0.45;" in params_m
    assert "p.aero.cd0 = 0.035;" in params_m
    assert "p.aero.cl_alpha = 4.8;" in params_m
    assert "p.aero.pitch_alpha = -0.08;" in params_m
    assert "p.trim.airspeed_m_s = 17.5;" in params_m
    assert "p.linear.A = [" in params_m and "p.linear.B = [" in params_m
    assert "p.linear.regime = 'cruise';" in params_m
    assert "%#codegen" in dyn_m
    assert "(%d states, %d inputs)\\n', mdl, 13, 4" in sim_m

    # The fit's coefficients are positive for damping, so the moment must oppose the rate:
    # omega_dot = -qbar * damping_per_pa / V * omega at zero alpha and zero surfaces.
    omega_dot = _eval_statement(
        dyn_m, "alpha_dot_aero",
        p=SimpleNamespace(aero=SimpleNamespace(
            ctrl_eff=np.ones(3), damping_per_pa=np.array([0.04, 0.05, 0.02]), pitch_alpha=-0.08)),
        qbar=200.0, V_safe=20.0, alpha=0.0, da=0.0, de=0.0, dr=0.0,
        omega=np.array([0.5, -0.4, 0.3]),
    )
    assert omega_dot == pytest.approx([-0.2, 0.2, -0.06])


@pytest.mark.parametrize("vtol_type", ("standard", "tiltrotor", "tailsitter"))
def test_vtol_matlab_export_all_subtypes(monkeypatch, tmp_path: Path, vtol_type: str):
    k = VTOL_MODEL_KNOBS
    vd = VehicleData(
        vehicle=f"vtol_{vtol_type}",
        type="vtol",
        mass_kg=k["mass_kg"],
        mass_source="file",
        torque_to_thrust_m=k["torque_to_thrust"],
        wing_area_m2=k["wing_area_m2"],
        wing_span_m=k["wing_span_m"],
        inertia_xx_kg_m2=k["inertia_xx"],
        inertia_yy_kg_m2=k["inertia_yy"],
        inertia_zz_kg_m2=k["inertia_zz"],
        source="vtol.yaml",
    )
    p_ulg = tmp_path / f"{vtol_type}.ulg"
    p_ulg.write_bytes(f"vtol-matlab-{vtol_type}".encode())
    log = vtol_model_log(vtol_type=vtol_type, seed=61)
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)
    model, _ = build_model([p_ulg], vd)
    model_path = tmp_path / f"{vtol_type}.model.yaml"
    write_model_file(model, model_path)

    out_dir = tmp_path / f"matlab_{vtol_type}"
    res = write_export(model, model_path, "matlab", ExportOptions(), out_dir)
    prefix = f"vtol_{vtol_type}"
    params_m = (out_dir / f"{prefix}_params.m").read_text(encoding="utf-8")
    dyn_m = (out_dir / f"{prefix}_dynamics.m").read_text(encoding="utf-8")
    sim_m = (out_dir / f"build_{prefix}_simulink.m").read_text(encoding="utf-8")

    _assert_matlab_balanced(params_m)
    _assert_matlab_balanced(dyn_m)
    _assert_matlab_balanced(sim_m)

    # Cruise rate damping opposes the rate (same sign convention as the fixed-wing export).
    tau = _eval_statement(
        dyn_m, "tau_cruise_fw",
        p=SimpleNamespace(cruise=SimpleNamespace(aero=SimpleNamespace(
            ctrl_eff=np.ones(3), damping_per_pa=np.array([0.04, 0.05, 0.02]), pitch_alpha=-0.08))),
        I_fw_diag=np.array([0.1, 0.2, 0.5]), qbar=200.0, V_safe=20.0, alpha=0.0,
        da=0.0, de=0.0, dr=0.0, omega_fw=np.array([0.5, -0.4, 0.3]),
    )
    assert tau == pytest.approx([-0.02, 0.04, -0.03])

    assert f"p.vtol_type = '{vtol_type}';" in params_m
    assert "p.linear.hover.A = [" in params_m and "p.linear.cruise.A = [" in params_m
    if vtol_type == "tailsitter":
        assert "p.rot_mc_to_fw = [0, 0, -1; 0, 1, 0; 1, 0, 0];" in params_m
        # Verify tailsitter inertia swap between hover p.I and cruise p.cruise.I
        assert (
            f"p.I = diag([{k['inertia_xx']:g}, {k['inertia_yy']:g}, {k['inertia_zz']:g}]);"
            in params_m
        )
        assert (
            f"p.cruise.I = diag([{k['inertia_zz']:g}, {k['inertia_yy']:g}, {k['inertia_xx']:g}]);"
            in params_m
        )
        assert any(n.what == "tailsitter transition" for n in res.dropped)
    else:
        assert "p.rot_mc_to_fw = eye(3);" in params_m
        if vtol_type == "tiltrotor":
            assert any(n.what == "tiltrotor nacelles" for n in res.dropped)


def test_matlab_export_refuses_unknown_type(tmp_path: Path):
    model = _mc_model()
    bad = ModelFile(
        vehicle=model.vehicle,
        type="rover",
        engine_version=model.engine_version,
        created=model.created,
        flights=[],
        geometry=model.geometry,
        coefficients=model.coefficients,
        not_modelled=[],
    )
    model_path = tmp_path / "rover.model.yaml"
    model_path.write_text("placeholder", encoding="utf-8")
    with pytest.raises(ExportError, match="does not support model type"):
        write_export(bad, model_path, "matlab", ExportOptions(), tmp_path / "out")


def test_cli_export_to_matlab_and_list(tmp_path: Path, capsys):
    assert cli.main(["export", "--list"]) == 0
    listed = capsys.readouterr().out.splitlines()
    assert "matlab" in listed

    model = dataclasses.replace(
        _mc_model(mass=Coefficient(1.8, "kg", "n/a", "vehicle_file")),
        vehicle="cli_quad",
    )
    model_path = tmp_path / "cli_quad.model.yaml"
    write_model_file(model, model_path)
    out_dir = tmp_path / "cli_out"
    code = cli.main(["export", str(model_path), "--to", "matlab", "--out", str(out_dir)])
    assert code == 0
    assert (out_dir / "cli_quad_params.m").exists()
    assert (out_dir / "build_cli_quad_simulink.m").exists()
    assert (out_dir / "manifest.json").exists()


@pytest.mark.parametrize("vtol_type", ("standard", "tiltrotor", "tailsitter"))
def test_vtol_component_matlab_export_option(monkeypatch, tmp_path: Path, vtol_type: str):
    """M8.4: `--vtol-model component` exports continuous slipstream/strip VTOL MATLAB dynamics
    while keeping `blended` as an option."""
    k = VTOL_MODEL_KNOBS
    vd = VehicleData(
        vehicle=f"comp_{vtol_type}",
        type="vtol",
        mass_kg=k["mass_kg"],
        mass_source="file",
        torque_to_thrust_m=k["torque_to_thrust"],
        wing_area_m2=k["wing_area_m2"],
        wing_span_m=k["wing_span_m"],
        inertia_xx_kg_m2=k["inertia_xx"],
        inertia_yy_kg_m2=k["inertia_yy"],
        inertia_zz_kg_m2=k["inertia_zz"],
        source="vtol.yaml",
    )
    p_ulg = tmp_path / f"{vtol_type}.ulg"
    p_ulg.write_bytes(f"vtol-comp-{vtol_type}".encode())
    log = vtol_model_log(vtol_type=vtol_type, seed=62)
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: log)
    model, _ = build_model([p_ulg], vd)
    model_path = tmp_path / f"{vtol_type}.model.yaml"
    write_model_file(model, model_path)

    out_dir = tmp_path / f"comp_{vtol_type}"
    rc = cli.main([
        "export", str(model_path), "--to", "matlab",
        "--vtol-model", "component", "--out", str(out_dir),
    ])
    assert rc == 0
    prefix = f"comp_{vtol_type}"
    params_m = (out_dir / f"{prefix}_params.m").read_text(encoding="utf-8")
    dyn_m = (out_dir / f"{prefix}_dynamics.m").read_text(encoding="utf-8")
    _assert_matlab_balanced(params_m)
    _assert_matlab_balanced(dyn_m)
    assert "p.vtol_model = 'component';" in params_m
    assert "p.component = struct(" in params_m
    assert "local_induced_velocity" in dyn_m and "local_strip_aero" in dyn_m
    manifest = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
    dropped_whats = {n["what"] for n in manifest["dropped"]}
    assert "transition aerodynamics" not in dropped_whats
    assert "transition geometry parameters" in dropped_whats
