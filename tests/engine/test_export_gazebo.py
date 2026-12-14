"""The Gazebo exporter (engine/export/gazebo.py)."""

from __future__ import annotations

import dataclasses
import json
import math
import re
import xml.etree.ElementTree as ET

import pytest

from spectra_flight.engine.export import (
    Export,
    ExportError,
    ExportOptions,
    exporters,
    write_export,
)
from spectra_flight.engine.export.gazebo import (
    GRAVITY,
    MAX_ROT_VELOCITY,
    ROTOR_MASS_KG,
    ROTOR_RADIUS_M,
    TARGET_VERSION,
    export,
    flu,
    rotor_mass_kg,
)
from spectra_flight.engine.export.physical import physical
from spectra_flight.engine.model_file import Coefficient, write_model_file
from tests.engine.test_export_physical import _ident, _model
from tests.engine.test_export_sih import _rotors

X500_ROTORS = [(0.174, 0.174, 1), (-0.174, -0.174, 1), (0.174, -0.174, -1), (-0.174, 0.174, -1)]
_LINE = re.compile(r"^[A-Z][A-Z0-9_]* -?[0-9.]+(e-?[0-9]+)?$")


def _x500(**given):
    """The x500's SDF values as a model file: T_max 8.54858 N at the whole model's 2.064 kg,
    its whole inertia (base plus the rotors at their arms), kappa 0.016, a = 1."""
    values = dict(
        thrust_per_kg=_ident(4.14176, "m/s^2"), mass=Coefficient(2.064, "kg", "n/a",
                                                                 "vehicle_file"),
        torque_to_thrust=Coefficient(0.016, "m", "n/a", "measured"),
        eff_x=_ident(8.54858 / 0.0236077), eff_y=_ident(8.54858 / 0.0236077),
        eff_z=_ident(8.54858 * 0.016 / 0.0438753), lag_total=_ident(0.02, "s"),
        mcoef=_ident(0.12024, "1/s"), a=_ident(1.0))
    values.update(given)
    return _rotors(_model(**values), X500_ROTORS)


def _sdf(result: Export) -> ET.Element:
    names = [n for n in result.files if n.endswith("/model.sdf")]
    assert len(names) == 1, list(result.files)
    return ET.fromstring(result.files[names[0]])


def _num(element: ET.Element, path: str) -> float:
    found = element.find(path)
    assert found is not None, path
    return float(found.text)


def _inertia(link: ET.Element) -> tuple[float, float, float]:
    return tuple(_num(link, f"inertial/inertia/{a}") for a in ("ixx", "iyy", "izz"))


def _links(root: ET.Element) -> tuple[ET.Element, list[ET.Element]]:
    model = root.find("model")
    base = model.find("link[@name='base_link']")
    rotors = [link for link in model.findall("link") if link.get("name") != "base_link"]
    return base, rotors


def _plugins(root: ET.Element) -> list[ET.Element]:
    return [p for p in root.find("model").findall("plugin")
            if p.get("name") == "gz::sim::systems::MulticopterMotorModel"]


def _params(result: Export) -> dict[str, float]:
    out = {}
    for line in result.files["vehicle.params"].splitlines():
        if line and not line.startswith("#"):
            name, value = line.split()
            out[name] = float(value)
    return out


def _dropped(result: Export) -> dict[str, str]:
    return {n.what: n.text for n in result.dropped}


def _assumed(result: Export) -> dict[str, str]:
    return {n.what: n.text for n in result.assumed}


def test_x500_truth_exports_the_x500():
    result = export(_x500(), ExportOptions())
    assert result.target_version == TARGET_VERSION == "PX4 v1.15.4 Gazebo (gz-garden)"
    root = _sdf(result)
    base, rotors = _links(root)
    assert _num(base, "inertial/mass") == pytest.approx(2.0, rel=1e-3)
    assert _inertia(base) == pytest.approx((0.02167, 0.02167, 0.04), rel=1e-3)
    assert len(rotors) == 4
    for link in rotors:
        assert _num(link, "inertial/mass") == pytest.approx(ROTOR_MASS_KG, rel=1e-3)
    plugins = _plugins(root)
    assert len(plugins) == 4
    for k, plugin in enumerate(plugins):
        assert _num(plugin, "motorConstant") == pytest.approx(8.54858e-06, rel=1e-3)
        assert _num(plugin, "momentConstant") == pytest.approx(0.016, rel=1e-3)
        assert _num(plugin, "rotorDragCoefficient") == pytest.approx(8.064e-05, rel=1e-3)
        assert _num(plugin, "maxRotVelocity") == MAX_ROT_VELOCITY == 1000.0
        assert _num(plugin, "timeConstantUp") == _num(plugin, "timeConstantDown") == 0.02
        assert _num(plugin, "rollingMomentCoefficient") == 0.0
        assert int(plugin.find("motorNumber").text) == k
        assert plugin.find("jointName").text == f"rotor_{k}_joint"
        assert plugin.find("linkName").text == f"rotor_{k}"
    p = _params(result)
    assert p["THR_MDL_FAC"] == 0.0
    assert p["CA_ROTOR_COUNT"] == 4
    assert GRAVITY == 9.80665


def test_the_frame_is_converted_once():
    assert flu(0.174, 0.174) == (0.174, -0.174)
    assert flu(-0.1, -0.2) == (-0.1, 0.2)
    root = _sdf(export(_x500(), ExportOptions()))
    _, rotors = _links(root)
    # the x500's own layout (x500_base/model.sdf), in the model's rotor order
    want = [((0.174, -0.174), "ccw"), ((-0.174, 0.174), "ccw"), ((0.174, 0.174), "cw"),
            ((-0.174, -0.174), "cw")]
    plugins = {p.find("linkName").text: p for p in _plugins(root)}
    for k, ((x, y), turning) in enumerate(want):
        link = rotors[k]
        assert link.get("name") == f"rotor_{k}"
        pose = [float(v) for v in link.find("pose").text.split()]
        assert pose[:2] == pytest.approx([x, y]) and pose[2] == 0.0
        assert plugins[f"rotor_{k}"].find("turningDirection").text == turning
        joint = root.find(f"model/joint[@name='rotor_{k}_joint']")
        assert joint.get("type") == "revolute"
        assert joint.find("parent").text == "base_link" and joint.find("child").text == f"rotor_{k}"
        assert joint.find("axis/xyz").text.split() == ["0", "0", "1"]
    # PX4's allocation stays in its own axes, with KM = spin * kappa
    p = _params(export(_x500(), ExportOptions()))
    for k, (x, y, spin) in enumerate(X500_ROTORS):
        assert (p[f"CA_ROTOR{k}_PX"], p[f"CA_ROTOR{k}_PY"]) == (x, y)
        assert p[f"CA_ROTOR{k}_KM"] == pytest.approx(spin * 0.016)


def _hexa(**given):
    rotors = [(0.3 * math.cos(k * math.pi / 3), 0.3 * math.sin(k * math.pi / 3), (-1) ** k)
              for k in range(6)]
    return _rotors(_model(mass=Coefficient(1.5, "kg", "n/a", "vehicle_file"), **given), rotors)


def _small_quad():
    """0.25 kg, arms 0.06 m, inertia (1.5e-4, 1.5e-4, 2.5e-4): the rotor mass is set by the
    inertia, not by the x500's 16 g."""
    model = _model(mass=Coefficient(0.25, "kg", "n/a", "vehicle_file"),
                   thrust_per_kg=_ident(10.0, "m/s^2"), eff_x=_ident(2.5 / 1.5e-4),
                   eff_y=_ident(2.5 / 1.5e-4), eff_z=_ident(2.5 * 0.02 / 2.5e-4))
    return _rotors(model, [(0.06, 0.06, 1), (-0.06, -0.06, 1), (0.06, -0.06, -1),
                           (-0.06, 0.06, -1)])


@pytest.mark.parametrize("make", [_small_quad, _hexa, lambda: _model(mass=None)],
                         ids=["small quad", "hexarotor", "no mass"])
def test_small_and_odd_vehicles(make):
    model = make()
    p, _, _ = physical(model)
    result = export(model, ExportOptions())
    root = _sdf(result)
    assert root.tag == "sdf"
    base, rotors = _links(root)
    assert len(rotors) == len(p.rotors) == len(_plugins(root))
    masses = [_num(link, "inertial/mass") for link in (base, *rotors)]
    assert all(m > 0.0 for m in masses), masses
    for link in (base, *rotors):
        assert all(i > 0.0 for i in _inertia(link)), link.get("name")
    # as written (6 significant figures)
    assert sum(masses) == pytest.approx(p.mass_kg, rel=1e-5)
    # the exporter's own numbers: base plus rotors is the model's mass and inertia
    v = {e.name: e.value for e in result.values}
    r = rotor_mass_kg(p)
    assert v["rotor mass"] == r and v["base_link mass"] + len(p.rotors) * r == pytest.approx(
        p.mass_kg, rel=1e-9)
    j = v["rotor inertia"]
    sx = sum(x * x for x, _, _ in p.rotors)
    sy = sum(y * y for _, y, _ in p.rotors)
    n = len(p.rotors)
    whole = (v["base_link ixx"] + r * sy + n * j, v["base_link iyy"] + r * sx + n * j,
             v["base_link izz"] + r * (sx + sy) + n * j)
    assert whole == pytest.approx(p.inertia, rel=1e-9)
    # and as written, the rotor links at their poses
    written = [0.0, 0.0, 0.0]
    for link in (base, *rotors):
        x, y = (float(t) for t in link.find("pose").text.split()[:2]) if link is not base else (
            0.0, 0.0)
        mass = _num(link, "inertial/mass")
        own = _inertia(link)
        written[0] += own[0] + mass * y * y
        written[1] += own[1] + mass * x * x
        written[2] += own[2] + mass * (x * x + y * y)
    assert written == pytest.approx(p.inertia, rel=1e-5)


def test_the_rotor_mass_rule():
    p, _, _ = physical(_x500())
    assert rotor_mass_kg(p) == ROTOR_MASS_KG == 0.016
    p, _, _ = physical(_small_quad())
    # yaw binds: 0.2 I_zz / sum(x^2 + y^2) = 0.2 * 2.5e-4 / (4 * 0.0072) = 1.736e-3, under 1 %
    # of 0.25 kg; the rotors' own inertia (4 * 0.4 R^2) is in the sum
    assert rotor_mass_kg(p) == pytest.approx(
        0.2 * 2.5e-4 / (4 * 0.0072 + 4 * 0.4 * ROTOR_RADIUS_M ** 2), rel=1e-9)
    assert rotor_mass_kg(p) == pytest.approx(0.2 * 2.5e-4 / (4 * 0.0072), rel=0.01)
    p, _, _ = physical(_model(mass=Coefficient(0.5, "kg", "n/a", "vehicle_file")))
    assert rotor_mass_kg(p) == pytest.approx(0.005)  # 1 % of the mass


def test_the_parameters_are_a_gate_parameter_file():
    result = export(_hexa(), ExportOptions())
    text = result.files["vehicle.params"]
    assert "\r" not in text and text.endswith("\n")
    data = [ln for ln in text.splitlines() if not ln.startswith("#")]
    assert data and all(_LINE.match(ln) for ln in data), data
    p = _params(result)
    assert p["CA_ROTOR_COUNT"] == 6
    for n in range(1, 7):
        assert (p[f"SIM_GZ_EC_FUNC{n}"], p[f"SIM_GZ_EC_MIN{n}"], p[f"SIM_GZ_EC_MAX{n}"]) == (
            100 + n, 0, 1000)
    assert "SIM_GZ_EC_FUNC7" not in p
    assert [line.split()[0] for line in data][-1] == "THR_MDL_FAC"
    for k in range(6):
        assert p[f"CA_ROTOR{k}_KM"] == pytest.approx((-1) ** k * 0.02)


def test_the_esc_check_is_off_for_a_motor_that_idles_at_zero():
    """SIM_GZ_EC_MINn 0 idles a motor at zero speed, which PX4 v1.15.4's Gazebo bridge reports
    as an ESC not armed: with the ESC check on, PX4 disarms right after arming (the record's
    R-44 and R-47: spike/sitl-logs/gz-model, gz-export-arming). The export turns it off and
    says so."""
    result = export(_x500(), ExportOptions())
    p = _params(result)
    assert p["SIM_GZ_EC_MIN1"] == 0 and p["FD_ESCS_EN"] == 0
    assert any(n.what == "ESC check" and "FD_ESCS_EN 0" in n.text for n in result.assumed)
    assert "`FD_ESCS_EN` 0" in result.files["README.md"]


def test_more_rotors_than_gazebos_outputs_are_refused():
    nine = [(0.3 * math.cos(k * 0.7), 0.3 * math.sin(k * 0.7), (-1) ** k) for k in range(9)]
    with pytest.raises(ExportError, match="9 rotors"):
        export(_rotors(_model(), nine), ExportOptions())


def test_a_linear_vehicle_gets_a_curve_near_1():
    # PX4's curve at 1 undoes the rotor's square exactly
    linear = export(_model(a=_ident(0.0)), ExportOptions(thr_mdl_fac=0.0))
    assert _params(linear)["THR_MDL_FAC"] > 0.99
    assert "thrust curve" not in _dropped(linear)
    between = export(_model(a=_ident(0.3)), ExportOptions(thr_mdl_fac=0.0))
    fac = _params(between)["THR_MDL_FAC"]
    assert 0.0 < fac < 1.0
    text = _dropped(between).get("thrust curve")
    assert text is not None and "%" in text and "square" in text, between.dropped


def test_what_gazebo_cannot_hold_is_said():
    model = _x500(tau_d=_ident(0.008, "s"), bcoef_x=_ident(0.2, "kg/m^2"),
                  bcoef_y=_ident(0.3, "kg/m^2"), c=_ident(0.5), mu_z=_ident(0.7, "1/s"))
    result = export(model, ExportOptions())
    dropped = _dropped(result)
    assert "damp_x 1" in dropped["rotational damping"]  # the model's values
    assert "N m s/rad" in dropped["rotational damping"]
    assert "bcoef_x" in dropped["speed-squared drag"] and "bcoef_y" in dropped[
        "speed-squared drag"]
    assert "mu_z 0.7" in dropped["body-z drag"]
    assert "none" in dropped["speed stability"]
    moving = export(_model(speed_x=_ident(-2.6), speed_y=_ident(2.3)), ExportOptions())
    assert "speed_x -2.6" in _dropped(moving)["speed stability"]
    assert "speed_y 2.3" in _dropped(moving)["speed stability"]
    assert "0.02 s" in dropped["spin-up and spin-down"]
    assert "tau_d" in dropped["transport delay"]
    assert "c 0.5" in dropped["voltage effect"]
    assumed = _assumed(result)
    assert "1000 rad/s" in assumed["maxRotVelocity"]
    assert "0.016 kg" in assumed["rotor mass"]
    assert "mass" not in assumed and "torque to thrust" not in assumed
    # a model without mass, kappa or mcoef says what was taken
    bare = export(_model(mass=None, torque_to_thrust=None), ExportOptions())
    assumed = _assumed(bare)
    assert {"mass", "torque to thrust", "drag", "maxRotVelocity", "rotor mass"} <= set(assumed)
    assert "rotorDragCoefficient 0" in assumed["drag"]
    assert "none" in _dropped(bare)["speed-squared drag"]


def test_the_files_are_named_for_the_vehicle(tmp_path):
    model = _x500()
    model = dataclasses.replace(model, vehicle="My X500 Quad")
    result = export(model, ExportOptions())
    want = {"model/my_x500_quad/model.sdf", "model/my_x500_quad/model.config", "vehicle.params",
            "README.md"}
    assert set(result.files) == want
    assert _sdf(result).find("model").get("name") == "my_x500_quad"
    config = ET.fromstring(result.files["model/my_x500_quad/model.config"])
    assert config.find("name").text == "my_x500_quad"
    assert config.find("sdf").text == "model.sdf"
    readme = result.files["README.md"]
    assert "PX4_SIM_MODEL=gz_my_x500_quad" in readme and "PX4_SYS_AUTOSTART=4001" in readme
    assert "GZ_SIM_RESOURCE_PATH" in readme
    named = export(model, ExportOptions(name="Other-Name 2"))
    assert "model/other_name_2/model.sdf" in named.files
    # through the registry, with the manifest listing the four files
    path = tmp_path / "x500.model.yaml"
    write_model_file(model, path)
    out = tmp_path / "out"
    write_export(model, path, "gazebo", ExportOptions(), out)
    manifest = json.loads((out / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["target"] == "gazebo" and manifest["files"] == sorted(want)
    assert (out / "model" / "my_x500_quad" / "model.sdf").is_file()
    assert b"\r" not in (out / "model" / "my_x500_quad" / "model.sdf").read_bytes()


def test_the_template_brings_the_x500s_sensors():
    base, _ = _links(_sdf(export(_x500(), ExportOptions())))
    sensors = {s.get("name"): s.get("type") for s in base.findall("sensor")}
    assert sensors == {"air_pressure_sensor": "air_pressure", "imu_sensor": "imu",
                       "navsat_sensor": "navsat"}
    assert base.find("sensor[@name='imu_sensor']/update_rate").text == "250"
    assert base.find("collision/geometry/box") is not None
    assert base.find("visual/geometry/box") is not None


def test_the_registry_loads_this_exporter():
    result = exporters()["gazebo"](_x500(), ExportOptions())
    assert isinstance(result, Export) and "vehicle.params" in result.files


def test_an_inertia_gazebo_cannot_load_is_refused():
    """Gazebo loads a link only when each principal moment of its inertia is at most the sum
    of the other two (a rigid body's). The octorotor 34d336ff's fit (eff_x 4.89, eff_y 1.91)
    gave the base link iyy 1.649 over ixx + izz 0.669 kg m^2; Gazebo said "A link named
    base_link has invalid inertia", spawned the model without its sensors and PX4 never got
    ready to arm (the record's R-53: spike/sitl-logs/public-34d336ff-gz). The export now
    refuses it, naming the moments."""
    # T_max 5 N: ixx 5/200 = 0.025, iyy 5/50 = 0.1, izz 5*0.02/3.33333 = 0.03; the base link's
    # each less the rotors' share
    model = _model(eff_y=_ident(50.0))
    with pytest.raises(ExportError, match=r"iyy 0\.0995984 kg m\^2 is more than ixx \+ izz, "
                       r"0\.0245984 \+ 0\.0291984") as e:
        export(model, ExportOptions())
    said = str(e.value)
    assert "invalid inertia" in said
    # either cause: the fit's inertia, or what is left of it once the rotor links' is taken off
    assert ("the vehicle's inertia, from the fit's eff_x, eff_y, eff_z, thrust_per_kg, mass and "
            "torque_to_thrust, after the rotor links' share is taken off") in said
    # iyy twice ixx (0.05, under ixx + izz 0.055) exports
    export(_model(eff_y=_ident(100.0)), ExportOptions())
