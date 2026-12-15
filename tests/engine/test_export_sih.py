"""The PX4 SIH exporter (engine/export/sih.py)."""

from __future__ import annotations

import dataclasses
import re

import pytest

from spectra_flight.engine.export import Export, ExportError, ExportOptions, exporters
from spectra_flight.engine.export.sih import SIH_DT_S, SIH_SLOTS, export, sih_slots
from spectra_flight.engine.model_file import Coefficient
from tests.engine.test_export_physical import _ident, _model

STOCK_ROTORS = [(0.2, 0.2, 1), (-0.2, -0.2, 1), (0.2, -0.2, -1), (-0.2, 0.2, -1)]
_LINE = re.compile(r"^[A-Z][A-Z0-9_]* -?[0-9.]+(e-?[0-9]+)?$")


def _rotors(model, rotors):
    geometry = dict(model.geometry)
    geometry["rotor_count"] = len(rotors)
    geometry["rotors"] = [{"x": x, "y": y, "spin": s} for x, y, s in rotors]
    return dataclasses.replace(model, geometry=geometry)


def _stock(**given):
    return _rotors(_model(**given), STOCK_ROTORS)


def _changed(**given):
    """The Task 1 truth model with thrust 7, inertia (0.04, 0.05, 0.06), Q_MAX 0.15 and lag
    0.077980; its damp_* stay."""
    return _rotors(_model(
        thrust_per_kg=_ident(7.0, "m/s^2"), eff_x=_ident(175.0), eff_y=_ident(140.0),
        eff_z=_ident(2.5), torque_to_thrust=Coefficient(0.15 / 7.0, "m", "n/a", "measured"),
        lag_total=_ident(0.077980, "s"), **given), STOCK_ROTORS)


def _params(result: Export) -> dict[str, float]:
    out = {}
    for line in result.files["vehicle.params"].splitlines():
        if line and not line.startswith("#"):
            name, value = line.split()
            out[name] = float(value)
    return out


def _dropped(result: Export) -> dict[str, str]:
    return {n.what: n.text for n in result.dropped}


def test_sih_stock_truth_exports_the_stock_parameters():
    result = export(_stock(), ExportOptions())
    p = _params(result)
    want = {"SIH_MASS": 1.0, "SIH_T_MAX": 5.0, "SIH_Q_MAX": 0.1, "SIH_L_ROLL": 0.2,
            "SIH_L_PITCH": 0.2, "SIH_IXX": 0.025, "SIH_IYY": 0.025, "SIH_IZZ": 0.03,
            "SIH_T_TAU": 0.05, "SIH_KDV": 1.0, "SIH_KDW": 0.025, "THR_MDL_FAC": 0.0}
    for name, value in want.items():
        assert p[name] == pytest.approx(value, rel=1e-4, abs=1e-6), name
    assert result.target_version == "PX4 v1.15.4 SIH"
    assert [v.name for v in result.values] == list(p)
    # the stock model needs no per-axis note and has no thrust curve to give up
    assert "per-axis damping" not in _dropped(result) and "thrust curve" not in _dropped(result)
    assert {"transport delay", "speed-squared drag", "voltage effect"} <= set(_dropped(result))


def test_sih_changed_truth():
    result = export(_changed(), ExportOptions())
    p = _params(result)
    for name, value in {"SIH_T_MAX": 7.0, "SIH_IXX": 0.04, "SIH_IYY": 0.05, "SIH_IZZ": 0.06,
                        "SIH_Q_MAX": 0.15, "SIH_T_TAU": 0.08}.items():
        assert p[name] == pytest.approx(value, rel=1e-4), name
    text = _dropped(result)["per-axis damping"]
    # KDW / I for the three axes (0.04667 / 0.04, / 0.05, / 0.06)
    for number in ("1.167", "0.9333", "0.7778"):
        assert number in text, text


def test_values_carry_their_sources_and_the_worst_grade():
    result = export(_stock(eff_x=_ident(200.0, grade="C")), ExportOptions())
    by_name = {v.name: v for v in result.values}
    assert by_name["SIH_IXX"].grade == "C" and "eff_x" in by_name["SIH_IXX"].source
    assert by_name["SIH_IYY"].grade == "A"
    assert by_name["SIH_T_MAX"].source == "thrust_per_kg, mass"
    assert by_name["SIH_Q_MAX"].grade == "A"
    assert by_name["SIH_L_ROLL"].grade == "n/a"
    assert by_name["SIH_KDV"].source.endswith("mu_z") and "mass" in by_name["SIH_KDV"].source


def test_the_file_is_a_gate_parameter_file():
    text = export(_stock(), ExportOptions()).files["vehicle.params"]
    assert "\r" not in text and text.endswith("\n")
    lines = text.splitlines()
    assert lines[0].startswith("#")
    data = [ln for ln in lines if not ln.startswith("#")]
    assert data and all(_LINE.match(ln) for ln in data), data
    names = [ln.split()[0] for ln in data]
    assert names == ["SIH_MASS", "SIH_T_MAX", "SIH_Q_MAX", "SIH_L_ROLL", "SIH_L_PITCH", "SIH_IXX",
                     "SIH_IYY", "SIH_IZZ", "SIH_T_TAU", "SIH_KDV", "SIH_KDW", "THR_MDL_FAC",
                     "CA_ROTOR0_PX", "CA_ROTOR0_PY", "CA_ROTOR1_PX", "CA_ROTOR1_PY",
                     "CA_ROTOR2_PX", "CA_ROTOR2_PY", "CA_ROTOR3_PX", "CA_ROTOR3_PY"]
    assert not any(v.split()[1].startswith("-0") and float(v.split()[1]) == 0 for v in data)


def test_small_numbers_stay_in_the_accepted_notation_and_zero_has_no_sign():
    result = export(_stock(damp_x=None, damp_y=None, damp_z=None, mu_z=None), ExportOptions())
    data = [ln for ln in result.files["vehicle.params"].splitlines() if not ln.startswith("#")]
    assert all(_LINE.match(ln) for ln in data)
    assert "SIH_KDW 0" in data and "SIH_KDV 0" in data
    assert SIH_DT_S == 0.004


def test_a_negligible_lag_is_the_step():
    result = export(_stock(lag_total=_ident(5e-5, "s")), ExportOptions())
    assert _params(result)["SIH_T_TAU"] == pytest.approx(SIH_DT_S, rel=1e-5)


def test_the_arms_are_written_in_sihs_slots():
    p = _params(export(_stock(), ExportOptions()))
    for k, (sx, sy) in enumerate(SIH_SLOTS):
        assert p[f"CA_ROTOR{k}_PX"] == pytest.approx(sx * p["SIH_L_PITCH"])
        assert p[f"CA_ROTOR{k}_PY"] == pytest.approx(sy * p["SIH_L_ROLL"])


def test_slots_follow_the_quadrants():
    rotors = [(-0.2, 0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, -0.2)]
    assert sih_slots(rotors) == [2, 3, 1, 0]
    shuffled = [STOCK_ROTORS[i] for i in (2, 0, 3, 1)]
    a = export(_stock(), ExportOptions()).files
    b = export(_rotors(_model(), shuffled), ExportOptions()).files
    assert a == b
    # rotors off the rectangle: mean distances still, and a note with the spread
    skew = [(0.2, 0.2, 1), (-0.25, -0.2, 1), (0.2, -0.2, -1), (-0.2, 0.2, -1)]
    result = export(_rotors(_model(), skew), ExportOptions())
    assert _params(result)["SIH_L_PITCH"] == pytest.approx(0.2125, rel=1e-4)
    assert "rotors off the rectangle" in _dropped(result)
    assert "rotors off the rectangle" not in _dropped(export(_stock(), ExportOptions()))


@pytest.mark.parametrize("rotors", [
    [(0.2, 0), (-0.2, 0), (0, 0.2), (0, -0.2)],
    [(0.2, 0.2), (0.1, 0.1), (0.2, -0.2), (-0.2, 0.2)],
])
def test_a_layout_that_is_not_one_per_quadrant_is_refused(rotors):
    with pytest.raises(ExportError, match="one rotor in each quadrant"):
        sih_slots(rotors)
    model = _rotors(_model(), [(x, y, 1) for x, y in rotors])
    with pytest.raises(ExportError, match="SIH needs one rotor in each quadrant"):
        export(model, ExportOptions())


def test_eight_rotors_are_refused_naming_the_count():
    eight = [(x, y, 1) for x in (0.1, -0.1, 0.3, -0.3) for y in (0.1, -0.1)]
    with pytest.raises(ExportError) as err:
        export(_rotors(_model(), eight), ExportOptions())
    assert "one rotor in each quadrant" in str(err.value) and "8 rotors" in str(err.value)


def _assumed(result: Export) -> dict[str, str]:
    return {n.what: n.text for n in result.assumed}


def test_mu_z_fills_the_drag():
    result = export(_stock(mass=Coefficient(2.0, "kg", "n/a", "vehicle_file")), ExportOptions())
    assert _params(result)["SIH_KDV"] == pytest.approx(2.0)  # mass * mu_z
    assert "body-z drag written for all directions" in _dropped(result)["drag"]
    # the manifest never says the horizontal drag is 0 where SIH_KDV carries mu_z
    assert _assumed(result)["drag"] == ("mcoef not determined: SIH_KDV (mass * mu_z, the "
                                        "body-z drag) acts in every direction, the horizontal "
                                        "included"), result.assumed
    assert [n.what for n in result.assumed].count("drag") == 1
    result = export(_stock(mcoef=_ident(0.5, "1/s"), mu_z=None), ExportOptions())
    assert _assumed(result)["drag"] == ("mu_z not determined: SIH_KDV (mass * mcoef) acts in "
                                        "every direction, the vertical included")
    result = export(_stock(mu_z=None), ExportOptions())
    assert _params(result)["SIH_KDV"] == 0.0
    assert any(n.what == "drag" and "SIH_KDV" in n.text for n in result.assumed)


def test_mcoef_is_written_and_the_unwritten_mu_z_is_compared():
    model = _stock(mcoef=_ident(0.5, "1/s"))
    result = export(model, ExportOptions())
    assert _params(result)["SIH_KDV"] == pytest.approx(0.5)
    text = _dropped(result)["drag"]
    assert "mu_z" in text and "100 %" in text  # mu_z 1.0 against mcoef 0.5
    assert "body-z drag written" not in text


def test_partly_determined_damping_names_what_sih_applies():
    """SIH_KDW, the mean of the determined axes' damping, acts on every axis: the manifest
    names the undetermined ones and the damping SIH gives them."""
    result = export(_stock(damp_z=None), ExportOptions())
    assert _params(result)["SIH_KDW"] == pytest.approx(0.025, rel=1e-4)
    assert _assumed(result)["damping"] == (
        "damp_z not determined: SIH's one constant SIH_KDW 0.025 N m s/rad acts on that axis "
        "too (KDW / I_zz 0.8333 1/s)"), result.assumed
    none = _assumed(export(_stock(damp_x=None, damp_y=None, damp_z=None), ExportOptions()))
    assert none["damping"].endswith("taken as 0 on those axes")


def test_the_dropped_terms_name_what_the_fit_split():
    model = _stock(tau_d=_ident(0.01, "s"), bcoef_x=_ident(0.2, "kg/m^2"),
                   bcoef_y=_ident(0.3, "kg/m^2"), c=_ident(0.5))
    dropped = _dropped(export(model, ExportOptions()))
    assert "tau_d" in dropped["transport delay"]
    assert "bcoef_x" in dropped["speed-squared drag"] and "bcoef_y" in dropped["speed-squared drag"]
    assert "c 0.5" in dropped["voltage effect"]
    assert "none" in dropped["speed stability"]
    moving = _dropped(export(_stock(speed_x=_ident(-2.6), speed_y=_ident(2.3)), ExportOptions()))
    assert "speed_x -2.6" in moving["speed stability"]
    assert "speed_y 2.3" in moving["speed stability"]


def test_the_thrust_curve_is_dropped_with_its_size_when_it_matters():
    # a vehicle curve with a = 0.6 flown at THR_MDL_FAC 0 cannot be matched by SIH's linear one
    model = _stock(a=_ident(0.6))
    result = export(model, ExportOptions(thr_mdl_fac=0.0))
    assert "thrust curve" in _dropped(result)
    assert 0.0 <= _params(result)["THR_MDL_FAC"] <= 1.0


def test_nominal_mass_is_said():
    result = export(_stock(mass=None), ExportOptions())
    assert _params(result)["SIH_MASS"] == 1.0
    text = next(n.text for n in result.assumed if n.what == "mass")
    assert "forces, torques and energies in this simulation are not the vehicle's" in text


def test_the_vehicle_name_is_in_the_header():
    first = export(_stock(), ExportOptions()).files["vehicle.params"].splitlines()[0]
    assert first.startswith("#") and "v" in first
    named = export(_stock(), ExportOptions(name="mine")).files["vehicle.params"].splitlines()[0]
    assert "mine" in named


def test_the_registry_loads_this_exporter():
    result = exporters()["sih"](_stock(), ExportOptions())
    assert isinstance(result, Export) and list(result.files) == ["vehicle.params"]
