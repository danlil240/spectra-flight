"""The model's ratios as physical values (engine/export/physical.py)."""

from __future__ import annotations

import dataclasses

import pytest

from spectra_flight.engine.export import ExportError
from spectra_flight.engine.export.physical import (
    NOMINAL_KAPPA_M,
    NOMINAL_MASS_KG,
    physical,
)
from spectra_flight.engine.model_file import COEFFICIENTS, Coefficient, ModelFile

_NOT = "not determined: fly a thing"


def _ident(value, unit="", grade="A", source="identified"):
    return Coefficient(value, unit, grade, source)


def _model(flights=None, geometry_source="vehicle_file", **given) -> ModelFile:
    """A SIH-like model (thrust 5 per kg, effectiveness 200, 3.33333, lag 48 ms) with the
    coefficients in `given` replacing the defaults; `None` makes one not determined."""
    co = {name: Coefficient(None, "", "none", "not_determined", None, f"{_NOT} ({name})")
          for name in COEFFICIENTS}
    co.update(
        thrust_per_kg=_ident(5.0, "m/s^2"), eff_x=_ident(200.0), eff_y=_ident(200.0),
        eff_z=_ident(3.33333), lag_total=_ident(0.047972, "s"),
        damp_x=_ident(1.0), damp_y=_ident(1.0), damp_z=_ident(0.833333), mu_z=_ident(1.0),
        mass=Coefficient(1.0, "kg", "n/a", "vehicle_file"),
        torque_to_thrust=Coefficient(0.02, "m", "n/a", "measured"),
        a=Coefficient(0.0, "", "none", "log_parameter"),
    )
    for name, value in given.items():
        if value is None:
            co[name] = Coefficient(None, "", "none", "not_determined", None, f"{_NOT} ({name})")
        else:
            co[name] = value
    if flights is None:
        flights = [{"log": "a.ulg", "sha256": "ab" * 32, "thr_mdl_fac": 0.0, "fitted": True}]
    return ModelFile(
        vehicle="v", type="multicopter", engine_version="0", created="2026-11-25T00:00:00Z",
        flights=flights,
        geometry={"source": geometry_source, "rotor_count": 4,
                  "rotors": [{"x": 0.1, "y": 0.1, "spin": 1}, {"x": -0.1, "y": -0.1, "spin": 1},
                             {"x": 0.1, "y": -0.1, "spin": -1}, {"x": -0.1, "y": 0.1, "spin": -1}]},
        coefficients=co, not_modelled=[])


def _flight(fac, fitted=True):
    return {"log": "x.ulg", "sha256": "cd" * 32, "thr_mdl_fac": fac, "fitted": fitted}


def test_flown_factor_is_the_fitted_flights():
    flights = [_flight(0.30), _flight(0.305), _flight(0.0, fitted=False)]
    phys, _, _ = physical(_model(flights=flights))
    assert phys.flown_thr_mdl_fac == pytest.approx(0.30, abs=0.01)
    phys, _, _ = physical(_model(flights=[_flight(0.30), _flight(0.0)]))
    assert phys.flown_thr_mdl_fac is None
    phys, _, _ = physical(_model(flights=[_flight(None)]))
    assert phys.flown_thr_mdl_fac is None


def test_sih_truth_to_physical():
    phys, exported, notes = physical(_model())
    assert phys.mass_kg == 1.0
    assert phys.t_max_n == pytest.approx(5.0, rel=1e-5)
    assert phys.inertia == pytest.approx((0.025, 0.025, 0.03), rel=1e-5)
    assert phys.damping == pytest.approx((0.025, 0.025, 0.025), rel=1e-5)
    assert phys.kappa_m == 0.02 and phys.lag_s == 0.047972 and phys.mu_z == 1.0
    assert phys.rotors[2] == (0.1, -0.1, -1)
    assert phys.mcoef is None and phys.bcoef == (None, None)
    assert not [n for n in notes if n.what in ("mass", "torque to thrust")]
    t_max = next(e for e in exported if e.name == "t_max")
    assert t_max.source == "thrust_per_kg, mass" and t_max.grade == "A"
    assert next(e for e in exported if e.name == "mass").grade == "n/a"


def test_the_speed_moment_is_the_coefficient_times_the_inertia():
    phys, exported, _ = physical(_model(speed_x=_ident(-2.6, grade="B"), speed_y=_ident(2.0)))
    assert phys.speed_moment == pytest.approx((-2.6 * 0.025, 2.0 * 0.025), rel=1e-5)
    by_name = {e.name: e for e in exported}
    assert by_name["speed_moment_x"].grade == "B"
    assert by_name["speed_moment_x"].source == "speed_x, inertia_xx"
    phys, exported, _ = physical(_model())  # not determined: none
    assert phys.speed_moment == (0.0, 0.0)
    assert not [e for e in exported if e.name.startswith("speed_moment")]


def test_ratios_survive_a_nominal_mass():
    model = _model(mass=None, torque_to_thrust=None)
    phys, _, notes = physical(model)
    by_what = {n.what: n for n in notes}
    assert phys.mass_kg == NOMINAL_MASS_KG == 1.0
    assert phys.kappa_m == NOMINAL_KAPPA_M == 0.016
    assert "forces, torques and energies in this simulation are not the vehicle's" in (
        by_what["mass"].text)
    assert "torque to thrust" in by_what
    co = model.coefficients
    for given in (None, 2.5):
        phys, _, _ = physical(model, mass_kg=given)
        if given is not None:
            assert phys.mass_kg == 2.5 and "mass" not in {
                n.what for n in physical(model, mass_kg=given)[2]}
        assert phys.t_max_n / phys.mass_kg == pytest.approx(co["thrust_per_kg"].value, rel=1e-9)
        assert phys.t_max_n / phys.inertia[0] == pytest.approx(co["eff_x"].value, rel=1e-9)
        assert phys.t_max_n * phys.kappa_m / phys.inertia[2] == pytest.approx(
            co["eff_z"].value, rel=1e-9)
    # a measured inertia with the nominal mass would break T_max / I_xx = eff_x: it is not
    # used, and the manifest says so with its value
    measured = _model(mass=None, inertia_xx=Coefficient(0.03, "kg m^2", "n/a", "measured"))
    phys, exported, notes = physical(measured)
    assert phys.t_max_n / phys.inertia[0] == pytest.approx(200.0, rel=1e-9)
    assert next(e for e in exported if e.name == "inertia_xx").source.startswith("eff_x")
    note = next(n for n in notes if n.what == "inertia")
    assert note.text == ("inertia_xx 0.03 kg m^2 (measured) not used: the mass is nominal, and "
                         "with it a measured inertia would break the ratios; taken from the "
                         "effectiveness"), note
    # with a mass given or in the model, it is exported as measured
    for phys, _, notes in (physical(measured, mass_kg=1.5), physical(_model(
            inertia_xx=Coefficient(0.03, "kg m^2", "n/a", "measured")))):
        assert phys.inertia[0] == 0.03 and "inertia" not in {n.what for n in notes}


def test_a_measured_inertia_is_kept():
    model = _model(inertia_xx=Coefficient(0.03, "kg m^2", "n/a", "measured"))
    phys, exported, _ = physical(model)
    assert phys.inertia[0] == 0.03
    e = next(e for e in exported if e.name == "inertia_xx")
    assert "measured" in e.source and e.grade == "n/a"
    # an identified inertia in the file is not taken: the effectiveness gives it
    model = _model(inertia_xx=Coefficient(0.9, "kg m^2", "C", "identified"))
    assert physical(model)[0].inertia[0] == pytest.approx(0.025, rel=1e-5)


@pytest.mark.parametrize("name", ["eff_y", "lag_total", "thrust_per_kg", "eff_z"])
def test_a_missing_required_coefficient(name):
    with pytest.raises(ExportError) as err:
        physical(_model(**{name: None}))
    assert name in str(err.value) and f"{_NOT} ({name})" in str(err.value)


def test_missing_optional_parts_are_assumed():
    model = _model(damp_x=None, damp_y=None, damp_z=None, mu_z=None)
    phys, _, notes = physical(model)
    assert phys.damping == (0.0, 0.0, 0.0)
    assert phys.mcoef is None and phys.mu_z is None and phys.bcoef == (None, None)
    by_what = {n.what: n.text for n in notes}
    assert "damp_x" in by_what["damping"] and "damp_z" in by_what["damping"]
    assert all(k in by_what["drag"] for k in ("mcoef", "mu_z", "bcoef_x", "bcoef_y"))


def test_the_grade_c_note_names_what_was_exported():
    """eff_x graded C does not reach the export when a measured inertia replaced it."""
    model = _model(eff_x=_ident(200.0, grade="C"),
                   inertia_xx=Coefficient(0.03, "kg m^2", "C", "measured"))
    c_notes = [n.text for n in physical(model)[2] if n.what == "grade C"]
    assert c_notes == ["inertia_xx is graded C: it is exported, but the model holds it with "
                       "little confidence"], c_notes


@pytest.mark.parametrize("mass", [-1.0, 0.0, float("nan"), float("inf")])
def test_a_mass_that_cannot_be_used(mass):
    with pytest.raises(ExportError, match="mass") as err:
        physical(_model(), mass_kg=mass)
    assert f"{mass:g}" in str(err.value) and "--mass-kg" in str(err.value)
    with pytest.raises(ExportError, match="mass") as err:
        physical(_model(mass=Coefficient(mass, "kg", "n/a", "vehicle_file")))
    assert f"{mass:g}" in str(err.value)


@pytest.mark.parametrize("name", ["thrust_per_kg", "eff_x", "eff_z", "lag_total"])
@pytest.mark.parametrize("value", [0.0, -2.0])
def test_a_required_coefficient_that_is_not_positive(name, value):
    with pytest.raises(ExportError) as err:
        physical(_model(**{name: _ident(value)}))
    assert name in str(err.value) and f"{value:g}" in str(err.value)
    assert "not a positive number" in str(err.value)


def test_the_fitted_flights_that_disagree_are_named():
    phys, exported, notes = physical(_model(a=None, flights=[_flight(0.3), _flight(0.7)]))
    assert phys.a == 0.0 and next(e for e in exported if e.name == "a").source == "assumed"
    note = next(n for n in notes if n.what == "thrust curve")
    assert note.text == ("a is not determined and the fitted flights' THR_MDL_FAC disagree "
                         "(0.3, 0.7; by more than 0.01): taken as 0"), note


def test_grade_c_and_unvouched_geometry_are_noted():
    model = _model(geometry_source="log_parameters", eff_x=_ident(200.0, grade="C"))
    phys, exported, notes = physical(model)
    c_notes = [n for n in notes if n.what == "grade C"]
    assert [n for n in c_notes if "eff_x" in n.text]
    assert not [n for n in c_notes if "eff_y" in n.text]
    assert [n for n in notes if n.what == "geometry"]
    # the worst grade among the sources: C of eff_x worsens inertia_xx, not inertia_yy
    grades = {e.name: e.grade for e in exported}
    assert grades["inertia_xx"] == "C" and grades["inertia_yy"] == "A"
    assert grades["damping_x"] == "C"
    assert not [n for n in physical(_model())[2] if n.what in ("grade C", "geometry")]


def test_physical_is_frozen():
    phys, _, _ = physical(_model())
    with pytest.raises(dataclasses.FrozenInstanceError):
        phys.mass_kg = 2.0  # type: ignore[misc]


def test_an_undetermined_curve_shape_is_assumed_when_nothing_was_flown():
    phys, exported, notes = physical(_model(a=None, flights=[_flight(None)]))
    assert phys.a == 0.0
    e = next(e for e in exported if e.name == "a")
    assert e.source == "assumed" and "THR_MDL_FAC" not in e.source
    note = next(n for n in notes if n.what == "thrust curve")
    assert "taken as 0" in note.text and "no fitted flight" in note.text


def test_an_undetermined_curve_shape_is_the_flown_factor_when_a_flight_carries_it():
    phys, exported, notes = physical(_model(a=None, flights=[_flight(0.3), _flight(0.7, False)]))
    assert phys.a == pytest.approx(0.3)
    assert next(e for e in exported if e.name == "a").source == "THR_MDL_FAC"
    assert "flown THR_MDL_FAC (0.3)" in next(n for n in notes if n.what == "thrust curve").text
