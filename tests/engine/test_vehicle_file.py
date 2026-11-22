"""The vehicle data file: loading, rejection, the mass override and the mismatch findings."""

from __future__ import annotations

import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.checks import CheckSet
from spectra_flight.engine.vehicle_file import (
    VehicleData,
    VehicleFileError,
    as_results_block,
    load_vehicle_file,
    with_mass,
)
from tests import synth

DESIGN_EXAMPLE = """\
vehicle: quad_x500
type: multicopter
mass_kg: 2.10              # take-off mass with battery
reference_area_m2:
  front: 0.045
  side: 0.050
  top: 0.110
propulsion:
  rotor_count: 4
  prop_diameter_m: 0.254
  thrust_curve:             # optional: bench test or maker's table
    - {throttle: 0.2, thrust_n: 2.1}
    - {throttle: 0.5, thrust_n: 7.4}
    - {throttle: 1.0, thrust_n: 16.8}
wing:                       # fixed-wing and VTOL only
  area_m2: 0.42
  span_m: 1.80
"""


def _write(tmp_path, text):
    path = tmp_path / "vehicle.yaml"
    path.write_text(text, encoding="utf-8")
    return path


def test_loads_the_design_example(tmp_path):
    data = load_vehicle_file(_write(tmp_path, DESIGN_EXAMPLE))
    assert data.vehicle == "quad_x500" and data.type == "multicopter"
    assert data.mass_kg == 2.10 and data.mass_source == "file"
    assert data.area_front_m2 == 0.045 and data.area_side_m2 == 0.050
    assert data.area_top_m2 == 0.110
    assert data.rotor_count == 4 and data.prop_diameter_m == 0.254
    assert data.thrust_curve[1] == (0.5, 7.4)
    assert data.wing_area_m2 == 0.42 and data.wing_span_m == 1.80
    assert data.source.endswith("vehicle.yaml")


MODEL_EXAMPLE = """\
propulsion:
  rotor_count: 4
  rotor_positions_m: [[0.175, 0.175], [-0.175, -0.175], [0.175, -0.175], [-0.175, 0.175]]
  torque_to_thrust_m: 0.016
inertia_kg_m2: {xx: 0.021, yy: 0.022, zz: 0.040}
"""


def test_the_model_fields_load(tmp_path):
    data = load_vehicle_file(_write(tmp_path, MODEL_EXAMPLE))
    assert data.rotor_positions_m == (
        (0.175, 0.175), (-0.175, -0.175), (0.175, -0.175), (-0.175, 0.175)
    )
    assert data.torque_to_thrust_m == 0.016
    assert (data.inertia_xx_kg_m2, data.inertia_yy_kg_m2, data.inertia_zz_kg_m2) == (
        0.021, 0.022, 0.040
    )
    values = as_results_block(data)["values"]
    assert values["inertia_zz_kg_m2"] == 0.040 and values["torque_to_thrust_m"] == 0.016
    assert values["rotor_positions_m"][1] == [-0.175, -0.175]


@pytest.mark.parametrize(
    ("text", "key"),
    [
        ("propulsion: {rotor_positions_m: [[0.1]]}\n", "rotor_positions_m"),
        ("propulsion: {rotor_positions_m: [[0.1, a]]}\n", "rotor_positions_m"),
        ("propulsion: {rotor_count: 4, rotor_positions_m: [[0, 0], [1, 0], [0, 1]]}\n",
         "rotor_positions_m"),
        ("propulsion: {torque_to_thrust_m: 0}\n", "torque_to_thrust_m"),
        ("inertia_kg_m2: {xx: -1}\n", "xx"),
        ("inertia_kg_m2: {xy: 1}\n", "xy"),
        ("propulsion: {rotor_count: 0}\n", "rotor_count"),
        ("propulsion: {rotor_count: true}\n", "rotor_count"),
        ("propulsion: {thrust_curve: [{throttle: 1.5, thrust_n: 3}]}\n", "throttle"),
        ("propulsion: {thrust_curve: [{throttle: 0.5, thrust_n: 3}, "
         "{throttle: 0.2, thrust_n: 4}]}\n", "rise"),
        ("propulsion: {blades: 2}\n", "blades"),
    ],
)
def test_the_model_fields_are_checked(tmp_path, text, key):
    with pytest.raises(VehicleFileError, match=key):
        load_vehicle_file(_write(tmp_path, text))


def test_rotor_positions_may_be_zero_or_negative(tmp_path):
    data = load_vehicle_file(
        _write(tmp_path, "propulsion: {rotor_positions_m: [[0, -0.2], [0.0, 0]]}\n")
    )
    assert data.rotor_positions_m == ((0.0, -0.2), (0.0, 0.0))


def test_every_field_is_optional(tmp_path):
    data = load_vehicle_file(_write(tmp_path, "vehicle: x\n"))
    assert data.vehicle == "x"
    block = as_results_block(data)
    assert block["values"] == {} and block["mass_kg"] is None


@pytest.mark.parametrize(
    ("text", "key"),
    [
        ("mas_kg: 2\n", "mas_kg"),
        ("mass_kg: -1\n", "mass_kg"),
        ("mass_kg: heavy\n", "mass_kg"),
        ("reference_area_m2: {front: 0}\n", "front"),
        ("propulsion:\n  thrust_curve: [{throttle: 0.5}]\n", "thrust_n"),
        ("type: blimp\n", "type"),
        ("mass_kg: [1\n", "YAML"),
        ("- just\n- a list\n", "mapping"),
    ],
)
def test_rejects(tmp_path, text, key):
    with pytest.raises(VehicleFileError, match=key):
        load_vehicle_file(_write(tmp_path, text))


def test_a_missing_file_is_a_vehicle_file_error(tmp_path):
    with pytest.raises(VehicleFileError, match="cannot read"):
        load_vehicle_file(tmp_path / "nope.yaml")


def test_mass_without_file():
    data = with_mass(None, 1.5)
    assert data.mass_kg == 1.5 and data.mass_source == "override"


def test_mass_overrides_the_file(tmp_path):
    data = with_mass(load_vehicle_file(_write(tmp_path, DESIGN_EXAMPLE)), 1.7)
    assert data.mass_kg == 1.7 and data.mass_source == "override"
    assert data.area_front_m2 == 0.045
    assert as_results_block(data)["values"]["mass_kg"] == 1.7


def test_mismatches_warn():
    results, _ = pipeline.analyze_log(
        synth.quad_hover_log(vehicle_type=2), vehicle_data=VehicleData(type="multicopter")
    )
    found = {f.id: f for f in results.findings}
    assert found["summary.vehicle_file.type"].level == "warning"
    assert found["summary.vehicle_file.type"].job == "summary"
    assert results.vehicle_file is not None

    results, _ = pipeline.analyze_log(
        synth.quad_hover_log(),
        checks=CheckSet((), "c.yaml", "a"),
        vehicle_data=VehicleData(vehicle="b"),
    )
    ids = {f.id for f in results.findings}
    assert "summary.vehicle_file.name" in ids and "summary.vehicle_file.type" not in ids


def test_no_vehicle_data_adds_nothing():
    results, _ = pipeline.analyze_log(synth.quad_hover_log())
    assert results.vehicle_file is None
    assert not any(f.id.startswith("summary.vehicle_file") for f in results.findings)
