import dataclasses

import numpy as np
import pytest

from spectra_flight.engine.rotors import GeometryError, rotor_geometry
from spectra_flight.engine.vehicle_file import VehicleData


def _sih():
    params = {"CA_ROTOR_COUNT": 4.0}
    for i, ((sx, sy), km) in enumerate(
        zip([(1, 1), (-1, -1), (1, -1), (-1, 1)], [0.05, 0.05, -0.05, -0.05], strict=True)
    ):
        params.update({f"CA_ROTOR{i}_PX": float(sx), f"CA_ROTOR{i}_PY": float(sy),
                       f"CA_ROTOR{i}_PZ": 0.0, f"CA_ROTOR{i}_KM": km})
    return params


def test_sih_stock_parameters():
    g = rotor_geometry(_sih(), None)
    assert g.count == 4
    assert g.source == "log_parameters"
    assert np.array_equal(g.x, [1, -1, 1, -1])
    assert np.array_equal(g.y, [1, -1, -1, 1])
    assert np.array_equal(g.spin, [1, 1, -1, -1])


def test_vehicle_file_positions_replace_xy_not_spin():
    data = VehicleData(rotor_positions_m=((0.2, 0.1), (-0.2, -0.1), (0.2, -0.1), (-0.2, 0.1)))
    g = rotor_geometry(_sih(), data)
    assert g.source == "vehicle_file"
    assert np.array_equal(g.x, [0.2, -0.2, 0.2, -0.2])
    assert np.array_equal(g.y, [0.1, -0.1, -0.1, 0.1])
    assert np.array_equal(g.spin, [1, 1, -1, -1])


def test_vehicle_file_without_positions_uses_the_log():
    assert rotor_geometry(_sih(), VehicleData()).source == "log_parameters"


def test_tilted_rotor_is_refused():
    params = {**_sih(), "CA_ROTOR0_AX": 0.2}  # 11 degrees
    with pytest.raises(GeometryError, match="tilted"):
        rotor_geometry(params, None)


def test_small_tilt_and_explicit_axis_are_accepted():
    params = {**_sih(), "CA_ROTOR0_AX": 0.05, "CA_ROTOR0_AZ": -1.0}
    assert rotor_geometry(params, None).count == 4


def test_position_count_mismatch():
    data = VehicleData(rotor_positions_m=((0.2, 0.1),) * 3)
    with pytest.raises(GeometryError, match="rotor_positions_m"):
        rotor_geometry(_sih(), data)


def test_no_rotor_count():
    params = _sih()
    del params["CA_ROTOR_COUNT"]
    with pytest.raises(GeometryError, match="CA_ROTOR_COUNT"):
        rotor_geometry(params, None)


def test_missing_position_and_km_are_named():
    params = _sih()
    del params["CA_ROTOR2_PY"]
    with pytest.raises(GeometryError, match="CA_ROTOR2_PY"):
        rotor_geometry(params, None)
    params = _sih()
    params["CA_ROTOR1_KM"] = 0.0
    with pytest.raises(GeometryError, match="CA_ROTOR1_KM"):
        rotor_geometry(params, None)


def test_geometry_is_frozen():
    g = rotor_geometry(_sih(), None)
    with pytest.raises(dataclasses.FrozenInstanceError):
        g.source = "x"
