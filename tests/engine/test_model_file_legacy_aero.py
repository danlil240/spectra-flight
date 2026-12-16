"""Model files written before the extended aerodynamic derivatives (review finding B).

The fixtures in tests/data/legacy_models were written by the engine at 29d9faa (the merge
before PR #7) from the synthetic fixed-wing and VTOL flights. They hold version 3 files without
cd_beta, cl_q, cy_*, roll_beta, ... and must still load, validate and export, the new
coefficients read as not determined.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.export import ExportOptions, matlab
from spectra_flight.engine.model_file import (
    FW_COEFFICIENTS,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.validation import score_log
from tests.engine.test_fw_validation import _fw_vehicle
from tests.engine.test_vtol_validation import _vtol_vehicle
from tests.synth_fw import fw_model_log
from tests.synth_vtol import vtol_model_log

DATA = Path(__file__).resolve().parent.parent / "data" / "legacy_models"
# the fixed-wing coefficients the files written at 29d9faa have
PRE_PR7_FW = (
    "ld_max", "v_bg", "v_ms", "cd0", "induced_k", "oswald_e", "cl_0", "cl_alpha",
    "roll_ctrl_eff", "roll_damp", "pitch_ctrl_eff", "pitch_damp", "pitch_alpha",
    "yaw_ctrl_eff", "yaw_damp", "cl_da", "cl_p", "cm_de", "cm_q", "cm_alpha", "cn_dr", "cn_r",
    "mass", "inertia_xx", "inertia_yy", "inertia_zz",
)
ADDED = tuple(k for k in FW_COEFFICIENTS if k not in PRE_PR7_FW)


@pytest.mark.parametrize("name", ("fw", "vtol"))
def test_pre_pr7_model_file_loads_with_new_coefficients_not_determined(name, tmp_path):
    path = DATA / f"{name}_v3_pre_pr7.model.yaml"
    raw = path.read_text(encoding="utf-8")
    assert "cd_beta" not in raw  # the fixture really is the old layout

    model = read_model_file(path)

    for key in ADDED:
        co = model.coefficients[key]
        assert co.value is None and co.source == "not_determined", key
        assert "older" in co.note or "before" in co.note, co.note
    assert model.coefficients["roll_ctrl_eff"].value is not None
    # written back, it is a file of the current layout that reads the same
    out = tmp_path / "again.model.yaml"
    write_model_file(model, out)
    assert read_model_file(out).coefficients["cd_beta"].value is None


def test_pre_pr7_fixed_wing_model_validates_and_exports():
    model = read_model_file(DATA / "fw_v3_pre_pr7.model.yaml")
    ctx = pipeline.build_context(fw_model_log(seed=2), _fw_vehicle())
    sc = score_log(ctx, model, "unseen_sha", mode="strict")
    assert sc.axes["roll"].grade in ("A", "B", "C")
    out = matlab.export(model, ExportOptions(name="legacy_fw"))
    assert any(name.endswith("_params.m") for name in out.files)


def test_pre_pr7_vtol_model_validates_and_exports():
    model = read_model_file(DATA / "vtol_v3_pre_pr7.model.yaml")
    ctx = pipeline.build_context(vtol_model_log(vtol_type="standard", seed=21), _vtol_vehicle())
    sc = score_log(ctx, model, "unseen_sha", mode="strict")
    assert sc.axes["roll"].windows > 0
    out = matlab.export(model, ExportOptions(name="legacy_vtol"))
    assert any(name.endswith("_params.m") for name in out.files)
