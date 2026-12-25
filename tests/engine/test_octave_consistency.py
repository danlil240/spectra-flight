"""M1.2: Numerical equivalence of exported MATLAB `_dynamics.m` executed in GNU Octave against
`spectra_flight.engine.dynamics` across 200 random states for multicopter, fixed-wing, and all
VTOL subtypes (standard, tiltrotor, tailsitter), plus a mutation check for the old damping sign bug.
"""

from __future__ import annotations

import dataclasses
import shutil

import pytest

from spectra_flight.engine.dynamics import check_octave_consistency
from spectra_flight.engine.model_file import Coefficient, ModelFile
from tests.engine.test_export_matlab import _fw_model
from tests.engine.test_export_physical import _ident
from tests.engine.test_export_physical import _model as _mc_model

_OCTAVE = shutil.which("octave") or shutil.which("octave-cli")

pytestmark = [
    pytest.mark.octave,
    pytest.mark.skipif(_OCTAVE is None, reason="GNU Octave not installed"),
]


def _rich_mc_model() -> ModelFile:
    return dataclasses.replace(
        _mc_model(
            mass=Coefficient(2.0, "kg", "n/a", "vehicle_file"),
            thrust_per_kg=_ident(10.0, "m/s^2"),
            a=_ident(0.35),
            tau_d=_ident(0.012, "s"),
            tau_m=_ident(0.038, "s"),
            tau_m_up=_ident(0.025, "s"),
            tau_m_down=_ident(0.055, "s"),
            lag_total=_ident(0.050, "s"),
            c=_ident(1.1),
            bcoef_x=_ident(40.0, "kg/m^2"),
            bcoef_y=_ident(50.0, "kg/m^2"),
            mcoef=_ident(0.18, "1/s"),
            mu_z=_ident(0.30, "1/s"),
            speed_x=_ident(-1.4, "rad/(s*m)"),
            speed_y=_ident(1.1, "rad/(s*m)"),
        ),
        vehicle="oct_quad",
    )


def _rich_fw_model() -> ModelFile:
    base = _fw_model()
    co = dict(base.coefficients)
    co.update({
        "cl_q": _ident(3.2),
        "cl_de": _ident(0.42),
        "cd_beta": _ident(0.18),
        "cm_0": _ident(0.03),
        "cy_beta": _ident(-0.35),
        "cy_p": _ident(-0.04),
        "cy_r": _ident(0.18),
        "cy_dr": _ident(0.14),
        "cl_beta": _ident(-0.09),
        "cl_r": _ident(0.11),
        "cl_dr": _ident(0.015),
        "cn_beta": _ident(0.08),
        "cn_p": _ident(-0.03),
        "cn_da": _ident(-0.02),
    })
    return dataclasses.replace(
        base,
        vehicle="oct_fw",
        geometry={**base.geometry, "pusher_t_max_n": 18.0, "pusher_v_zero_m_s": 36.0},
        coefficients=co,
    )


def _rich_vtol_model(vtol_type: str) -> ModelFile:
    mc = _rich_mc_model()
    fw = _rich_fw_model()
    co = dict(mc.coefficients)
    for k, v in fw.coefficients.items():
        if k not in ("mass", "inertia_xx", "inertia_yy", "inertia_zz"):
            co[k] = v
    geom = {
        **mc.geometry,
        "vtol_type": vtol_type,
        "wing_area_m2": fw.geometry["wing_area_m2"],
        "wing_span_m": fw.geometry["wing_span_m"],
        "mean_chord_m": fw.geometry["mean_chord_m"],
        "aspect_ratio": fw.geometry["aspect_ratio"],
        "airspd_trim_m_s": fw.geometry["airspd_trim_m_s"],
        "v_trans_m_s": 14.0,
        "pusher_count": 1,
        "pusher_indices": [4],
    }
    return ModelFile(
        vehicle=f"oct_vtol_{vtol_type}",
        type="vtol",
        engine_version=mc.engine_version,
        created=mc.created,
        flights=mc.flights,
        geometry=geom,
        coefficients=co,
        not_modelled=[],
        excitation={},
    )


def test_octave_multicopter_matches_dynamics_engine():
    rep = check_octave_consistency(_rich_mc_model(), n_samples=200, seed=11, rtol=1e-9)
    assert rep.ok, rep.details


def test_octave_fixed_wing_matches_dynamics_engine():
    rep = check_octave_consistency(_rich_fw_model(), n_samples=200, seed=12, rtol=1e-9)
    assert rep.ok, rep.details


@pytest.mark.parametrize("vtol_type", ("standard", "tiltrotor", "tailsitter"))
@pytest.mark.parametrize("vtol_mode", ("blended", "component"))
def test_octave_vtol_matches_dynamics_engine(vtol_type: str, vtol_mode: str):
    rep = check_octave_consistency(
        _rich_vtol_model(vtol_type), n_samples=200, seed=13, rtol=1e-9, vtol_mode=vtol_mode
    )
    assert rep.ok, rep.details


@pytest.mark.parametrize("vtol_mode", ("blended", "component"))
def test_octave_servo_lag_fw_and_vtol_matches_dynamics_engine(vtol_mode: str):
    """Active servo_lag (16-state FW and 16+N-state VTOL) matches GNU Octave to < 1e-9."""
    fw = _rich_fw_model()
    fw_sl = dataclasses.replace(
        fw,
        coefficients={**fw.coefficients, "servo_lag": _ident(0.035, "s")},
    )
    rep_fw = check_octave_consistency(fw_sl, n_samples=100, seed=21, rtol=1e-9)
    assert rep_fw.ok, rep_fw.details

    vtol = _rich_vtol_model("standard")
    vtol_sl = dataclasses.replace(
        vtol,
        coefficients={**vtol.coefficients, "servo_lag": _ident(0.035, "s")},
    )
    rep_vtol = check_octave_consistency(
        vtol_sl, n_samples=100, seed=22, rtol=1e-9, vtol_mode=vtol_mode
    )
    assert rep_vtol.ok, rep_vtol.details


def test_octave_catches_reintroduced_damping_sign_bug():
    """Putting the old v0.2.2 fixed-wing damping sign bug back MUST fail the Octave check."""
    old_bug = "- (p.aero.damping_per_pa(:) / V_safe) .* omega"
    broken = "+ (p.aero.damping_per_pa(:) / V_safe) .* omega"

    def _inject_bug(code: str) -> str:
        assert old_bug in code
        return code.replace(old_bug, broken, 1)

    rep = check_octave_consistency(
        _rich_fw_model(), n_samples=40, seed=14, rtol=1e-9, mutate_dynamics=_inject_bug
    )
    assert not rep.ok
    assert rep.max_rel_err > 1e-3


def test_octave_linearized_eigenvalues_match_python_stability():
    """M3.4: Exported MATLAB `p.linear.A_body` loads cleanly in GNU Octave and its eigenvalues
    match `analyze_model_stability` to < 1e-9."""
    import subprocess
    import tempfile
    from pathlib import Path

    import numpy as np

    from spectra_flight.engine.export import ExportOptions, matlab
    from spectra_flight.engine.stability import analyze_model_stability

    for model in (_rich_mc_model(), _rich_fw_model()):
        exp = matlab.export(model, ExportOptions(name="lin_check"))
        stab = analyze_model_stability(model)
        py_eigs = np.sort_complex(np.linalg.eigvals(stab.linear.A_body))

        with tempfile.TemporaryDirectory(prefix="spectra_oct_lin_") as tmp:
            tmp_dir = Path(tmp)
            for fname, content in exp.files.items():
                (tmp_dir / fname).write_text(content, encoding="utf-8")
            script = (
                "p = lin_check_params();\n"
                "ev = eig(p.linear.A_body);\n"
                "fid = fopen('eigs.csv', 'w');\n"
                "for k = 1:length(ev)\n"
                "    fprintf(fid, '%.17g,%.17g\\n', real(ev(k)), imag(ev(k)));\n"
                "end\n"
                "fclose(fid);\n"
            )
            (tmp_dir / "check_eigs.m").write_text(script, encoding="utf-8")
            proc = subprocess.run(
                [_OCTAVE, "--no-gui", "--quiet", "--eval", "check_eigs"],
                cwd=str(tmp_dir),
                capture_output=True,
                text=True,
                timeout=60,
                check=False,
            )
            assert proc.returncode == 0, proc.stderr
            raw = np.loadtxt(tmp_dir / "eigs.csv", delimiter=",", ndmin=2)
            oct_eigs = np.sort_complex(raw[:, 0] + 1j * raw[:, 1])

        assert np.allclose(oct_eigs, py_eigs, rtol=1e-9, atol=1e-9), (oct_eigs, py_eigs)
