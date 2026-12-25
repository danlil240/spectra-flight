"""Translate a `type == 'vtol'` ModelFile into unified physical SI values for simulator export.

Combines hover multicopter propulsion/rotors/inertia (`physical`) with cruise fixed-wing
aerodynamics/wing/control derivatives (`fw_physical`), keeping a single consistent mass and
rigid-body inertia across both phases (applying the exact tailsitter `I_xx <-> I_zz` swap
between hover MC and cruise FW body frames). Every nominal value and grade-C coefficient is
recorded in `notes` (manifest `assumed`).
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass

from ..model_file import (
    COEFFICIENTS,
    FW_COEFFICIENTS,
    FW_OPTIONAL_COEFFICIENTS,
    OPTIONAL_COEFFICIENTS,
    Coefficient,
    ModelFile,
)
from . import Exported, ExportError, Note
from .fw_physical import (
    NOMINAL_AIRSPD_TRIM_M_S,
    NOMINAL_CD0,
    NOMINAL_CL0,
    NOMINAL_CL_ALPHA,
    NOMINAL_INDUCED_K,
    NOMINAL_THRUST_TO_WEIGHT,
    NOMINAL_WING_AREA_M2,
    NOMINAL_WING_SPAN_M,
    FWPhysical,
    G,
    fw_physical,
)
from .fw_physical import (
    REQUIRED as FW_REQUIRED,
)
from .physical import (
    NOMINAL_KAPPA_M,
    Physical,
    physical,
)
from .physical import (
    REQUIRED as MC_REQUIRED,
)

NOMINAL_VTOL_MASS_KG = 2.5
NOMINAL_VTOL_ARM_M = 0.25
NOMINAL_VTOL_LAG_S = 0.03
NOMINAL_VTOL_CL_DA = 0.12
NOMINAL_VTOL_CM_DE = 0.80
NOMINAL_VTOL_CN_DR = 0.08


@dataclass(frozen=True)
class VTOLPhysical:
    vtol_type: str  # "standard" | "tiltrotor" | "tailsitter" | "unknown"
    hover: Physical  # in hover (MC) body FRD frame
    cruise: FWPhysical  # in cruise (FW) body FRD frame (tailsitter I_xx <-> I_zz applied)
    has_hover: bool
    has_cruise: bool
    pusher_count: int
    pusher_indices: tuple[int, ...]
    v_trans_m_s: float


def _positive(value: float | None) -> bool:
    return value is not None and math.isfinite(float(value)) and float(value) > 0.0


def _nonzero(value: float | None) -> bool:
    return value is not None and math.isfinite(float(value)) and abs(float(value)) > 0.0


def _has_hover(model: ModelFile) -> bool:
    if not (model.geometry.get("rotors") or []):
        return False
    for name in MC_REQUIRED:
        c = model.coefficients.get(name)
        if c is None or not _positive(c.value):
            return False
    return True


def _has_cruise(model: ModelFile) -> bool:
    for name in FW_REQUIRED:
        c = model.coefficients.get(name)
        if c is None or not _nonzero(c.value):
            return False
    return True


def _mc_view(model: ModelFile) -> ModelFile:
    geo = model.geometry
    mc_geo = {
        "source": "vehicle_file" if geo.get("source") == "vehicle_file" else "log_parameters",
        "rotor_count": int(geo["rotor_count"]),
        "rotors": list(geo["rotors"]),
    }
    mc_co = {k: model.coefficients[k] for k in COEFFICIENTS}
    for k in OPTIONAL_COEFFICIENTS:
        if k in model.coefficients:
            mc_co[k] = model.coefficients[k]
    return dataclasses.replace(model, type="multicopter", geometry=mc_geo, coefficients=mc_co)


def _fw_view(
    model: ModelFile,
    *,
    mass_override: float | None = None,
    inertia_override: tuple[float, float, float] | None = None,
    inertia_grades: tuple[str, str, str] = ("n/a", "n/a", "n/a"),
) -> ModelFile:
    geo = model.geometry
    fw_geo = {
        "source": geo.get("source", "none"),
        "wing_area_m2": geo.get("wing_area_m2"),
        "wing_span_m": geo.get("wing_span_m"),
        "mean_chord_m": geo.get("mean_chord_m"),
        "aspect_ratio": geo.get("aspect_ratio"),
        "airspd_trim_m_s": geo.get("airspd_trim_m_s"),
    }
    fw_co = {k: model.coefficients[k] for k in FW_COEFFICIENTS}
    for k in FW_OPTIONAL_COEFFICIENTS:
        if k in model.coefficients:
            fw_co[k] = model.coefficients[k]
    if mass_override is not None and fw_co["mass"].value is None:
        fw_co["mass"] = Coefficient(float(mass_override), "kg", "n/a", "default", None, "shared")
    if inertia_override is not None:
        for idx, key in enumerate(("inertia_xx", "inertia_yy", "inertia_zz")):
            val = float(inertia_override[idx])
            g = inertia_grades[idx]
            orig = fw_co[key]
            if g in ("A", "B", "C"):
                src = "identified"
            elif orig.source == "measured":
                src = "measured"
            else:
                src = "default"
            fw_co[key] = Coefficient(val, "kg m^2", g, src, None, "from hover rigid-body frame")
    return dataclasses.replace(model, type="fixed_wing", geometry=fw_geo, coefficients=fw_co)


def _nominal_hover(
    model: ModelFile, m: float, inertia_mc: tuple[float, float, float]
) -> tuple[Physical, list[Exported], list[Note]]:
    rotors_raw = model.geometry.get("rotors") or []
    if rotors_raw:
        rotors = tuple((float(r["x"]), float(r["y"]), int(r["spin"])) for r in rotors_raw)
    else:
        a = NOMINAL_VTOL_ARM_M
        rotors = ((a, a, 1), (-a, -a, 1), (a, -a, -1), (-a, a, -1))
    t_max = 0.65 * m * G  # ~2.6:1 thrust-to-weight on 4 lift rotors
    phys = Physical(
        mass_kg=m, t_max_n=t_max, rotors=rotors, inertia=inertia_mc,
        kappa_m=NOMINAL_KAPPA_M, lag_s=NOMINAL_VTOL_LAG_S, damping=(0.0, 0.0, 0.0),
        mcoef=None, mu_z=None, bcoef=(None, None), a=0.0, flown_thr_mdl_fac=None,
    )
    exported = [
        Exported("t_max", t_max, "N", "nominal", "n/a"),
        Exported("kappa", NOMINAL_KAPPA_M, "m", "nominal", "n/a"),
        Exported("lag", NOMINAL_VTOL_LAG_S, "s", "nominal", "n/a"),
    ]
    notes = [
        Note(
            "hover propulsion",
            "hover multicopter dynamics were not determined in the model: nominal lift-rotor "
            f"thrust (T_max = {t_max:.2f} N per rotor), lag ({NOMINAL_VTOL_LAG_S:g} s), and "
            "layout assumed",
        ),
    ]
    return phys, exported, notes


def _nominal_cruise(
    model: ModelFile, m: float, inertia_fw: tuple[float, float, float]
) -> tuple[FWPhysical, list[Exported], list[Note]]:
    geo = model.geometry
    area = (
        float(geo["wing_area_m2"])
        if _positive(geo.get("wing_area_m2"))
        else NOMINAL_WING_AREA_M2
    )
    span = float(geo["wing_span_m"]) if _positive(geo.get("wing_span_m")) else NOMINAL_WING_SPAN_M
    chord = area / span
    ar = (span * span) / area
    v_trim = (
        float(geo["airspd_trim_m_s"])
        if _positive(geo.get("airspd_trim_m_s"))
        else NOMINAL_AIRSPD_TRIM_M_S
    )
    v_min = max(8.0, 0.72 * v_trim)
    v_max = max(v_trim + 6.0, 1.6 * v_trim)
    roll_eff = NOMINAL_VTOL_CL_DA * area * span / inertia_fw[0]
    pitch_eff = NOMINAL_VTOL_CM_DE * area * chord / inertia_fw[1]
    yaw_eff = NOMINAL_VTOL_CN_DR * area * span / inertia_fw[2]
    t_max = NOMINAL_THRUST_TO_WEIGHT * m * G
    phys = FWPhysical(
        mass_kg=m, wing_area_m2=area, wing_span_m=span, mean_chord_m=chord, aspect_ratio=ar,
        inertia=inertia_fw, cd0=NOMINAL_CD0, induced_k=NOMINAL_INDUCED_K, cl_0=NOMINAL_CL0,
        cl_alpha=NOMINAL_CL_ALPHA, roll_ctrl_eff=roll_eff, pitch_ctrl_eff=pitch_eff,
        yaw_ctrl_eff=yaw_eff, cl_da=NOMINAL_VTOL_CL_DA, cm_de=NOMINAL_VTOL_CM_DE,
        cn_dr=NOMINAL_VTOL_CN_DR, damping_per_pa=(0.0, 0.0, 0.0), pitch_alpha=None,
        airspd_trim_m_s=v_trim, airspd_min_m_s=v_min, airspd_max_m_s=v_max, t_max_n=t_max,
    )
    area_src = "geometry" if geo.get("wing_area_m2") else "nominal"
    span_src = "geometry" if geo.get("wing_span_m") else "nominal"
    trim_src = "geometry" if geo.get("airspd_trim_m_s") else "nominal"
    exported = [
        Exported("wing_area_m2", area, "m^2", area_src, "n/a"),
        Exported("wing_span_m", span, "m", span_src, "n/a"),
        Exported("cd0", NOMINAL_CD0, "", "nominal", "n/a"),
        Exported("induced_k", NOMINAL_INDUCED_K, "", "nominal", "n/a"),
        Exported("cl_0", NOMINAL_CL0, "", "nominal", "n/a"),
        Exported("cl_alpha", NOMINAL_CL_ALPHA, "1/rad", "nominal", "n/a"),
        Exported("cl_da", NOMINAL_VTOL_CL_DA, "", "nominal", "n/a"),
        Exported("cm_de", NOMINAL_VTOL_CM_DE, "", "nominal", "n/a"),
        Exported("cn_dr", NOMINAL_VTOL_CN_DR, "", "nominal", "n/a"),
        Exported("airspd_trim", v_trim, "m/s", trim_src, "n/a"),
        Exported("fw_t_max", t_max, "N", "nominal", "n/a"),
    ]
    notes = [
        Note(
            "cruise aerodynamics",
            "cruise fixed-wing control effectiveness was not determined in the model: nominal "
            "wing polar, lift curve, and control-surface effectiveness assumed",
        ),
    ]
    return phys, exported, notes


def vtol_physical(
    model: ModelFile, mass_kg: float | None = None
) -> tuple[VTOLPhysical, list[Exported], list[Note]]:
    """Convert a `type == 'vtol'` ModelFile into unified hover + cruise SI physical parameters."""
    if model.type != "vtol":
        raise ExportError(f"expected a vtol model, got {model.type!r}")

    has_h = _has_hover(model)
    has_c = _has_cruise(model)
    if not has_h and not has_c:
        raise ExportError(
            "neither hover propulsion/effectiveness (thrust_per_kg, eff_x/y/z, lag_total) nor "
            "cruise control effectiveness (roll_ctrl_eff, pitch_ctrl_eff) is determined in the "
            "VTOL model file"
        )

    vtol_type = str(model.geometry.get("vtol_type") or "unknown")
    exported: list[Exported] = []
    notes: list[Note] = []

    if has_h:
        h_phys, h_exp, h_notes = physical(_mc_view(model), mass_kg=mass_kg)
        exported.extend(h_exp)
        notes.extend(h_notes)
        h_by_name = {e.name: e for e in h_exp}
        if vtol_type == "tailsitter":
            fw_inertia = (h_phys.inertia[2], h_phys.inertia[1], h_phys.inertia[0])
            fw_i_grades = (
                h_by_name["inertia_zz"].grade,
                h_by_name["inertia_yy"].grade,
                h_by_name["inertia_xx"].grade,
            )
        else:
            fw_inertia = h_phys.inertia
            fw_i_grades = (
                h_by_name["inertia_xx"].grade,
                h_by_name["inertia_yy"].grade,
                h_by_name["inertia_zz"].grade,
            )
        if has_c:
            c_phys, c_exp, c_notes = fw_physical(
                _fw_view(
                    model,
                    mass_override=h_phys.mass_kg,
                    inertia_override=fw_inertia,
                    inertia_grades=fw_i_grades,
                ),
                mass_kg=mass_kg,
            )
            # Rename FW pusher t_max to avoid clobbering hover rotor t_max in provenance lookup
            for e in c_exp:
                if e.name == "t_max":
                    exported.append(dataclasses.replace(e, name="fw_t_max"))
                elif e.name not in ("mass", "inertia_xx", "inertia_yy", "inertia_zz"):
                    exported.append(e)
            for n in c_notes:
                if n.what not in ("mass", "inertia"):
                    notes.append(n)
        else:
            c_phys, c_exp, c_notes = _nominal_cruise(model, h_phys.mass_kg, fw_inertia)
            exported.extend(c_exp)
            notes.extend(c_notes)
    else:
        # Cruise-only VTOL model
        c_phys, c_exp, c_notes = fw_physical(_fw_view(model), mass_kg=mass_kg)
        for e in c_exp:
            exported.append(dataclasses.replace(e, name="fw_t_max") if e.name == "t_max" else e)
        notes.extend(c_notes)
        if vtol_type == "tailsitter":
            mc_inertia = (c_phys.inertia[2], c_phys.inertia[1], c_phys.inertia[0])
        else:
            mc_inertia = c_phys.inertia
        h_phys, h_exp, h_notes = _nominal_hover(model, c_phys.mass_kg, mc_inertia)
        exported.extend(h_exp)
        notes.extend(h_notes)

    # Deduplicate exported entries by name and notes by (what, text)
    seen_e: set[str] = set()
    dedup_e: list[Exported] = []
    for e in exported:
        if e.name not in seen_e:
            seen_e.add(e.name)
            dedup_e.append(e)
    seen_n: set[tuple[str, str]] = set()
    dedup_n: list[Note] = []
    for n in notes:
        key = (n.what, n.text)
        if key not in seen_n:
            seen_n.add(key)
            dedup_n.append(n)

    p_indices = tuple(int(i) for i in (model.geometry.get("pusher_indices") or ()))
    p_count = int(model.geometry.get("pusher_count") or len(p_indices))
    v_trans = max(10.0, 0.85 * c_phys.airspd_trim_m_s)

    return (
        VTOLPhysical(
            vtol_type=vtol_type,
            hover=h_phys,
            cruise=c_phys,
            has_hover=has_h,
            has_cruise=has_c,
            pusher_count=p_count,
            pusher_indices=p_indices,
            v_trans_m_s=v_trans,
        ),
        dedup_e,
        dedup_n,
    )
