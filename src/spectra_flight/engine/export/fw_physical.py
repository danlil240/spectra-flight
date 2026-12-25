"""Translate a fixed-wing ModelFile into physical SI values for simulator exporters.

Missing measurements (mass, wing area/span, inertia, drag polar, lift curve, max thrust) are
filled with stated nominal values while preserving the identified rotational effectiveness ratios
and glide polar `(L/D)_max`, `V_bg` whenever present. Every nominal value and grade-C coefficient
is recorded in `notes` (manifest `assumed`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..model_file import Coefficient, ModelFile
from . import Exported, ExportError, Note
from .physical import worst_grade

G = 9.80665
RHO_SEA_LEVEL = 1.225

NOMINAL_MASS_KG = 2.0
NOMINAL_WING_AREA_M2 = 0.40
NOMINAL_WING_SPAN_M = 1.80
NOMINAL_CD0 = 0.04
NOMINAL_INDUCED_K = 0.06
NOMINAL_CL0 = 0.20
NOMINAL_CL_ALPHA = 4.5
NOMINAL_AIRSPD_TRIM_M_S = 16.0
NOMINAL_THRUST_TO_WEIGHT = 0.80

REQUIRED = ("roll_ctrl_eff", "pitch_ctrl_eff")


@dataclass(frozen=True)
class FWPhysical:
    mass_kg: float
    wing_area_m2: float
    wing_span_m: float
    mean_chord_m: float
    aspect_ratio: float
    inertia: tuple[float, float, float]  # (I_xx, I_yy, I_zz) kg m^2
    cd0: float
    induced_k: float
    cl_0: float
    cl_alpha: float
    roll_ctrl_eff: float  # rad/s^2/Pa
    pitch_ctrl_eff: float  # rad/s^2/Pa
    yaw_ctrl_eff: float  # rad/s^2/Pa
    cl_da: float
    cm_de: float
    cn_dr: float
    damping_per_pa: tuple[float, float, float]  # (L_p, M_q, N_r) m/(Pa*s^2), 0 where undetermined
    pitch_alpha: float | None  # rad/s^2/(Pa*rad)
    airspd_trim_m_s: float
    airspd_min_m_s: float
    airspd_max_m_s: float
    t_max_n: float  # max static propeller thrust (N)
    v_zero_thrust_m_s: float | None = None  # zero-thrust pitch speed V_0 [m/s] (None: static)
    cl_q: float = 0.0
    cl_de: float = 0.0
    cd_beta: float = 0.0
    cm_0: float = 0.0
    cy_beta: float = 0.0
    cy_p: float = 0.0
    cy_r: float = 0.0
    cy_dr: float = 0.0
    cl_beta: float = 0.0
    cl_r: float = 0.0
    cl_dr: float = 0.0
    cn_beta: float = 0.0
    cn_p: float = 0.0
    cn_da: float = 0.0
    servo_lag_s: float = 0.0


def _positive(value: float) -> bool:
    return math.isfinite(value) and value > 0.0


def _nonzero(value: float) -> bool:
    return math.isfinite(value) and abs(value) > 0.0


def _required_nonzero(model: ModelFile, name: str) -> Coefficient:
    c = model.coefficients.get(name)
    if c is None or c.value is None:
        why = c.note if c is not None and c.note else "the model file does not hold it"
        raise ExportError(f"{name} is not determined, and the fixed-wing export needs it: {why}")
    if not _nonzero(float(c.value)):
        raise ExportError(f"{name} is {float(c.value):g} in the model file: must be non-zero")
    return c


def fw_physical(
    model: ModelFile, mass_kg: float | None = None
) -> tuple[FWPhysical, list[Exported], list[Note]]:
    """Convert a `type == 'fixed_wing'` ModelFile into SI physical parameters with provenance."""
    if model.type != "fixed_wing":
        raise ExportError(f"expected a fixed_wing model, got {model.type!r}")
    co = model.coefficients
    req = {name: _required_nonzero(model, name) for name in REQUIRED}

    exported: list[Exported] = []
    notes: list[Note] = []
    used: list[str] = ["roll_ctrl_eff", "pitch_ctrl_eff"]

    def det(name: str) -> float | None:
        c = co.get(name)
        return None if c is None or c.value is None else float(c.value)

    def grade_of(*names: str) -> str:
        return worst_grade([co[n].grade for n in names if n in co])

    # 1. Mass
    model_mass = det("mass")
    nominal_mass = False
    if mass_kg is not None:
        if not _positive(float(mass_kg)):
            raise ExportError(f"--mass-kg {float(mass_kg):g}: the mass must be a positive number")
        m, mass_src = float(mass_kg), ["--mass-kg"]
        exported.append(Exported("mass", m, "kg", "--mass-kg", "n/a"))
    elif model_mass is not None:
        if not _positive(model_mass):
            raise ExportError(f"mass is {model_mass:g} kg in the model file: must be positive")
        m, mass_src = model_mass, ["mass"]
        used.append("mass")
        exported.append(Exported("mass", m, "kg", "mass", "n/a"))
    else:
        m, mass_src, nominal_mass = NOMINAL_MASS_KG, ["nominal"], True
        notes.append(Note("mass", f"no mass given and none in the model: {NOMINAL_MASS_KG:g} kg "
                          "taken as nominal; forces and inertias scale with mass"))
        exported.append(Exported("mass", m, "kg", "nominal", "n/a"))

    # 2. Wing geometry
    geo = model.geometry
    area_raw = geo.get("wing_area_m2")
    span_raw = geo.get("wing_span_m")
    if area_raw is not None and _positive(float(area_raw)):
        area = float(area_raw)
        exported.append(Exported("wing_area_m2", area, "m^2", "geometry", "n/a"))
    else:
        area = NOMINAL_WING_AREA_M2
        notes.append(Note("wing area", f"wing_area_m2 not in model geometry: "
                          f"{NOMINAL_WING_AREA_M2:g} m^2 taken as nominal"))
        exported.append(Exported("wing_area_m2", area, "m^2", "nominal", "n/a"))

    if span_raw is not None and _positive(float(span_raw)):
        span = float(span_raw)
        exported.append(Exported("wing_span_m", span, "m", "geometry", "n/a"))
    else:
        span = NOMINAL_WING_SPAN_M
        notes.append(Note("wing span", f"wing_span_m not in model geometry: "
                          f"{NOMINAL_WING_SPAN_M:g} m taken as nominal"))
        exported.append(Exported("wing_span_m", span, "m", "nominal", "n/a"))

    chord = area / span
    ar = (span * span) / area

    # 3. Inertia (measured when available and mass is real, else rigid-body gyration estimate)
    nom_i = (0.04 * m * span * span, 0.03 * m * span * span, 0.06 * m * span * span)
    inertia: list[float] = []
    assumed_axes: list[str] = []
    for k, axis in enumerate("xyz"):
        key = f"inertia_{axis}{axis}"
        c = co.get(key)
        if c is not None and c.value is not None and _positive(float(c.value)) and not nominal_mass:
            val = float(c.value)
            used.append(key)
            exported.append(Exported(key, val, "kg m^2", f"{key} (measured)", c.grade))
        else:
            val = nom_i[k]
            assumed_axes.append(f"{key} {val:.4g} kg m^2")
            exported.append(Exported(key, val, "kg m^2", "nominal (mass, span)", "n/a"))
        inertia.append(val)
    if assumed_axes:
        notes.append(Note("inertia", f"not measured in the model: estimated from mass and wing "
                          f"span ({', '.join(assumed_axes)})"))

    # 4. Drag polar: cd0 + induced_k directly, else from ld_max + v_bg, else nominal
    cd0_m, k_m = det("cd0"), det("induced_k")
    ld_m, vbg_m = det("ld_max"), det("v_bg")
    if cd0_m is not None and k_m is not None and _positive(cd0_m) and _positive(k_m):
        cd0, ind_k = cd0_m, k_m
        used += ["cd0", "induced_k"]
        exported.append(Exported("cd0", cd0, "", "cd0", grade_of("cd0")))
        exported.append(Exported("induced_k", ind_k, "", "induced_k", grade_of("induced_k")))
    elif ld_m is not None and vbg_m is not None and _positive(ld_m) and _positive(vbg_m):
        cd0 = (m * G) / (RHO_SEA_LEVEL * area * ld_m * vbg_m * vbg_m)
        ind_k = (RHO_SEA_LEVEL * area * vbg_m * vbg_m) / (4.0 * m * G * ld_m)
        used += ["ld_max", "v_bg"]
        src_str = ", ".join(["ld_max", "v_bg", *mass_src, "wing_area_m2"])
        g_drag = grade_of("ld_max", "v_bg")
        exported.append(Exported("cd0", cd0, "", src_str, g_drag))
        exported.append(Exported("induced_k", ind_k, "", src_str, g_drag))
    else:
        cd0, ind_k = NOMINAL_CD0, NOMINAL_INDUCED_K
        notes.append(Note("drag polar", f"neither cd0/induced_k nor ld_max/v_bg determined: "
                          f"nominal cd0={NOMINAL_CD0:g}, k={NOMINAL_INDUCED_K:g} taken"))
        exported.append(Exported("cd0", cd0, "", "nominal", "n/a"))
        exported.append(Exported("induced_k", ind_k, "", "nominal", "n/a"))

    # 5. Lift curve
    cl0_m, cla_m = det("cl_0"), det("cl_alpha")
    if cl0_m is not None and cla_m is not None and _positive(cla_m):
        cl_0, cl_alpha = cl0_m, cla_m
        used += ["cl_0", "cl_alpha"]
        exported.append(Exported("cl_0", cl_0, "", "cl_0", grade_of("cl_0")))
        exported.append(Exported("cl_alpha", cl_alpha, "1/rad", "cl_alpha", grade_of("cl_alpha")))
    else:
        cl_0, cl_alpha = NOMINAL_CL0, NOMINAL_CL_ALPHA
        notes.append(Note("lift curve", f"cl_0 / cl_alpha not determined: nominal cl_0="
                          f"{NOMINAL_CL0:g}, cl_alpha={NOMINAL_CL_ALPHA:g} 1/rad taken"))
        exported.append(Exported("cl_0", cl_0, "", "nominal", "n/a"))
        exported.append(Exported("cl_alpha", cl_alpha, "1/rad", "nominal", "n/a"))

    # 6. Control effectiveness & dimensionless control moments
    roll_eff = float(req["roll_ctrl_eff"].value)
    pitch_eff = float(req["pitch_ctrl_eff"].value)
    yaw_raw = det("yaw_ctrl_eff")
    if yaw_raw is not None and _nonzero(yaw_raw):
        yaw_eff = yaw_raw
        used.append("yaw_ctrl_eff")
        yaw_src, yaw_g = "yaw_ctrl_eff", grade_of("yaw_ctrl_eff")
    else:
        yaw_eff = 0.5 * abs(pitch_eff)
        notes.append(Note("yaw effectiveness", f"yaw_ctrl_eff not determined: assumed "
                          f"{yaw_eff:.4g} rad/s^2/Pa (half of |pitch_ctrl_eff|)"))
        yaw_src, yaw_g = "assumed", "n/a"

    cl_da = roll_eff * inertia[0] / (area * span)
    cm_de = pitch_eff * inertia[1] / (area * chord)
    cn_dr = yaw_eff * inertia[2] / (area * span)
    exported.append(Exported("cl_da", cl_da, "", "roll_ctrl_eff, inertia_xx",
                             grade_of("roll_ctrl_eff")))
    exported.append(Exported("cm_de", cm_de, "", "pitch_ctrl_eff, inertia_yy",
                             grade_of("pitch_ctrl_eff")))
    exported.append(Exported("cn_dr", cn_dr, "", f"{yaw_src}, inertia_zz", yaw_g))

    # 7. Rate damping
    damps: list[float] = []
    missing_damps: list[str] = []
    for key in ("roll_damp", "pitch_damp", "yaw_damp"):
        dv = det(key)
        if dv is not None and _positive(dv):
            damps.append(dv)
            used.append(key)
            exported.append(Exported(key, dv, "m/(Pa*s^2)", key, grade_of(key)))
        else:
            damps.append(0.0)
            missing_damps.append(key)
            exported.append(Exported(key, 0.0, "m/(Pa*s^2)", "assumed", "n/a"))
    if missing_damps:
        notes.append(Note("damping", f"{', '.join(missing_damps)} not determined: taken as 0"))

    # 8. Trim airspeed & nominal propulsion
    trim_raw = geo.get("airspd_trim_m_s")
    if trim_raw is not None and _positive(float(trim_raw)):
        v_trim = float(trim_raw)
        exported.append(Exported("airspd_trim", v_trim, "m/s", "geometry", "n/a"))
    elif vbg_m is not None and _positive(vbg_m):
        v_trim = 1.25 * vbg_m
        notes.append(Note("trim airspeed", f"FW_AIRSPD_TRIM not logged: taken as 1.25 * V_bg "
                          f"({v_trim:.1f} m/s)"))
        exported.append(Exported("airspd_trim", v_trim, "m/s", "v_bg", grade_of("v_bg")))
    else:
        v_trim = NOMINAL_AIRSPD_TRIM_M_S
        notes.append(Note("trim airspeed", f"neither FW_AIRSPD_TRIM nor v_bg available: nominal "
                          f"{NOMINAL_AIRSPD_TRIM_M_S:g} m/s taken"))
        exported.append(Exported("airspd_trim", v_trim, "m/s", "nominal", "n/a"))
    v_min = max(8.0, 0.72 * v_trim)
    v_max = max(v_trim + 6.0, 1.6 * v_trim)

    raw_tmax = model.geometry.get("pusher_t_max_n")
    if raw_tmax is not None and _positive(float(raw_tmax)):
        t_max = float(raw_tmax)
        exported.append(Exported("t_max", t_max, "N", "pusher propulsion catalog", "n/a"))
    else:
        t_max = NOMINAL_THRUST_TO_WEIGHT * m * G
        notes.append(Note("max thrust", f"fixed-wing model has no thrust-stand curve: nominal "
                          f"T_max = {t_max:.2f} N ({NOMINAL_THRUST_TO_WEIGHT:g} * weight) taken"))
        exported.append(Exported("t_max", t_max, "N", "nominal", "n/a"))

    raw_vzero = model.geometry.get("pusher_v_zero_m_s")
    v_zero_thrust: float | None = None
    if raw_vzero is not None and _positive(float(raw_vzero)):
        v_zero_thrust = float(raw_vzero)
        exported.append(Exported(
            "v_zero_thrust", v_zero_thrust, "m/s", "pusher propulsion catalog", "n/a"
        ))

    # 9. Extended 6-component aerodynamic derivatives (default to 0.0 if undetermined)
    def _opt_dimless(key: str, unit: str) -> float:
        v = det(key)
        if v is not None and math.isfinite(v):
            used.append(key)
            exported.append(Exported(key, v, unit, key, grade_of(key)))
            return v
        return 0.0

    def _opt_rot(dim_key: str, red_key: str, inertia_val: float, length: float,
                 unit: str, is_rate: bool = False) -> float:
        rv = det(red_key)
        if rv is not None and math.isfinite(rv):
            factor = (2.0 * inertia_val / (area * length * length) if is_rate
                      else inertia_val / (area * length))
            val = rv * factor
            used.append(red_key)
            exported.append(Exported(dim_key, val, unit, red_key, grade_of(red_key)))
            return val
        dv = det(dim_key)
        if dv is not None and math.isfinite(dv):
            used.append(dim_key)
            exported.append(Exported(dim_key, dv, unit, dim_key, grade_of(dim_key)))
            return dv
        return 0.0

    cl_q_val = _opt_dimless("cl_q", "1/rad")
    cl_de_val = _opt_dimless("cl_de", "")
    cd_beta_val = _opt_dimless("cd_beta", "1/rad^2")
    cm_0_val = _opt_dimless("cm_0", "")
    cy_beta_val = _opt_dimless("cy_beta", "1/rad")
    cy_p_val = _opt_dimless("cy_p", "1/rad")
    cy_r_val = _opt_dimless("cy_r", "1/rad")
    cy_dr_val = _opt_dimless("cy_dr", "")
    cl_beta_val = _opt_rot("cl_beta", "roll_beta", inertia[0], span, "1/rad")
    cl_r_val = _opt_rot("cl_r", "roll_yaw_rate", inertia[0], span, "1/rad", is_rate=True)
    cl_dr_val = _opt_rot("cl_dr", "roll_rudder", inertia[0], span, "")
    cn_beta_val = _opt_rot("cn_beta", "yaw_beta", inertia[2], span, "1/rad")
    cn_p_val = _opt_rot("cn_p", "yaw_roll_rate", inertia[2], span, "1/rad", is_rate=True)
    cn_da_val = _opt_rot("cn_da", "yaw_aileron", inertia[2], span, "")

    servo_lag_val = 0.0
    if "servo_lag" in co:
        sl_v = det("servo_lag")
        if sl_v is not None and _positive(sl_v) and co["servo_lag"].grade != "none":
            servo_lag_val = float(sl_v)
            used.append("servo_lag")
            exported.append(Exported("servo_lag", servo_lag_val, "s", "servo_lag",
                                     grade_of("servo_lag")))

    # Flag any grade-C coefficients that went into the export
    grade_c = [k for k in dict.fromkeys(used) if k in co and co[k].grade == "C"]
    if grade_c:
        notes.append(Note("grade C coefficients",
                          f"exported with grade C uncertainty: {', '.join(grade_c)}"))

    return (
        FWPhysical(
            mass_kg=m, wing_area_m2=area, wing_span_m=span, mean_chord_m=chord,
            aspect_ratio=ar, inertia=(inertia[0], inertia[1], inertia[2]),
            cd0=cd0, induced_k=ind_k, cl_0=cl_0, cl_alpha=cl_alpha,
            roll_ctrl_eff=roll_eff, pitch_ctrl_eff=pitch_eff, yaw_ctrl_eff=yaw_eff,
            cl_da=cl_da, cm_de=cm_de, cn_dr=cn_dr,
            damping_per_pa=(damps[0], damps[1], damps[2]),
            pitch_alpha=det("pitch_alpha"),
            airspd_trim_m_s=v_trim, airspd_min_m_s=v_min, airspd_max_m_s=v_max,
            t_max_n=t_max,
            v_zero_thrust_m_s=v_zero_thrust,
            cl_q=cl_q_val, cl_de=cl_de_val, cd_beta=cd_beta_val, cm_0=cm_0_val,
            cy_beta=cy_beta_val, cy_p=cy_p_val, cy_r=cy_r_val, cy_dr=cy_dr_val,
            cl_beta=cl_beta_val, cl_r=cl_r_val, cl_dr=cl_dr_val,
            cn_beta=cn_beta_val, cn_p=cn_p_val, cn_da=cn_da_val,
            servo_lag_s=servo_lag_val,
        ),
        exported,
        notes,
    )
