"""The PX4 SIH exporter (docs/design/2026-11-25-validation-export-multicopter.md, "Export",
"SIH"): a model file as `vehicle.params`, the parameters of PX4 v1.15.4's SIH quadrotor.

SIH has one rotor in each quadrant, in an order and with spin directions fixed in its code
(`SIH_SLOTS`), one lag, one rotational damping constant, one drag constant and a linear rotor.
The values come from `physical()`; what the simulator cannot hold is listed under `dropped`,
each with its size where it has one. `sih_slots` is shared with the replay plan.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from ..formatting import text6
from ..model_file import ModelFile
from . import Export, Exported, ExportError, ExportOptions, Note
from .curve import flown_factor, sim_thr_mdl_fac
from .fw_physical import RHO_SEA_LEVEL, fw_physical
from .physical import Physical, physical, speed_stability_dropped, worst_grade
from .vtol_physical import vtol_physical

SIH_DT_S = 0.004  # SIH's step: its lag is a per-step Euler update
SIH_SLOTS = ((1, 1), (-1, -1), (1, -1), (-1, 1))  # signs of (x, y), slots 0 to 3
FW_SIH_AUTOSTART = 10041  # PX4 v1.15.4 10041_sihsim_airplane (fixed-wing SIH)
VTOL_TAILSITTER_SIH_AUTOSTART = 10042  # PX4 v1.15.4 10042_sihsim_xvert (tailsitter SIH)
VTOL_STANDARD_SIH_AUTOSTART = 10043  # PX4 v1.15.4 10043_sihsim_standard_vtol (standard VTOL SIH)
TARGET_VERSION = "PX4 v1.15.4 SIH"
CURVE_NOTED = 0.005  # the thrust curve is named under dropped above this difference
SPREAD_NOTED = 0.01  # a rotor distance that varies by more than this share is named
DAMPING_NOTED = 0.01  # per-axis damping is named when one axis is off by more than this share
_TINY_LAG_S = 1e-4


def sih_slots(rotors: Sequence[Sequence[float]], whose: str = "the model") -> list[int]:
    """For each SIH slot, the index of the rotor (x, y, ...) in that quadrant; whose names
    where the rotors come from in the error ("the model", "the log")."""
    if len(rotors) != 4:
        raise ExportError(f"SIH needs one rotor in each quadrant (four rotors): {whose} has "
                          f"{len(rotors)} rotors")
    slots: list[int] = []
    for sx, sy in SIH_SLOTS:
        found = [i for i, r in enumerate(rotors)
                 if r[0] * sx > 0.0 and r[1] * sy > 0.0]
        if len(found) != 1:
            raise ExportError(
                "SIH needs one rotor in each quadrant: none or more than one is in the "
                f"quadrant x {'+' if sx > 0 else '-'}, y {'+' if sy > 0 else '-'} (rotors on an "
                "axis belong to none)")
        slots.append(found[0])
    return slots


def _fmt(value: float) -> str:
    """A number at 6 significant figures; never -0."""
    try:
        return text6(value)
    except ValueError:
        raise ExportError(
            f"{value} cannot be written to a parameter file: not a finite number") from None


def _lag_to_tau(lag_s: float) -> float:
    """SIH_T_TAU: SIH's lag is `x += dt / T_TAU (u - x)` per step, whose exact time constant is
    `-dt / ln(1 - dt / T_TAU)`; this is its inverse."""
    if lag_s < _TINY_LAG_S:
        return SIH_DT_S
    return SIH_DT_S / (1.0 - math.exp(-SIH_DT_S / lag_s))


def _spread(values: list[float]) -> float:
    """(max - min) as a share of the mean."""
    mean = sum(values) / len(values)
    return (max(values) - min(values)) / mean if mean > 0.0 else 0.0


def export(model: ModelFile, options: ExportOptions) -> Export:
    if model.type == "fixed_wing":
        return _export_fixed_wing(model, options)
    if model.type == "vtol":
        return _export_vtol(model, options)
    p, provenance, notes = physical(model, options.mass_kg)
    sih_slots(p.rotors)  # refuses a layout SIH cannot hold; the arms below are order-free
    co = model.coefficients
    by_name = {e.name: e for e in provenance}

    def det(name: str) -> float | None:
        c = co.get(name)
        return None if c is None or c.value is None else float(c.value)

    values: list[Exported] = []

    def put(name: str, value: float, unit: str, *names: str, source: str | None = None,
            extra: Sequence[str] = ()) -> float:
        """Record a parameter with the provenance entries `names` it came from."""
        parts = [by_name[n] for n in names]
        tokens: list[str] = []
        for text in (*(e.source for e in parts), *extra):
            for token in text.split(", "):
                if token not in tokens:
                    tokens.append(token)
        values.append(Exported(name, value, unit, source or ", ".join(tokens),
                               worst_grade([e.grade for e in parts]) if parts else "n/a"))
        return value

    # physical()'s drag note ("taken as 0") is SIH's own here: one constant acts in every
    # direction, so a drag not determined is not 0 when the other one is written
    assumed = [n for n in notes if n.what != "drag"]
    dropped: list[Note] = []

    put("SIH_MASS", p.mass_kg, "kg", "mass")
    put("SIH_T_MAX", p.t_max_n, "N", "t_max")
    put("SIH_Q_MAX", p.t_max_n * p.kappa_m, "N m", "t_max", "kappa")

    xs = [abs(r[0]) for r in p.rotors]
    ys = [abs(r[1]) for r in p.rotors]
    l_pitch = sum(xs) / 4.0
    l_roll = sum(ys) / 4.0
    values.append(Exported("SIH_L_ROLL", l_roll, "m", "rotor positions (geometry)", "n/a"))
    values.append(Exported("SIH_L_PITCH", l_pitch, "m", "rotor positions (geometry)", "n/a"))
    if _spread(xs) > SPREAD_NOTED or _spread(ys) > SPREAD_NOTED:
        dropped.append(Note("rotors off the rectangle", (
            "SIH's rotors are at the corners of a rectangle: the arms are written as their mean "
            f"distances; the distances from the y axis spread by {100 * _spread(xs):.2g} %, "
            f"those from the x axis by {100 * _spread(ys):.2g} %")))

    put("SIH_IXX", p.inertia[0], "kg m^2", "inertia_xx")
    put("SIH_IYY", p.inertia[1], "kg m^2", "inertia_yy")
    put("SIH_IZZ", p.inertia[2], "kg m^2", "inertia_zz")
    put("SIH_T_TAU", _lag_to_tau(p.lag_s), "s", "lag")

    _drag(p, put, assumed, dropped)
    _damping(p, det, put, assumed, dropped)

    flown = flown_factor(p, options.thr_mdl_fac)
    fac, diff = sim_thr_mdl_fac(p.a, flown, lambda u: u)
    extra = ["--thr-mdl-fac"] if options.thr_mdl_fac is not None else (
        ["the fitted flights' thr_mdl_fac"] if p.flown_thr_mdl_fac is not None else [])
    put("THR_MDL_FAC", fac, "", "a", extra=extra)
    if diff > CURVE_NOTED:
        dropped.append(Note("thrust curve", (
            f"SIH's rotor is linear in the command: with THR_MDL_FAC {fac:.3g} the thrust "
            f"against the demand differs from the vehicle's (curve {p.a:.3g} flown at "
            f"THR_MDL_FAC {flown:.3g}) by up to {100 * diff:.2g} % of full thrust")))

    # SIH's own rotor order: slot k is in its quadrant, at the mean arms
    for k, (sx, sy) in enumerate(SIH_SLOTS):
        values.append(Exported(f"CA_ROTOR{k}_PX", sx * l_pitch, "m", "rotor positions (geometry)",
                               "n/a"))
        values.append(Exported(f"CA_ROTOR{k}_PY", sy * l_roll, "m", "rotor positions (geometry)",
                               "n/a"))

    tau_d = det("tau_d")
    dropped.insert(0, Note("transport delay", (
        f"folded into the lag: SIH_T_TAU carries lag_total {p.lag_s:.3g} s"
        + (f" (the fit split it: tau_d {tau_d:.3g} s and the motor's own)" if tau_d is not None
           else ""))))
    bcoefs = [f"{n} {v:.3g}" for n, v in zip(("bcoef_x", "bcoef_y"), p.bcoef, strict=True)
              if v is not None]
    dropped.insert(1, Note("speed-squared drag", (
        f"SIH has only drag linear in the velocity: {', '.join(bcoefs)} kg/m^2 not written"
        if bcoefs else "SIH has only drag linear in the velocity; the model determines none "
        "squared")))
    dropped.append(speed_stability_dropped(model, "SIH has no moment from the air velocity"))
    c = det("c")
    dropped.insert(2, Note("voltage effect", (
        "thrust is exported at the reference voltage; SIH has no battery voltage effect"
        + (f" (c {c:.3g})" if c is not None else ""))))

    name = options.name or model.vehicle
    lines = [f"# {TARGET_VERSION} parameters of {name}, exported by spectra-flight",
             "# Rotors are in SIH's own order and signs; see MANIFEST.md for what was assumed "
             "and dropped."]
    lines += [f"{v.name} {_fmt(v.value)}" for v in values]
    return Export(TARGET_VERSION, {"vehicle.params": "\n".join(lines) + "\n"}, values, assumed,
                  dropped)


def _drag(p: Physical, put, assumed: list[Note], dropped: list[Note]) -> None:
    """SIH_KDV: one constant for all directions, from mcoef, else mu_z, else 0; the assumed
    note says what acts where the other is not determined."""
    if p.mcoef is not None:
        put("SIH_KDV", p.mass_kg * p.mcoef, "kg/s", "mass", "mcoef")
        if p.mu_z is None:
            assumed.append(Note("drag", "mu_z not determined: SIH_KDV (mass * mcoef) acts in "
                                "every direction, the vertical included"))
        text = "SIH's drag is one constant for all directions: SIH_KDV is mass * mcoef"
        if p.mu_z is not None:
            gap = 100.0 * abs(p.mu_z - p.mcoef) / p.mcoef if p.mcoef else math.inf
            text += (f"; mu_z {p.mu_z:.3g} 1/s is not written (it differs from mcoef by "
                     f"{gap:.3g} %)")
        dropped.append(Note("drag", text))
    elif p.mu_z is not None:
        put("SIH_KDV", p.mass_kg * p.mu_z, "kg/s", "mass", "mu_z")
        assumed.append(Note("drag", "mcoef not determined: SIH_KDV (mass * mu_z, the body-z "
                            "drag) acts in every direction, the horizontal included"))
        dropped.append(Note("drag", "body-z drag written for all directions: SIH_KDV is mass "
                            "* mu_z, as mcoef (the horizontal drag) is not determined"))
    else:
        put("SIH_KDV", 0.0, "kg/s", source="assumed")
        assumed.append(Note("drag", "neither mcoef nor mu_z is determined: SIH_KDV is written "
                            "as 0 (no linear drag)"))


def _damping(p: Physical, det, put, assumed: list[Note], dropped: list[Note]) -> None:
    """SIH_KDW: the mean of the determined damp_i * I_i; 0 when none. It acts on every axis,
    so where some are not determined the assumed note names the damping SIH gives them."""
    axes = [i for i, axis in enumerate("xyz") if det(f"damp_{axis}") is not None]
    if not axes:
        put("SIH_KDW", 0.0, "N m s/rad", source="assumed")
        return
    kdw = sum(p.damping[i] for i in axes) / len(axes)
    put("SIH_KDW", kdw, "N m s/rad", *(f"damping_{'xyz'[i]}" for i in axes))
    missing = [i for i in range(3) if i not in axes]
    if missing:
        names = ", ".join(f"damp_{'xyz'[i]}" for i in missing)
        rates = ", ".join(f"KDW / I_{'xyz'[i] * 2} {kdw / p.inertia[i]:.4g} 1/s" for i in missing)
        assumed[:] = [n for n in assumed if n.what != "damping"]
        assumed.append(Note("damping", (
            f"{names} not determined: SIH's one constant SIH_KDW {kdw:.4g} N m s/rad acts on "
            f"{'that axis' if len(missing) == 1 else 'those axes'} too ({rates})")))
    had = {i: float(det(f"damp_{'xyz'[i]}")) for i in axes}
    got = {i: kdw / p.inertia[i] for i in axes}
    off = [abs(got[i] - had[i]) > DAMPING_NOTED * abs(had[i]) for i in axes]
    if any(off):
        parts = [f"{'xyz'[i]} {got[i]:.4g} against {had[i]:.4g}" for i in axes]
        dropped.append(Note("per-axis damping", (
            f"SIH has one rotational damping constant (SIH_KDW {kdw:.4g} N m s/rad): KDW / I "
            f"in 1/s is {'; '.join(parts)} (the model's)")))


def _export_fixed_wing(model: ModelFile, options: ExportOptions) -> Export:
    """Export a fixed-wing ModelFile to PX4 v1.15.4 SIH fixed-wing (`SIH_VEHICLE_TYPE 1`)."""
    p, provenance, notes = fw_physical(model, options.mass_kg)
    by_name = {e.name: e for e in provenance}
    values: list[Exported] = []
    assumed = list(notes)
    dropped: list[Note] = []

    def put(name: str, value: float, unit: str, *names: str, source: str | None = None) -> float:
        parts = [by_name[k] for k in names if k in by_name]
        tokens: list[str] = []
        for text in (e.source for e in parts):
            for token in text.split(", "):
                if token not in tokens:
                    tokens.append(token)
        values.append(Exported(name, value, unit, source or ", ".join(tokens) or "derived",
                               worst_grade([e.grade for e in parts]) if parts else "n/a"))
        return value

    put("SYS_AUTOSTART", float(FW_SIH_AUTOSTART), "", source="PX4 SIH fixed-wing")
    put("SIH_VEHICLE_TYPE", 1.0, "", source="fixed-wing")
    put("SIH_MASS", p.mass_kg, "kg", "mass")
    put("SIH_IXX", p.inertia[0], "kg m^2", "inertia_xx")
    put("SIH_IYY", p.inertia[1], "kg m^2", "inertia_yy")
    put("SIH_IZZ", p.inertia[2], "kg m^2", "inertia_zz")
    put("SIH_T_MAX", p.t_max_n, "N", "t_max")

    # PX4 v1.15.4 SIH fixed-wing (sih.cpp) already computes full aerodynamic wing/tail/fuselage
    # drag from hardcoded lookup tables; adding extra isotropic SIH_KDV would double-count drag.
    q_trim = 0.5 * RHO_SEA_LEVEL * (p.airspd_trim_m_s ** 2)
    put("SIH_KDV", 0.0, "kg/s", source="assumed")
    assumed.append(Note(
        "isotropic drag SIH_KDV",
        "SIH_KDV set to 0: PX4 v1.15.4 SIH fixed-wing already models aerodynamic wing/tail/"
        "fuselage drag internally; non-zero SIH_KDV would double-count drag and add vertical/"
        "lateral velocity damping",
    ))

    # Mean rotational damping at trim airspeed: q_trim * (L_w / V_trim) * I
    active_kdw = [
        q_trim * (d_pa / p.airspd_trim_m_s) * inertia_i
        for d_pa, inertia_i in zip(p.damping_per_pa, p.inertia, strict=True)
        if d_pa > 0.0
    ]
    if active_kdw:
        kdw = sum(active_kdw) / len(active_kdw)
        damp_keys = [k for k, v in zip(("roll_damp", "pitch_damp", "yaw_damp"),
                                       p.damping_per_pa, strict=True) if v > 0.0]
        put("SIH_KDW", kdw, "N m s/rad", *damp_keys, "airspd_trim")
    else:
        put("SIH_KDW", 0.0, "N m s/rad", source="assumed")

    put("FW_AIRSPD_TRIM", p.airspd_trim_m_s, "m/s", "airspd_trim")
    put("FW_AIRSPD_MIN", p.airspd_min_m_s, "m/s", "airspd_trim")
    put("FW_AIRSPD_MAX", p.airspd_max_m_s, "m/s", "airspd_trim")

    dropped.append(Note(
        "control surface effectiveness",
        f"PX4 v1.15.4 SIH fixed-wing uses hardcoded airfoil/control-surface tables: identified "
        f"roll_ctrl_eff {p.roll_ctrl_eff:.4g}, pitch_ctrl_eff {p.pitch_ctrl_eff:.4g}, "
        f"yaw_ctrl_eff {p.yaw_ctrl_eff:.4g} rad/s^2/Pa are not parameterized in SIH "
        "(use --to gazebo for custom aerodynamic surfaces)",
    ))
    dropped.append(Note(
        "parabolic drag polar and lift curve",
        f"PX4 v1.15.4 SIH fixed-wing uses hardcoded wing/tail/fuselage aerodynamic tables: "
        f"identified cd0={p.cd0:.4g}, induced_k={p.induced_k:.4g}, cl_0={p.cl_0:.4g}, "
        f"cl_alpha={p.cl_alpha:.4g} 1/rad are not exposed as SIH parameters",
    ))
    if p.pitch_alpha is not None:
        dropped.append(Note(
            "static pitch stability M_alpha",
            f"pitch_alpha {p.pitch_alpha:.4g} rad/s^2/(Pa*rad) is hardcoded in SIH",
        ))
    ext_active = [
        f"{name}={val:.4g}"
        for name, val in (
            ("cl_q", p.cl_q), ("cl_de", p.cl_de), ("cd_beta", p.cd_beta), ("cm_0", p.cm_0),
            ("cy_beta", p.cy_beta), ("cy_p", p.cy_p), ("cy_r", p.cy_r), ("cy_dr", p.cy_dr),
            ("cl_beta", p.cl_beta), ("cl_r", p.cl_r), ("cl_dr", p.cl_dr),
            ("cn_beta", p.cn_beta), ("cn_p", p.cn_p), ("cn_da", p.cn_da),
        )
        if abs(val) > 0.0
    ]
    if ext_active:
        dropped.append(Note(
            "extended lateral/cross derivatives",
            f"PX4 SIH uses fixed lookup tables; not parameterized: {', '.join(ext_active)}",
        ))

    name = options.name or model.vehicle
    lines = [
        f"# {TARGET_VERSION} fixed-wing parameters of {name}, exported by spectra-flight",
        f"# Airframe {FW_SIH_AUTOSTART} (SIH_VEHICLE_TYPE 1); see MANIFEST.md for assumed and "
        "dropped terms.",
    ] + [f"{v.name} {_fmt(v.value)}" for v in values]
    return Export(TARGET_VERSION, {"vehicle.params": "\n".join(lines) + "\n"}, values, assumed,
                  dropped)


def _export_vtol(model: ModelFile, options: ExportOptions) -> Export:
    vp, provenance, notes = vtol_physical(model, options.mass_kg)
    hp, cp = vp.hover, vp.cruise
    by_name = {e.name: e for e in provenance}
    values: list[Exported] = []
    assumed = [n for n in notes if n.what != "drag"]
    dropped: list[Note] = []

    def put(name: str, value: float, unit: str, *names: str, source: str | None = None,
            extra: Sequence[str] = ()) -> float:
        parts = [by_name[k] for k in names if k in by_name]
        tokens: list[str] = []
        for text in (*(e.source for e in parts), *extra):
            for token in text.split(", "):
                if token not in tokens:
                    tokens.append(token)
        values.append(Exported(name, value, unit, source or ", ".join(tokens) or "derived",
                               worst_grade([e.grade for e in parts]) if parts else "n/a"))
        return value

    is_tailsitter = vp.vtol_type == "tailsitter"
    autostart = VTOL_TAILSITTER_SIH_AUTOSTART if is_tailsitter else VTOL_STANDARD_SIH_AUTOSTART
    sih_type = 2.0 if is_tailsitter else 3.0
    label = "tailsitter VTOL" if is_tailsitter else "standard VTOL"

    put("SYS_AUTOSTART", float(autostart), "", source=f"PX4 SIH {label}")
    put("SIH_VEHICLE_TYPE", sih_type, "", source=label)
    put("SIH_MASS", hp.mass_kg, "kg", "mass")
    put("SIH_IXX", hp.inertia[0], "kg m^2", "inertia_xx")
    put("SIH_IYY", hp.inertia[1], "kg m^2", "inertia_yy")
    put("SIH_IZZ", hp.inertia[2], "kg m^2", "inertia_zz")
    put("SIH_T_MAX", hp.t_max_n, "N", "t_max")
    put("SIH_Q_MAX", hp.t_max_n * hp.kappa_m, "N m", "t_max", "kappa")

    xs = [abs(r[0]) for r in hp.rotors]
    ys = [abs(r[1]) for r in hp.rotors]
    l_pitch = sum(xs) / max(len(xs), 1)
    l_roll = sum(ys) / max(len(ys), 1)
    values.append(Exported("SIH_L_ROLL", l_roll, "m", "rotor positions (geometry)", "n/a"))
    values.append(Exported("SIH_L_PITCH", l_pitch, "m", "rotor positions (geometry)", "n/a"))
    if len(hp.rotors) != 4:
        dropped.append(Note(
            "lift rotor layout",
            f"PX4 SIH VTOL assumes a 4-rotor hover layout; the model's {len(hp.rotors)} lift "
            "rotors are summarized by mean arm lengths SIH_L_ROLL and SIH_L_PITCH",
        ))
    elif _spread(xs) > SPREAD_NOTED or _spread(ys) > SPREAD_NOTED:
        dropped.append(Note(
            "rotors off the rectangle",
            "SIH's hover rotors sit at the corners of a rectangle: arms are written as their "
            f"mean distances (spread x {100 * _spread(xs):.2g} %, y {100 * _spread(ys):.2g} %)",
        ))

    put("SIH_T_TAU", _lag_to_tau(hp.lag_s), "s", "lag")

    # PX4 SIH VTOL computes aerodynamic wing/fuselage drag internally
    put("SIH_KDV", 0.0, "kg/s", source="assumed")
    assumed.append(Note(
        "isotropic drag SIH_KDV",
        "SIH_KDV set to 0: PX4 v1.15.4 SIH VTOL already models aerodynamic wing/tail/fuselage "
        "drag internally; non-zero SIH_KDV would double-count drag in cruise",
    ))

    # Mean rotational damping from hover (or cruise at trim airspeed if hover damping absent)
    hover_d = [d for d in hp.damping if d > 0.0]
    if hover_d:
        kdw = sum(hover_d) / len(hover_d)
        d_keys = [f"damping_{ax}" for ax, d in zip("xyz", hp.damping, strict=True) if d > 0.0]
        put("SIH_KDW", kdw, "N m s/rad", *d_keys)
    else:
        q_trim = 0.5 * RHO_SEA_LEVEL * (cp.airspd_trim_m_s ** 2)
        cruise_d = [
            q_trim * (d_pa / cp.airspd_trim_m_s) * ii
            for d_pa, ii in zip(cp.damping_per_pa, cp.inertia, strict=True)
            if d_pa > 0.0
        ]
        if cruise_d:
            kdw = sum(cruise_d) / len(cruise_d)
            put("SIH_KDW", kdw, "N m s/rad", "airspd_trim")
        else:
            put("SIH_KDW", 0.0, "N m s/rad", source="assumed")

    flown = flown_factor(hp, options.thr_mdl_fac)
    sim_fac, curve_err = sim_thr_mdl_fac(hp.a, flown, lambda u: u)
    put("THR_MDL_FAC", sim_fac, "", "a")
    if curve_err > CURVE_NOTED:
        dropped.append(Note(
            "hover thrust curve",
            f"SIH uses linear thrust; THR_MDL_FAC {sim_fac:.3g} matches hover thrust to within "
            f"{100.0 * curve_err:.1f} %",
        ))

    put("VT_ARSP_TRANS", vp.v_trans_m_s, "m/s", "airspd_trim")
    put("FW_AIRSPD_TRIM", cp.airspd_trim_m_s, "m/s", "airspd_trim")
    put("FW_AIRSPD_MIN", cp.airspd_min_m_s, "m/s", "airspd_trim")
    put("FW_AIRSPD_MAX", cp.airspd_max_m_s, "m/s", "airspd_trim")

    if vp.vtol_type == "tiltrotor":
        dropped.append(Note(
            "tiltrotor nacelle tilt mechanics",
            "PX4 v1.15.4 SIH has no dedicated tiltrotor vehicle type; exported onto standard "
            f"VTOL airframe {VTOL_STANDARD_SIH_AUTOSTART} (SIH_VEHICLE_TYPE 3)",
        ))
    dropped.append(Note(
        "cruise aerodynamic surfaces and polar",
        f"PX4 v1.15.4 SIH VTOL uses hardcoded wing/tail/control-surface lookup tables: "
        f"identified cd0={cp.cd0:.4g}, induced_k={cp.induced_k:.4g}, "
        f"roll_ctrl_eff={cp.roll_ctrl_eff:.4g}, pitch_ctrl_eff={cp.pitch_ctrl_eff:.4g} "
        "rad/s^2/Pa are not parameterized in SIH (use --to gazebo for custom surfaces)",
    ))

    name = options.name or model.vehicle
    lines = [
        f"# {TARGET_VERSION} VTOL ({vp.vtol_type}) parameters of {name}, "
        "exported by spectra-flight",
        f"# Airframe {autostart} (SIH_VEHICLE_TYPE {int(sih_type)}); see MANIFEST.md for assumed "
        "and dropped terms.",
    ] + [f"{v.name} {_fmt(v.value)}" for v in values]
    return Export(TARGET_VERSION, {"vehicle.params": "\n".join(lines) + "\n"}, values, assumed,
                  dropped)
