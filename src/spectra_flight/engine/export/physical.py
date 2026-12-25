"""A model file's ratios as physical values: kilograms, newtons, kg m^2 (docs/design/
2026-11-25-validation-export-multicopter.md, "Export", "Ratios to physical values").

A simulated vehicle moves the same for any mass when every ratio is kept, so a missing
measurement is replaced by a stated nominal value and the ratios are honoured exactly: with
`T_max = thrust_per_kg * m`, `I_xx = T_max / eff_x` and `I_zz = T_max * kappa / eff_z`, the
simulation's `T_max / m`, `T_max / I_xx` and `T_max * kappa / I_zz` are the model's own for any
`m` and `kappa`. Shared by the exporters of every target.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..model_file import Coefficient, ModelFile
from . import Exported, ExportError, Note

NOMINAL_MASS_KG = 1.0
NOMINAL_KAPPA_M = 0.016
FLOWN_FAC_SPREAD = 0.01  # the flights' THR_MDL_FAC agree when they differ by no more than this
REQUIRED = ("thrust_per_kg", "eff_x", "eff_y", "eff_z", "lag_total")
_GRADE_ORDER = ("A", "B", "C", "none")  # best to worst; "n/a" (a given value) has no place


@dataclass(frozen=True)
class Physical:
    mass_kg: float
    t_max_n: float  # one rotor at full command
    rotors: tuple[tuple[float, float, int], ...]  # (x, y, spin) m, body FRD, the model's order
    inertia: tuple[float, float, float]  # kg m^2, xx yy zz
    kappa_m: float
    lag_s: float
    damping: tuple[float, float, float]  # N m s/rad, d_i * I_i; 0 where not determined
    mcoef: float | None
    mu_z: float | None  # 1/s
    bcoef: tuple[float | None, float | None]  # kg/m^2
    a: float  # the vehicle's thrust curve shape
    flown_thr_mdl_fac: float | None  # the fitted flights' value when they agree to 0.01
    # N m per m/s of air velocity: roll by body y, pitch by body x; 0 where not determined
    speed_moment: tuple[float, float] = (0.0, 0.0)
    # Optional asymmetric motor spin-up / spin-down time constants (s); None when symmetric
    lag_up_s: float | None = None
    lag_down_s: float | None = None
    # Optional cross-axis speed stability [N m per m/s]: roll by body x, pitch by body y
    speed_moment_cross: tuple[float, float] = (0.0, 0.0)
    # Optional rotor spin-up inertial yaw reaction k_spin = J_r * omega_max / I_zz [rad/s]
    yaw_inertia: float = 0.0
    # Optional split pure transport delay tau_d (s) and pure motor lag tau_m (s)
    tau_d_s: float = 0.0
    tau_m_s: float | None = None


def worst_grade(grades: list[str]) -> str:
    """The worst of A, B, C, none; n/a (a given value) does not worsen one, and only n/a is n/a."""
    ranked = [g for g in grades if g in _GRADE_ORDER]
    return max(ranked, key=_GRADE_ORDER.index) if ranked else "n/a"


def _fitted_facs(model: ModelFile) -> list[float]:
    """THR_MDL_FAC of each flight that shaped the model (`fitted`) and carries it."""
    return [float(f["thr_mdl_fac"]) for f in model.flights
            if f.get("fitted", True) and f.get("thr_mdl_fac") is not None]


def flown_thr_mdl_fac(model: ModelFile) -> float | None:
    """THR_MDL_FAC of the flights that shaped the model (`fitted`), when they agree to 0.01.

    A log held out whole did not shape the model and its vehicle setting may differ.
    """
    values = _fitted_facs(model)
    if not values or max(values) - min(values) > FLOWN_FAC_SPREAD:
        return None
    return sum(values) / len(values)


def _positive(value: float) -> bool:
    return math.isfinite(value) and value > 0.0


def _required(model: ModelFile, name: str) -> Coefficient:
    c = model.coefficients.get(name)
    if c is None or c.value is None:
        why = c.note if c is not None and c.note else "the model file does not hold it"
        raise ExportError(f"{name} is not determined, and the export needs it: {why}")
    if not _positive(float(c.value)):
        raise ExportError(f"{name} is {float(c.value):g} in the model file: not a positive "
                          "number, and the export divides by it or scales by it")
    return c


def physical(model: ModelFile, mass_kg: float | None = None
             ) -> tuple[Physical, list[Exported], list[Note]]:
    """The model's values in physical units, their provenance, and what was assumed or flagged."""
    co = model.coefficients
    req = {name: _required(model, name) for name in REQUIRED}
    exported: list[Exported] = []
    notes: list[Note] = []
    # the coefficients whose values went out (for the grade C notes); an effectiveness joins
    # when an inertia is made from it
    used = ["thrust_per_kg", "lag_total"]

    def grade_of(*names: str) -> str:
        return worst_grade([co[n].grade for n in names])

    def det(name: str) -> float | None:
        c = co.get(name)
        return None if c is None or c.value is None else float(c.value)

    # mass: the nominal one is assumed, and graded n/a like a given one (the ratios hold)
    model_mass = det("mass")
    nominal_mass = False
    if mass_kg is not None:
        if not _positive(float(mass_kg)):
            raise ExportError(f"--mass-kg {float(mass_kg):g}: the mass must be a positive number")
        m, mass_names = float(mass_kg), []
        exported.append(Exported("mass", m, "kg", "--mass-kg", "n/a"))
    elif model_mass is not None:
        if not _positive(model_mass):
            raise ExportError(f"mass is {model_mass:g} kg in the model file: the mass must be a "
                              "positive number (or give --mass-kg)")
        m, mass_names = model_mass, ["mass"]
        used.append("mass")
        exported.append(Exported("mass", m, "kg", "mass", "n/a"))
    else:
        m, mass_names, nominal_mass = NOMINAL_MASS_KG, [], True
        notes.append(Note("mass", f"no mass given and none in the model: {NOMINAL_MASS_KG:g} kg "
                          "taken as nominal; forces, torques and energies in this simulation "
                          "are not the vehicle's; motion is"))
        exported.append(Exported("mass", m, "kg", "nominal", "n/a"))

    t_max = float(req["thrust_per_kg"].value) * m
    exported.append(Exported("t_max", t_max, "N", ", ".join(["thrust_per_kg", *mass_names]),
                             grade_of("thrust_per_kg", *mass_names)))

    kappa = det("torque_to_thrust")
    kappa_names: list[str] = []
    if kappa is None:
        kappa = NOMINAL_KAPPA_M
        notes.append(Note("torque to thrust", f"torque_to_thrust is not determined: "
                          f"{NOMINAL_KAPPA_M:g} m taken as nominal; it scales the yaw inertia "
                          "and the rotor torque together, so yaw motion is the vehicle's"))
        exported.append(Exported("kappa", kappa, "m", "nominal", "n/a"))
    else:
        kappa_names = ["torque_to_thrust"]
        used.append("torque_to_thrust")
        k_entry = co["torque_to_thrust"]
        if k_entry.source in ("catalog_bench", "catalog_derived"):
            extra = f": {k_entry.note}" if k_entry.note else ""
            notes.append(
                Note(
                    "torque to thrust",
                    f"torque_to_thrust ({kappa:g} m) comes from {k_entry.source}{extra}; "
                    "it scales yaw inertia and rotor torque together",
                )
            )
        exported.append(Exported("kappa", kappa, "m", "torque_to_thrust",
                                 grade_of("torque_to_thrust")))

    # inertia: a measured one as it is, else from the effectiveness. With the nominal mass a
    # measured inertia would break T_max / I = eff: it is not used, and said so
    inertia: list[float] = []
    unused: list[str] = []
    for axis in "xyz":
        name, eff = f"inertia_{axis}{axis}", f"eff_{axis}"
        c = co.get(name)
        measured = c is not None and c.source == "measured" and c.value is not None
        if measured and nominal_mass:
            unused.append(f"{name} {float(c.value):g} kg m^2")
        if measured and not nominal_mass:
            value, source, grade = float(c.value), f"{name} (measured)", c.grade
            used.append(name)
        else:
            e = float(req[eff].value)
            used.append(eff)
            names = [eff, "thrust_per_kg", *mass_names]
            if axis == "z":
                value = t_max * kappa / e
                names += kappa_names
            else:
                value = t_max / e
            source, grade = ", ".join(names), grade_of(*names)
        inertia.append(value)
        exported.append(Exported(name, value, "kg m^2", source, grade))
    if unused:
        notes.append(Note("inertia", f"{', '.join(unused)} (measured) not used: the mass is "
                          "nominal, and with it a measured inertia would break the ratios; "
                          "taken from the effectiveness"))

    lag = float(req["lag_total"].value)
    exported.append(Exported("lag", lag, "s", "lag_total", grade_of("lag_total")))
    tau_d_raw = det("tau_d")
    tau_m_raw = det("tau_m")
    tau_d_s = float(tau_d_raw) if tau_d_raw is not None and _positive(tau_d_raw) else 0.0
    tau_m_s: float | None = None
    if tau_d_s > 0.0:
        used.append("tau_d")
        exported.append(Exported("tau_d", tau_d_s, "s", "tau_d", grade_of("tau_d")))
        if tau_m_raw is not None and math.isfinite(tau_m_raw) and tau_m_raw >= 0.0:
            tau_m_s = float(tau_m_raw)
            used.append("tau_m")
            exported.append(Exported("tau_m", tau_m_s, "s", "tau_m", grade_of("tau_m")))
        else:
            tau_m_s = max(0.0, lag - tau_d_s)
    tau_up_v, tau_dn_v = det("tau_m_up"), det("tau_m_down")
    lag_up = float(tau_up_v) if tau_up_v is not None and _positive(tau_up_v) else None
    lag_down = float(tau_dn_v) if tau_dn_v is not None and _positive(tau_dn_v) else None
    if lag_up is not None and lag_down is not None:
        exported.append(Exported("lag_up", lag_up, "s", "tau_m_up", grade_of("tau_m_up")))
        exported.append(Exported("lag_down", lag_down, "s", "tau_m_down", grade_of("tau_m_down")))
        if tau_d_s <= 0.0:
            implied_td = lag - 0.5 * (lag_up + lag_down)
            if implied_td > 1e-4:
                tau_d_s = implied_td
                exported.append(Exported("tau_d", tau_d_s, "s",
                                         "lag_total, tau_m_up, tau_m_down",
                                         grade_of("lag_total", "tau_m_up", "tau_m_down")))

    # rotational damping d_i * I_i: 0 where d_i is not determined
    damping: list[float] = []
    no_damping = []
    for axis, inertia_i in zip("xyz", inertia, strict=True):
        d = det(f"damp_{axis}")
        if d is None:
            damping.append(0.0)
            no_damping.append(f"damp_{axis}")
            continue
        used.append(f"damp_{axis}")
        damping.append(d * inertia_i)
        inertia_grade = next(e.grade for e in exported if e.name == f"inertia_{axis}{axis}")
        exported.append(Exported(f"damping_{axis}", d * inertia_i, "N m s/rad",
                                 f"damp_{axis}, inertia_{axis}{axis}",
                                 worst_grade([co[f"damp_{axis}"].grade, inertia_grade])))
    if no_damping:
        notes.append(Note("damping", f"{', '.join(no_damping)} not determined: rotational "
                          "damping taken as 0 on those axes"))

    # speed stability times the inertia: 0 where it is not determined, held at 0, or ungraded
    moment = [0.0, 0.0]
    for i, axis in enumerate("xy"):
        key = f"speed_{axis}"
        value = det(key)
        if not value:
            continue
        if co[key].grade == "none":
            note_text = co[key].note or ""
            if "kept" not in note_text:
                notes.append(Note(key, f"{key} is ungraded (grade none): omitted from physical "
                                  "export and taken as 0"))
                continue
            notes.append(Note(key, f"{key} is graded none ({note_text}): exported alongside "
                              f"damp_{axis} because it was fitted with it"))
        used.append(key)
        moment[i] = value * inertia[i]
        inertia_grade = next(e.grade for e in exported if e.name == f"inertia_{axis}{axis}")
        exported.append(Exported(f"speed_moment_{axis}", moment[i], "N m/(m/s)",
                                 f"{key}, inertia_{axis}{axis}",
                                 worst_grade([co[key].grade, inertia_grade])))

    moment_cross = [0.0, 0.0]
    for i, (key, axis) in enumerate((("speed_x_vx", "x"), ("speed_y_vy", "y"))):
        if key not in co:
            continue
        value = det(key)
        if not value or co[key].grade == "none":
            continue
        used.append(key)
        moment_cross[i] = value * inertia[i]
        inertia_grade = next(e.grade for e in exported if e.name == f"inertia_{axis}{axis}")
        exported.append(Exported(f"speed_moment_cross_{axis}", moment_cross[i], "N m/(m/s)",
                                 f"{key}, inertia_{axis}{axis}",
                                 worst_grade([co[key].grade, inertia_grade])))

    yaw_inertia = 0.0
    if "yaw_inertia" in co:
        yi_val = det("yaw_inertia")
        if yi_val is not None and _positive(yi_val) and co["yaw_inertia"].grade != "none":
            used.append("yaw_inertia")
            yaw_inertia = float(yi_val)
            exported.append(Exported("yaw_inertia", yaw_inertia, "rad/s", "yaw_inertia",
                                     grade_of("yaw_inertia")))

    # drag
    drag = {name: det(name) for name in ("mcoef", "mu_z", "bcoef_x", "bcoef_y")}
    units = {"mcoef": "1/s", "mu_z": "1/s", "bcoef_x": "kg/m^2", "bcoef_y": "kg/m^2"}
    for name, value in drag.items():
        if value is not None:
            used.append(name)
            exported.append(Exported(name, value, units[name], name, grade_of(name)))
    no_drag = [name for name, value in drag.items() if value is None]
    if no_drag:
        notes.append(Note("drag", f"{', '.join(no_drag)} not determined: taken as 0 (no drag "
                          "from them)"))

    # the thrust curve's shape: the model's `a` (a log parameter's value is the flown factor)
    flown = flown_thr_mdl_fac(model)
    a_value = det("a")
    if a_value is None:
        if flown is not None:
            a_value = flown
            notes.append(Note("thrust curve", "a is not determined: the curve is taken as the "
                              f"flown THR_MDL_FAC ({a_value:g})"))
            exported.append(Exported("a", a_value, "", "THR_MDL_FAC", "n/a"))
        else:
            a_value = 0.0
            facs = _fitted_facs(model)
            why = ("no fitted flight carries THR_MDL_FAC" if not facs else
                   f"the fitted flights' THR_MDL_FAC disagree ({', '.join(f'{v:g}' for v in facs)}"
                   f"; by more than {FLOWN_FAC_SPREAD:g})")
            notes.append(Note("thrust curve", f"a is not determined and {why}: taken as 0"))
            exported.append(Exported("a", a_value, "", "assumed", "n/a"))
    else:
        used.append("a")
        exported.append(Exported("a", a_value, "", "a", grade_of("a")))

    for name in dict.fromkeys(used):
        if co[name].grade == "C":
            notes.append(Note("grade C", f"{name} is graded C: it is exported, but the model "
                              "holds it with little confidence"))
    geometry = model.geometry
    if geometry.get("source") == "log_parameters":
        notes.append(Note("geometry", "the rotor positions come from the log's parameters: "
                          "nobody vouched for them"))

    rotors = tuple((float(r["x"]), float(r["y"]), int(r["spin"])) for r in geometry["rotors"])
    phys = Physical(m, t_max, rotors, (inertia[0], inertia[1], inertia[2]), kappa, lag,
                    (damping[0], damping[1], damping[2]), drag["mcoef"], drag["mu_z"],
                    (drag["bcoef_x"], drag["bcoef_y"]), a_value, flown, (moment[0], moment[1]),
                    lag_up, lag_down, (moment_cross[0], moment_cross[1]), yaw_inertia,
                    tau_d_s, tau_m_s)
    return phys, exported, notes


def speed_stability_dropped(model: ModelFile, what: str) -> Note:
    """The note of a target that cannot hold the speed stability: `what` says why."""
    co = model.coefficients
    shown = [f"{key} {co[key].value:.3g} rad/s^2 per m/s" for key in ("speed_x", "speed_y")
             if key in co and co[key].value]
    return Note("speed stability", f"{what}: {', '.join(shown)} not written" if shown
                else f"{what}; the model determines none")
