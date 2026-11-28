"""The model command's engine: the vehicle model fitted to several logs together, as a model
file (docs/design/2026-11-22-vehicle-model-multicopter.md, "The model file" and "Model and fit",
"Several flights").

Each log is loaded with the drag and model analyzers' topics, the drag job runs on it, and its
model samples are collected: with the drag fit's wind (its measures drag.wind_north_ms and
drag.wind_east_ms) for the body z air velocity when the drag job graded the flight A or B, else
the ground velocity, as `analyze` does (a drag job that fails leaves the drag not determined,
with its error, as `analyze` isolates a failing analyzer). All flights are then fitted together
at fit.py's
defaults (all the samples, at the full fit rate: unlike `analyze`, no time budget), graded, and
every coefficient is filled in: the fit's, the thrust in newtons and the inertia (one mass for
all the logs, the vehicle file's or --mass-kg), the vehicle file's torque per thrust, and the
drag job's ballistic and momentum coefficients from the best flight graded A or B (otherwise not
determined, with the drag job's reason).

With two or more logs each log is also fitted alone, before the joint fit (so a log the fit
cannot use, every stretch shorter than the fit needs, say, is named); every shared coefficient
graded A, B or C in both fits whose single-log interval does not overlap the joint one is a
warning naming the log (the delay and the lag apart only when both fits split them). Logs
flying different THR_MDL_FAC warn too: a thrust curve that is held is held at the first log's.
When some of the logs have no rate setpoints (so no axis has instruments), the bias note names
them. Paths in the model file (the flights' logs, the notes) are POSIX paths.

Hold-out (validation's data): `holdout_every` leaves every Nth block of 20 s of each fitted
log's in-air time out of the fit (samples.holdout_spans), and `holdout_logs` leave whole logs
out: such a log is loaded and checked like the others (a multicopter, one vehicle's rotors) but
takes no part in the fits, the coefficients or the excitation. The model file records the spans
(`holdout_s`; a held-out log's are all its in-air spans, with no trim or v_ref, and `fitted`
false). A log too short for one span at `holdout_every` warns: nothing of it is held out. The
fit also leaves out HOLDOUT_GUARD_S either side of each span (a slower topic is interpolated
onto the samples); the file records the spans alone. The drag job still runs on every whole
log. Two logs of one SHA-256 (a log under two names) are refused.

A log that cannot be used (missing, unreadable, not a multicopter, not applicable for the model)
raises ModelBuildError naming the log and the reason.
"""

from __future__ import annotations

import dataclasses
import datetime as _dt
import math
import os
from collections.abc import Callable, Sequence
from pathlib import Path

import numpy as np

from spectra_flight import __version__

from ... import pipeline
from ... import segments as segments_module
from ... import vehicle as vehicle_module
from ...model_file import Coefficient, ModelFile, file_sha256
from ...rotors import GeometryError, RotorGeometry, rotor_geometry
from ...vehicle_file import VehicleData
from .. import drag as drag_job
from .. import required_topics
from ..base import NotApplicable
from ..drag.grade import LETTERS as DRAG_LETTERS
from . import ANALYZER as MODEL_ANALYZER
from . import UNITS, coefficient_block, identified_inertia, measured_inertia
from . import fixed_wing as fw_model
from .fit import KEYS, NO_SETPOINTS, ModelFit, fit_model
from .grade import CoefficientGrade, excitation, grade_fit
from .samples import HOLDOUT_GUARD_S, ModelSamples, holdout_spans, model_samples, without

# The spec's non-goals: what the reduced-form model leaves in its residual.
NOT_MODELLED = (
    "rotor inertia",
    "asymmetric motor response",
    "inflow",
    "ground effect",
    "gyroscopic terms",
    "products of inertia",
    "battery model",
    "rotor aerodynamics beyond the reduced form",
)
DRAG_USED = ("A", "B")  # the drag job's grades whose coefficients and wind the model takes
# model file name, the drag measure, its unit, the drag finding that says why it is missing
DRAG_COEFFICIENTS = (
    ("bcoef_x", "drag.bcoef_x", "kg/m^2", "drag.body.x"),
    ("bcoef_y", "drag.bcoef_y", "kg/m^2", "drag.body.y"),
    ("mcoef", "drag.mcoef", "1/s", "drag.momentum"),
)
POSITION_TOLERANCE_M = 1e-3  # rotor positions further apart between logs warn
SIGNIFICANT = 6  # significant figures of the numbers in the model file (far below the intervals)
_GRADED = ("A", "B", "C")
# The model file's coefficients after the fit's: the fit's KEYS, then these, in this order.
_ORDER = ("thrust_per_kg", "thrust_max", *(k for k in KEYS if k != "thrust_per_kg"), "mass",
          "inertia_xx", "inertia_yy", "inertia_zz", "torque_to_thrust")

# Stages and the share of the progress each ends at.
_LOAD_END = 0.5
_FIT_END = 0.75


class ModelBuildError(ValueError):
    """A log, or the logs together, that cannot give a model; the message names the log and the
    reason."""


@dataclasses.dataclass(frozen=True)
class _Drag:
    letter: str  # the drag job's grade: A, B, C or none
    measures: dict[str, float]
    reasons: dict[str, str]  # drag finding id -> its detail


@dataclasses.dataclass(frozen=True, eq=False)
class _Flight:
    path: Path
    sha256: str
    duration_s: float
    geometry: RotorGeometry
    samples: ModelSamples
    drag: _Drag
    airframe: str
    thr_mdl_fac_logged: bool  # the log has THR_MDL_FAC (else the samples took 0)
    in_air: list[tuple[float, float]]  # the flight segmentation's in-air spans


def _named(path: Path, text: str) -> str:
    return text if str(path) in text else f"{path}: {text}"


def _noted(path: Path, text: str) -> str:
    """_named for the model file's notes: the path as written in flights[].log (POSIX)."""
    return text if path.as_posix() in text else f"{path.as_posix()}: {text}"


def _drag(ctx) -> _Drag:
    """The drag job on one log: its grade, measures and the details of its findings. A drag job
    that fails is no drag, with its error, not the end of the model (`analyze` isolates a
    failing analyzer too)."""
    try:
        out = drag_job.run(ctx)
    except NotApplicable as error:
        return _Drag("none", {}, {"drag.not_measured": f"the drag job does not apply: {error}"})
    except Exception as error:  # a bug in the drag job: say so, build the rest
        return _Drag("none", {}, {
            "drag.not_measured": f"the drag job failed: {type(error).__name__}: {error}"})
    score = out.measures.get("drag.grade")
    letter = DRAG_LETTERS[int(score)] if score is not None and 0 <= score < len(
        DRAG_LETTERS) else "none"
    return _Drag(letter, dict(out.measures), {f.id: f.detail for f in out.findings})


def _wind(d: _Drag) -> tuple[float, float] | None:
    north, east = d.measures.get("drag.wind_north_ms"), d.measures.get("drag.wind_east_ms")
    if d.letter not in DRAG_USED or north is None or east is None:
        return None
    return float(north), float(east)


def _load(
    path: Path, topics: set[str], data: VehicleData | None,
    *, preloaded: tuple[str, object, object] | None = None,
) -> _Flight:
    """One log, ready for the fit. Raises ModelBuildError naming the log."""
    if preloaded is not None:
        digest, log, ctx = preloaded
    else:
        try:
            digest = file_sha256(path)
        except OSError as error:
            raise ModelBuildError(
                f"{path}: cannot read the log: {error.strerror or error}"
            ) from error
        try:
            log = pipeline.load_ulog(path, topics)
        except (OSError, ValueError) as error:
            raise ModelBuildError(_named(path, f"cannot read the log: {error}")) from error
        ctx = pipeline.build_context(log, data)
    kind = ctx.vehicle.vehicle_class
    if kind != "multicopter":
        raise ModelBuildError(f"{path}: not a multicopter (the log says {kind}); the vehicle "
                              "model is for multicopters")
    try:
        geometry = rotor_geometry(log.params, data)
    except GeometryError as error:
        raise ModelBuildError(f"{path}: not usable for the model: {error}") from error
    drag = _drag(ctx)
    try:
        samples = model_samples(ctx, _wind(drag))
    except NotApplicable as error:
        raise ModelBuildError(f"{path}: not usable for the model: {error}") from error
    airframe = ctx.vehicle.sys_name or ""
    if ctx.vehicle.airframe_id is not None:
        airframe = f"airframe {ctx.vehicle.airframe_id}"
    return _Flight(path, digest, float(log.duration_s), geometry, samples, drag, airframe,
                   "THR_MDL_FAC" in log.params,
                   [(float(s.t0), float(s.t1)) for s in ctx.segments.in_air])


def _fit(flights: Sequence[_Flight], who: str) -> ModelFit:
    try:
        return fit_model([(f.samples, f.geometry) for f in flights])
    except ValueError as error:
        raise ModelBuildError(f"{who}: the model could not be fitted: {error}") from error


def _without_setpoints(fit: ModelFit, flights: Sequence[_Flight]) -> ModelFit:
    """The fit with its NO_SETPOINTS notes naming the logs that have no rate setpoints, when
    there are several logs (one such log leaves every axis to least squares)."""
    missing = [f.path.as_posix() for f in flights if f.samples.dynamic and f.samples.w_sp is None]
    if len(flights) < 2 or not missing:
        return fit
    said = (f"{NO_SETPOINTS} ({', '.join(missing)} {'logs' if len(missing) == 1 else 'log'} no "
            "vehicle_rates_setpoint)")
    return dataclasses.replace(
        fit, notes={k: v.replace(NO_SETPOINTS, said) for k, v in fit.notes.items()},
        method={k: v.replace(NO_SETPOINTS, said) for k, v in fit.method.items()})


# --- the coefficients ------------------------------------------------------------------------


def _from_block(name: str, entry: dict, fit: ModelFit, a_logged: bool = True) -> Coefficient:
    """A model-file coefficient from the results block's entry (coefficient_block): a value
    held at the autopilot's (a: THR_MDL_FAC, when the first log has it: `a_logged`) or a
    default (c: 0, or a: 0 without THR_MDL_FAC in the log) says so in its source."""
    source, value, note = entry["source"], entry["value"], entry["note"] or ""
    grade = entry["grade"] if entry["grade"] is not None else "n/a"
    if source == "held":
        source = "log_parameter" if name == "a" and a_logged else "default"
        if value is None:
            source = "not_determined"
    if source == "not_determined":
        value, grade = None, "none"
        note = note or fit.held.get(name, "") or "not determined"
    interval = entry["interval"]
    return Coefficient(value, entry["unit"], grade, source,
                       None if interval is None else (interval[0], interval[1]), note)


def _mass(data: VehicleData | None) -> Coefficient:
    if data is None or data.mass_kg is None:
        return Coefficient(None, "kg", "none", "not_determined", None,
                           "needs the vehicle's mass (mass_kg in the vehicle file, or --mass-kg)")
    if data.mass_source == "override":
        return Coefficient(data.mass_kg, "kg", "n/a", "override", None, "from --mass-kg")
    where = f" ({data.source})" if data.source else ""
    return Coefficient(data.mass_kg, "kg", "n/a", "vehicle_file", None,
                       f"from the vehicle file{where}")


def _kappa(data: VehicleData | None) -> Coefficient:
    kappa = data.torque_to_thrust_m if data is not None else None
    if kappa is None:
        return Coefficient(None, "m", "none", "not_determined", None,
                           "needs torque_to_thrust_m in the vehicle file (from a thrust stand)")
    return Coefficient(kappa, "m", "n/a", "measured", None,
                       "the vehicle file's torque_to_thrust_m")


def _drag_reason(flight: _Flight, finding: str) -> str:
    """Why the drag job of this flight gives no value for the coefficient `finding` reports."""
    d = flight.drag
    if d.letter in DRAG_USED:  # graded, but this coefficient not resolved: its finding says why
        return d.reasons.get(finding) or f"the drag fit, grade {d.letter}, did not give it"
    if d.letter != "none":
        return f"the drag fit is grade {d.letter} ({' or '.join(DRAG_USED)} needed)"
    return d.reasons.get("drag.not_measured", "the drag job gave no grade")


def _drag_coefficients(flights: Sequence[_Flight]) -> dict[str, Coefficient]:
    """bcoef_x, bcoef_y and mcoef from the best flight the drag job graded A or B (the first of
    the best); otherwise not determined with the drag job's reason for each log."""
    used = [f for f in flights if f.drag.letter in DRAG_USED]
    best = max(used, key=lambda f: DRAG_LETTERS.index(f.drag.letter), default=None)
    out: dict[str, Coefficient] = {}
    for name, measure, unit, finding in DRAG_COEFFICIENTS:
        value = None if best is None else best.drag.measures.get(measure)
        if value is not None and math.isfinite(value):
            out[name] = Coefficient(float(value), unit, best.drag.letter, "identified", None,
                                    f"from the drag fit of {best.path.as_posix()}, grade "
                                    f"{best.drag.letter}")
            continue
        if best is not None:
            note = _noted(best.path, _drag_reason(best, finding))
        elif len(flights) == 1:
            note = _drag_reason(flights[0], finding)
        else:  # each log's reason, and what to fly once
            fly = f" {drag_job.WHAT_TO_FLY}"
            reasons = [_drag_reason(f, finding) for f in flights]
            note = "; ".join(_noted(f.path, r.removesuffix(fly).rstrip("."))
                             for f, r in zip(flights, reasons, strict=True))
            note += "." + (fly if any(r.endswith(fly) for r in reasons) else "")
        out[name] = Coefficient(None, unit, "none", "not_determined", None, note)
    return out


def _coefficients(fit: ModelFit, grades: dict[str, CoefficientGrade], data: VehicleData | None,
                  geometry: RotorGeometry, flights: Sequence[_Flight]) -> dict[str, Coefficient]:
    mass = data.mass_kg if data is not None else None
    kappa = data.torque_to_thrust_m if data is not None else None
    identified = identified_inertia(fit, grades, mass, geometry, kappa)
    block = coefficient_block(data, fit, grades, identified, measured_inertia(data))
    a_logged = flights[0].thr_mdl_fac_logged
    found = {name: _from_block(name, entry, fit, a_logged) for name, entry in block.items()}
    found["mass"] = _mass(data)
    found["torque_to_thrust"] = _kappa(data)
    ordered = {name: found[name] for name in _ORDER}
    ordered.update({k: v for k, v in found.items() if k not in ordered})
    ordered.update(_drag_coefficients(flights))
    return {name: _rounded(c) for name, c in ordered.items()}


# --- the flights and the geometry ------------------------------------------------------------


def _number(value: float | None) -> float | None:
    """A finite value to SIGNIFICANT significant figures (None for none)."""
    if value is None or not math.isfinite(value):
        return None
    return float(f"{float(value):.{SIGNIFICANT}g}")


def _rounded(c: Coefficient) -> Coefficient:
    interval = None if c.interval is None else (_number(c.interval[0]), _number(c.interval[1]))
    return dataclasses.replace(c, value=_number(c.value), interval=interval)


def _flights(entries: Sequence[tuple[_Flight, bool, list[tuple[float, float]]]], fit: ModelFit,
             data: VehicleData | None) -> list[dict]:
    """The model file's flights, one per (flight, held out, spans left out of the fit). The
    fitted ones, in order, take the fit's trims and v_ref; a held-out log has none."""
    mass = data.mass_kg if data is not None else None
    fitted = iter(zip(fit.trims, fit.v_ref, strict=True))
    out = []
    for f, held, spans in entries:
        if held:
            trims, v_ref = None, None
        else:
            trim, v_ref = next(fitted)
            trims = [_number(v) for v in np.asarray(trim, dtype=np.float64)]
            trims = None if all(v is None for v in trims) else trims
        out.append({
            "log": f.path.as_posix(),
            "sha256": f.sha256,
            "duration_s": _number(f.duration_s),
            "mass_kg": mass,
            "mass_source": None if mass is None else (data.mass_source or "file"),
            "trim_rad_s2": trims,
            "v_ref": _number(v_ref),
            "w_z_source": f.samples.w_z_source,
            "thr_mdl_fac": _number(f.samples.thr_mdl_fac),
            "holdout_s": spans,
            "fitted": not held,
        })
    return out


def _geometry(g: RotorGeometry) -> dict:
    return {
        "source": g.source,
        "rotor_count": g.count,
        "rotors": [{"x": _number(x), "y": _number(y), "spin": int(s)}
                   for x, y, s in zip(g.x, g.y, g.spin, strict=True)],
    }


def _same_rotors(flights: Sequence[_Flight]) -> list[str]:
    """Raises ModelBuildError for a log whose rotor count or spins differ from the first log's
    (one model is one vehicle); warnings for rotor positions that differ."""
    first = flights[0]
    warnings = []
    for f in flights[1:]:
        if f.geometry.count != first.geometry.count or not np.array_equal(
                f.geometry.spin, first.geometry.spin):
            raise ModelBuildError(
                f"{f.path}: its rotors ({f.geometry.count}, spins "
                f"{[int(s) for s in f.geometry.spin]}) are not those of {first.path} "
                f"({first.geometry.count}, spins {[int(s) for s in first.geometry.spin]}): "
                "one model is one vehicle")
        apart = max(float(np.max(np.abs(f.geometry.x - first.geometry.x))),
                    float(np.max(np.abs(f.geometry.y - first.geometry.y))))
        if apart > POSITION_TOLERANCE_M:
            warnings.append(f"{f.path}: its rotor positions (CA_ROTORn_PX/PY) differ from "
                            f"{first.path}'s by up to {apart * 1000:.0f} mm; the fit uses each "
                            "log's own, the model file the first log's")
    return warnings


def _same_thr_mdl_fac(flights: Sequence[_Flight]) -> list[str]:
    """A warning when the logs fly different THR_MDL_FAC: a thrust curve the flights cannot fix
    is held at the first log's."""
    values = [f.samples.thr_mdl_fac for f in flights]
    if all(v == values[0] for v in values):
        return []
    flown = ", ".join(f"{f.path}: {v:g}" for f, v in zip(flights, values, strict=True))
    return [f"the logs fly different THR_MDL_FAC ({flown}); where the thrust curve's a is held "
            f"(not determined), it is held at the first log's, {values[0]:g}"]


# --- each log alone against the joint fit ----------------------------------------------------


def _compared(joint: ModelFit, alone: ModelFit) -> tuple[str, ...]:
    keys = [k for k in KEYS if k not in ("tau_d", "tau_m")]
    if joint.lag_split and alone.lag_split:
        keys += ["tau_d", "tau_m"]
    return tuple(k for k in KEYS if k in keys)


def _fmt(value: float) -> str:
    return f"{value:.4g}"


def disagreements(path: Path, joint: ModelFit, joint_grades: dict[str, CoefficientGrade],
                  alone: ModelFit, alone_grades: dict[str, CoefficientGrade]) -> list[str]:
    """A warning for each shared coefficient graded A, B or C in both fits whose interval from
    this log alone does not overlap the joint one."""
    warnings = []
    for key in _compared(joint, alone):
        if key in joint.held or key in alone.held:
            continue
        if joint_grades[key].grade not in _GRADED or alone_grades[key].grade not in _GRADED:
            continue
        lo, hi = joint.intervals[key]
        lo_1, hi_1 = alone.intervals[key]
        if not all(math.isfinite(v) for v in (lo, hi, lo_1, hi_1)):
            continue
        if hi_1 < lo or lo_1 > hi:
            unit = f" {UNITS[key]}" if UNITS[key] else ""
            warnings.append(
                f"{path}: its own fit disagrees with the joint one on {key}: "
                f"{_fmt(alone.values[key])}{unit} (90 %: {_fmt(lo_1)} to {_fmt(hi_1)}) alone, "
                f"{_fmt(joint.values[key])}{unit} (90 %: {_fmt(lo)} to {_fmt(hi)}) jointly; "
                "is it the same vehicle, mass and set-up?")
    return warnings


# --- the model -------------------------------------------------------------------------------


def same_file(a: Path, b: Path) -> bool:
    """a and b name one file (also through another spelling, or a link to it)."""
    try:
        if a.exists() and b.exists() and os.path.samefile(a, b):
            return True
    except OSError:
        pass
    return os.path.normcase(a.resolve()) == os.path.normcase(b.resolve())


@dataclasses.dataclass(frozen=True, eq=False)
class _FWFlight:
    path: Path
    sha256: str
    duration_s: float
    samples: fw_model.FWModelSamples
    drag_measures: dict[str, float]
    drag_grade: str
    drag_reason: str
    airframe: str
    geometry: dict
    in_air: list[tuple[float, float]]


def _load_fw(path: Path, digest: str, log, ctx) -> _FWFlight:
    try:
        samples = fw_model.fw_model_samples(ctx)
    except NotApplicable as error:
        raise ModelBuildError(f"{path}: not usable for the fixed-wing model: {error}") from error
    drag_m, drag_g, drag_r = fw_model._drag_from_ctx(ctx)
    airframe = ctx.vehicle.sys_name or ""
    if ctx.vehicle.airframe_id is not None:
        airframe = f"airframe {ctx.vehicle.airframe_id}"
    return _FWFlight(
        path=path, sha256=digest, duration_s=float(log.duration_s), samples=samples,
        drag_measures=drag_m, drag_grade=drag_g, drag_reason=drag_r, airframe=airframe,
        geometry=fw_model.fw_geometry_dict(log.params, ctx.vehicle_data),
        in_air=[(float(s.t0), float(s.t1)) for s in ctx.segments.in_air],
    )


def _fw_disagreements(
    path: Path,
    joint: fw_model.FWModelFit,
    joint_grades: dict[str, fw_model.FWGrade],
    alone: fw_model.FWModelFit,
    alone_grades: dict[str, fw_model.FWGrade],
) -> list[str]:
    warnings: list[str] = []
    for axis in ("roll", "pitch", "yaw"):
        aj, aa = joint.axes[axis], alone.axes[axis]
        terms = [(aj.ctrl_key, aj.ctrl_val, aj.ctrl_ci, aa.ctrl_val, aa.ctrl_ci),
                 (aj.damp_key, aj.damp_val, aj.damp_ci, aa.damp_val, aa.damp_ci)]
        if aj.alpha_key and aj.alpha_used and aa.alpha_used:
            terms.append((aj.alpha_key, aj.alpha_val, aj.alpha_ci, aa.alpha_val, aa.alpha_ci))
        for key, vj, cij, va, cia in terms:
            if joint_grades[key].grade not in _GRADED or alone_grades[key].grade not in _GRADED:
                continue
            if cij is None or cia is None or vj is None or va is None:
                continue
            if cia[1] < cij[0] or cia[0] > cij[1]:
                unit = f" {fw_model.FW_UNITS[key]}" if fw_model.FW_UNITS[key] else ""
                warnings.append(
                    f"{path}: its own fit disagrees with the joint one on {key}: "
                    f"{_fmt(va)}{unit} (90 %: {_fmt(cia[0])} to {_fmt(cia[1])}) alone, "
                    f"{_fmt(vj)}{unit} (90 %: {_fmt(cij[0])} to {_fmt(cij[1])}) jointly; "
                    "is it the same aircraft, mass and set-up?"
                )
    return warnings


def _build_fw_model(
    first_flight: _FWFlight,
    rest: Sequence[Path],
    held_flag: Sequence[bool],
    topics: set[str],
    vehicle_data: VehicleData | None,
    holdout_every: int | None,
    report: Callable[[str, float], None],
) -> tuple[ModelFile, list[str]]:
    total_logs = 1 + len(rest)
    loaded: list[_FWFlight] = [first_flight]
    for i, path in enumerate(rest, start=1):
        report(f"loading {path.name}", _LOAD_END * i / total_logs)
        try:
            digest = file_sha256(path)
        except OSError as error:
            raise ModelBuildError(
                f"{path}: cannot read the log: {error.strerror or error}"
            ) from error
        twin = next((f for f in loaded if f.sha256 == digest), None)
        if twin is not None:
            raise ModelBuildError(f"{twin.path} and {path} are the same log (one SHA-256): "
                                  "give it once")
        try:
            log = pipeline.load_ulog(path, topics)
        except (OSError, ValueError) as error:
            raise ModelBuildError(_named(path, f"cannot read the log: {error}")) from error
        ctx = pipeline.build_context(log, vehicle_data)
        kind = ctx.vehicle.vehicle_class
        if kind != "fixed_wing":
            raise ModelBuildError(
                f"{path}: vehicle class is {kind}, expected fixed_wing (cannot mix vehicle "
                "classes in one model)"
            )
        loaded.append(_load_fw(path, digest, log, ctx))

    fitted_logs = [f for f, held in zip(loaded, held_flag, strict=True) if not held]
    spans_of = {id(f): holdout_spans(f.in_air, holdout_every) if holdout_every else []
                for f in fitted_logs}
    warnings = [f"{f.path}: too short for --holdout-every {holdout_every}: nothing is held out"
                for f in fitted_logs if holdout_every and not spans_of[id(f)]]

    flights: list[_FWFlight] = []
    for f in fitted_logs:
        widened = [(t0 - HOLDOUT_GUARD_S, t1 + HOLDOUT_GUARD_S) for t0, t1 in spans_of[id(f)]]
        kept = fw_model.without_fw(f.samples, widened)
        if len(kept.t) == 0:
            raise ModelBuildError(f"{f.path}: nothing is left of it to fit after the hold-out")
        flights.append(dataclasses.replace(f, samples=kept))

    alone: list[fw_model.FWModelFit] = []
    if len(flights) > 1:
        for i, f in enumerate(flights):
            report(f"fitting {f.path.name} alone",
                   _LOAD_END + (_FIT_END - _LOAD_END) * i / len(flights))
            try:
                alone.append(fw_model.fit_fw_model([f.samples], vehicle_data))
            except ValueError as error:
                raise ModelBuildError(
                    f"{f.path}: the fixed-wing model could not be fitted: {error}"
                ) from error

    report(f"fitting {flights[0].path.name}" if len(flights) == 1 else
           f"fitting the {len(flights)} logs together", _FIT_END)
    try:
        fit = fw_model.fit_fw_model([f.samples for f in flights], vehicle_data)
    except ValueError as error:
        who = str(flights[0].path) if len(flights) == 1 else "the logs together"
        raise ModelBuildError(
            f"{who}: the fixed-wing model could not be fitted: {error}"
        ) from error
    grades = fw_model.grade_fw_fit(fit)

    for f, own in zip(flights if alone else (), alone, strict=True):
        warnings += _fw_disagreements(f.path, fit, grades, own, fw_model.grade_fw_fit(own))

    # Best-graded glide polar from fitted logs only (never held-out logs)
    grade_rank = {"none": 0, "C": 1, "B": 2, "A": 3}
    best_drag = max(flights, key=lambda f: grade_rank.get(f.drag_grade, 0))
    co_raw = fw_model.fw_coefficients(
        fit, grades, vehicle_data, best_drag.drag_measures, best_drag.drag_grade,
        best_drag.drag_reason,
    )
    co = {k: _rounded(v) for k, v in co_raw.items()}

    # Flight entries
    mass = vehicle_data.mass_kg if vehicle_data is not None else None
    mass_src = None if mass is None else (vehicle_data.mass_source or "file")
    fitted_iter = iter(zip(fit.trims_rad_s2, fit.v_refs, strict=True))
    flight_entries: list[dict] = []
    for f, held in zip(loaded, held_flag, strict=True):
        spans = list(f.in_air) if held else spans_of[id(f)]
        if held:
            trims, v_ref = None, None
        else:
            tr, vr = next(fitted_iter)
            trims = [_number(v) for v in tr]
            trims = None if all(v is None for v in trims) else trims
            v_ref = _number(vr)
        flight_entries.append({
            "log": f.path.as_posix(),
            "sha256": f.sha256,
            "duration_s": _number(f.duration_s),
            "mass_kg": mass,
            "mass_source": mass_src,
            "trim_rad_s2": trims,
            "v_ref": v_ref,
            "w_z_source": f.samples.rho_source,
            "thr_mdl_fac": None,
            "holdout_s": spans,
            "fitted": not held,
        })

    glide_s = best_drag.drag_measures.get("drag.fw.glide_s")
    exc = fw_model.fw_excitation(fit, glide_s)
    name = (vehicle_data.vehicle if vehicle_data is not None and vehicle_data.vehicle
            else (flights[0].airframe or flights[0].path.stem))
    model = ModelFile(
        vehicle=name,
        type="fixed_wing",
        engine_version=__version__,
        created=_dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        flights=flight_entries,
        geometry=flights[0].geometry,
        coefficients=co,
        not_modelled=list(fw_model.FW_NOT_MODELLED),
        excitation={k: _number(v) for k, v in exc.items()},
    )
    report("done", 1.0)
    return model, warnings


def build_model(paths: Sequence[Path], vehicle_data: VehicleData | None,
                progress: Callable[[str, float], None] | None = None, *,
                holdout_every: int | None = None, holdout_logs: Sequence[Path] = ()
                ) -> tuple[ModelFile, list[str]]:
    """The model fitted to all the logs together, and its warnings. Supports both multicopter
    and fixed-wing logs (all logs in one call must share the same vehicle class). One mass
    applies to all of them (`vehicle_data`'s). `holdout_every` (at least 2) leaves every Nth
    block of each fitted log's in-air time out of the fit; `holdout_logs` leave whole logs out
    (one also among `paths` is held out; one that is not is added after them). Raises
    ModelBuildError naming a log that cannot be used, or both paths of one log (one SHA-256)
    given twice."""

    def report(stage: str, fraction: float) -> None:
        if progress is not None:
            progress(stage, fraction)

    paths = [Path(p) for p in paths]
    held_paths = [Path(p) for p in holdout_logs]
    if not paths and not held_paths:
        raise ModelBuildError("no logs to fit")
    if holdout_every is not None and holdout_every < 2:
        raise ModelBuildError(f"hold out every {holdout_every}th block: needs at least 2")
    held_among = [any(same_file(p, h) for h in held_paths) for p in paths]
    added = [h for i, h in enumerate(held_paths)
             if not any(same_file(h, p) for p in [*paths, *held_paths[:i]])]
    if all(held_among):
        raise ModelBuildError("no log is left to fit: every log is held out")
    topics = required_topics([*drag_job.ANALYZERS, MODEL_ANALYZER, fw_model.ANALYZER])
    topics |= vehicle_module.REQUIRED_TOPICS | segments_module.REQUIRED_TOPICS

    everything = [*paths, *added]
    held_flag = [*held_among, *[True] * len(added)]

    # Peek at the first log to dispatch fixed-wing vs multicopter cleanly
    first_path = everything[0]
    report(f"loading {first_path.name}", 0.0)
    try:
        first_digest = file_sha256(first_path)
    except OSError as error:
        raise ModelBuildError(
            f"{first_path}: cannot read the log: {error.strerror or error}"
        ) from error
    try:
        first_log = pipeline.load_ulog(first_path, topics)
    except (OSError, ValueError) as error:
        raise ModelBuildError(_named(first_path, f"cannot read the log: {error}")) from error
    first_ctx = pipeline.build_context(first_log, vehicle_data)
    if first_ctx.vehicle.vehicle_class == "fixed_wing":
        first_fw = _load_fw(first_path, first_digest, first_log, first_ctx)
        return _build_fw_model(
            first_fw, everything[1:], held_flag, topics, vehicle_data, holdout_every, report
        )

    loaded: list[_Flight] = [_load(
        first_path, topics, vehicle_data, preloaded=(first_digest, first_log, first_ctx),
    )]
    for i, path in enumerate(everything[1:], start=1):
        report(f"loading {path.name}", _LOAD_END * i / len(everything))
        flight = _load(path, topics, vehicle_data)
        twin = next((f for f in loaded if f.sha256 == flight.sha256), None)
        if twin is not None:  # under two names, a fitted log could be listed as held out too
            raise ModelBuildError(f"{twin.path} and {path} are the same log (one SHA-256): "
                                  "give it once")
        loaded.append(flight)
    # the held-out logs are checked against the fitted logs' rotors (those come first)
    fitted_logs = [f for f, held in zip(loaded, held_flag, strict=True) if not held]
    held_logs = [f for f, held in zip(loaded, held_flag, strict=True) if held]
    warnings = _same_rotors([*fitted_logs, *held_logs])
    warnings += _same_thr_mdl_fac(fitted_logs)

    # what each fitted log is fitted on: its samples less the hold-out spans
    spans_of = {id(f): holdout_spans(f.in_air, holdout_every) if holdout_every else []
                for f in fitted_logs}
    warnings += [f"{f.path}: too short for --holdout-every {holdout_every}: nothing is held out"
                 for f in fitted_logs if holdout_every and not spans_of[id(f)]]
    flights = []
    for f in fitted_logs:
        # the fit leaves out the spans widened by the guard: a kept sample beside a span is not
        # interpolated from a held-out source sample of a slower topic
        widened = [(t0 - HOLDOUT_GUARD_S, t1 + HOLDOUT_GUARD_S) for t0, t1 in spans_of[id(f)]]
        kept = without(f.samples, widened)
        if len(kept.t) == 0:
            raise ModelBuildError(f"{f.path}: nothing is left of it to fit after the hold-out")
        flights.append(dataclasses.replace(f, samples=kept))
    paths = [f.path for f in flights]

    # Each log alone first (with two or more): a flight the fit cannot use fails here, named,
    # rather than inside the joint fit.
    alone: list[ModelFit] = []
    if len(flights) > 1:
        for i, f in enumerate(flights):
            report(f"fitting {f.path.name} alone",
                   _LOAD_END + (_FIT_END - _LOAD_END) * i / len(flights))
            alone.append(_fit([f], str(f.path)))
    report(f"fitting {paths[0].name}" if len(paths) == 1 else
           f"fitting the {len(paths)} logs together", _FIT_END)
    fit = _fit(flights, str(paths[0]) if len(paths) == 1 else "the logs together")
    fit = _without_setpoints(fit, flights)
    grades = grade_fit(fit)
    geometry = flights[0].geometry
    for f, own in zip(flights if alone else (), alone, strict=True):
        warnings += disagreements(f.path, fit, grades, own, grade_fit(own))

    exc = excitation(fit, [(f.samples, f.geometry) for f in flights])
    data = vehicle_data
    name = data.vehicle if data is not None and data.vehicle else (
        flights[0].airframe or flights[0].path.stem)
    model = ModelFile(
        vehicle=name,
        type="multicopter",
        engine_version=__version__,
        created=_dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        flights=_flights([(f, held, list(f.in_air) if held else spans_of[id(f)])
                          for f, held in zip(loaded, held_flag, strict=True)], fit, data),
        geometry=_geometry(geometry),
        coefficients=_coefficients(fit, grades, data, geometry, flights),
        not_modelled=list(NOT_MODELLED),
        excitation={k: _number(v) for k, v in exc.items()},
    )
    report("done", 1.0)
    return model, warnings
