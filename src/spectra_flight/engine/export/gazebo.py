"""The Gazebo exporter (docs/design/2026-11-25-validation-export-multicopter.md, "Export",
"Gazebo"): a model file as a self-contained Gazebo (gz-garden) model, `model/<name>/model.sdf`
and `model.config`, with the `vehicle.params` PX4 v1.15.4 flies it with on airframe 4001 and a
`README.md` on how to start it.

Gazebo's `MulticopterMotorModel` works on rotor speed: thrust `motorConstant * w^2`, the speed
a first-order lag of the command (`SIM_GZ_EC_MINn` to `SIM_GZ_EC_MAXn`, here 0 to
MAX_ROT_VELOCITY, so the thrust is the square of the command). Any rotor count up to PX4's
eight ESC outputs, in the model's own order: rotor i is the link `rotor_i`, `motorNumber` i,
`SIM_GZ_EC_FUNC(i+1)` and `CA_ROTORi`. PX4's body axes are forward-right-down, Gazebo's
forward-left-up: the SDF's positions are `flu(x, y)`, converted here once; the parameters stay
in PX4's axes. The rotors are links of their own; the base link carries the rest of the mass
and of the inertia, so that the whole model's are the model file's. The sensors are the x500's,
copied as they are into `gazebo_template.sdf`.
"""

from __future__ import annotations

import math
import re
from collections.abc import Sequence
from importlib import resources
from xml.sax.saxutils import escape

from ..formatting import text6
from ..model_file import ModelFile
from . import Export, Exported, ExportError, ExportOptions, Note
from .curve import flown_factor, sim_thr_mdl_fac
from .fw_physical import FWPhysical, fw_physical
from .physical import Physical, physical, speed_stability_dropped, worst_grade
from .vtol_physical import VTOLPhysical, vtol_physical

TARGET_VERSION = "PX4 v1.15.4 Gazebo (gz-garden)"
AIRFRAME = 4001  # PX4's gz_x500: a model without an airframe of its own flies on it
VTOL_AIRFRAME = 4004  # PX4's gz_standard_vtol
FW_AIRFRAME = 4008  # PX4's gz_advanced_plane
FW_MAX_DEFLECTION_RAD = 0.5  # full control surface deflection (+/-0.5 rad ~ +/-29 deg)
FW_SURFACE_MASS_KG = 0.01  # small control surface link mass (kg)
MAX_ROT_VELOCITY = 1000.0  # rad/s, the x500's; the model has no rotor speed
ROTOR_MASS_KG = 0.016  # the x500's rotor link (0.016076923 kg)
ROTOR_MASS_SHARE = 0.01  # a rotor link is at most this share of the mass
ROTOR_INERTIA_SHARE = 0.2  # the rotor links carry at most this share of an axis's inertia
ROTOR_RADIUS_M = 0.01  # a rotor link's own inertia: a solid sphere of this radius
GRAVITY = 9.80665  # m/s^2
MAX_ROTORS = 8  # SIM_GZ_EC_FUNC1 to 8: PX4 v1.15.4's Gazebo ESC outputs
CURVE_NOTED = 0.005  # the thrust curve is named under dropped above this difference
BOX_HEIGHT_M = 0.05  # the base link's box
BOX_MIN_M = 0.05  # its least length and width
SDF_VERSION = "1.9"
_SLOWDOWN = 10  # rotorVelocitySlowdownSim, the x500's: the joint shows the speed / 10
_NAME_RUN = re.compile(r"[^a-z0-9_]+")


def flu(x: float, y: float) -> tuple[float, float]:
    """A position in PX4's body axes (forward, right) in Gazebo's (forward, left)."""
    return x, -y


def _own_inertia(rotor_mass: float) -> float:
    """A rotor link's own inertia about each axis: a solid sphere of ROTOR_RADIUS_M."""
    return 0.4 * rotor_mass * ROTOR_RADIUS_M ** 2


def rotor_mass_kg(p: Physical) -> float:
    """The mass of one rotor link: the x500's, at most ROTOR_MASS_SHARE of the mass, and small
    enough that the rotors (points at their arms, plus their own small inertia) carry at most
    ROTOR_INERTIA_SHARE of each axis's inertia, so the base link's stays positive:
    min(ROTOR_MASS_KG, 0.01 m, 0.2 I_xx / sum y^2, 0.2 I_yy / sum x^2, 0.2 I_zz / sum(x^2 + y^2)),
    each sum with the N rotors' own 0.4 R^2 added (R = ROTOR_RADIUS_M; it keeps a sum of 0
    finite)."""
    n = len(p.rotors)
    own = n * _own_inertia(1.0)
    sx = sum(x * x for x, _, _ in p.rotors)
    sy = sum(y * y for _, y, _ in p.rotors)
    bounds = [ROTOR_MASS_KG, ROTOR_MASS_SHARE * p.mass_kg]
    for inertia, arms in zip(p.inertia, (sy, sx, sx + sy), strict=True):
        bounds.append(ROTOR_INERTIA_SHARE * inertia / (arms + own))
    return min(bounds)


def _check_inertia(inertia: tuple[float, ...]) -> None:
    """Gazebo loads a link only when each principal moment of its inertia is at most the sum
    of the other two, as a rigid body's is ("A link named base_link has invalid inertia"
    otherwise, and the model comes up without its sensors). The base link's is checked as it
    is written (6 significant figures). ExportError naming the moments when it is not."""
    written = [float(_fmt(i)) for i in inertia]
    names = ("ixx", "iyy", "izz")
    for k in range(3):
        a, b = ((k + 1) % 3, (k + 2) % 3) if k != 1 else (0, 2)
        if written[k] > written[a] + written[b]:
            raise ExportError(
                f"the base link's inertia is not a rigid body's, and Gazebo does not load it "
                f"(\"invalid inertia\"): {names[k]} {_fmt(written[k])} kg m^2 is more than "
                f"{names[a]} + {names[b]}, {_fmt(written[a])} + {_fmt(written[b])}; the base "
                "link's inertia is the vehicle's inertia, from the fit's eff_x, eff_y, eff_z, "
                "thrust_per_kg, mass and torque_to_thrust, after the rotor links' share is "
                "taken off, so either can be the cause")


def model_name(options: ExportOptions, model: ModelFile) -> str:
    """The exported model's name: `options.name`, else the model's vehicle name, as lower-case
    letters, digits and `_` (a run of anything else is one `_`)."""
    name = _NAME_RUN.sub("_", (options.name or model.vehicle).lower()).strip("_")
    return name or "vehicle"


def _fmt(value: float) -> str:
    """A number at 6 significant figures; never -0."""
    try:
        return text6(value)
    except ValueError:
        raise ExportError(
            f"{value} cannot be written to a Gazebo model or a parameter file: not a finite "
            "number") from None


def _sensors() -> str:
    """The <sensor> elements of gazebo_template.sdf, as they are there (base link level)."""
    text = resources.files(__package__).joinpath("gazebo_template.sdf").read_text(
        encoding="utf-8")
    lines = text.splitlines()
    first = next(i for i, line in enumerate(lines) if line.lstrip().startswith("<sensor"))
    last = max(i for i, line in enumerate(lines) if line.strip() == "</sensor>")
    return "\n".join(lines[first:last + 1])


def export(model: ModelFile, options: ExportOptions) -> Export:
    if model.type == "fixed_wing":
        return _export_fixed_wing(model, options)
    if model.type == "vtol":
        return _export_vtol(model, options)
    p, provenance, notes = physical(model, options.mass_kg)
    n = len(p.rotors)
    if n > MAX_ROTORS:
        raise ExportError(f"Gazebo in PX4 v1.15.4 has {MAX_ROTORS} ESC outputs "
                          f"(SIM_GZ_EC_FUNC1 to {MAX_ROTORS}): the model has {n} rotors")
    co = model.coefficients
    by_name = {e.name: e for e in provenance}

    def det(name: str) -> float | None:
        c = co.get(name)
        return None if c is None or c.value is None else float(c.value)

    values: list[Exported] = []

    def put(name: str, value: float, unit: str, *names: str, source: str | None = None,
            extra: Sequence[str] = ()) -> float:
        """Record a value with the provenance entries `names` it came from."""
        parts = [by_name[k] for k in names]
        tokens: list[str] = []
        for text in (*(e.source for e in parts), *extra):
            for token in text.split(", "):
                if token not in tokens:
                    tokens.append(token)
        values.append(Exported(name, value, unit, source or ", ".join(tokens),
                               worst_grade([e.grade for e in parts]) if parts else "n/a"))
        return value

    # physical()'s drag and damping notes are the SIH's view; Gazebo's are its own below
    assumed = [note for note in notes if note.what not in ("drag", "damping")]
    dropped: list[Note] = []

    # the links: the rotors as points at their arms with a small inertia of their own, the
    # base link the rest, so that the whole model's mass and inertia are the model file's
    r = rotor_mass_kg(p)
    j = _own_inertia(r)
    sx = sum(x * x for x, _, _ in p.rotors)
    sy = sum(y * y for _, y, _ in p.rotors)
    put("rotor mass", r, "kg", source="assumed")
    put("rotor inertia", j, "kg m^2", source="assumed")
    base_mass = put("base_link mass", p.mass_kg - n * r, "kg", "mass", extra=["rotor mass"])
    base_inertia = tuple(
        put(f"base_link i{axis}{axis}", p.inertia[k] - r * arms - n * j, "kg m^2",
            f"inertia_{axis}{axis}", extra=["rotor mass"])
        for k, (axis, arms) in enumerate(zip("xyz", (sy, sx, sx + sy), strict=True)))
    _check_inertia(base_inertia)
    assumed.append(Note("rotor mass", (
        f"{r:.4g} kg per rotor (the x500's {ROTOR_MASS_KG:g} kg, at most "
        f"{100 * ROTOR_MASS_SHARE:g} % of the mass and small enough that the rotors carry at "
        f"most {100 * ROTOR_INERTIA_SHARE:g} % of each axis's inertia) is taken from the base "
        "link, which keeps the rest of the mass and of the inertia: the whole model's are the "
        "model file's")))

    # the motors
    put("maxRotVelocity", MAX_ROT_VELOCITY, "rad/s", source="assumed")
    assumed.append(Note("maxRotVelocity", (
        f"the model has no rotor speed: {MAX_ROT_VELOCITY:g} rad/s taken (the x500's); "
        "motorConstant is T_max over its square, so the thrust at full command is the "
        "model's")))
    k_motor = put("motorConstant", p.t_max_n / MAX_ROT_VELOCITY ** 2, "N/(rad/s)^2", "t_max",
                  extra=["maxRotVelocity"])
    put("momentConstant", p.kappa_m, "m", "kappa")
    lag_up = (p.lag_up_s + p.tau_d_s) if p.lag_up_s is not None else p.lag_s
    lag_dn = (p.lag_down_s + p.tau_d_s) if p.lag_down_s is not None else p.lag_s
    up_src = (
        ("lag_up", "tau_d")
        if (p.lag_up_s is not None and p.tau_d_s > 0.0)
        else (("lag_up",) if p.lag_up_s is not None else ("lag",))
    )
    dn_src = (
        ("lag_down", "tau_d")
        if (p.lag_down_s is not None and p.tau_d_s > 0.0)
        else (("lag_down",) if p.lag_down_s is not None else ("lag",))
    )
    put("timeConstantUp", lag_up, "s", *up_src)
    put("timeConstantDown", lag_dn, "s", *dn_src)
    if p.mcoef is not None:
        # the rotors' summed drag at hover speed is m * mcoef per m/s
        w_hover = math.sqrt(p.mass_kg * GRAVITY / (n * k_motor))
        drag = put("rotorDragCoefficient", p.mass_kg * p.mcoef / (n * w_hover),
                   "N/((rad/s) (m/s))", "mass", "mcoef", "t_max", extra=["maxRotVelocity"])
    else:
        drag = put("rotorDragCoefficient", 0.0, "N/((rad/s) (m/s))", source="assumed")
        assumed.append(Note("drag", "mcoef not determined: rotorDragCoefficient 0 (no drag "
                            "across the rotors)"))

    # PX4's parameters, in its own axes and the model's rotor order
    params: list[Exported] = []

    def param(name: str, value: float, unit: str, *names: str, source: str | None = None,
              extra: Sequence[str] = ()) -> float:
        put(name, value, unit, *names, source=source, extra=extra)
        params.append(values[-1])
        return value

    param("CA_ROTOR_COUNT", float(n), "", source="rotor positions (geometry)")
    for i, (x, y, spin) in enumerate(p.rotors):
        param(f"CA_ROTOR{i}_PX", x, "m", source="rotor positions (geometry)")
        param(f"CA_ROTOR{i}_PY", y, "m", source="rotor positions (geometry)")
        param(f"CA_ROTOR{i}_KM", spin * p.kappa_m, "m", "kappa", extra=["spin (geometry)"])
    for c in range(1, n + 1):
        param(f"SIM_GZ_EC_FUNC{c}", float(100 + c), "", source=f"motor {c}")
        param(f"SIM_GZ_EC_MIN{c}", 0.0, "rad/s", source="the model's curve (thrust 0 at 0)")
        param(f"SIM_GZ_EC_MAX{c}", MAX_ROT_VELOCITY, "rad/s", source="maxRotVelocity")
    # A motor idling at 0 rad/s reads to PX4 v1.15.4's Gazebo bridge as an ESC not armed, and
    # PX4 disarms 0.3 s after arming with the ESC check on (the record's R-44, R-47)
    param("FD_ESCS_EN", 0.0, "", source="assumed")
    assumed.append(Note("ESC check", (
        "FD_ESCS_EN 0: with SIM_GZ_EC_MINn 0 a motor at idle turns at 0 rad/s, which PX4's "
        "Gazebo bridge reports as an ESC not armed, and PX4 would disarm right after arming; "
        "no ESC failure is detected in this simulation")))
    flown = flown_factor(p, options.thr_mdl_fac)
    fac, diff = sim_thr_mdl_fac(p.a, flown, lambda u: u ** 2)
    extra = ["--thr-mdl-fac"] if options.thr_mdl_fac is not None else (
        ["the fitted flights' thr_mdl_fac"] if p.flown_thr_mdl_fac is not None else [])
    param("THR_MDL_FAC", fac, "", "a", extra=extra)

    _dropped(p, det, diff, fac, flown, dropped)
    dropped.append(speed_stability_dropped(
        model, "the motor model has no coefficient for this moment of the air velocity"))

    name = model_name(options, model)
    sdf = _sdf(name, p, r, j, base_mass, base_inertia, k_motor, drag)
    config = _config(name, model.vehicle)
    lines = [f"# {TARGET_VERSION} parameters of {name}, exported by spectra-flight",
             f"# For model/{name} on airframe {AIRFRAME}; rotors in the model's order, in PX4's "
             "axes; see MANIFEST.md for what was assumed and dropped."]
    lines += [f"{v.name} {_fmt(v.value)}" for v in params]
    files = {
        f"model/{name}/model.sdf": sdf,
        f"model/{name}/model.config": config,
        "vehicle.params": "\n".join(lines) + "\n",
        "README.md": _readme(name, n),
    }
    return Export(TARGET_VERSION, files, values, assumed, dropped)


def _dropped(p: Physical, det, diff: float, fac: float, flown: float,
             dropped: list[Note]) -> None:
    """What the motor model cannot hold, each with the model's values."""
    tau_d = det("tau_d")
    dropped.append(Note("transport delay", (
        f"folded into the lag: timeConstantUp and timeConstantDown carry lag_total {p.lag_s:.3g} s"
        + (f" (the fit split it: tau_d {tau_d:.3g} s and the motor's own)" if tau_d is not None
           else ""))))
    if p.lag_up_s is None or p.lag_down_s is None:
        dropped.append(Note("spin-up and spin-down", (
            "the motor model has separate spin-up and spin-down times; the model has one lag: both "
            f"are {p.lag_s:.3g} s")))
    damps = [(axis, det(f"damp_{axis}"), p.damping[k]) for k, axis in enumerate("xyz")]
    shown = [f"damp_{axis} {d:.4g} 1/s ({dI:.4g} N m s/rad)" for axis, d, dI in damps
             if d is not None]
    dropped.append(Note("rotational damping", (
        f"the motor model has no rotational damping: {', '.join(shown)} not written" if shown
        else "the motor model has no rotational damping; the model determines none")))
    bcoefs = [f"{k} {v:.3g}" for k, v in zip(("bcoef_x", "bcoef_y"), p.bcoef, strict=True)
              if v is not None]
    dropped.append(Note("speed-squared drag", (
        f"the rotors' drag is linear in the velocity: {', '.join(bcoefs)} kg/m^2 not written"
        if bcoefs else "the rotors' drag is linear in the velocity; the model determines none "
        "squared")))
    dropped.append(Note("body-z drag", (
        f"the rotors' drag acts across their axis only: mu_z {p.mu_z:.3g} 1/s not written"
        if p.mu_z is not None else "the rotors' drag acts across their axis only; the model "
        "determines no mu_z")))
    c = det("c")
    dropped.append(Note("voltage effect", (
        "thrust is exported at the reference voltage; Gazebo has no battery voltage effect"
        + (f" (c {c:.3g})" if c is not None else ""))))
    if diff > CURVE_NOTED:
        dropped.append(Note("thrust curve", (
            f"Gazebo's thrust is the square of the command (SIM_GZ_EC_MINn 0): with "
            f"THR_MDL_FAC {fac:.3g} the thrust against the demand differs from the vehicle's "
            f"(curve {p.a:.3g} flown at THR_MDL_FAC {flown:.3g}) by up to {100 * diff:.2g} % "
            "of full thrust")))


def _sdf(name: str, p: Physical, r: float, j: float, base_mass: float,
         base_inertia: tuple[float, ...], k_motor: float, drag: float) -> str:
    """model.sdf: the base link (a box, the template's sensors), per rotor a link, a revolute
    joint about z and a MulticopterMotorModel plugin."""
    f = _fmt
    xs = [abs(x) for x, _, _ in p.rotors]
    ys = [abs(y) for _, y, _ in p.rotors]
    box = (max(2.0 * max(xs), BOX_MIN_M), max(2.0 * max(ys), BOX_MIN_M), BOX_HEIGHT_M)
    box_text = " ".join(f(v) for v in box)
    reach = min(math.hypot(x, y) for x, y, _ in p.rotors)
    radius = max(0.4 * reach, ROTOR_RADIUS_M)
    out = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        "<!-- Exported by spectra-flight (engine/export/gazebo.py) from a model file: the "
        "sensors are the x500's (PX4-gazebo-models d754381a, models/x500_base/model.sdf); see "
        "MANIFEST.md beside the model folder for what was assumed and dropped. -->",
        f"<sdf version='{SDF_VERSION}'>",
        f"  <model name='{name}'>",
        f"    <pose>0 0 {f(BOX_HEIGHT_M / 2.0)} 0 0 0</pose>",
        "    <self_collide>false</self_collide>",
        "    <static>false</static>",
        '    <link name="base_link">',
        "      <inertial>",
        f"        <mass>{f(base_mass)}</mass>",
        "        <inertia>",
        f"          <ixx>{f(base_inertia[0])}</ixx>",
        "          <ixy>0</ixy>",
        "          <ixz>0</ixz>",
        f"          <iyy>{f(base_inertia[1])}</iyy>",
        "          <iyz>0</iyz>",
        f"          <izz>{f(base_inertia[2])}</izz>",
        "        </inertia>",
        "      </inertial>",
        "      <gravity>true</gravity>",
        "      <velocity_decay/>",
        '      <visual name="base_link_visual">',
        f"        <geometry><box><size>{box_text}</size></box></geometry>",
        "      </visual>",
        '      <collision name="base_link_collision">',
        f"        <geometry><box><size>{box_text}</size></box></geometry>",
        "        <surface>",
        "          <contact><ode><min_depth>0.001</min_depth><max_vel>0</max_vel></ode></contact>",
        "          <friction><ode/></friction>",
        "        </surface>",
        "      </collision>",
        _sensors(),
        "    </link>",
    ]
    for i, (x, y, _) in enumerate(p.rotors):
        gx, gy = flu(x, y)
        out += [
            f'    <link name="rotor_{i}">',
            "      <gravity>true</gravity>",
            "      <self_collide>false</self_collide>",
            "      <velocity_decay/>",
            f"      <pose>{f(gx)} {f(gy)} 0 0 0 0</pose>",
            "      <inertial>",
            f"        <mass>{f(r)}</mass>",
            "        <inertia>",
            f"          <ixx>{f(j)}</ixx>",
            "          <ixy>0</ixy>",
            "          <ixz>0</ixz>",
            f"          <iyy>{f(j)}</iyy>",
            "          <iyz>0</iyz>",
            f"          <izz>{f(j)}</izz>",
            "        </inertia>",
            "      </inertial>",
            f'      <visual name="rotor_{i}_visual">',
            f"        <geometry><cylinder><radius>{f(radius)}</radius><length>0.005</length>"
            "</cylinder></geometry>",
            "      </visual>",
            "    </link>",
            f'    <joint name="rotor_{i}_joint" type="revolute">',
            "      <parent>base_link</parent>",
            f"      <child>rotor_{i}</child>",
            "      <axis>",
            "        <xyz>0 0 1</xyz>",
            "        <limit>",
            "          <lower>-1e+16</lower>",
            "          <upper>1e+16</upper>",
            "        </limit>",
            "        <dynamics>",
            "          <spring_reference>0</spring_reference>",
            "          <spring_stiffness>0</spring_stiffness>",
            "        </dynamics>",
            "      </axis>",
            "    </joint>",
        ]
    lag_up = (p.lag_up_s + p.tau_d_s) if p.lag_up_s is not None else p.lag_s
    lag_dn = (p.lag_down_s + p.tau_d_s) if p.lag_down_s is not None else p.lag_s
    for i, (_, _, spin) in enumerate(p.rotors):
        out += [
            '    <plugin filename="gz-sim-multicopter-motor-model-system" '
            'name="gz::sim::systems::MulticopterMotorModel">',
            f"      <jointName>rotor_{i}_joint</jointName>",
            f"      <linkName>rotor_{i}</linkName>",
            f"      <turningDirection>{'ccw' if spin > 0 else 'cw'}</turningDirection>",
            f"      <timeConstantUp>{f(lag_up)}</timeConstantUp>",
            f"      <timeConstantDown>{f(lag_dn)}</timeConstantDown>",
            f"      <maxRotVelocity>{f(MAX_ROT_VELOCITY)}</maxRotVelocity>",
            f"      <motorConstant>{f(k_motor)}</motorConstant>",
            f"      <momentConstant>{f(p.kappa_m)}</momentConstant>",
            "      <commandSubTopic>command/motor_speed</commandSubTopic>",
            f"      <motorNumber>{i}</motorNumber>",
            f"      <rotorDragCoefficient>{f(drag)}</rotorDragCoefficient>",
            "      <rollingMomentCoefficient>0</rollingMomentCoefficient>",
            f"      <rotorVelocitySlowdownSim>{_SLOWDOWN}</rotorVelocitySlowdownSim>",
            "      <motorType>velocity</motorType>",
            "    </plugin>",
        ]
    out += ["  </model>", "</sdf>"]
    return "\n".join(out) + "\n"


def _config(name: str, vehicle: str) -> str:
    return "\n".join([
        '<?xml version="1.0"?>',
        "<model>",
        f"  <name>{name}</name>",
        "  <version>1.0</version>",
        f'  <sdf version="{SDF_VERSION}">model.sdf</sdf>',
        "  <author>",
        "    <name>spectra-flight</name>",
        "  </author>",
        f"  <description>{escape(vehicle)}, exported by spectra-flight from its model file: a "
        "base link and one rotor link, joint and MulticopterMotorModel per rotor, the x500's "
        "sensors.</description>",
        "</model>",
    ]) + "\n"


def _readme(name: str, rotors: int) -> str:
    return "\n".join([
        f"# {name}: a Gazebo model exported by spectra-flight",
        "",
        f"For {TARGET_VERSION}: a model of {rotors} rotors, `model/{name}/`, and the PX4 "
        "parameters it flies with, `vehicle.params`. `MANIFEST.md` lists every value, where it "
        "came from, and what was assumed and dropped.",
        "",
        "## Starting PX4 with it",
        "",
        f"1. Put the folder `model/{name}` where Gazebo finds models: add `model` to "
        "`GZ_SIM_RESOURCE_PATH`.",
        "2. Start PX4's SITL build on the x500's airframe with this model:",
        "",
        "   ```sh",
        f"   GZ_SIM_RESOURCE_PATH=/path/to/this/export/model PX4_SYS_AUTOSTART={AIRFRAME} \\",
        f"       PX4_SIM_MODEL=gz_{name} ./build/px4_sitl_default/bin/px4",
        "   ```",
        "",
        "3. Apply `vehicle.params` (for each line `NAME VALUE`, `param set NAME VALUE`), after "
        "any other parameter file: it sets the rotor geometry (`CA_ROTOR_COUNT`, "
        "`CA_ROTORn_PX/PY/KM`), the motor outputs (`SIM_GZ_EC_FUNCn`, `SIM_GZ_EC_MINn` 0, "
        "`SIM_GZ_EC_MAXn`), `FD_ESCS_EN` 0 (a motor idling at 0 rad/s reads as an ESC not "
        "armed, and PX4 would disarm) and `THR_MDL_FAC`.",
        "",
        "With spectra-flight's SITL gate: `SIM=gz EXPORT=/path/to/this/export "
        "examples/sitl-gate/run_sitl.sh` does all three.",
        "",
    ])


# --- fixed-wing Gazebo export (gz_advanced_plane, airframe 4008) -----------------------------


def _fw_surface_mass_kg(
    p: FWPhysical, poses: Sequence[tuple[float, float, float]]
) -> float:
    """Child-link mass small enough that the 5 child links (including parallel-axis m*r^2) carry
    at most 20% of each principal inertia and at most 0.5% of vehicle mass each."""
    n = len(poses)
    own = n * _own_inertia(1.0)
    r_xx = sum(y * y + z * z for _, y, z in poses)
    r_yy = sum(x * x + z * z for x, _, z in poses)
    r_zz = sum(x * x + y * y for x, y, _ in poses)
    bounds = [FW_SURFACE_MASS_KG, 0.005 * p.mass_kg]
    for inertia_i, r2_sum in zip(p.inertia, (r_xx, r_yy, r_zz), strict=True):
        bounds.append(ROTOR_INERTIA_SHARE * inertia_i / (r2_sum + own))
    return min(bounds)


def _export_fixed_wing(model: ModelFile, options: ExportOptions) -> Export:
    p, provenance, notes = fw_physical(model, options.mass_kg)
    by_name = {e.name: e for e in provenance}
    values: list[Exported] = []
    assumed = [n for n in notes if n.what != "damping"]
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

    # Link positions in Gazebo FLU: left/right ailerons, elevator, rudder, front thruster
    fuse_len = max(0.6 * p.wing_span_m, 0.5)
    wing_cp_y = 0.25 * p.wing_span_m
    tail_arm = 0.45 * p.wing_span_m
    child_poses = (
        (0.0, wing_cp_y, 0.0),
        (0.0, -wing_cp_y, 0.0),
        (-tail_arm, 0.0, 0.0),
        (-tail_arm, 0.0, 0.08),
        (0.5 * fuse_len, 0.0, 0.0),
    )

    # Subtract both own inertia and parallel-axis m*r^2 so total rigid-body mass/inertia match
    sub_mass = _fw_surface_mass_kg(p, child_poses)
    sub_j = _own_inertia(sub_mass)
    pa_x = sub_mass * sum(y * y + z * z for _, y, z in child_poses) + len(child_poses) * sub_j
    pa_y = sub_mass * sum(x * x + z * z for x, _, z in child_poses) + len(child_poses) * sub_j
    pa_z = sub_mass * sum(x * x + y * y for x, y, _ in child_poses) + len(child_poses) * sub_j
    base_mass = put("base_link mass", p.mass_kg - len(child_poses) * sub_mass, "kg", "mass")
    base_inertia = tuple(
        put(f"base_link i{ax}{ax}", p.inertia[k] - pa, "kg m^2", f"inertia_{ax}{ax}")
        for k, (ax, pa) in enumerate(zip("xyz", (pa_x, pa_y, pa_z), strict=True))
    )
    _check_inertia(base_inertia)

    # AdvancedLiftDrag parameters matching identified parabolic drag polar, lift curve, and
    # static pitch/yaw stiffness (M_alpha via horizontal tail CLa, N_beta via vertical tail CLa)
    # while keeping total aircraft lift slope (S_w * CLa_w + S_ht * CLa_ht = S * CLa) exact.
    half_area = put("wing half_area", 0.5 * p.wing_area_m2, "m^2", "wing_area_m2")
    cl0 = put("wing CL0", p.cl_0, "", "cl_0")
    cd0 = put("wing CD0", p.cd0, "", "cd0")
    oswald_e = max(0.1, min(1.5, 1.0 / (math.pi * p.aspect_ratio * p.induced_k)))
    eff = put("wing eff", oswald_e, "", "induced_k", "wing_area_m2", "wing_span_m")

    htail_area = 0.20 * p.wing_area_m2
    vtail_area = 0.12 * p.wing_area_m2
    max_tail_cla = 6.0

    # Horizontal tail lift slope from identified static pitch stability (qbar*Iyy*pitch_alpha):
    # lift L_ht = qbar * S_ht * CLa_ht * alpha at cp=(-tail_arm, 0, 0) yields pitch accel
    # qdot = -(qbar * S_ht * tail_arm * CLa_ht / Iyy) * alpha =>
    # CLa_ht = -pitch_alpha * Iyy / (S_ht * tail_arm)
    htail_cla = 0.0
    htail_clamped = False
    if p.pitch_alpha is not None and p.pitch_alpha < 0.0:
        htail_cla_target = (-p.pitch_alpha * p.inertia[1]) / (htail_area * tail_arm)
        max_for_wing = max(0.0, 0.75 * p.cl_alpha * (p.wing_area_m2 / htail_area))
        htail_cla_cap = min(max_tail_cla, max_for_wing)
        htail_cla = min(htail_cla_target, htail_cla_cap)
        htail_clamped = htail_cla < htail_cla_target * (1.0 - 1e-6)
        htail_cla = put("horizontal_tail CLa", htail_cla, "1/rad", "pitch_alpha", "inertia_yy")

    wing_cla_val = p.cl_alpha - (htail_area / p.wing_area_m2) * htail_cla
    cla = put("wing CLa", wing_cla_val, "1/rad", "cl_alpha")

    # Vertical tail lift slope from weathercock stiffness N_beta = qbar * S * b * cn_beta:
    # side force at cp=(-tail_arm, 0, 0.08) with upward=(0,1,0) yields +yaw restoring torque
    # N = qbar * S_vt * tail_arm * CLa_vt * beta => CLa_vt = S * b * cn_beta / (S_vt * tail_arm)
    vtail_cla = 0.0
    vtail_clamped = False
    if p.cn_beta > 0.0:
        vtail_cla_target = (p.wing_area_m2 * p.wing_span_m * p.cn_beta) / (vtail_area * tail_arm)
        vtail_cla = min(vtail_cla_target, max_tail_cla)
        vtail_clamped = vtail_cla < vtail_cla_target * (1.0 - 1e-6)
        vtail_cla = put("vertical_tail CLa", vtail_cla, "1/rad", "cn_beta")

    # Control-joint rad-to-CL calibrated with identified polarity:
    # - PX4 CA_SV_CS0_TYPE=1 (left aileron) & CA_SV_CS1_TYPE=2 (right aileron) deflect oppositely,
    #   so identical rad_to_cl sign on left/right wings generates pure roll torque with zero heave.
    ail_sign = 1.0 if p.cl_da >= 0.0 else -1.0
    ele_sign = 1.0 if p.cm_de >= 0.0 else -1.0
    rud_sign = 1.0 if p.cn_dr >= 0.0 else -1.0
    ail_rad_to_cl = put(
        "aileron control_joint_rad_to_cl",
        ail_sign * 4.0 * abs(p.cl_da) / FW_MAX_DEFLECTION_RAD, "1/rad", "cl_da",
    )
    # Positive +Z lift at cp=(-tail_arm, 0, 0) yields nose-down pitch (-q FRD), hence -ele_sign
    ele_rad_to_cl = put(
        "elevator control_joint_rad_to_cl",
        -ele_sign * (p.wing_area_m2 * p.mean_chord_m * abs(p.cm_de))
        / (htail_area * tail_arm * FW_MAX_DEFLECTION_RAD),
        "1/rad", "cm_de",
    )
    # Positive +Y (left FLU) lift at cp=(-tail_arm, 0, 0) yields yaw right (+r FRD), hence rud_sign
    rud_rad_to_cl = put(
        "rudder control_joint_rad_to_cl",
        rud_sign * (p.wing_area_m2 * p.wing_span_m * abs(p.cn_dr))
        / (vtail_area * tail_arm * FW_MAX_DEFLECTION_RAD),
        "1/rad", "cn_dr",
    )
    k_motor = put("motorConstant", p.t_max_n / (MAX_ROT_VELOCITY ** 2), "N/(rad/s)^2", "t_max")

    # PX4 v1.15.4 parameters for gz_advanced_plane (SYS_AUTOSTART 4008): 4 servos + 1 motor
    params: list[Exported] = []

    def param(name: str, value: float, unit: str, *names: str, source: str | None = None) -> float:
        put(name, value, unit, *names, source=source)
        params.append(values[-1])
        return value

    param("SYS_AUTOSTART", float(FW_AIRFRAME), "", source="gz_advanced_plane")
    param("FW_AIRSPD_TRIM", p.airspd_trim_m_s, "m/s", "airspd_trim")
    param("FW_AIRSPD_MIN", p.airspd_min_m_s, "m/s", "airspd_trim")
    param("FW_AIRSPD_MAX", p.airspd_max_m_s, "m/s", "airspd_trim")
    param("SIM_GZ_EC_FUNC1", 101.0, "", source="thruster motor 1")
    param("SIM_GZ_EC_MIN1", 0.0, "rad/s", source="nominal")
    param("SIM_GZ_EC_MAX1", MAX_ROT_VELOCITY, "rad/s", source="assumed")
    servo_specs = (
        (1, 201.0, 1.0, "left aileron"),
        (2, 202.0, 2.0, "right aileron"),
        (3, 203.0, 3.0, "elevator"),
        (4, 204.0, 4.0, "rudder"),
    )
    for ch, func, cs_type, label in servo_specs:
        param(f"SIM_GZ_SV_FUNC{ch}", func, "", source=f"{label} servo")
        param(f"SIM_GZ_SV_MIN{ch}", -FW_MAX_DEFLECTION_RAD, "rad", source="max deflection")
        param(f"SIM_GZ_SV_MAX{ch}", FW_MAX_DEFLECTION_RAD, "rad", source="max deflection")
        param(f"CA_SV_CS{ch - 1}_TYPE", cs_type, "", source=label)
    param("FD_ESCS_EN", 0.0, "", source="assumed")

    d_names = [f"{k} {v:.4g} m/(Pa*s^2)"
               for k, v in zip(("roll_damp", "pitch_damp", "yaw_damp"), p.damping_per_pa,
                               strict=True)
               if v > 0.0]
    dropped.append(Note(
        "rotational rate damping",
        f"Gazebo AdvancedLiftDrag models strip lift/drag rather than explicit body-rate "
        f"derivatives: {', '.join(d_names)} not directly parameterized" if d_names
        else "Gazebo AdvancedLiftDrag has no explicit rotational damping parameters; "
        "model determined none",
    ))
    if p.pitch_alpha is None:
        dropped.append(Note(
            "static pitch stability M_alpha",
            "pitch_alpha was not determined, so horizontal_tail CLa is set to 0 "
            "(no aerodynamic pitch stiffness)",
        ))
    elif p.pitch_alpha >= 0.0:
        dropped.append(Note(
            "static pitch stability M_alpha",
            f"non-negative pitch_alpha {p.pitch_alpha:.4g} rad/s^2/(Pa*rad) is not modelled "
            "by tail geometry; horizontal_tail CLa is set to 0",
        ))
    elif htail_clamped:
        dropped.append(Note(
            "static pitch stability M_alpha",
            f"identified pitch_alpha {p.pitch_alpha:.4g} rad/s^2/(Pa*rad) exceeds tail geometry "
            f"cap; horizontal_tail CLa clamped to {htail_cla:.3g} 1/rad",
        ))
    if vtail_clamped:
        dropped.append(Note(
            "weathercock yaw stability N_beta",
            f"identified cn_beta {p.cn_beta:.4g} exceeds vertical tail cap; "
            f"vertical_tail CLa clamped to {vtail_cla:.3g} 1/rad",
        ))
    ext_active = [
        f"{name}={val:.4g}"
        for name, val in (
            ("cl_q", p.cl_q), ("cl_de", p.cl_de), ("cd_beta", p.cd_beta), ("cm_0", p.cm_0),
            ("cy_beta", p.cy_beta), ("cy_p", p.cy_p), ("cy_r", p.cy_r), ("cy_dr", p.cy_dr),
            ("cl_beta", p.cl_beta), ("cl_r", p.cl_r), ("cl_dr", p.cl_dr),
            *([] if p.cn_beta > 0.0 and not vtail_clamped else [("cn_beta", p.cn_beta)]),
            ("cn_p", p.cn_p), ("cn_da", p.cn_da),
        )
        if abs(val) > 0.0
    ]
    if ext_active:
        dropped.append(Note(
            "extended lateral/cross derivatives",
            f"Gazebo AdvancedLiftDrag does not directly parameterize: {', '.join(ext_active)}",
        ))
    dropped.append(Note(
        "propwash and stall aerodynamics",
        "propwash over tail/wing surfaces and post-stall aerodynamics are not modelled",
    ))

    name = model_name(options, model)
    sdf = _fw_sdf(name, p, sub_mass, sub_j, base_mass, base_inertia, half_area, cl0, cla, cd0,
                  eff, htail_area, vtail_area, htail_cla, vtail_cla, tail_arm, fuse_len,
                  wing_cp_y, ail_rad_to_cl, ele_rad_to_cl, rud_rad_to_cl, k_motor)
    config = _fw_config(name, model.vehicle)
    lines = [
        f"# {TARGET_VERSION} fixed-wing parameters of {name}, exported by spectra-flight",
        f"# For model/{name} on airframe {FW_AIRFRAME}; see MANIFEST.md for assumed/dropped terms.",
    ] + [f"{v.name} {_fmt(v.value)}" for v in params]
    files = {
        f"model/{name}/model.sdf": sdf,
        f"model/{name}/model.config": config,
        "vehicle.params": "\n".join(lines) + "\n",
        "README.md": _fw_readme(name),
    }
    return Export(TARGET_VERSION, files, values, assumed, dropped)


def _fw_sdf(
    name: str, p: FWPhysical, sub_mass: float, sub_j: float, base_mass: float,
    base_inertia: tuple[float, ...], half_area: float, cl0: float, cla: float, cd0: float,
    eff: float, htail_area: float, vtail_area: float, htail_cla: float, vtail_cla: float,
    tail_arm: float, fuse_len: float, wing_cp_y: float, ail_rad_to_cl: float,
    ele_rad_to_cl: float, rud_rad_to_cl: float, k_motor: float,
) -> str:
    f = _fmt
    out = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        "<!-- Exported by spectra-flight (engine/export/gazebo.py) from a fixed-wing model file; "
        "see MANIFEST.md for what was assumed and dropped. -->",
        f"<sdf version='{SDF_VERSION}'>",
        f"  <model name='{name}'>",
        "    <pose>0 0 0.25 0 0 0</pose>",
        "    <self_collide>false</self_collide>",
        "    <static>false</static>",
        '    <link name="base_link">',
        "      <inertial>",
        f"        <mass>{f(base_mass)}</mass>",
        "        <inertia>",
        f"          <ixx>{f(base_inertia[0])}</ixx><ixy>0</ixy><ixz>0</ixz>",
        f"          <iyy>{f(base_inertia[1])}</iyy><iyz>0</iyz>",
        f"          <izz>{f(base_inertia[2])}</izz>",
        "        </inertia>",
        "      </inertial>",
        "      <gravity>true</gravity>",
        '      <visual name="fuselage_visual">',
        f"        <geometry><box><size>{f(fuse_len)} 0.12 0.12</size></box></geometry>",
        "      </visual>",
        '      <visual name="wing_visual">',
        f"        <geometry><box><size>{f(p.mean_chord_m)} {f(p.wing_span_m)} 0.025</size>"
        "</box></geometry>",
        "      </visual>",
        '      <collision name="base_link_collision">',
        f"        <geometry><box><size>{f(fuse_len)} {f(p.wing_span_m)} 0.12</size>"
        "</box></geometry>",
        "      </collision>",
        _sensors(),
        '      <sensor name="air_speed_sensor" type="air_speed">',
        "        <always_on>1</always_on><update_rate>50</update_rate>",
        "      </sensor>",
        "    </link>",
    ]

    surfaces = (
        ("left_aileron", f"0 {f(wing_cp_y)} 0", "0 1 0", "servo_0"),
        ("right_aileron", f"0 {f(-wing_cp_y)} 0", "0 1 0", "servo_1"),
        ("elevator", f"{f(-tail_arm)} 0 0", "0 1 0", "servo_2"),
        ("rudder", f"{f(-tail_arm)} 0 0.08", "0 0 1", "servo_3"),
    )
    for s_name, pose_xyz, axis_xyz, _topic in surfaces:
        out += [
            f'    <link name="{s_name}">',
            f"      <pose>{pose_xyz} 0 0 0</pose>",
            "      <inertial>",
            f"        <mass>{f(sub_mass)}</mass>",
            f"        <inertia><ixx>{f(sub_j)}</ixx><ixy>0</ixy><ixz>0</ixz>"
            f"<iyy>{f(sub_j)}</iyy><iyz>0</iyz><izz>{f(sub_j)}</izz></inertia>",
            "      </inertial>",
            "    </link>",
            f'    <joint name="{s_name}_joint" type="revolute">',
            "      <parent>base_link</parent>",
            f"      <child>{s_name}</child>",
            "      <axis>",
            f"        <xyz>{axis_xyz}</xyz>",
            f"        <limit><lower>{f(-FW_MAX_DEFLECTION_RAD)}</lower>"
            f"<upper>{f(FW_MAX_DEFLECTION_RAD)}</upper></limit>",
            "      </axis>",
            "    </joint>",
        ]

    out += [
        '    <link name="rotor_0">',
        f"      <pose>{f(0.5 * fuse_len)} 0 0 0 1.570796 0</pose>",
        "      <inertial>",
        f"        <mass>{f(sub_mass)}</mass>",
        f"        <inertia><ixx>{f(sub_j)}</ixx><ixy>0</ixy><ixz>0</ixz>"
        f"<iyy>{f(sub_j)}</iyy><iyz>0</iyz><izz>{f(sub_j)}</izz></inertia>",
        "      </inertial>",
        "    </link>",
        '    <joint name="rotor_0_joint" type="revolute">',
        "      <parent>base_link</parent>",
        "      <child>rotor_0</child>",
        "      <axis><xyz>0 0 1</xyz>"
        "<limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis>",
        "    </joint>",
    ]

    # AdvancedLiftDrag surfaces: parabolic polar on left/right wings; horizontal/vertical tails
    # carry htail_cla (for M_alpha) and vtail_cla (for N_beta) while wing CLa is reduced by
    # (S_ht / S) * htail_cla so total aircraft lift slope matches the identified polar exactly.
    lift_drag_specs = (
        ("left_wing", half_area, cl0, cla, cd0, p.aspect_ratio, eff, f"0 {f(wing_cp_y)} 0",
         "0 0 1", "left_aileron_joint", ail_rad_to_cl),
        ("right_wing", half_area, cl0, cla, cd0, p.aspect_ratio, eff, f"0 {f(-wing_cp_y)} 0",
         "0 0 1", "right_aileron_joint", ail_rad_to_cl),
        ("horizontal_tail", htail_area, 0.0, htail_cla, 0.0, 4.0, 0.8, f"{f(-tail_arm)} 0 0",
         "0 0 1", "elevator_joint", ele_rad_to_cl),
        ("vertical_tail", vtail_area, 0.0, vtail_cla, 0.0, 3.0, 0.8, f"{f(-tail_arm)} 0 0.08",
         "0 1 0", "rudder_joint", rud_rad_to_cl),
    )
    for (
        _label, s_area, s_cl0, s_cla, s_cd0, s_ar, s_eff, cp, upward, joint, rad_to_cl
    ) in lift_drag_specs:
        out += [
            '    <plugin filename="gz-sim-advanced-lift-drag-system" '
            'name="gz::sim::systems::AdvancedLiftDrag">',
            "      <link_name>base_link</link_name>",
            "      <air_density>1.225</air_density>",
            f"      <CL0>{f(s_cl0)}</CL0>",
            f"      <CLa>{f(s_cla)}</CLa>",
            f"      <CD0>{f(s_cd0)}</CD0>",
            f"      <aspect_ratio>{f(s_ar)}</aspect_ratio>",
            f"      <eff>{f(s_eff)}</eff>",
            f"      <area>{f(s_area)}</area>",
            "      <forward>1 0 0</forward>",
            f"      <upward>{upward}</upward>",
            f"      <cp>{cp}</cp>",
            f"      <control_joint_name>{joint}</control_joint_name>",
            f"      <control_joint_rad_to_cl>{f(rad_to_cl)}</control_joint_rad_to_cl>",
            "    </plugin>",
        ]

    # JointPositionController plugins connecting PX4 gz_bridge servo_0..servo_3 to each joint
    for s_name, _pose, _axis, topic in surfaces:
        out += [
            '    <plugin filename="gz-sim-joint-position-controller-system" '
            'name="gz::sim::systems::JointPositionController">',
            f"      <joint_name>{s_name}_joint</joint_name>",
            f"      <sub_topic>{topic}</sub_topic>",
            "      <p_gain>10.0</p_gain>",
            "      <i_gain>0.0</i_gain>",
            "      <d_gain>0.1</d_gain>",
            "    </plugin>",
        ]

    out += [
        '    <plugin filename="gz-sim-multicopter-motor-model-system" '
        'name="gz::sim::systems::MulticopterMotorModel">',
        "      <jointName>rotor_0_joint</jointName>",
        "      <linkName>rotor_0</linkName>",
        "      <turningDirection>ccw</turningDirection>",
        "      <timeConstantUp>0.02</timeConstantUp>",
        "      <timeConstantDown>0.02</timeConstantDown>",
        f"      <maxRotVelocity>{f(MAX_ROT_VELOCITY)}</maxRotVelocity>",
        f"      <motorConstant>{f(k_motor)}</motorConstant>",
        "      <momentConstant>0.016</momentConstant>",
        "      <commandSubTopic>command/motor_speed</commandSubTopic>",
        "      <motorNumber>0</motorNumber>",
        "      <rotorDragCoefficient>0</rotorDragCoefficient>",
        "      <rollingMomentCoefficient>0</rollingMomentCoefficient>",
        f"      <rotorVelocitySlowdownSim>{_SLOWDOWN}</rotorVelocitySlowdownSim>",
        "      <motorType>velocity</motorType>",
        "    </plugin>",
    ]
    out += ["  </model>", "</sdf>"]
    return "\n".join(out) + "\n"


def _fw_config(name: str, vehicle: str) -> str:
    return "\n".join([
        '<?xml version="1.0"?>',
        "<model>",
        f"  <name>{name}</name>",
        "  <version>1.0</version>",
        f'  <sdf version="{SDF_VERSION}">model.sdf</sdf>',
        "  <author>",
        "    <name>spectra-flight</name>",
        "  </author>",
        f"  <description>{escape(vehicle)}, exported by spectra-flight from its fixed-wing "
        "model file: base link, wing/tail AdvancedLiftDrag surfaces, JointPositionController "
        "servos, airspeed sensor, and propeller thruster.</description>",
        "</model>",
    ]) + "\n"


def _fw_readme(name: str) -> str:
    return "\n".join([
        f"# {name} (PX4 v1.15.4 Gazebo fixed-wing)",
        "",
        f"Exported by spectra-flight for Gazebo (gz-garden) on PX4 airframe `{FW_AIRFRAME}` "
        "(gz_advanced_plane). See `MANIFEST.md` for every exported value, assumption, and "
        "dropped aerodynamic term.",
        "",
        "## Quick start",
        "",
        "```bash",
        'export GZ_SIM_RESOURCE_PATH="$PWD/model:$GZ_SIM_RESOURCE_PATH"',
        f"PX4_SIM_MODEL=gz_{name} PX4_SYS_AUTOSTART={FW_AIRFRAME} "
        "./build/px4_sitl_default/bin/px4",
        "```",
        "",
        "Load `vehicle.params` via QGroundControl or the PX4 shell (`param import`).",
        "",
    ])


# --- VTOL Gazebo export (PX4 v1.15.4 gz_standard_vtol, airframe 4004) ------------------------


def _export_vtol(model: ModelFile, options: ExportOptions) -> Export:
    vp, provenance, notes = vtol_physical(model, options.mass_kg)
    hp, cp = vp.hover, vp.cruise
    n_lift = len(hp.rotors)
    n_total = n_lift + 1  # lift rotors + 1 forward pusher thruster
    if n_total > MAX_ROTORS:
        raise ExportError(
            f"Gazebo in PX4 v1.15.4 has {MAX_ROTORS} ESC outputs (SIM_GZ_EC_FUNC1 to "
            f"{MAX_ROTORS}): VTOL export needs {n_lift} lift rotors + 1 pusher = {n_total}"
        )

    by_name = {e.name: e for e in provenance}
    values: list[Exported] = []
    assumed = [n for n in notes if n.what not in ("drag", "damping")]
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

    # Geometry in Gazebo FLU: lift rotors + pusher + 4 control surfaces
    fuse_len = max(0.6 * cp.wing_span_m, 0.5)
    wing_cp_y = 0.25 * cp.wing_span_m
    tail_arm = 0.45 * cp.wing_span_m
    pusher_x = -0.5 * fuse_len

    # Total vehicle inertia in the gz_standard_vtol (horizontal cruise) body frame
    inertia_body = cp.inertia
    lift_poses = [(*flu(x, y), 0.04) for x, y, _ in hp.rotors]
    surf_poses = [
        (0.0, wing_cp_y, 0.0),
        (0.0, -wing_cp_y, 0.0),
        (-tail_arm, 0.0, 0.0),
        (-tail_arm, 0.0, 0.08),
    ]
    pusher_pose = (pusher_x, 0.0, 0.0)
    all_child_poses = [*lift_poses, pusher_pose, *surf_poses]

    # Size child link mass small enough that base_link mass & inertia stay physically valid
    own_unit = len(all_child_poses) * _own_inertia(1.0)
    sx = sum(y * y + z * z for _, y, z in all_child_poses) + own_unit
    sy = sum(x * x + z * z for x, _, z in all_child_poses) + own_unit
    sz = sum(x * x + y * y for x, y, _ in all_child_poses) + own_unit
    child_mass = min(
        FW_SURFACE_MASS_KG,
        0.02 * cp.mass_kg / max(len(all_child_poses), 1),
        ROTOR_INERTIA_SHARE * inertia_body[0] / sx,
        ROTOR_INERTIA_SHARE * inertia_body[1] / sy,
        ROTOR_INERTIA_SHARE * inertia_body[2] / sz,
    )
    # Also preserve rigid-body triangle-inequality margins (I_j + I_k - I_i > 0)
    s_axes = (sx, sy, sz)
    for i, j, k in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
        margin = inertia_body[j] + inertia_body[k] - inertia_body[i]
        delta_s = s_axes[j] + s_axes[k] - s_axes[i]
        if margin > 0.0 and delta_s > 0.0:
            child_mass = min(child_mass, 0.5 * margin / delta_s)
    child_j = _own_inertia(child_mass)
    pa_x = child_mass * sx
    pa_y = child_mass * sy
    pa_z = child_mass * sz
    base_mass = put(
        "base_link mass", cp.mass_kg - len(all_child_poses) * child_mass, "kg", "mass"
    )
    base_inertia = tuple(
        put(f"base_link i{ax}{ax}", inertia_body[k] - pa, "kg m^2", f"inertia_{ax}{ax}")
        for k, (ax, pa) in enumerate(zip("xyz", (pa_x, pa_y, pa_z), strict=True))
    )
    _check_inertia(base_inertia)

    # Hover lift rotor propulsion parameters
    k_lift = put("lift motorConstant", hp.t_max_n / (MAX_ROT_VELOCITY ** 2), "N/(rad/s)^2", "t_max")
    k_moment = put("lift momentConstant", hp.kappa_m, "m", "kappa")
    tau_lift = put("lift timeConstant", hp.lag_s, "s", "lag")
    k_pusher = put(
        "pusher motorConstant", cp.t_max_n / (MAX_ROT_VELOCITY ** 2), "N/(rad/s)^2", "fw_t_max"
    )

    # Hover rotor drag coefficient from mcoef (when available)
    if hp.mcoef is not None and hp.mcoef > 0.0:
        w_hover = MAX_ROT_VELOCITY * math.sqrt(
            min(1.0, (cp.mass_kg * GRAVITY) / max(n_lift * hp.t_max_n, 1e-6))
        )
        c_drag = put(
            "lift rotorDragCoefficient",
            (cp.mass_kg * hp.mcoef) / max(n_lift * w_hover, 1e-6),
            "N/(m/s)/(rad/s)",
            "mcoef", "mass", "t_max",
        )
    else:
        c_drag = 0.0

    # Cruise AdvancedLiftDrag aerodynamic surfaces
    half_area = put("wing half_area", 0.5 * cp.wing_area_m2, "m^2", "wing_area_m2")
    cl0 = put("wing CL0", cp.cl_0, "", "cl_0")
    cla = put("wing CLa", cp.cl_alpha, "1/rad", "cl_alpha")
    cd0 = put("wing CD0", cp.cd0, "", "cd0")
    oswald_e = max(0.1, min(1.5, 1.0 / (math.pi * cp.aspect_ratio * cp.induced_k)))
    eff = put("wing eff", oswald_e, "", "induced_k", "wing_area_m2", "wing_span_m")

    htail_area = 0.20 * cp.wing_area_m2
    vtail_area = 0.12 * cp.wing_area_m2
    ail_sign = 1.0 if cp.cl_da >= 0.0 else -1.0
    ele_sign = 1.0 if cp.cm_de >= 0.0 else -1.0
    rud_sign = 1.0 if cp.cn_dr >= 0.0 else -1.0
    ail_rad_to_cl = put(
        "aileron control_joint_rad_to_cl",
        ail_sign * 4.0 * abs(cp.cl_da) / FW_MAX_DEFLECTION_RAD, "1/rad", "cl_da",
    )
    ele_rad_to_cl = put(
        "elevator control_joint_rad_to_cl",
        -ele_sign * (cp.wing_area_m2 * cp.mean_chord_m * abs(cp.cm_de))
        / (htail_area * tail_arm * FW_MAX_DEFLECTION_RAD),
        "1/rad", "cm_de",
    )
    rud_rad_to_cl = put(
        "rudder control_joint_rad_to_cl",
        rud_sign * (cp.wing_area_m2 * cp.wing_span_m * abs(cp.cn_dr))
        / (vtail_area * tail_arm * FW_MAX_DEFLECTION_RAD),
        "1/rad", "cn_dr",
    )

    # PX4 v1.15.4 parameters for gz_standard_vtol (SYS_AUTOSTART 4004)
    params: list[Exported] = []

    def param(name: str, value: float, unit: str, *names: str, source: str | None = None) -> float:
        put(name, value, unit, *names, source=source)
        params.append(values[-1])
        return value

    param("SYS_AUTOSTART", float(VTOL_AIRFRAME), "", source="gz_standard_vtol")
    param("VT_TYPE", 2.0, "", source="standard VTOL (gz_standard_vtol)")
    param("VT_ARSP_TRANS", vp.v_trans_m_s, "m/s", "airspd_trim")
    param("FW_AIRSPD_TRIM", cp.airspd_trim_m_s, "m/s", "airspd_trim")
    param("FW_AIRSPD_MIN", cp.airspd_min_m_s, "m/s", "airspd_trim")
    param("FW_AIRSPD_MAX", cp.airspd_max_m_s, "m/s", "airspd_trim")
    param("CA_ROTOR_COUNT", float(n_total), "", source="lift rotors + pusher")

    for i, (rx, ry, spin) in enumerate(hp.rotors):
        param(f"CA_ROTOR{i}_PX", rx, "m", source="geometry")
        param(f"CA_ROTOR{i}_PY", ry, "m", source="geometry")
        param(f"CA_ROTOR{i}_AX", 0.0, "", source="vertical lift rotor")
        param(f"CA_ROTOR{i}_AZ", -1.0, "", source="vertical lift rotor")
        param(f"CA_ROTOR{i}_KM", float(spin) * hp.kappa_m, "m", "kappa")
        ch = i + 1
        param(f"SIM_GZ_EC_FUNC{ch}", float(100 + ch), "", source=f"lift motor {ch}")
        param(f"SIM_GZ_EC_MIN{ch}", 0.0, "rad/s", source="nominal")
        param(f"SIM_GZ_EC_MAX{ch}", MAX_ROT_VELOCITY, "rad/s", source="assumed")

    # Pusher motor channel
    p_ch = n_lift + 1
    param(f"CA_ROTOR{n_lift}_PX", pusher_x, "m", source="assumed")
    param(f"CA_ROTOR{n_lift}_PY", 0.0, "m", source="assumed")
    param(f"CA_ROTOR{n_lift}_AX", 1.0, "", source="forward pusher")
    param(f"CA_ROTOR{n_lift}_AZ", 0.0, "", source="forward pusher")
    param(f"CA_ROTOR{n_lift}_KM", 0.0, "m", source="assumed")
    param(f"SIM_GZ_EC_FUNC{p_ch}", float(100 + p_ch), "", source="pusher motor")
    param(f"SIM_GZ_EC_MIN{p_ch}", 0.0, "rad/s", source="nominal")
    param(f"SIM_GZ_EC_MAX{p_ch}", MAX_ROT_VELOCITY, "rad/s", source="assumed")

    # 4 control surface servos
    servo_specs = (
        (1, 201.0, 1.0, "left aileron"),
        (2, 202.0, 2.0, "right aileron"),
        (3, 203.0, 3.0, "elevator"),
        (4, 204.0, 4.0, "rudder"),
    )
    for ch, func, cs_type, label in servo_specs:
        param(f"SIM_GZ_SV_FUNC{ch}", func, "", source=f"{label} servo")
        param(f"SIM_GZ_SV_MIN{ch}", -FW_MAX_DEFLECTION_RAD, "rad", source="max deflection")
        param(f"SIM_GZ_SV_MAX{ch}", FW_MAX_DEFLECTION_RAD, "rad", source="max deflection")
        param(f"CA_SV_CS{ch - 1}_TYPE", cs_type, "", source=label)

    # Hover thrust curve mapping
    flown = flown_factor(hp, options.thr_mdl_fac)
    sim_fac, curve_err = sim_thr_mdl_fac(hp.a, flown, lambda u: u * u)
    param("THR_MDL_FAC", sim_fac, "", "a")
    if curve_err > CURVE_NOTED:
        dropped.append(Note(
            "hover thrust curve",
            f"Gazebo MulticopterMotorModel is quadratic in speed; THR_MDL_FAC {sim_fac:.3g} "
            f"matches hover thrust to within {100.0 * curve_err:.1f} %",
        ))
    param("FD_ESCS_EN", 0.0, "", source="assumed")

    # Honest dropped notes
    if vp.vtol_type == "tiltrotor":
        dropped.append(Note(
            "tiltrotor nacelle tilt mechanics",
            "exported onto PX4 gz_standard_vtol (airframe 4004) with dedicated lift rotors and "
            "a forward pusher; tilting nacelle servo kinematics are not modelled in the SDF",
        ))
    elif vp.vtol_type == "tailsitter":
        dropped.append(Note(
            "tailsitter nose-up hover orientation",
            "exported onto PX4 gz_standard_vtol (airframe 4004) in horizontal fuselage axes with "
            "inertia mapped to the cruise wing frame; 90-degree nose-up tailsitter hover "
            "kinematics are not replicated by gz_standard_vtol (use --to sih for native "
            "tailsitter SIH airframe 10042)",
        ))
    dropped.append(Note(
        "transition aerodynamics and rotor-wing interaction",
        "transition blending, wing-rotor downwash interference, and post-stall aerodynamics are "
        "not modelled",
    ))
    if any(d > 0.0 for d in hp.damping) or any(d > 0.0 for d in cp.damping_per_pa):
        dropped.append(Note(
            "rotational rate damping",
            "Gazebo MulticopterMotorModel and AdvancedLiftDrag have no explicit body-rate "
            "damping parameters; identified hover/cruise rotational damping terms are not written",
        ))

    name = model_name(options, model)
    sdf = _vtol_sdf(
        name, vp, child_mass, child_j, base_mass, base_inertia, lift_poses, pusher_pose,
        k_lift, k_moment, tau_lift, c_drag, k_pusher, half_area, cl0, cla, cd0, eff,
        htail_area, vtail_area, tail_arm, fuse_len, wing_cp_y,
        ail_rad_to_cl, ele_rad_to_cl, rud_rad_to_cl,
    )
    config = _vtol_config(name, model.vehicle, vp.vtol_type)
    lines = [
        f"# {TARGET_VERSION} VTOL ({vp.vtol_type}) parameters of {name}, "
        "exported by spectra-flight",
        f"# For model/{name} on airframe {VTOL_AIRFRAME}; "
        "see MANIFEST.md for assumed/dropped terms.",
    ] + [f"{v.name} {_fmt(v.value)}" for v in params]
    files = {
        f"model/{name}/model.sdf": sdf,
        f"model/{name}/model.config": config,
        "vehicle.params": "\n".join(lines) + "\n",
        "README.md": _vtol_readme(name, vp.vtol_type),
    }
    return Export(TARGET_VERSION, files, values, assumed, dropped)


def _vtol_sdf(
    name: str, vp: VTOLPhysical, child_mass: float, child_j: float, base_mass: float,
    base_inertia: tuple[float, ...], lift_poses: Sequence[tuple[float, float, float]],
    pusher_pose: tuple[float, float, float], k_lift: float, k_moment: float, tau_lift: float,
    c_drag: float, k_pusher: float, half_area: float, cl0: float, cla: float, cd0: float,
    eff: float, htail_area: float, vtail_area: float, tail_arm: float, fuse_len: float,
    wing_cp_y: float, ail_rad_to_cl: float, ele_rad_to_cl: float, rud_rad_to_cl: float,
) -> str:
    f = _fmt
    hp, cp = vp.hover, vp.cruise
    n_lift = len(hp.rotors)
    out = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f"<!-- Exported by spectra-flight (engine/export/gazebo.py) from a VTOL ({vp.vtol_type}) "
        "model file; see MANIFEST.md for what was assumed and dropped. -->",
        f"<sdf version='{SDF_VERSION}'>",
        f"  <model name='{name}'>",
        "    <pose>0 0 0.25 0 0 0</pose>",
        "    <self_collide>false</self_collide>",
        "    <static>false</static>",
        '    <link name="base_link">',
        "      <inertial>",
        f"        <mass>{f(base_mass)}</mass>",
        "        <inertia>",
        f"          <ixx>{f(base_inertia[0])}</ixx><ixy>0</ixy><ixz>0</ixz>",
        f"          <iyy>{f(base_inertia[1])}</iyy><iyz>0</iyz>",
        f"          <izz>{f(base_inertia[2])}</izz>",
        "        </inertia>",
        "      </inertial>",
        "      <gravity>true</gravity>",
        '      <visual name="fuselage_visual">',
        f"        <geometry><box><size>{f(fuse_len)} 0.14 0.14</size></box></geometry>",
        "      </visual>",
        '      <visual name="wing_visual">',
        f"        <geometry><box><size>{f(cp.mean_chord_m)} {f(cp.wing_span_m)} 0.025</size>"
        "</box></geometry>",
        "      </visual>",
        '      <collision name="base_link_collision">',
        f"        <geometry><box><size>{f(fuse_len)} {f(cp.wing_span_m)} 0.14</size>"
        "</box></geometry>",
        "      </collision>",
        _sensors(),
        '      <sensor name="air_speed_sensor" type="air_speed">',
        "        <always_on>1</always_on><update_rate>50</update_rate>",
        "      </sensor>",
        "    </link>",
    ]

    # Lift rotors (rotor_0 .. rotor_{n_lift-1})
    for i, (px, py, pz) in enumerate(lift_poses):
        out += [
            f'    <link name="rotor_{i}">',
            f"      <pose>{f(px)} {f(py)} {f(pz)} 0 0 0</pose>",
            "      <inertial>",
            f"        <mass>{f(child_mass)}</mass>",
            f"        <inertia><ixx>{f(child_j)}</ixx><ixy>0</ixy><ixz>0</ixz>"
            f"<iyy>{f(child_j)}</iyy><iyz>0</iyz><izz>{f(child_j)}</izz></inertia>",
            "      </inertial>",
            "    </link>",
            f'    <joint name="rotor_{i}_joint" type="revolute">',
            "      <parent>base_link</parent>",
            f"      <child>rotor_{i}</child>",
            "      <axis><xyz>0 0 1</xyz>"
            "<limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis>",
            "    </joint>",
        ]

    # Forward pusher rotor (rotor_{n_lift}) pitched +pi/2 around Y so +Z thrust points +X FLU
    out += [
        f'    <link name="rotor_{n_lift}">',
        f"      <pose>{f(pusher_pose[0])} {f(pusher_pose[1])} {f(pusher_pose[2])} "
        "0 1.570796 0</pose>",
        "      <inertial>",
        f"        <mass>{f(child_mass)}</mass>",
        f"        <inertia><ixx>{f(child_j)}</ixx><ixy>0</ixy><ixz>0</ixz>"
        f"<iyy>{f(child_j)}</iyy><iyz>0</iyz><izz>{f(child_j)}</izz></inertia>",
        "      </inertial>",
        "    </link>",
        f'    <joint name="rotor_{n_lift}_joint" type="revolute">',
        "      <parent>base_link</parent>",
        f"      <child>rotor_{n_lift}</child>",
        "      <axis><xyz>0 0 1</xyz>"
        "<limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis>",
        "    </joint>",
    ]

    # Control surfaces (left/right aileron, elevator, rudder)
    surfaces = (
        ("left_aileron", f"0 {f(wing_cp_y)} 0", "0 1 0", "servo_0"),
        ("right_aileron", f"0 {f(-wing_cp_y)} 0", "0 1 0", "servo_1"),
        ("elevator", f"{f(-tail_arm)} 0 0", "0 1 0", "servo_2"),
        ("rudder", f"{f(-tail_arm)} 0 0.08", "0 0 1", "servo_3"),
    )
    for s_name, pose_xyz, axis_xyz, _topic in surfaces:
        out += [
            f'    <link name="{s_name}">',
            f"      <pose>{pose_xyz} 0 0 0</pose>",
            "      <inertial>",
            f"        <mass>{f(child_mass)}</mass>",
            f"        <inertia><ixx>{f(child_j)}</ixx><ixy>0</ixy><ixz>0</ixz>"
            f"<iyy>{f(child_j)}</iyy><iyz>0</iyz><izz>{f(child_j)}</izz></inertia>",
            "      </inertial>",
            "    </link>",
            f'    <joint name="{s_name}_joint" type="revolute">',
            "      <parent>base_link</parent>",
            f"      <child>{s_name}</child>",
            "      <axis>",
            f"        <xyz>{axis_xyz}</xyz>",
            f"        <limit><lower>{f(-FW_MAX_DEFLECTION_RAD)}</lower>"
            f"<upper>{f(FW_MAX_DEFLECTION_RAD)}</upper></limit>",
            "      </axis>",
            "    </joint>",
        ]

    # AdvancedLiftDrag wings and tail
    lift_drag_specs = (
        ("left_wing", half_area, cl0, cla, cd0, cp.aspect_ratio, eff, f"0 {f(wing_cp_y)} 0",
         "0 0 1", "left_aileron_joint", ail_rad_to_cl),
        ("right_wing", half_area, cl0, cla, cd0, cp.aspect_ratio, eff, f"0 {f(-wing_cp_y)} 0",
         "0 0 1", "right_aileron_joint", ail_rad_to_cl),
        ("horizontal_tail", htail_area, 0.0, 0.0, 0.0, 4.0, 0.8, f"{f(-tail_arm)} 0 0",
         "0 0 1", "elevator_joint", ele_rad_to_cl),
        ("vertical_tail", vtail_area, 0.0, 0.0, 0.0, 3.0, 0.8, f"{f(-tail_arm)} 0 0.08",
         "0 1 0", "rudder_joint", rud_rad_to_cl),
    )
    for (
        _label, s_area, s_cl0, s_cla, s_cd0, s_ar, s_eff, s_cp, upward, joint, rad_to_cl
    ) in lift_drag_specs:
        out += [
            '    <plugin filename="gz-sim-advanced-lift-drag-system" '
            'name="gz::sim::systems::AdvancedLiftDrag">',
            "      <link_name>base_link</link_name>",
            "      <air_density>1.225</air_density>",
            f"      <CL0>{f(s_cl0)}</CL0>",
            f"      <CLa>{f(s_cla)}</CLa>",
            f"      <CD0>{f(s_cd0)}</CD0>",
            f"      <aspect_ratio>{f(s_ar)}</aspect_ratio>",
            f"      <eff>{f(s_eff)}</eff>",
            f"      <area>{f(s_area)}</area>",
            "      <forward>1 0 0</forward>",
            f"      <upward>{upward}</upward>",
            f"      <cp>{s_cp}</cp>",
            f"      <control_joint_name>{joint}</control_joint_name>",
            f"      <control_joint_rad_to_cl>{f(rad_to_cl)}</control_joint_rad_to_cl>",
            "    </plugin>",
        ]

    # JointPositionController plugins for the 4 control surfaces
    for s_name, _pose, _axis, topic in surfaces:
        out += [
            '    <plugin filename="gz-sim-joint-position-controller-system" '
            'name="gz::sim::systems::JointPositionController">',
            f"      <joint_name>{s_name}_joint</joint_name>",
            f"      <sub_topic>{topic}</sub_topic>",
            "      <p_gain>10.0</p_gain>",
            "      <i_gain>0.0</i_gain>",
            "      <d_gain>0.1</d_gain>",
            "    </plugin>",
        ]

    # MulticopterMotorModel plugins for lift rotors
    for i, (_x, _y, spin) in enumerate(hp.rotors):
        direction = "cw" if spin > 0 else "ccw"
        out += [
            '    <plugin filename="gz-sim-multicopter-motor-model-system" '
            'name="gz::sim::systems::MulticopterMotorModel">',
            f"      <jointName>rotor_{i}_joint</jointName>",
            f"      <linkName>rotor_{i}</linkName>",
            f"      <turningDirection>{direction}</turningDirection>",
            f"      <timeConstantUp>{f(tau_lift)}</timeConstantUp>",
            f"      <timeConstantDown>{f(tau_lift)}</timeConstantDown>",
            f"      <maxRotVelocity>{f(MAX_ROT_VELOCITY)}</maxRotVelocity>",
            f"      <motorConstant>{f(k_lift)}</motorConstant>",
            f"      <momentConstant>{f(k_moment)}</momentConstant>",
            "      <commandSubTopic>command/motor_speed</commandSubTopic>",
            f"      <motorNumber>{i}</motorNumber>",
            f"      <rotorDragCoefficient>{f(c_drag)}</rotorDragCoefficient>",
            "      <rollingMomentCoefficient>0</rollingMomentCoefficient>",
            f"      <rotorVelocitySlowdownSim>{_SLOWDOWN}</rotorVelocitySlowdownSim>",
            "      <motorType>velocity</motorType>",
            "    </plugin>",
        ]

    # MulticopterMotorModel plugin for forward pusher
    out += [
        '    <plugin filename="gz-sim-multicopter-motor-model-system" '
        'name="gz::sim::systems::MulticopterMotorModel">',
        f"      <jointName>rotor_{n_lift}_joint</jointName>",
        f"      <linkName>rotor_{n_lift}</linkName>",
        "      <turningDirection>ccw</turningDirection>",
        "      <timeConstantUp>0.02</timeConstantUp>",
        "      <timeConstantDown>0.02</timeConstantDown>",
        f"      <maxRotVelocity>{f(MAX_ROT_VELOCITY)}</maxRotVelocity>",
        f"      <motorConstant>{f(k_pusher)}</motorConstant>",
        "      <momentConstant>0.016</momentConstant>",
        "      <commandSubTopic>command/motor_speed</commandSubTopic>",
        f"      <motorNumber>{n_lift}</motorNumber>",
        "      <rotorDragCoefficient>0</rotorDragCoefficient>",
        "      <rollingMomentCoefficient>0</rollingMomentCoefficient>",
        f"      <rotorVelocitySlowdownSim>{_SLOWDOWN}</rotorVelocitySlowdownSim>",
        "      <motorType>velocity</motorType>",
        "    </plugin>",
        "  </model>",
        "</sdf>",
    ]
    return "\n".join(out) + "\n"


def _vtol_config(name: str, vehicle: str, vtol_type: str) -> str:
    return "\n".join([
        '<?xml version="1.0"?>',
        "<model>",
        f"  <name>{name}</name>",
        "  <version>1.0</version>",
        f'  <sdf version="{SDF_VERSION}">model.sdf</sdf>',
        "  <author>",
        "    <name>spectra-flight</name>",
        "  </author>",
        f"  <description>{escape(vehicle)} ({escape(vtol_type)} VTOL), exported by "
        "spectra-flight: base link, vertical lift rotors, forward pusher thruster, wing/tail "
        "AdvancedLiftDrag surfaces, JointPositionController servos, and airspeed sensor."
        "</description>",
        "</model>",
    ]) + "\n"


def _vtol_readme(name: str, vtol_type: str) -> str:
    return "\n".join([
        f"# {name} (PX4 v1.15.4 Gazebo VTOL — {vtol_type})",
        "",
        f"Exported by spectra-flight for Gazebo (gz-garden) on PX4 airframe `{VTOL_AIRFRAME}` "
        "(gz_standard_vtol). See `MANIFEST.md` for every exported value, assumption, and "
        "dropped aerodynamic or architectural term.",
        "",
        "## Quick start",
        "",
        "```bash",
        'export GZ_SIM_RESOURCE_PATH="$PWD/model:$GZ_SIM_RESOURCE_PATH"',
        f"PX4_SIM_MODEL=gz_{name} PX4_SYS_AUTOSTART={VTOL_AIRFRAME} "
        "./build/px4_sitl_default/bin/px4",
        "```",
        "",
        "Load `vehicle.params` via QGroundControl or the PX4 shell (`param import`).",
        "",
    ])
