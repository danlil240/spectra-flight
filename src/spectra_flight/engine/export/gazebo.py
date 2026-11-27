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
from .physical import Physical, physical, worst_grade

TARGET_VERSION = "PX4 v1.15.4 Gazebo (gz-garden)"
AIRFRAME = 4001  # PX4's gz_x500: a model without an airframe of its own flies on it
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
    put("timeConstantUp", p.lag_s, "s", "lag")
    put("timeConstantDown", p.lag_s, "s", "lag")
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
    for i, (_, _, spin) in enumerate(p.rotors):
        out += [
            '    <plugin filename="gz-sim-multicopter-motor-model-system" '
            'name="gz::sim::systems::MulticopterMotorModel">',
            f"      <jointName>rotor_{i}_joint</jointName>",
            f"      <linkName>rotor_{i}</linkName>",
            f"      <turningDirection>{'ccw' if spin > 0 else 'cw'}</turningDirection>",
            f"      <timeConstantUp>{f(p.lag_s)}</timeConstantUp>",
            f"      <timeConstantDown>{f(p.lag_s)}</timeConstantDown>",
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
