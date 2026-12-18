"""MATLAB & Simulink exporter (`--to matlab`).

Exports a multicopter, fixed-wing, or VTOL `ModelFile` to a self-contained MATLAB / Simulink
package (R2020b+, and GNU Octave compatible for the `.m` scripts):

- `<name>_params.m`          : pure SI parameter struct `p` with provenance comments
- `<name>_dynamics.m`        : `%#codegen` 6-DOF rigid-body dynamics function (NED / body FRD)
- `build_<name>_simulink.m`  : programmatic Simulink `.slx` reference-model builder
- `simulate_<name>.m`        : standalone `ode45` trim verification script
- `README.md`                : conventions, state/input layout, and quick start
"""

from __future__ import annotations

import math
import re

from ..model_file import ModelFile
from . import Export, Exported, ExportError, ExportOptions, Note
from .curve import flown_factor
from .fw_physical import FWPhysical, fw_physical
from .physical import Physical, physical
from .vtol_physical import VTOLPhysical, vtol_physical

TARGET_VERSION = "MATLAB / Simulink (R2020b+)"
G = 9.80665
RHO_SEA_LEVEL = 1.225
MAX_IDENT_LEN = 40  # leaves room for `build_<name>_simulink` under MATLAB's 63-char limit


# --- formatting & identifier helpers ---------------------------------------------------------


def _matlab_ident(raw: str | None) -> str:
    """Sanitize a vehicle name into a valid MATLAB identifier (<= MAX_IDENT_LEN chars)."""
    text = (raw or "").strip()
    cleaned = re.sub(r"[^A-Za-z0-9_]+", "_", text).strip("_")
    if not cleaned:
        cleaned = "vehicle"
    if not cleaned[0].isalpha():
        cleaned = "v_" + cleaned
    return cleaned[:MAX_IDENT_LEN]


def _mnum(value: float | None, *, default: float = 0.0) -> str:
    v = default if value is None else float(value)
    if math.isinf(v):
        return "Inf" if v > 0 else "-Inf"
    if not math.isfinite(v):
        return "0.0"
    return f"{v:.15g}"


def _mstr(text: str) -> str:
    return "'" + text.replace("'", "''") + "'"


def _mrow(values) -> str:
    return "[" + ", ".join(_mnum(v) for v in values) + "]"


def _mmat(mat) -> str:
    """Format a 2D array as a readable multi-line MATLAB matrix literal."""
    rows = [", ".join(_mnum(float(v)) for v in row) for row in mat]
    if not rows:
        return "[]"
    return "[\n    " + ";\n    ".join(rows) + "\n]"


def _mcell(items) -> str:
    return "{" + ", ".join(_mstr(str(s)) for s in items) + "}"


def _linear_block_m(prefix: str, lin, trim, lateral_ok: bool) -> str:
    """Emit MATLAB struct assignments for a linearized 3-param attitude-error system."""
    return (
        f"{prefix} = struct();\n"
        f"{prefix}.regime = {_mstr(trim.regime)};\n"
        f"{prefix}.airspeed_m_s = {_mnum(trim.airspeed_m_s)};\n"
        f"{prefix}.converged = {'true' if trim.converged else 'false'};\n"
        f"{prefix}.lateral_observability_ok = {'true' if lateral_ok else 'false'};\n"
        f"{prefix}.state_names = {_mcell(lin.state_names)};\n"
        f"{prefix}.input_names = {_mcell(lin.input_names)};\n"
        f"{prefix}.x_trim = {_mrow(lin.x_trim)}.';\n"
        f"{prefix}.u_trim = {_mrow(lin.u_trim)}.';\n"
        f"{prefix}.A = {_mmat(lin.A)};\n"
        f"{prefix}.B = {_mmat(lin.B)};\n"
        f"{prefix}.A_body = {_mmat(lin.A_body)};\n"
        f"{prefix}.B_body = {_mmat(lin.B_body)};\n"
    )


def _mc_linear_m(phys: Physical, c_volt: float) -> str:
    from ..dynamics import MulticopterDynamics
    from ..stability import linearize_reduced, solve_trim

    dyn = MulticopterDynamics.from_physical(phys, voltage_exponent=c_volt)
    trim = solve_trim(dyn, airspeed=0.0)
    lin = linearize_reduced(dyn, trim.x, trim.u)
    return "% Linearized 3-parameter attitude-error state-space (hover trim)\n" + _linear_block_m(
        "p.linear", lin, trim, True
    )


def _fw_linear_m(phys: FWPhysical) -> str:
    from ..dynamics import FixedWingDynamics
    from ..stability import has_sideslip_derivatives, linearize_reduced, solve_trim

    dyn = FixedWingDynamics.from_fw_physical(phys)
    trim = solve_trim(dyn, airspeed=phys.airspd_trim_m_s)
    lin = linearize_reduced(dyn, trim.x, trim.u)
    return "% Linearized 3-parameter attitude-error state-space (cruise trim)\n" + _linear_block_m(
        "p.linear", lin, trim, has_sideslip_derivatives(dyn)
    )


def _vtol_linear_m(vp: VTOLPhysical) -> str:
    from ..dynamics import VTOLDynamics
    from ..stability import has_sideslip_derivatives, linearize_reduced, solve_trim

    dyn = VTOLDynamics.from_vtol_physical(vp)
    t_hov = solve_trim(dyn, airspeed=0.0)
    l_hov = linearize_reduced(dyn, t_hov.x, t_hov.u)
    t_cru = solve_trim(dyn, airspeed=vp.cruise.airspd_trim_m_s)
    l_cru = linearize_reduced(dyn, t_cru.x, t_cru.u)
    lat_ok = has_sideslip_derivatives(dyn.cruise)
    return (
        "% Linearized 3-parameter attitude-error state-space (hover & cruise trims)\n"
        "p.linear = struct();\n"
        + _linear_block_m("p.linear.hover", l_hov, t_hov, True)
        + _linear_block_m("p.linear.cruise", l_cru, t_cru, lat_ok)
    )


def _hover_esc_command(t_max_n: float, a: float, mass_kg: float, n_rotors: int) -> float:
    """Normalized hover ESC command c in [0, 1] solving N * t_max * ((1-a)*c + a*c^2) = m*g."""
    f_req = (mass_kg * G) / max(n_rotors * t_max_n, 1e-9)
    f_req = min(max(f_req, 0.0), 1.0)
    if a <= 1e-9:
        return f_req
    disc = (1.0 - a) ** 2 + 4.0 * a * f_req
    return min(max((-(1.0 - a) + math.sqrt(max(disc, 0.0))) / (2.0 * a), 0.0), 1.0)


def _voltage_exponent(model: ModelFile) -> tuple[float, Exported | None]:
    c = model.coefficients.get("c")
    if c is None or c.value is None or not math.isfinite(float(c.value)):
        return 0.0, None
    val = float(c.value)
    return val, Exported("voltage_exponent", val, "", "c", c.grade)


# --- multicopter export ----------------------------------------------------------------------


def _mc_params_m(name: str, phys: Physical, c_volt: float, flown_fac: float) -> str:
    xs = [r[0] for r in phys.rotors]
    ys = [r[1] for r in phys.rotors]
    spins = [float(r[2]) for r in phys.rotors]
    n = len(phys.rotors)
    bx = math.inf if phys.bcoef[0] is None else phys.bcoef[0]
    by = math.inf if phys.bcoef[1] is None else phys.bcoef[1]
    kx = 0.0 if phys.bcoef[0] is None else 1.0 / phys.bcoef[0]
    ky = 0.0 if phys.bcoef[1] is None else 1.0 / phys.bcoef[1]
    mcoef = 0.0 if phys.mcoef is None else phys.mcoef
    mu_z = 0.0 if phys.mu_z is None else phys.mu_z
    lag_up = phys.lag_up_s if phys.lag_up_s is not None else phys.lag_s
    lag_dn = phys.lag_down_s if phys.lag_down_s is not None else phys.lag_s
    u_hover = _hover_esc_command(phys.t_max_n, phys.a, phys.mass_kg, n)

    return f"""function p = {name}_params()
% {name.upper()}_PARAMS  Physical parameters for {name} (multicopter).
% Generated by spectra-flight (--to matlab). All values in SI units (NED / body FRD).

p = struct();
p.vehicle = {_mstr(name)};
p.type = 'multicopter';
p.g = {_mnum(G)};          % gravity [m/s^2]
p.rho0 = {_mnum(RHO_SEA_LEVEL)};      % sea-level reference air density [kg/m^3]

% Rigid body (body FRD)
p.mass = {_mnum(phys.mass_kg)};        % vehicle mass [kg]
p.I = diag({_mrow(phys.inertia)});  % inertia tensor [kg*m^2]
p.I_inv = inv(p.I);

% Propulsion & rotor geometry (PX4 CA_ROTOR order, body FRD)
p.n_rotors = {n};
p.t_max = {_mnum(phys.t_max_n)};      % max thrust per rotor at u = 1 [N]
p.a = {_mnum(phys.a)};                % thrust curve f(u) = (1 - a)*u + a*u^2
p.kappa = {_mnum(phys.kappa_m)};      % rotor reaction torque per thrust [N*m/N]
p.lag_s = {_mnum(phys.lag_s)};        % first-order motor lag time constant [s]
p.tau_m_up = {_mnum(lag_up)};     % motor spin-up time constant [s]
p.tau_m_down = {_mnum(lag_dn)};   % motor spin-down time constant [s]
p.u_hover = {_mnum(u_hover)};         % equilibrium hover ESC command [0..1]

p.rotors = struct();
p.rotors.x = {_mrow(xs)};             % rotor x positions [m]
p.rotors.y = {_mrow(ys)};             % rotor y positions [m]
p.rotors.spin = {_mrow(spins)};       % spin direction (+1 CCW / -1 CW in FRD yaw)

% Allocation matrix mapping per-rotor thrust T_i [N] to [T_total; tau_x; tau_y; tau_z]
p.mixer = [
    ones(1, p.n_rotors);
    -p.rotors.y;
    p.rotors.x;
    p.kappa * p.rotors.spin
];

% Rotational damping [N*m*s/rad]
p.damping = {_mrow(phys.damping)};

% Speed stability: the moment of the air flowing across the rotors [N*m per m/s],
% roll by the body y and pitch by the body x air velocity
p.speed_moment = {_mrow(phys.speed_moment)};

% Aerodynamic drag (PX4 EKF2 blended body drag + rotor momentum drag + vertical drag)
p.drag = struct();
p.drag.bcoef_x = {_mnum(bx)};         % body x ballistic coefficient [kg/m^2]
p.drag.bcoef_y = {_mnum(by)};         % body y ballistic coefficient [kg/m^2]
p.drag.k_x = {_mnum(kx)};             % 1 / bcoef_x [m^2/kg]
p.drag.k_y = {_mnum(ky)};             % 1 / bcoef_y [m^2/kg]
p.drag.mcoef = {_mnum(mcoef)};        % rotor momentum drag coefficient [1/s]
p.drag.mu_z = {_mnum(mu_z)};          % linear body z drag [1/s]

% Battery & PX4 reference
p.voltage = struct('exponent', {_mnum(c_volt)});
p.px4 = struct('thr_mdl_fac', {_mnum(flown_fac)});

{_mc_linear_m(phys, c_volt)}end
"""


def _mc_dynamics_m(name: str, n_rotors: int) -> str:
    return f"""function [xdot, accel_body, omega_dot] = {name}_dynamics(x, u, wind_ned, rho, p)
%#codegen
% {name.upper()}_DYNAMICS  6-DOF rigid-body multicopter dynamics (NED / body FRD).
%
% State x ({13 + n_rotors}x1):
%   x(1:3)        pos_ned [m]       North, East, Down
%   x(4:6)        vel_ned [m/s]     North, East, Down
%   x(7:10)       quat              [w; x; y; z] unit quaternion (body FRD -> NED)
%   x(11:13)      omega [rad/s]     [p; q; r] body angular velocity
%   x(14:{13 + n_rotors})      u_mot             lagged ESC commands [0..1] ({n_rotors} rotors)
%
% Inputs:
%   u ({n_rotors}x1)      commanded ESC throttle [0..1]
%   wind_ned (3x1)  ambient wind in NED [m/s]
%   rho (scalar)    air density [kg/m^3]
%   p (struct)      from {name}_params()
%
% Outputs:
%   xdot ({13 + n_rotors}x1)   state derivative
%   accel_body (3x1)  IMU specific force in body FRD [m/s^2]
%   omega_dot (3x1)   body angular acceleration [rad/s^2]

vel_ned = x(4:6);
q = x(7:10);
omega = x(11:13);
u_mot = x(14:{13 + n_rotors});

q_norm = sqrt(q.' * q);
if q_norm > 1e-9
    qn = q / q_norm;
else
    qn = [1; 0; 0; 0];
end
qw = qn(1); qx = qn(2); qy = qn(3); qz = qn(4);

% Rotation matrix R: body FRD -> NED
R = [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qw*qz),     2*(qx*qz + qw*qy);
     2*(qx*qy + qw*qz),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qw*qx);
     2*(qx*qz - qw*qy),     2*(qy*qz + qw*qx),     1 - 2*(qx*qx + qy*qy)];

% Asymmetric first-order motor lag & thrust curve
u_cmd = min(max(u(:), 0.0), 1.0);
u_eff = min(max(u_mot(:), 0.0), 1.0);
tau_vec = p.tau_m_down * ones(size(u_cmd));
tau_vec(u_cmd > u_eff) = p.tau_m_up;
u_mot_dot = zeros({n_rotors}, 1);
active_lag = tau_vec > 1e-6;
u_mot_dot(active_lag) = (u_cmd(active_lag) - u_eff(active_lag)) ./ tau_vec(active_lag);
u_eff(~active_lag) = u_cmd(~active_lag);

f_r = (1.0 - p.a) * u_eff + p.a * (u_eff .^ 2);
T_r = p.t_max * f_r;
wrench = p.mixer * T_r;
T_tot = wrench(1);
tau_rot = wrench(2:4);

% Airspeed & PX4 EKF2 blended drag in body FRD
v_air = R.' * (vel_ned - wind_ned(:));
ux = v_air(1); uy = v_air(2); uz = v_air(3);
v_norm = sqrt(ux*ux + uy*uy + uz*uz);
v_xy = sqrt(ux*ux + uy*uy);
if v_xy > 1e-6
    k_eff = sqrt((p.drag.k_x * ux)^2 + (p.drag.k_y * uy)^2) / v_xy;
else
    k_eff = 0.0;
end
rho_scale = sqrt(max(rho, 0.1) / p.rho0);
a_drag = [ -0.5 * rho * k_eff * ux * v_norm - p.drag.mcoef * rho_scale * ux;
           -0.5 * rho * k_eff * uy * v_norm - p.drag.mcoef * rho_scale * uy;
           -p.drag.mu_z * uz ];

accel_body = [0.0; 0.0; -T_tot / p.mass] + a_drag;
vel_dot = R * accel_body + [0.0; 0.0; p.g];

% Quaternion kinematics with Baumgarte norm stabilization
wx = omega(1); wy = omega(2); wz = omega(3);
qdot = 0.5 * [-qx*wx - qy*wy - qz*wz;
               qw*wx + qy*wz - qz*wy;
               qw*wy - qx*wz + qz*wx;
               qw*wz + qx*wy - qy*wx] + 10.0 * (1.0 - (q.' * q)) * q;

% Rigid-body rotational dynamics
tau_speed = [p.speed_moment(1) * uy; p.speed_moment(2) * ux; 0.0];
tau_total = tau_rot + tau_speed - p.damping(:) .* omega;
omega_dot = p.I_inv * (tau_total - cross(omega, p.I * omega));

xdot = [vel_ned; vel_dot; qdot; omega_dot; u_mot_dot];
end
"""


def _mc_simulate_m(name: str, n_rotors: int) -> str:
    return f"""% SIMULATE_{name.upper()}  Standalone 5 s hover smoke test (MATLAB / GNU Octave).
p = {name}_params();

u0 = p.u_hover * ones({n_rotors}, 1);
x0 = [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0; u0];
wind_ned = [0; 0; 0];
rho = p.rho0;

[t, X] = ode45(@(t, x) {name}_dynamics(x, u0, wind_ned, rho, p), [0, 5], x0);
pos_end = X(end, 1:3);
vel_end = X(end, 4:6);
fprintf('{name}: 5 s hover -> pos [%.3f, %.3f, %.3f] m, vel [%.4f, %.4f, %.4f] m/s\\n', ...
    pos_end(1), pos_end(2), pos_end(3), vel_end(1), vel_end(2), vel_end(3));
"""


def _build_simulink_m(name: str, n_states: int, n_inputs: int, trim_init: str) -> str:
    mdl = f"{name}_simulink"
    return f"""% BUILD_{name.upper()}_SIMULINK  Build {mdl}.slx model in Simulink (R2020b+).
% Run this script inside MATLAB with Simulink installed. It loads `{name}_params()` into the
% model workspace, wires a MATLAB Function block around `{name}_dynamics`, and saves `{mdl}.slx`.

mdl = '{mdl}';
p = {name}_params();
{trim_init}

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
new_system(mdl);
open_system(mdl);

% Store parameter struct `p` and initial state `x0` in the model workspace
hws = get_param(mdl, 'ModelWorkspace');
assignin(hws, 'p', p);
assignin(hws, 'x0', x0);

% Add blocks
add_block('simulink/Sources/In1', [mdl '/u'], 'Position', [40, 60, 70, 74]);
set_param([mdl '/u'], 'PortDimensions', '{n_inputs}');
add_block('simulink/Sources/In1', [mdl '/wind_ned'], 'Position', [40, 120, 70, 134]);
set_param([mdl '/wind_ned'], 'PortDimensions', '3');
add_block('simulink/Sources/In1', [mdl '/rho'], 'Position', [40, 180, 70, 194]);
set_param([mdl '/rho'], 'PortDimensions', '1');

add_block('simulink/Continuous/Integrator', [mdl '/StateIntegrator'], ...
    'InitialCondition', 'x0', 'Position', [430, 60, 460, 90]);

add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Dynamics'], ...
    'Position', [190, 45, 340, 195]);

add_block('simulink/Sinks/Out1', [mdl '/x'], 'Position', [540, 68, 570, 82]);
add_block('simulink/Sinks/Out1', [mdl '/accel_body'], 'Position', [540, 118, 570, 132]);
add_block('simulink/Sinks/Out1', [mdl '/omega_dot'], 'Position', [540, 168, 570, 182]);

% Configure MATLAB Function block script & parameter scope
rt = sfroot();
chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Dynamics']);
chart.Script = sprintf([ ...
    'function [xdot, accel_body, omega_dot] = fcn(x, u, wind_ned, rho, p)\\n' ...
    '%%#codegen\\n' ...
    '[xdot, accel_body, omega_dot] = {name}_dynamics(x, u, wind_ned, rho, p);\\n' ...
    'end\\n']);
p_data = chart.find('-isa', 'Stateflow.Data', 'Name', 'p');
if ~isempty(p_data)
    p_data.Scope = 'Parameter';
end

% Wire connections
add_line(mdl, 'StateIntegrator/1', 'Dynamics/1', 'autorouting', 'on');
add_line(mdl, 'u/1', 'Dynamics/2', 'autorouting', 'on');
add_line(mdl, 'wind_ned/1', 'Dynamics/3', 'autorouting', 'on');
add_line(mdl, 'rho/1', 'Dynamics/4', 'autorouting', 'on');
add_line(mdl, 'Dynamics/1', 'StateIntegrator/1', 'autorouting', 'on');
add_line(mdl, 'StateIntegrator/1', 'x/1', 'autorouting', 'on');
add_line(mdl, 'Dynamics/2', 'accel_body/1', 'autorouting', 'on');
add_line(mdl, 'Dynamics/3', 'omega_dot/1', 'autorouting', 'on');

set_param(mdl, 'SolverType', 'Variable-Step', 'Solver', 'ode45', 'StopTime', '10');
try
    Simulink.BlockDiagram.arrangeSystem(mdl);
catch
end
save_system(mdl);
fprintf('Saved Simulink model: %s.slx (%d states, %d inputs)\\n', mdl, {n_states}, {n_inputs});
"""


def _export_mc(model: ModelFile, options: ExportOptions) -> Export:
    name = _matlab_ident(options.name or model.vehicle)
    phys, exported, assumed = physical(model, options.mass_kg)
    flown_fac = flown_factor(phys, options.thr_mdl_fac)
    c_volt, c_exp = _voltage_exponent(model)
    if c_exp is not None:
        exported.append(c_exp)

    dropped: list[Note] = []
    tau_d = model.coefficients.get("tau_d")
    if tau_d is not None and tau_d.value is not None and float(tau_d.value) > 0.0:
        dropped.append(Note(
            "transport delay",
            f"motor transport delay ({float(tau_d.value) * 1000:.1f} ms) is folded into "
            f"first-order lag p.lag_s = {phys.lag_s * 1000:.1f} ms; insert a Simulink Transport "
            "Delay block on u if separate pure delay is required",
        ))
    if c_exp is not None:
        dropped.append(Note(
            "battery voltage sag",
            f"voltage exponent c = {c_volt:g} is exported in p.voltage.exponent, but "
            f"{name}_dynamics runs at nominal voltage (V = V_ref) unless coupled to a battery "
            "block",
        ))
    if phys.bcoef[0] is None and phys.bcoef[1] is None:
        dropped.append(Note(
            "body quadratic drag",
            "BCOEF_X and BCOEF_Y were not determined in the model file, so p.drag.k_x = k_y = 0",
        ))

    n = len(phys.rotors)
    trim_init = (
        f"u0 = p.u_hover * ones({n}, 1);\n"
        "x0 = [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0; u0];"
    )
    readme = f"""# {name} — MATLAB / Simulink Export

Generated by `spectra-flight` (`--to matlab`, {TARGET_VERSION}).

## Files

- `{name}_params.m` — physical parameters in SI units (NED / body FRD)
- `{name}_dynamics.m` — `%#codegen` 6-DOF rigid-body dynamics (`[xdot, accel_body, omega_dot]`)
- `build_{name}_simulink.m` — builds `{name}_simulink.slx` with a MATLAB Function block
- `simulate_{name}.m` — 5 s `ode45` hover trim check (runs in MATLAB or GNU Octave)
- `manifest.json`, `MANIFEST.md` — full parameter provenance, assumptions, and dropped effects

## State & input layout

- **State `x` ({13 + n}×1):** `pos_ned(1:3)`, `vel_ned(4:6)`, `quat(7:10)` (`[w;x;y;z]`),
  `omega(11:13)`, `u_mot(14:{13 + n})`.
- **Input `u` ({n}×1):** normalized ESC commands `[0..1]` in PX4 `CA_ROTOR` order.

## Quick start

```matlab
% MATLAB or GNU Octave (no Simulink required)
simulate_{name}

% Build native Simulink reference block
build_{name}_simulink
```
"""
    files = {
        f"{name}_params.m": _mc_params_m(name, phys, c_volt, flown_fac),
        f"{name}_dynamics.m": _mc_dynamics_m(name, n),
        f"build_{name}_simulink.m": _build_simulink_m(name, 13 + n, n, trim_init),
        f"simulate_{name}.m": _mc_simulate_m(name, n),
        "README.md": readme,
    }
    return Export(TARGET_VERSION, files, exported, assumed, dropped)


# --- fixed-wing export -----------------------------------------------------------------------


def _fw_params_m(name: str, phys: FWPhysical) -> str:
    pitch_alpha = 0.0 if phys.pitch_alpha is None else phys.pitch_alpha
    q_trim = 0.5 * RHO_SEA_LEVEL * (phys.airspd_trim_m_s ** 2)
    cl_trim = (phys.mass_kg * G) / max(q_trim * phys.wing_area_m2, 1e-6)
    alpha_trim = (cl_trim - phys.cl_0) / max(phys.cl_alpha, 1e-6)
    cd_trim = phys.cd0 + phys.induced_k * (cl_trim ** 2)
    thr_trim = min(max((q_trim * phys.wing_area_m2 * cd_trim) / max(phys.t_max_n, 1e-6), 0.0), 1.0)

    ctrl_eff = (phys.roll_ctrl_eff, phys.pitch_ctrl_eff, phys.yaw_ctrl_eff)
    return f"""function p = {name}_params()
% {name.upper()}_PARAMS  Physical parameters for {name} (fixed-wing).
% Generated by spectra-flight (--to matlab). All values in SI units (NED / body FRD).

p = struct();
p.vehicle = {_mstr(name)};
p.type = 'fixed_wing';
p.g = {_mnum(G)};          % gravity [m/s^2]
p.rho0 = {_mnum(RHO_SEA_LEVEL)};      % sea-level reference air density [kg/m^3]

% Rigid body (body FRD)
p.mass = {_mnum(phys.mass_kg)};        % vehicle mass [kg]
p.I = diag({_mrow(phys.inertia)});  % inertia tensor [kg*m^2]
p.I_inv = inv(p.I);

% Wing geometry
p.wing = struct();
p.wing.area = {_mnum(phys.wing_area_m2)};         % S [m^2]
p.wing.span = {_mnum(phys.wing_span_m)};          % b [m]
p.wing.chord = {_mnum(phys.mean_chord_m)};        % mean aerodynamic chord [m]
p.wing.aspect_ratio = {_mnum(phys.aspect_ratio)}; % b^2 / S

% Aerodynamics & control derivatives
p.aero = struct();
p.aero.cd0 = {_mnum(phys.cd0)};                   % zero-lift drag coefficient
p.aero.induced_k = {_mnum(phys.induced_k)};       % induced drag factor k in C_D = C_D0 + k*C_L^2
p.aero.cd_beta = {_mnum(phys.cd_beta)};           % sideslip drag factor [1/rad^2]
p.aero.cl_0 = {_mnum(phys.cl_0)};                 % zero-alpha lift coefficient
p.aero.cl_alpha = {_mnum(phys.cl_alpha)};         % lift-curve slope [1/rad]
p.aero.cl_q = {_mnum(phys.cl_q)};                 % pitch-rate lift derivative [1/rad]
p.aero.cl_de = {_mnum(phys.cl_de)};               % elevator lift derivative
p.aero.cy_beta = {_mnum(phys.cy_beta)};           % side-force sideslip derivative [1/rad]
p.aero.cy_p = {_mnum(phys.cy_p)};                 % side-force roll-rate derivative [1/rad]
p.aero.cy_r = {_mnum(phys.cy_r)};                 % side-force yaw-rate derivative [1/rad]
p.aero.cy_dr = {_mnum(phys.cy_dr)};               % side-force rudder derivative
p.aero.cl_beta = {_mnum(phys.cl_beta)};           % dihedral effect C_l_beta [1/rad]
p.aero.cl_r = {_mnum(phys.cl_r)};                 % roll due to yaw rate C_l_r [1/rad]
p.aero.cl_da = {_mnum(phys.cl_da)};               % roll control derivative C_l_da
p.aero.cl_dr = {_mnum(phys.cl_dr)};               % rudder-to-roll derivative C_l_dr
p.aero.cm_0 = {_mnum(phys.cm_0)};                 % zero-alpha pitching moment C_m0
p.aero.cm_de = {_mnum(phys.cm_de)};               % pitch control derivative C_m_de
p.aero.cn_beta = {_mnum(phys.cn_beta)};           % directional stability C_n_beta [1/rad]
p.aero.cn_p = {_mnum(phys.cn_p)};                 % yaw due to roll rate C_n_p [1/rad]
p.aero.cn_da = {_mnum(phys.cn_da)};               % adverse yaw C_n_da
p.aero.cn_dr = {_mnum(phys.cn_dr)};               % yaw control derivative C_n_dr
p.aero.ctrl_eff = {_mrow(ctrl_eff)};  % [rad/s^2/Pa]
p.aero.damping_per_pa = {_mrow(phys.damping_per_pa)};  % [L_p, M_q, N_r] [m/(Pa*s^2)]
p.aero.pitch_alpha = {_mnum(pitch_alpha)};        % longitudinal static stability [rad/s^2/(Pa*rad)]

% Propulsion & trim reference
p.propulsion = struct('t_max', {_mnum(phys.t_max_n)});  % max forward thrust [N]
p.trim = struct();
p.trim.airspeed_m_s = {_mnum(phys.airspd_trim_m_s)};
p.trim.airspeed_min_m_s = {_mnum(phys.airspd_min_m_s)};
p.trim.airspeed_max_m_s = {_mnum(phys.airspd_max_m_s)};
p.trim.alpha_rad = {_mnum(alpha_trim)};
p.trim.throttle = {_mnum(thr_trim)};

{_fw_linear_m(phys)}end
"""


def _fw_dynamics_m(name: str) -> str:
    return f"""function [xdot, accel_body, omega_dot] = {name}_dynamics(x, u, wind_ned, rho, p)
%#codegen
% {name.upper()}_DYNAMICS  6-DOF rigid-body fixed-wing dynamics (NED / body FRD).
%
% State x (13x1):
%   x(1:3)   pos_ned [m]      North, East, Down
%   x(4:6)   vel_ned [m/s]    North, East, Down
%   x(7:10)  quat             [w; x; y; z] unit quaternion (body FRD -> NED)
%   x(11:13) omega [rad/s]    [p; q; r] body angular velocity
%
% Inputs:
%   u (4x1)         [da; de; dr; throttle], surfaces in [-1, 1], throttle in [0, 1]
%   wind_ned (3x1)  ambient wind in NED [m/s]
%   rho (scalar)    air density [kg/m^3]
%   p (struct)      from {name}_params()

vel_ned = x(4:6);
q = x(7:10);
omega = x(11:13);

q_norm = sqrt(q.' * q);
if q_norm > 1e-9
    qn = q / q_norm;
else
    qn = [1; 0; 0; 0];
end
qw = qn(1); qx = qn(2); qy = qn(3); qz = qn(4);

R = [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qw*qz),     2*(qx*qz + qw*qy);
     2*(qx*qy + qw*qz),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qw*qx);
     2*(qx*qz - qw*qy),     2*(qy*qz + qw*qx),     1 - 2*(qx*qx + qy*qy)];

da = min(max(u(1), -1.0), 1.0);
de = min(max(u(2), -1.0), 1.0);
dr = min(max(u(3), -1.0), 1.0);
thr = min(max(u(4), 0.0), 1.0);

v_air = R.' * (vel_ned - wind_ned(:));
V = sqrt(v_air.' * v_air);
V_safe = max(V, 1.0);
qbar = 0.5 * max(rho, 0.1) * V * V;
alpha = atan2(v_air(3), max(v_air(1), 0.5));
if V > 0.5
    beta = asin(min(max(v_air(2) / V_safe, -1.0), 1.0));
else
    beta = 0.0;
end
p_hat = omega(1) * p.wing.span / (2.0 * V_safe);
q_hat = omega(2) * p.wing.chord / (2.0 * V_safe);
r_hat = omega(3) * p.wing.span / (2.0 * V_safe);

CL = p.aero.cl_0 + p.aero.cl_alpha * alpha + p.aero.cl_q * q_hat + p.aero.cl_de * de;
CD = p.aero.cd0 + p.aero.induced_k * CL * CL + p.aero.cd_beta * beta * beta;
CY = p.aero.cy_beta * beta + p.aero.cy_p * p_hat + p.aero.cy_r * r_hat + p.aero.cy_dr * dr;
L = qbar * p.wing.area * CL;
D = qbar * p.wing.area * CD;
Y = qbar * p.wing.area * CY;
T = p.propulsion.t_max * thr;

ca = cos(alpha); sa = sin(alpha);
F_body = [T - D*ca + L*sa; Y; -D*sa - L*ca];
accel_body = F_body / p.mass;
vel_dot = R * accel_body + [0.0; 0.0; p.g];

wx = omega(1); wy = omega(2); wz = omega(3);
qdot = 0.5 * [-qx*wx - qy*wy - qz*wz;
               qw*wx + qy*wz - qz*wy;
               qw*wy - qx*wz + qz*wx;
               qw*wz + qx*wy - qy*wx] + 10.0 * (1.0 - (q.' * q)) * q;

I_diag = [p.I(1,1); p.I(2,2); p.I(3,3)];
alpha_dot_aero = qbar * (p.aero.ctrl_eff(:) .* [da; de; dr] ...
    - (p.aero.damping_per_pa(:) / V_safe) .* omega ...
    + [0.0; p.aero.pitch_alpha * alpha; 0.0]);
tau_ext = qbar * p.wing.area * [
    p.wing.span * (p.aero.cl_beta * beta + p.aero.cl_r * r_hat + p.aero.cl_dr * dr);
    p.wing.chord * p.aero.cm_0;
    p.wing.span * (p.aero.cn_beta * beta + p.aero.cn_p * p_hat + p.aero.cn_da * da)
];
tau_aero = I_diag .* alpha_dot_aero + tau_ext;
omega_dot = p.I_inv * (tau_aero - cross(omega, p.I * omega));

xdot = [vel_ned; vel_dot; qdot; omega_dot];
end
"""


def _fw_simulate_m(name: str) -> str:
    return f"""% SIMULATE_{name.upper()}  Standalone 5 s cruise smoke test (MATLAB / GNU Octave).
p = {name}_params();

V0 = p.trim.airspeed_m_s;
a0 = p.trim.alpha_rad;
q0 = [cos(a0/2); 0; sin(a0/2); 0];
x0 = [0; 0; -50; V0; 0; 0; q0; 0; 0; 0];
u0 = [0; 0; 0; p.trim.throttle];
wind_ned = [0; 0; 0];
rho = p.rho0;

[t, X] = ode45(@(t, x) {name}_dynamics(x, u0, wind_ned, rho, p), [0, 5], x0);
fprintf('{name}: 5 s cruise check (V0=%.1f m/s) -> end altitude %.1f m, speed %.1f m/s\\n', ...
    V0, -X(end, 3), norm(X(end, 4:6)));
"""


def _export_fw(model: ModelFile, options: ExportOptions) -> Export:
    name = _matlab_ident(options.name or model.vehicle)
    phys, exported, assumed = fw_physical(model, options.mass_kg)
    dropped = [
        Note(
            "stall nonlinearity",
            "lift model is linear C_L = C_L0 + C_L_alpha * alpha without post-stall separation",
        ),
        Note(
            "servo lag",
            "control surface actuator lag and rate limits are not modelled in the reference block",
        ),
    ]
    if abs(phys.cy_beta) <= 0.0:
        dropped.insert(
            1,
            Note(
                "lateral side force",
                "aerodynamic side-force derivative C_Y(beta) is not identified and set to zero",
            ),
        )
    trim_init = (
        "V0 = p.trim.airspeed_m_s;\n"
        "a0 = p.trim.alpha_rad;\n"
        "x0 = [0; 0; -50; V0; 0; 0; cos(a0/2); 0; sin(a0/2); 0; 0; 0; 0];"
    )
    readme = f"""# {name} — MATLAB / Simulink Export (Fixed-Wing)

Generated by `spectra-flight` (`--to matlab`, {TARGET_VERSION}).

## Files

- `{name}_params.m` — physical parameters, wing geometry, drag polar, and aerodynamic derivatives
- `{name}_dynamics.m` — `%#codegen` 6-DOF rigid-body dynamics (`[xdot, accel_body, omega_dot]`)
- `build_{name}_simulink.m` — builds `{name}_simulink.slx` with a MATLAB Function block
- `simulate_{name}.m` — 5 s `ode45` cruise smoke test (MATLAB or GNU Octave)
- `manifest.json`, `MANIFEST.md` — full parameter provenance, assumptions, and dropped effects

## State & input layout

- **State `x` (13×1):** `pos_ned(1:3)`, `vel_ned(4:6)`, `quat(7:10)` (`[w;x;y;z]`), `omega(11:13)`.
- **Input `u` (4×1):** `[da; de; dr; throttle]` (control surfaces `[-1, 1]`, throttle `[0, 1]`).
"""
    files = {
        f"{name}_params.m": _fw_params_m(name, phys),
        f"{name}_dynamics.m": _fw_dynamics_m(name),
        f"build_{name}_simulink.m": _build_simulink_m(name, 13, 4, trim_init),
        f"simulate_{name}.m": _fw_simulate_m(name),
        "README.md": readme,
    }
    return Export(TARGET_VERSION, files, exported, assumed, dropped)


# --- VTOL export -----------------------------------------------------------------------------


def _vtol_params_m(name: str, vp: VTOLPhysical, c_volt: float) -> str:
    h, c = vp.hover, vp.cruise
    n = len(h.rotors)
    xs = [r[0] for r in h.rotors]
    ys = [r[1] for r in h.rotors]
    spins = [float(r[2]) for r in h.rotors]
    bx = math.inf if h.bcoef[0] is None else h.bcoef[0]
    by = math.inf if h.bcoef[1] is None else h.bcoef[1]
    kx = 0.0 if h.bcoef[0] is None else 1.0 / h.bcoef[0]
    ky = 0.0 if h.bcoef[1] is None else 1.0 / h.bcoef[1]
    mcoef = 0.0 if h.mcoef is None else h.mcoef
    mu_z = 0.0 if h.mu_z is None else h.mu_z
    lag_up = h.lag_up_s if h.lag_up_s is not None else h.lag_s
    lag_dn = h.lag_down_s if h.lag_down_s is not None else h.lag_s
    u_hover = _hover_esc_command(h.t_max_n, h.a, h.mass_kg, n)
    pitch_alpha = 0.0 if c.pitch_alpha is None else c.pitch_alpha
    rot_str = (
        "[0, 0, -1; 0, 1, 0; 1, 0, 0]"
        if vp.vtol_type == "tailsitter"
        else "eye(3)"
    )

    return f"""function p = {name}_params()
% {name.upper()}_PARAMS  Unified physical parameters for {name} (VTOL: {vp.vtol_type}).
% Generated by spectra-flight (--to matlab). All values in SI units (NED / hover MC body FRD).

p = struct();
p.vehicle = {_mstr(name)};
p.type = 'vtol';
p.vtol_type = {_mstr(vp.vtol_type)};
p.g = {_mnum(G)};
p.rho0 = {_mnum(RHO_SEA_LEVEL)};
p.v_trans_m_s = {_mnum(vp.v_trans_m_s)};
p.pusher_count = {vp.pusher_count};
p.pusher_indices = {_mrow([float(i) for i in vp.pusher_indices])};

% Rigid body in hover (MC) body FRD frame
p.mass = {_mnum(h.mass_kg)};
p.I = diag({_mrow(h.inertia)});
p.I_inv = inv(p.I);
% Rotation mapping hover MC body vectors -> cruise FW body vectors
p.rot_mc_to_fw = {rot_str};

% Hover (multicopter) subsystem
p.hover = struct();
p.hover.n_rotors = {n};
p.hover.t_max = {_mnum(h.t_max_n)};
p.hover.a = {_mnum(h.a)};
p.hover.kappa = {_mnum(h.kappa_m)};
p.hover.lag_s = {_mnum(h.lag_s)};
p.hover.tau_m_up = {_mnum(lag_up)};
p.hover.tau_m_down = {_mnum(lag_dn)};
p.hover.u_hover = {_mnum(u_hover)};
p.hover.rotors = struct('x', {_mrow(xs)}, 'y', {_mrow(ys)}, 'spin', {_mrow(spins)});
p.hover.mixer = [
    ones(1, p.hover.n_rotors);
    -p.hover.rotors.y;
    p.hover.rotors.x;
    p.hover.kappa * p.hover.rotors.spin
];
p.hover.damping = {_mrow(h.damping)};
p.hover.speed_moment = {_mrow(h.speed_moment)};
p.hover.drag = struct('bcoef_x', {_mnum(bx)}, 'bcoef_y', {_mnum(by)}, ...
    'k_x', {_mnum(kx)}, 'k_y', {_mnum(ky)}, 'mcoef', {_mnum(mcoef)}, 'mu_z', {_mnum(mu_z)});
p.hover.voltage_exponent = {_mnum(c_volt)};

% Cruise (fixed-wing) subsystem (in cruise FW body FRD frame)
p.cruise = struct();
p.cruise.I = diag({_mrow(c.inertia)});
p.cruise.wing = struct('area', {_mnum(c.wing_area_m2)}, 'span', {_mnum(c.wing_span_m)}, ...
    'chord', {_mnum(c.mean_chord_m)}, 'aspect_ratio', {_mnum(c.aspect_ratio)});
p.cruise.aero = struct( ...
    'cd0', {_mnum(c.cd0)}, 'induced_k', {_mnum(c.induced_k)}, 'cd_beta', {_mnum(c.cd_beta)}, ...
    'cl_0', {_mnum(c.cl_0)}, 'cl_alpha', {_mnum(c.cl_alpha)}, ...
    'cl_q', {_mnum(c.cl_q)}, 'cl_de', {_mnum(c.cl_de)}, ...
    'cy_beta', {_mnum(c.cy_beta)}, 'cy_p', {_mnum(c.cy_p)}, ...
    'cy_r', {_mnum(c.cy_r)}, 'cy_dr', {_mnum(c.cy_dr)}, ...
    'cl_beta', {_mnum(c.cl_beta)}, 'cl_r', {_mnum(c.cl_r)}, ...
    'cl_da', {_mnum(c.cl_da)}, 'cl_dr', {_mnum(c.cl_dr)}, ...
    'cm_0', {_mnum(c.cm_0)}, 'cm_de', {_mnum(c.cm_de)}, ...
    'cn_beta', {_mnum(c.cn_beta)}, 'cn_p', {_mnum(c.cn_p)}, ...
    'cn_da', {_mnum(c.cn_da)}, 'cn_dr', {_mnum(c.cn_dr)}, ...
    'ctrl_eff', {_mrow((c.roll_ctrl_eff, c.pitch_ctrl_eff, c.yaw_ctrl_eff))}, ...
    'damping_per_pa', {_mrow(c.damping_per_pa)}, ...
    'pitch_alpha', {_mnum(pitch_alpha)});
p.cruise.propulsion = struct('t_max', {_mnum(c.t_max_n)});
p.cruise.trim = struct('airspeed_m_s', {_mnum(c.airspd_trim_m_s)}, ...
    'airspeed_min_m_s', {_mnum(c.airspd_min_m_s)}, 'airspeed_max_m_s', {_mnum(c.airspd_max_m_s)});

{_vtol_linear_m(vp)}end
"""


def _vtol_dynamics_m(name: str, n_rotors: int) -> str:
    n_inputs = n_rotors + 5
    return f"""function [xdot, accel_body, omega_dot] = {name}_dynamics(x, u, wind_ned, rho, p)
%#codegen
% {name.upper()}_DYNAMICS  6-DOF unified VTOL dynamics (NED / hover MC body FRD).
%
% State x ({13 + n_rotors}x1):
%   x(1:3)        pos_ned [m]       North, East, Down
%   x(4:6)        vel_ned [m/s]     North, East, Down
%   x(7:10)       quat              [w; x; y; z] unit quaternion (hover MC body FRD -> NED)
%   x(11:13)      omega [rad/s]     body angular velocity in hover MC FRD
%   x(14:{13 + n_rotors})      u_mot             lagged lift-rotor ESC commands [0..1]
%
% Inputs u ({n_inputs}x1):
%   u(1:{n_rotors})        u_lift            lift-rotor ESC commands [0..1]
%   u({n_rotors + 1}:{n_rotors + 3})       [da; de; dr]      control surfaces [-1, 1]
%   u({n_rotors + 4})          throttle_pusher   pusher throttle [0, 1]
%   u({n_rotors + 5})          blend             0 = pure hover, 1 = pure cruise

vel_ned = x(4:6);
q = x(7:10);
omega = x(11:13);
u_mot = x(14:{13 + n_rotors});

q_norm = sqrt(q.' * q);
if q_norm > 1e-9
    qn = q / q_norm;
else
    qn = [1; 0; 0; 0];
end
qw = qn(1); qx = qn(2); qy = qn(3); qz = qn(4);

R = [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qw*qz),     2*(qx*qz + qw*qy);
     2*(qx*qy + qw*qz),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qw*qx);
     2*(qx*qz - qw*qy),     2*(qy*qz + qw*qx),     1 - 2*(qx*qx + qy*qy)];

u_lift_cmd = min(max(u(1:{n_rotors}), 0.0), 1.0);
da = min(max(u({n_rotors + 1}), -1.0), 1.0);
de = min(max(u({n_rotors + 2}), -1.0), 1.0);
dr = min(max(u({n_rotors + 3}), -1.0), 1.0);
thr_p = min(max(u({n_rotors + 4}), 0.0), 1.0);
blend = min(max(u({n_rotors + 5}), 0.0), 1.0);

% --- Hover (MC) lift rotors & drag ---
u_eff = min(max(u_mot(:), 0.0), 1.0);
tau_vec = p.hover.tau_m_down * ones(size(u_lift_cmd));
tau_vec(u_lift_cmd > u_eff) = p.hover.tau_m_up;
u_mot_dot = zeros({n_rotors}, 1);
active_lag = tau_vec > 1e-6;
u_mot_dot(active_lag) = (u_lift_cmd(active_lag) - u_eff(active_lag)) ./ tau_vec(active_lag);
u_eff(~active_lag) = u_lift_cmd(~active_lag);
f_r = (1.0 - p.hover.a) * u_eff + p.hover.a * (u_eff .^ 2);
wrench = p.hover.mixer * (p.hover.t_max * f_r);
F_hover = [0.0; 0.0; -wrench(1)];

v_air_mc = R.' * (vel_ned - wind_ned(:));
ux = v_air_mc(1); uy = v_air_mc(2); uz = v_air_mc(3);
tau_speed_mc = [p.hover.speed_moment(1) * uy; p.hover.speed_moment(2) * ux; 0.0];
tau_hover = wrench(2:4) + (1.0 - blend) * (tau_speed_mc - p.hover.damping(:) .* omega);
v_norm = sqrt(ux*ux + uy*uy + uz*uz);
v_xy = sqrt(ux*ux + uy*uy);
if v_xy > 1e-6
    k_eff = sqrt((p.hover.drag.k_x * ux)^2 + (p.hover.drag.k_y * uy)^2) / v_xy;
else
    k_eff = 0.0;
end
rho_scale = sqrt(max(rho, 0.1) / p.rho0);
F_drag_mc = p.mass * [ -0.5 * rho * k_eff * ux * v_norm - p.hover.drag.mcoef * rho_scale * ux;
                       -0.5 * rho * k_eff * uy * v_norm - p.hover.drag.mcoef * rho_scale * uy;
                       -p.hover.drag.mu_z * uz ];

% --- Cruise (FW) aerodynamics & pusher (mapped through rot_mc_to_fw for tailsitters) ---
v_air_fw = p.rot_mc_to_fw * v_air_mc;
omega_fw = p.rot_mc_to_fw * omega;
V_fw = sqrt(v_air_fw.' * v_air_fw);
V_safe = max(V_fw, 1.0);
qbar = 0.5 * max(rho, 0.1) * V_fw * V_fw;
alpha = atan2(v_air_fw(3), max(v_air_fw(1), 0.5));
if V_fw > 0.5
    beta = asin(min(max(v_air_fw(2) / V_safe, -1.0), 1.0));
else
    beta = 0.0;
end
p_hat = omega_fw(1) * p.cruise.wing.span / (2.0 * V_safe);
q_hat = omega_fw(2) * p.cruise.wing.chord / (2.0 * V_safe);
r_hat = omega_fw(3) * p.cruise.wing.span / (2.0 * V_safe);
CL = p.cruise.aero.cl_0 + p.cruise.aero.cl_alpha * alpha ...
    + p.cruise.aero.cl_q * q_hat + p.cruise.aero.cl_de * de;
CD = p.cruise.aero.cd0 + p.cruise.aero.induced_k * CL * CL + p.cruise.aero.cd_beta * beta * beta;
CY = p.cruise.aero.cy_beta * beta + p.cruise.aero.cy_p * p_hat ...
    + p.cruise.aero.cy_r * r_hat + p.cruise.aero.cy_dr * dr;
L = qbar * p.cruise.wing.area * CL;
D = qbar * p.cruise.wing.area * CD;
Y = qbar * p.cruise.wing.area * CY;
T_p = p.cruise.propulsion.t_max * thr_p;
ca = cos(alpha); sa = sin(alpha);
F_cruise_fw = [T_p - D*ca + L*sa; Y; -D*sa - L*ca];

I_fw_diag = [p.cruise.I(1,1); p.cruise.I(2,2); p.cruise.I(3,3)];
tau_cruise_fw = I_fw_diag .* (qbar * (p.cruise.aero.ctrl_eff(:) .* [da; de; dr] ...
    - (p.cruise.aero.damping_per_pa(:) / V_safe) .* omega_fw ...
    + [0.0; p.cruise.aero.pitch_alpha * alpha; 0.0]));
tau_cruise_ext = qbar * p.cruise.wing.area * [
    p.cruise.wing.span * (p.cruise.aero.cl_beta * beta + p.cruise.aero.cl_r * r_hat ...
        + p.cruise.aero.cl_dr * dr);
    p.cruise.wing.chord * p.cruise.aero.cm_0;
    p.cruise.wing.span * (p.cruise.aero.cn_beta * beta + p.cruise.aero.cn_p * p_hat ...
        + p.cruise.aero.cn_da * da)
];
tau_cruise_fw = tau_cruise_fw + tau_cruise_ext;

F_total = F_hover + (1.0 - blend) * F_drag_mc + blend * (p.rot_mc_to_fw.' * F_cruise_fw);
tau_total = tau_hover + blend * (p.rot_mc_to_fw.' * tau_cruise_fw);

accel_body = F_total / p.mass;
vel_dot = R * accel_body + [0.0; 0.0; p.g];

wx = omega(1); wy = omega(2); wz = omega(3);
qdot = 0.5 * [-qx*wx - qy*wy - qz*wz;
               qw*wx + qy*wz - qz*wy;
               qw*wy - qx*wz + qz*wx;
               qw*wz + qx*wy - qy*wx] + 10.0 * (1.0 - (q.' * q)) * q;

omega_dot = p.I_inv * (tau_total - cross(omega, p.I * omega));
xdot = [vel_ned; vel_dot; qdot; omega_dot; u_mot_dot];
end
"""


def _vtol_simulate_m(name: str, n_rotors: int) -> str:
    return f"""% SIMULATE_{name.upper()}  Standalone 5 s hover smoke test (MATLAB / GNU Octave).
p = {name}_params();

u_lift0 = p.hover.u_hover * ones({n_rotors}, 1);
u0 = [u_lift0; 0; 0; 0; 0; 0];  % blend = 0 (hover)
x0 = [0; 0; -15; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0; u_lift0];
wind_ned = [0; 0; 0];
rho = p.rho0;

[t, X] = ode45(@(t, x) {name}_dynamics(x, u0, wind_ned, rho, p), [0, 5], x0);
pos_end = X(end, 1:3);
fprintf('{name} (VTOL %s): 5 s hover check -> end pos [%.3f, %.3f, %.3f] m\\n', ...
    p.vtol_type, pos_end(1), pos_end(2), pos_end(3));
"""


def _export_vtol(model: ModelFile, options: ExportOptions) -> Export:
    name = _matlab_ident(options.name or model.vehicle)
    vp, exported, assumed = vtol_physical(model, options.mass_kg)
    c_volt, c_exp = _voltage_exponent(model)
    if c_exp is not None:
        exported.append(c_exp)

    dropped = [
        Note(
            "transition aerodynamics",
            "hover and cruise aerodynamics are blended linearly with input `blend` in [0, 1]; "
            "rotor-wing interference during transition is not fitted",
        ),
        Note(
            "stall nonlinearity",
            "cruise lift is linear C_L = C_L0 + C_L_alpha * alpha without post-stall separation",
        ),
    ]
    if vp.vtol_type == "tiltrotor":
        dropped.append(Note(
            "tiltrotor nacelles",
            "nacelle tilt kinematics are approximated via the scalar hover/cruise blend input",
        ))
    elif vp.vtol_type == "tailsitter":
        dropped.append(Note(
            "tailsitter transition",
            "tailsitter cruise aerodynamics use the 90 deg MC->FW rotation matrix p.rot_mc_to_fw, "
            "while transition pitch-over rotor-wash over the wing is not modelled",
        ))

    n = len(vp.hover.rotors)
    n_inputs = n + 5
    trim_init = (
        f"u_lift0 = p.hover.u_hover * ones({n}, 1);\n"
        "x0 = [0; 0; -15; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0; u_lift0];"
    )
    readme = f"""# {name} — MATLAB / Simulink Export (VTOL: {vp.vtol_type})

Generated by `spectra-flight` (`--to matlab`, {TARGET_VERSION}).

## Files

- `{name}_params.m` — unified hover + cruise SI parameter struct (`p.hover`, `p.cruise`)
- `{name}_dynamics.m` — `%#codegen` 6-DOF VTOL dynamics in hover MC body FRD
- `build_{name}_simulink.m` — builds `{name}_simulink.slx` with a MATLAB Function block
- `simulate_{name}.m` — 5 s `ode45` hover trim smoke test (MATLAB or GNU Octave)
- `manifest.json`, `MANIFEST.md` — full parameter provenance, assumptions, and dropped effects

## State & input layout

- **State `x` ({13 + n}×1):** `pos_ned(1:3)`, `vel_ned(4:6)`, `quat(7:10)`,
  `omega(11:13)`, `u_mot(14:{13 + n})`.
- **Input `u` ({n_inputs}×1):** `[u_lift(1:{n}); da; de; dr; throttle_pusher; blend]`
  (`blend` 0 = hover, 1 = cruise).
"""
    files = {
        f"{name}_params.m": _vtol_params_m(name, vp, c_volt),
        f"{name}_dynamics.m": _vtol_dynamics_m(name, n),
        f"build_{name}_simulink.m": _build_simulink_m(name, 13 + n, n_inputs, trim_init),
        f"simulate_{name}.m": _vtol_simulate_m(name, n),
        "README.md": readme,
    }
    return Export(TARGET_VERSION, files, exported, assumed, dropped)


# --- entry point -----------------------------------------------------------------------------


def export(model: ModelFile, options: ExportOptions) -> Export:
    """Export a multicopter, fixed-wing, or VTOL ModelFile to MATLAB / Simulink."""
    if model.type == "multicopter":
        return _export_mc(model, options)
    if model.type == "fixed_wing":
        return _export_fw(model, options)
    if model.type == "vtol":
        return _export_vtol(model, options)
    raise ExportError(f"MATLAB/Simulink export does not support model type {model.type!r}")
