"""Unified authoritative 6-DOF vehicle dynamics engine (NED / body FRD).

Provides a single canonical Python implementation of the nonlinear 6-DOF equations shared
across simulation, validation, output-error refinement, linearization, and simulator export
verification:
- ``MulticopterDynamics``: asymmetric motor lag, thrust curve + battery voltage exponent,
  air-relative velocity, PX4 EKF2 blended drag + momentum drag + vertical drag, speed stability
  moments, rotational damping, and full Euler gyroscopic coupling (-omega x I*omega).
- ``FixedWingDynamics``: air-relative alpha/qbar, linear lift & parabolic drag polar, pusher
  thrust, dynamic-pressure-scaled control effectiveness & stabilizing aerodynamic damping,
  pitch stiffness, and Euler rigid-body coupling.
- ``VTOLDynamics``: continuous hover/cruise blend supporting standard, tiltrotor, and
  tailsitter (R_y(-90 deg) body-frame rotation) configurations.
"""

from __future__ import annotations

import math
import re
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Protocol

import numpy as np

from .export import ExportOptions, matlab
from .export.fw_physical import FWPhysical, fw_physical
from .export.physical import Physical, physical
from .export.vtol_physical import VTOLPhysical, vtol_physical
from .model_file import ModelFile

G = 9.80665
RHO_SEA_LEVEL = 1.225
_R_MC_TO_FW_TAILSITTER = np.array(
    [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]], dtype=np.float64
)


class VehicleDynamics(Protocol):
    """Common protocol for any 6-DOF dynamics model."""

    @property
    def state_dim(self) -> int: ...

    @property
    def input_dim(self) -> int: ...

    def derivatives(
        self,
        x: np.ndarray,
        u: np.ndarray,
        wind_ned: np.ndarray | None = None,
        rho: float = RHO_SEA_LEVEL,
        v_ratio: float = 1.0,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]: ...


def _quat_to_dcm(q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Normalize unit quaternion [w, x, y, z] and return (qn, R_bn: body FRD -> NED)."""
    norm = float(np.linalg.norm(q))
    qn = q / norm if norm > 1e-9 else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    qw, qx, qy, qz = float(qn[0]), float(qn[1]), float(qn[2]), float(qn[3])
    r = np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qw * qz), 2.0 * (qx * qz + qw * qy)],
            [2.0 * (qx * qy + qw * qz), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qw * qx)],
            [2.0 * (qx * qz - qw * qy), 2.0 * (qy * qz + qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )
    return qn, r


def _quat_dot(q: np.ndarray, omega: np.ndarray) -> np.ndarray:
    """Quaternion kinematics with Baumgarte unit-norm stabilization."""
    qw, qx, qy, qz = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    wx, wy, wz = float(omega[0]), float(omega[1]), float(omega[2])
    qd = 0.5 * np.array(
        [
            -qx * wx - qy * wy - qz * wz,
            qw * wx + qy * wz - qz * wy,
            qw * wy - qx * wz + qz * wx,
            qw * wz + qx * wy - qy * wx,
        ],
        dtype=np.float64,
    )
    return qd + 10.0 * (1.0 - float(np.dot(q, q))) * q


@dataclass(frozen=True)
class MulticopterDynamics:
    """6-DOF nonlinear multicopter dynamics matching Spectra-Flight physical & MATLAB models."""

    mass_kg: float
    inertia: np.ndarray  # (3,) [I_xx, I_yy, I_zz] kg*m^2
    t_max_n: float
    a: float
    kappa_m: float
    tau_m_up: float
    tau_m_down: float
    rotors_x: np.ndarray  # (N,)
    rotors_y: np.ndarray  # (N,)
    rotors_spin: np.ndarray  # (N,)
    damping: np.ndarray  # (3,) N*m*s/rad
    speed_moment: np.ndarray  # (2,) N*m/(m/s)
    k_drag: np.ndarray  # (2,) 1/bcoef_x, 1/bcoef_y [m^2/kg]
    mcoef: float  # 1/s
    mu_z: float  # 1/s
    voltage_exponent: float = 0.0

    @classmethod
    def from_physical(cls, phys: Physical, voltage_exponent: float = 0.0) -> MulticopterDynamics:
        xs = np.array([r[0] for r in phys.rotors], dtype=np.float64)
        ys = np.array([r[1] for r in phys.rotors], dtype=np.float64)
        spins = np.array([float(r[2]) for r in phys.rotors], dtype=np.float64)
        kx = 0.0 if phys.bcoef[0] is None else 1.0 / float(phys.bcoef[0])
        ky = 0.0 if phys.bcoef[1] is None else 1.0 / float(phys.bcoef[1])
        tau_up = phys.lag_up_s if phys.lag_up_s is not None else phys.lag_s
        tau_dn = phys.lag_down_s if phys.lag_down_s is not None else phys.lag_s
        return cls(
            mass_kg=float(phys.mass_kg),
            inertia=np.array(phys.inertia, dtype=np.float64),
            t_max_n=float(phys.t_max_n),
            a=float(phys.a),
            kappa_m=float(phys.kappa_m),
            tau_m_up=float(tau_up),
            tau_m_down=float(tau_dn),
            rotors_x=xs,
            rotors_y=ys,
            rotors_spin=spins,
            damping=np.array(phys.damping, dtype=np.float64),
            speed_moment=np.array(phys.speed_moment, dtype=np.float64),
            k_drag=np.array([kx, ky], dtype=np.float64),
            mcoef=0.0 if phys.mcoef is None else float(phys.mcoef),
            mu_z=0.0 if phys.mu_z is None else float(phys.mu_z),
            voltage_exponent=float(voltage_exponent),
        )

    @property
    def n_rotors(self) -> int:
        return len(self.rotors_x)

    @property
    def state_dim(self) -> int:
        return 13 + self.n_rotors

    @property
    def input_dim(self) -> int:
        return self.n_rotors

    @property
    def mixer(self) -> np.ndarray:
        return np.vstack(
            [
                np.ones(self.n_rotors, dtype=np.float64),
                -self.rotors_y,
                self.rotors_x,
                self.kappa_m * self.rotors_spin,
            ]
        )

    def hover_esc(self) -> float:
        f_req = (self.mass_kg * G) / max(self.n_rotors * self.t_max_n, 1e-9)
        f_req = min(max(f_req, 0.0), 1.0)
        if self.a <= 1e-9:
            return f_req
        disc = (1.0 - self.a) ** 2 + 4.0 * self.a * f_req
        return min(max((-(1.0 - self.a) + math.sqrt(max(disc, 0.0))) / (2.0 * self.a), 0.0), 1.0)

    def hover_command(self) -> np.ndarray:
        return np.full(self.n_rotors, self.hover_esc(), dtype=np.float64)

    def hover_state(self, pos_ned: Sequence[float] = (0.0, 0.0, -10.0)) -> np.ndarray:
        x = np.zeros(self.state_dim, dtype=np.float64)
        x[0:3] = pos_ned
        x[6] = 1.0  # unit quaternion [1, 0, 0, 0]
        x[13:] = self.hover_esc()
        return x

    def derivatives(
        self,
        x: np.ndarray,
        u: np.ndarray,
        wind_ned: np.ndarray | None = None,
        rho: float = RHO_SEA_LEVEL,
        v_ratio: float = 1.0,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        vel_ned = np.asarray(x[3:6], dtype=np.float64)
        q = np.asarray(x[6:10], dtype=np.float64)
        omega = np.asarray(x[10:13], dtype=np.float64)
        u_mot = np.asarray(x[13 : 13 + self.n_rotors], dtype=np.float64)
        w_ned = np.zeros(3, dtype=np.float64) if wind_ned is None else np.asarray(wind_ned, float)

        qn, r_bn = _quat_to_dcm(q)

        # Asymmetric first-order motor lag
        u_cmd = np.clip(np.asarray(u, dtype=np.float64), 0.0, 1.0)
        u_eff = np.clip(u_mot, 0.0, 1.0)
        tau_vec = np.where(u_cmd > u_eff, self.tau_m_up, self.tau_m_down)
        u_mot_dot = np.zeros(self.n_rotors, dtype=np.float64)
        active = tau_vec > 1e-6
        u_mot_dot[active] = (u_cmd[active] - u_eff[active]) / tau_vec[active]
        u_eff = np.where(active, u_eff, u_cmd)

        v_scale = (
            max(float(v_ratio), 0.1) ** self.voltage_exponent
            if self.voltage_exponent
            else 1.0
        )
        f_r = ((1.0 - self.a) * u_eff + self.a * u_eff * u_eff) * v_scale
        t_r = self.t_max_n * f_r
        wrench = self.mixer @ t_r
        t_tot = float(wrench[0])
        tau_rot = wrench[1:4]

        # Air-relative velocity & PX4 EKF2 blended drag
        v_air = r_bn.T @ (vel_ned - w_ned)
        ux, uy, uz = float(v_air[0]), float(v_air[1]), float(v_air[2])
        v_norm = math.sqrt(ux * ux + uy * uy + uz * uz)
        v_xy = math.hypot(ux, uy)
        if v_xy > 1e-6:
            k_eff = math.hypot(float(self.k_drag[0]) * ux, float(self.k_drag[1]) * uy) / v_xy
        else:
            k_eff = 0.0
        rho_scale = math.sqrt(max(float(rho), 0.1) / RHO_SEA_LEVEL)
        a_drag = np.array(
            [
                -0.5 * rho * k_eff * ux * v_norm - self.mcoef * rho_scale * ux,
                -0.5 * rho * k_eff * uy * v_norm - self.mcoef * rho_scale * uy,
                -self.mu_z * uz,
            ],
            dtype=np.float64,
        )
        accel_body = np.array([0.0, 0.0, -t_tot / self.mass_kg], dtype=np.float64) + a_drag
        vel_dot = r_bn @ accel_body + np.array([0.0, 0.0, G], dtype=np.float64)

        # Quaternion kinematics & Euler rigid-body rotational dynamics
        qdot = _quat_dot(qn, omega)
        tau_speed = np.array(
            [float(self.speed_moment[0]) * uy, float(self.speed_moment[1]) * ux, 0.0],
            dtype=np.float64,
        )
        tau_total = tau_rot + tau_speed - self.damping * omega
        omega_dot = (tau_total - np.cross(omega, self.inertia * omega)) / self.inertia

        xdot = np.concatenate([vel_ned, vel_dot, qdot, omega_dot, u_mot_dot])
        return xdot, accel_body, omega_dot


@dataclass(frozen=True)
class FixedWingDynamics:
    """6-DOF nonlinear fixed-wing dynamics matching FWPhysical and MATLAB export."""

    mass_kg: float
    inertia: np.ndarray  # (3,) kg*m^2
    wing_area_m2: float
    cl_0: float
    cl_alpha: float
    cd0: float
    induced_k: float
    t_max_n: float
    ctrl_eff: np.ndarray  # (3,) rad/s^2/Pa for [da, de, dr]
    damping_per_pa: np.ndarray  # (3,) m/(Pa*s^2) positive stabilizing [Lp, Mq, Nr]
    pitch_alpha: float  # rad/s^2/(Pa*rad)
    wing_span_m: float = 1.80
    mean_chord_m: float | None = None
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

    @classmethod
    def from_fw_physical(cls, phys: FWPhysical) -> FixedWingDynamics:
        return cls(
            mass_kg=float(phys.mass_kg),
            inertia=np.array(phys.inertia, dtype=np.float64),
            wing_area_m2=float(phys.wing_area_m2),
            cl_0=float(phys.cl_0),
            cl_alpha=float(phys.cl_alpha),
            cd0=float(phys.cd0),
            induced_k=float(phys.induced_k),
            t_max_n=float(phys.t_max_n),
            ctrl_eff=np.array(
                [phys.roll_ctrl_eff, phys.pitch_ctrl_eff, phys.yaw_ctrl_eff], dtype=np.float64
            ),
            damping_per_pa=np.array(phys.damping_per_pa, dtype=np.float64),
            pitch_alpha=0.0 if phys.pitch_alpha is None else float(phys.pitch_alpha),
            wing_span_m=float(phys.wing_span_m),
            mean_chord_m=float(phys.mean_chord_m),
            cl_q=float(phys.cl_q),
            cl_de=float(phys.cl_de),
            cd_beta=float(phys.cd_beta),
            cm_0=float(phys.cm_0),
            cy_beta=float(phys.cy_beta),
            cy_p=float(phys.cy_p),
            cy_r=float(phys.cy_r),
            cy_dr=float(phys.cy_dr),
            cl_beta=float(phys.cl_beta),
            cl_r=float(phys.cl_r),
            cl_dr=float(phys.cl_dr),
            cn_beta=float(phys.cn_beta),
            cn_p=float(phys.cn_p),
            cn_da=float(phys.cn_da),
        )

    @classmethod
    def from_coefficients(
        cls,
        *,
        mass_kg: float,
        inertia: Sequence[float] | np.ndarray,
        wing_area_m2: float,
        wing_span_m: float,
        mean_chord_m: float | None = None,
        t_max_n: float = 15.0,
        cl_0: float = 0.2,
        cl_alpha: float = 4.5,
        cl_q: float = 0.0,
        cl_de: float = 0.0,
        cd0: float = 0.04,
        induced_k: float = 0.06,
        cd_beta: float = 0.0,
        cm_0: float = 0.0,
        cm_alpha: float = -0.5,
        cm_q: float = -8.0,
        cm_de: float = -0.8,
        cy_beta: float = 0.0,
        cy_p: float = 0.0,
        cy_r: float = 0.0,
        cy_dr: float = 0.0,
        cl_beta: float = 0.0,
        cl_p: float = -0.4,
        cl_r: float = 0.0,
        cl_da: float = 0.15,
        cl_dr: float = 0.0,
        cn_beta: float = 0.0,
        cn_p: float = 0.0,
        cn_r: float = -0.15,
        cn_da: float = 0.0,
        cn_dr: float = -0.10,
    ) -> FixedWingDynamics:
        """Construct FixedWingDynamics directly from dimensionless 6-component derivatives."""
        iner = np.asarray(inertia, dtype=np.float64)
        s = float(wing_area_m2)
        b = float(wing_span_m)
        c = float(mean_chord_m) if mean_chord_m is not None else s / max(b, 1e-6)
        ctrl_eff = np.array([
            s * b * cl_da / iner[0],
            s * c * cm_de / iner[1],
            s * b * cn_dr / iner[2],
        ], dtype=np.float64)
        damping_per_pa = np.array([
            -s * b * b * cl_p / (2.0 * iner[0]),
            -s * c * c * cm_q / (2.0 * iner[1]),
            -s * b * b * cn_r / (2.0 * iner[2]),
        ], dtype=np.float64)
        pitch_alpha = s * c * cm_alpha / iner[1]
        return cls(
            mass_kg=float(mass_kg),
            inertia=iner,
            wing_area_m2=s,
            cl_0=float(cl_0),
            cl_alpha=float(cl_alpha),
            cd0=float(cd0),
            induced_k=float(induced_k),
            t_max_n=float(t_max_n),
            ctrl_eff=ctrl_eff,
            damping_per_pa=damping_per_pa,
            pitch_alpha=float(pitch_alpha),
            wing_span_m=b,
            mean_chord_m=c,
            cl_q=float(cl_q),
            cl_de=float(cl_de),
            cd_beta=float(cd_beta),
            cm_0=float(cm_0),
            cy_beta=float(cy_beta),
            cy_p=float(cy_p),
            cy_r=float(cy_r),
            cy_dr=float(cy_dr),
            cl_beta=float(cl_beta),
            cl_r=float(cl_r),
            cl_dr=float(cl_dr),
            cn_beta=float(cn_beta),
            cn_p=float(cn_p),
            cn_da=float(cn_da),
        )

    @property
    def state_dim(self) -> int:
        return 13

    @property
    def input_dim(self) -> int:
        return 4  # [da, de, dr, throttle]

    def aero_wrench(
        self,
        v_air: np.ndarray,
        omega: np.ndarray,
        u: np.ndarray,
        rho: float = RHO_SEA_LEVEL,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Compute body-frame aerodynamic + propulsion (force_body, tau_aero)."""
        da = float(np.clip(u[0], -1.0, 1.0))
        de = float(np.clip(u[1], -1.0, 1.0))
        dr = float(np.clip(u[2], -1.0, 1.0))
        thr = float(np.clip(u[3], 0.0, 1.0))

        v_mag = float(np.linalg.norm(v_air))
        v_safe = max(v_mag, 1.0)
        qbar = 0.5 * max(float(rho), 0.1) * v_mag * v_mag
        alpha = math.atan2(float(v_air[2]), max(float(v_air[0]), 0.5))
        beta = (
            math.asin(min(max(float(v_air[1]) / v_safe, -1.0), 1.0))
            if v_mag > 0.5
            else 0.0
        )
        b = float(self.wing_span_m)
        c = (
            float(self.mean_chord_m)
            if self.mean_chord_m is not None
            else self.wing_area_m2 / max(b, 1e-6)
        )
        p_hat = float(omega[0]) * b / (2.0 * v_safe)
        q_hat = float(omega[1]) * c / (2.0 * v_safe)
        r_hat = float(omega[2]) * b / (2.0 * v_safe)

        cl = self.cl_0 + self.cl_alpha * alpha + self.cl_q * q_hat + self.cl_de * de
        cd = self.cd0 + self.induced_k * cl * cl + self.cd_beta * beta * beta
        cy = self.cy_beta * beta + self.cy_p * p_hat + self.cy_r * r_hat + self.cy_dr * dr
        lift = qbar * self.wing_area_m2 * cl
        drag = qbar * self.wing_area_m2 * cd
        side = qbar * self.wing_area_m2 * cy
        thrust = self.t_max_n * thr

        ca, sa = math.cos(alpha), math.sin(alpha)
        f_body = np.array([thrust - drag * ca + lift * sa, side, -drag * sa - lift * ca])

        alpha_dot_aero = qbar * (
            self.ctrl_eff * np.array([da, de, dr], dtype=np.float64)
            - (self.damping_per_pa / v_safe) * omega
            + np.array([0.0, self.pitch_alpha * alpha, 0.0], dtype=np.float64)
        )
        tau_ext = qbar * self.wing_area_m2 * np.array(
            [
                b * (self.cl_beta * beta + self.cl_r * r_hat + self.cl_dr * dr),
                c * self.cm_0,
                b * (self.cn_beta * beta + self.cn_p * p_hat + self.cn_da * da),
            ],
            dtype=np.float64,
        )
        tau_aero = self.inertia * alpha_dot_aero + tau_ext
        return f_body, tau_aero

    def derivatives(
        self,
        x: np.ndarray,
        u: np.ndarray,
        wind_ned: np.ndarray | None = None,
        rho: float = RHO_SEA_LEVEL,
        v_ratio: float = 1.0,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        del v_ratio
        vel_ned = np.asarray(x[3:6], dtype=np.float64)
        q = np.asarray(x[6:10], dtype=np.float64)
        omega = np.asarray(x[10:13], dtype=np.float64)
        w_ned = np.zeros(3, dtype=np.float64) if wind_ned is None else np.asarray(wind_ned, float)

        qn, r_bn = _quat_to_dcm(q)
        v_air = r_bn.T @ (vel_ned - w_ned)
        f_body, tau_aero = self.aero_wrench(v_air, omega, np.asarray(u, dtype=np.float64), rho)
        accel_body = f_body / self.mass_kg
        vel_dot = r_bn @ accel_body + np.array([0.0, 0.0, G], dtype=np.float64)
        qdot = _quat_dot(qn, omega)
        omega_dot = (tau_aero - np.cross(omega, self.inertia * omega)) / self.inertia
        xdot = np.concatenate([vel_ned, vel_dot, qdot, omega_dot])
        return xdot, accel_body, omega_dot


@dataclass(frozen=True)
class VTOLDynamics:
    """Unified 6-DOF VTOL dynamics combining hover multicopter and cruise fixed-wing physics.

    State: hover-frame x (13 + n_lift_rotors).
    Input: u = [u_lift (n_rotors), da, de, dr, pusher_throttle, blend_lambda in [0, 1]].
    """

    hover: MulticopterDynamics
    cruise: FixedWingDynamics
    vtol_type: str = "standard"

    @classmethod
    def from_vtol_physical(cls, phys: VTOLPhysical) -> VTOLDynamics:
        return cls(
            hover=MulticopterDynamics.from_physical(phys.hover),
            cruise=FixedWingDynamics.from_fw_physical(phys.cruise),
            vtol_type=phys.vtol_type,
        )

    @property
    def state_dim(self) -> int:
        return self.hover.state_dim

    @property
    def input_dim(self) -> int:
        return self.hover.n_rotors + 5

    def derivatives(
        self,
        x: np.ndarray,
        u: np.ndarray,
        wind_ned: np.ndarray | None = None,
        rho: float = RHO_SEA_LEVEL,
        v_ratio: float = 1.0,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        n_r = self.hover.n_rotors
        u_arr = np.asarray(u, dtype=np.float64)
        u_lift = u_arr[:n_r]
        u_fw = u_arr[n_r : n_r + 4]
        lam = float(np.clip(u_arr[n_r + 4], 0.0, 1.0))

        # Hover contribution (rotors always active; hover drag & damping weighted by 1 - lam)
        xdot_h, acc_h, _ = self.hover.derivatives(x, u_lift, wind_ned=wind_ned, rho=rho,
                                                  v_ratio=v_ratio)
        if lam <= 1e-12:
            return xdot_h, acc_h, xdot_h[10:13]

        vel_ned = np.asarray(x[3:6], dtype=np.float64)
        q = np.asarray(x[6:10], dtype=np.float64)
        omega = np.asarray(x[10:13], dtype=np.float64)
        w_ned = np.zeros(3, dtype=np.float64) if wind_ned is None else np.asarray(wind_ned, float)
        qn, r_bn = _quat_to_dcm(q)
        v_air_mc = r_bn.T @ (vel_ned - w_ned)

        # Transform velocity & angular velocity into cruise FW frame for tailsitter
        if self.vtol_type == "tailsitter":
            v_air_fw = _R_MC_TO_FW_TAILSITTER @ v_air_mc
            omega_fw = _R_MC_TO_FW_TAILSITTER @ omega
            f_fw, tau_fw = self.cruise.aero_wrench(v_air_fw, omega_fw, u_fw, rho)
            f_fw_mc = _R_MC_TO_FW_TAILSITTER.T @ f_fw
            tau_fw_mc = _R_MC_TO_FW_TAILSITTER.T @ tau_fw
        else:
            f_fw_mc, tau_fw_mc = self.cruise.aero_wrench(v_air_mc, omega, u_fw, rho)

        # Extract pure rotor force & moment from hover derivative at zero wind/damping
        u_mot_dot = xdot_h[13:]
        u_mot = np.clip(np.asarray(x[13 : 13 + n_r], dtype=np.float64), 0.0, 1.0)
        v_scale = (
            max(float(v_ratio), 0.1) ** self.hover.voltage_exponent
            if self.hover.voltage_exponent
            else 1.0
        )
        f_r = ((1.0 - self.hover.a) * u_mot + self.hover.a * u_mot * u_mot) * v_scale
        wrench_r = self.hover.mixer @ (self.hover.t_max_n * f_r)
        a_rotors = np.array([0.0, 0.0, -float(wrench_r[0]) / self.hover.mass_kg])
        a_drag_h = acc_h - a_rotors

        accel_body = a_rotors + (1.0 - lam) * a_drag_h + lam * (f_fw_mc / self.hover.mass_kg)
        vel_dot = r_bn @ accel_body + np.array([0.0, 0.0, G], dtype=np.float64)
        qdot = _quat_dot(qn, omega)

        tau_hover_aero = (
            np.array(
                [
                    float(self.hover.speed_moment[0]) * float(v_air_mc[1]),
                    float(self.hover.speed_moment[1]) * float(v_air_mc[0]),
                    0.0,
                ]
            )
            - self.hover.damping * omega
        )
        tau_total = wrench_r[1:4] + (1.0 - lam) * tau_hover_aero + lam * tau_fw_mc
        omega_dot = (
            tau_total - np.cross(omega, self.hover.inertia * omega)
        ) / self.hover.inertia
        xdot = np.concatenate([vel_ned, vel_dot, qdot, omega_dot, u_mot_dot])
        return xdot, accel_body, omega_dot


def dynamics_from_model(
    model: ModelFile, mass_kg: float | None = None
) -> MulticopterDynamics | FixedWingDynamics | VTOLDynamics:
    """Build the authoritative 6-DOF dynamics object directly from a ModelFile."""
    if model.type == "multicopter":
        phys, _, _ = physical(model, mass_kg=mass_kg)
        c_coeff = model.coefficients.get("c")
        c_val = (
            float(c_coeff.value)
            if c_coeff is not None and c_coeff.value is not None
            and math.isfinite(float(c_coeff.value))
            else 0.0
        )
        return MulticopterDynamics.from_physical(phys, voltage_exponent=c_val)
    if model.type == "fixed_wing":
        phys_fw, _, _ = fw_physical(model, mass_kg=mass_kg)
        return FixedWingDynamics.from_fw_physical(phys_fw)
    if model.type == "vtol":
        phys_vtol, _, _ = vtol_physical(model, mass_kg=mass_kg)
        return VTOLDynamics.from_vtol_physical(phys_vtol)
    raise ValueError(f"unsupported model type: {model.type!r}")


@dataclass(frozen=True)
class SimulationTrace:
    """Result of integrating a VehicleDynamics model over time."""

    t: np.ndarray  # (M,)
    x: np.ndarray  # (M, state_dim)
    accel_body: np.ndarray  # (M, 3)
    omega_dot: np.ndarray  # (M, 3)


def step_rk4(
    dyn: VehicleDynamics,
    x: np.ndarray,
    u: np.ndarray,
    dt: float,
    *,
    wind_ned: np.ndarray | None = None,
    rho: float = RHO_SEA_LEVEL,
    v_ratio: float = 1.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Advance state `x` by one RK4 step of size `dt` with quaternion renormalization."""
    k1, acc1, wdot1 = dyn.derivatives(x, u, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio)
    k2, _, _ = dyn.derivatives(x + 0.5 * dt * k1, u, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio)
    k3, _, _ = dyn.derivatives(x + 0.5 * dt * k2, u, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio)
    k4, _, _ = dyn.derivatives(x + dt * k3, u, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio)
    x_next = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    q_norm = float(np.linalg.norm(x_next[6:10]))
    if q_norm > 1e-9:
        x_next[6:10] /= q_norm
    return x_next, acc1, wdot1


def simulate(
    dyn: VehicleDynamics,
    x0: np.ndarray,
    u: np.ndarray | Callable[[float, np.ndarray], np.ndarray],
    *,
    duration_s: float,
    dt: float = 0.005,
    wind_ned: np.ndarray | None = None,
    rho: float = RHO_SEA_LEVEL,
    v_ratio: float = 1.0,
) -> SimulationTrace:
    """Integrate `dyn` from `x0` over `[0, duration_s]` using RK4 with fixed step `dt`."""
    steps = max(1, int(round(duration_s / dt)))
    t_arr = np.arange(steps + 1, dtype=np.float64) * dt
    x_hist = np.empty((steps + 1, len(x0)), dtype=np.float64)
    acc_hist = np.empty((steps + 1, 3), dtype=np.float64)
    wdot_hist = np.empty((steps + 1, 3), dtype=np.float64)
    x_cur = np.array(x0, dtype=np.float64, copy=True)
    x_hist[0] = x_cur

    for k in range(steps):
        uk = u(float(t_arr[k]), x_cur) if callable(u) else np.asarray(u, dtype=np.float64)
        x_next, acc_k, wdot_k = step_rk4(
            dyn, x_cur, uk, dt, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio
        )
        acc_hist[k] = acc_k
        wdot_hist[k] = wdot_k
        x_cur = x_next
        x_hist[k + 1] = x_cur

    u_end = u(float(t_arr[-1]), x_cur) if callable(u) else np.asarray(u, dtype=np.float64)
    _, acc_end, wdot_end = dyn.derivatives(x_cur, u_end, wind_ned=wind_ned, rho=rho,
                                           v_ratio=v_ratio)
    acc_hist[-1] = acc_end
    wdot_hist[-1] = wdot_end
    return SimulationTrace(t=t_arr, x=x_hist, accel_body=acc_hist, omega_dot=wdot_hist)


def linearize(
    dyn: VehicleDynamics,
    x0: np.ndarray,
    u0: np.ndarray,
    *,
    wind_ned: np.ndarray | None = None,
    rho: float = RHO_SEA_LEVEL,
    v_ratio: float = 1.0,
    eps: float = 1e-5,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute central-difference state-space Jacobians (A = df/dx, B = df/du) around (x0, u0)."""
    x0 = np.asarray(x0, dtype=np.float64)
    u0 = np.asarray(u0, dtype=np.float64)
    nx, nu = len(x0), len(u0)
    a_mat = np.zeros((nx, nx), dtype=np.float64)
    b_mat = np.zeros((nx, nu), dtype=np.float64)

    for j in range(nx):
        dx = np.zeros(nx, dtype=np.float64)
        h = eps * max(1.0, abs(float(x0[j])))
        dx[j] = h
        fp, _, _ = dyn.derivatives(x0 + dx, u0, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio)
        fm, _, _ = dyn.derivatives(x0 - dx, u0, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio)
        a_mat[:, j] = (fp - fm) / (2.0 * h)

    for j in range(nu):
        du = np.zeros(nu, dtype=np.float64)
        h = eps * max(1.0, abs(float(u0[j])))
        du[j] = h
        fp, _, _ = dyn.derivatives(x0, u0 + du, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio)
        fm, _, _ = dyn.derivatives(x0, u0 - du, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio)
        b_mat[:, j] = (fp - fm) / (2.0 * h)

    return a_mat, b_mat


@dataclass(frozen=True)
class ConsistencyReport:
    """Result of cross-checking a simulator exporter against the unified Python dynamics engine."""

    ok: bool
    mismatches: list[str] = field(default_factory=list)


def check_matlab_consistency(model: ModelFile, mass_kg: float | None = None) -> ConsistencyReport:
    """Verify MATLAB export parameters and sign conventions agree with the unified Python engine."""
    dyn = dynamics_from_model(model, mass_kg=mass_kg)
    exp = matlab.export(model, ExportOptions(mass_kg=mass_kg, name="check_veh"))
    params_m = exp.files["check_veh_params.m"]
    dyn_m = exp.files["check_veh_dynamics.m"]
    mismatches: list[str] = []

    def _extract_scalar(key: str) -> float | None:
        m = re.search(rf"{re.escape(key)}\s*=\s*([-+0-9.eE]+)\s*;", params_m)
        return None if m is None else float(m.group(1))

    if isinstance(dyn, MulticopterDynamics):
        checks = [
            ("p.mass", dyn.mass_kg),
            ("p.t_max", dyn.t_max_n),
            ("p.a", dyn.a),
            ("p.kappa", dyn.kappa_m),
            ("p.tau_m_up", dyn.tau_m_up),
            ("p.tau_m_down", dyn.tau_m_down),
            ("p.u_hover", dyn.hover_esc()),
        ]
        for key, expected in checks:
            got = _extract_scalar(key)
            if got is None or not math.isclose(got, expected, rel_tol=1e-4, abs_tol=1e-6):
                mismatches.append(f"{key}: matlab={got} vs unified={expected}")
        if "- p.damping(:) .* omega" not in dyn_m:
            mismatches.append("multicopter MATLAB dynamics missing negative damping sign")
    elif isinstance(dyn, FixedWingDynamics):
        if "- (p.aero.damping_per_pa(:) / V_safe) .* omega" not in dyn_m:
            mismatches.append("fixed-wing MATLAB dynamics missing negative damping sign")
        fw_checks = [
            ("p.mass", dyn.mass_kg),
            ("p.aero.cl_beta", dyn.cl_beta),
            ("p.aero.cn_beta", dyn.cn_beta),
            ("p.aero.cy_beta", dyn.cy_beta),
            ("p.aero.cm_0", dyn.cm_0),
            ("p.aero.cd_beta", dyn.cd_beta),
        ]
        for key, expected in fw_checks:
            got = _extract_scalar(key)
            if got is None or not math.isclose(got, expected, rel_tol=1e-4, abs_tol=1e-6):
                mismatches.append(f"{key}: matlab={got} vs unified={expected}")

    return ConsistencyReport(ok=len(mismatches) == 0, mismatches=mismatches)
