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
import shutil
import subprocess
import tempfile
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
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
    speed_moment_cross: np.ndarray = field(
        default_factory=lambda: np.zeros(2, dtype=np.float64)
    )
    yaw_inertia: float = 0.0
    tau_d: float = 0.0

    @classmethod
    def from_physical(cls, phys: Physical, voltage_exponent: float = 0.0) -> MulticopterDynamics:
        xs = np.array([r[0] for r in phys.rotors], dtype=np.float64)
        ys = np.array([r[1] for r in phys.rotors], dtype=np.float64)
        spins = np.array([float(r[2]) for r in phys.rotors], dtype=np.float64)
        kx = 0.0 if phys.bcoef[0] is None else 1.0 / float(phys.bcoef[0])
        ky = 0.0 if phys.bcoef[1] is None else 1.0 / float(phys.bcoef[1])
        tau_d = float(phys.tau_d_s)
        if phys.lag_up_s is not None and phys.lag_down_s is not None:
            tau_up = float(phys.lag_up_s)
            tau_dn = float(phys.lag_down_s)
        elif tau_d > 0.0:
            tau_m_pure = (
                float(phys.tau_m_s)
                if phys.tau_m_s is not None
                else max(0.0, float(phys.lag_s) - tau_d)
            )
            tau_up = tau_m_pure
            tau_dn = tau_m_pure
        else:
            tau_up = float(phys.lag_s)
            tau_dn = float(phys.lag_s)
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
            speed_moment_cross=np.array(phys.speed_moment_cross, dtype=np.float64),
            yaw_inertia=float(phys.yaw_inertia),
            tau_d=tau_d,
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
        tau_rot = wrench[1:4].copy()
        if self.yaw_inertia != 0.0:
            tau_rot[2] += (
                float(self.inertia[2])
                * self.yaw_inertia
                * float(np.dot(self.rotors_spin, u_mot_dot))
            )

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
            [
                float(self.speed_moment[0]) * uy + float(self.speed_moment_cross[0]) * ux,
                float(self.speed_moment[1]) * ux + float(self.speed_moment_cross[1]) * uy,
                0.0,
            ],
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
    v_zero_thrust_m_s: float | None = None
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
    tau_servo: float = 0.0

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
            v_zero_thrust_m_s=phys.v_zero_thrust_m_s,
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
            tau_servo=float(phys.servo_lag_s),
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
        tau_servo: float = 0.0,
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
            tau_servo=float(tau_servo),
        )

    @property
    def has_servo_states(self) -> bool:
        return self.tau_servo > 1e-6

    @property
    def state_dim(self) -> int:
        return 16 if self.has_servo_states else 13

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
        if self.v_zero_thrust_m_s is not None and self.v_zero_thrust_m_s > 0.0:
            v_fwd = max(float(v_air[0]), 0.0)
            thrust = self.t_max_n * thr * max(0.0, 1.0 - v_fwd / self.v_zero_thrust_m_s)
        else:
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
        u_arr = np.asarray(u, dtype=np.float64)
        if self.has_servo_states:
            delta_cmd = np.clip(u_arr[0:3], -1.0, 1.0)
            delta_act = np.clip(np.asarray(x[13:16], dtype=np.float64), -1.0, 1.0)
            delta_dot = (delta_cmd - delta_act) / self.tau_servo
            u_eff = np.array(
                [float(delta_act[0]), float(delta_act[1]), float(delta_act[2]), float(u_arr[3])],
                dtype=np.float64,
            )
        else:
            delta_dot = None
            u_eff = u_arr
        f_body, tau_aero = self.aero_wrench(v_air, omega, u_eff, rho)
        accel_body = f_body / self.mass_kg
        vel_dot = r_bn @ accel_body + np.array([0.0, 0.0, G], dtype=np.float64)
        qdot = _quat_dot(qn, omega)
        omega_dot = (tau_aero - np.cross(omega, self.inertia * omega)) / self.inertia
        if delta_dot is not None:
            xdot = np.concatenate([vel_ned, vel_dot, qdot, omega_dot, delta_dot])
        else:
            xdot = np.concatenate([vel_ned, vel_dot, qdot, omega_dot])
        return xdot, accel_body, omega_dot


def _sigmoid(z: float) -> float:
    if z >= 40.0:
        return 1.0
    if z <= -40.0:
        return 0.0
    return 1.0 / (1.0 + math.exp(-z))


def _induced_velocity(
    thrust_n: float, v_par: float, v_perp_norm: float, rho: float, disk_area_m2: float
) -> float:
    """Solve momentum-theory rotor induced velocity nu_i from
    T = 2 * rho * A * nu * sqrt(|v_perp|^2 + (V_par + nu)^2).
    """
    if thrust_n <= 1e-9 or disk_area_m2 <= 1e-9:
        return 0.0
    two_rho_a = 2.0 * max(rho, 0.1) * disk_area_m2
    nu_h = math.sqrt(thrust_n / two_rho_a)
    # Safeguard descending/vortex-ring inflow so Newton remains in positive-thrust branch
    v_par_eff = max(v_par, -0.5 * nu_h)
    nu = nu_h
    vp2 = v_perp_norm * v_perp_norm
    for _ in range(8):
        w = v_par_eff + nu
        s = math.sqrt(vp2 + w * w)
        if s <= 1e-9:
            break
        f = two_rho_a * nu * s - thrust_n
        df = two_rho_a * (s + (nu * w) / s)
        step = f / max(df, 1e-9)
        nu_next = max(0.0, nu - step)
        if abs(nu_next - nu) <= 1e-9 * max(1.0, nu_h):
            nu = nu_next
            break
        nu = nu_next
    return nu


def _strip_aero(
    v_loc: np.ndarray,
    x_hat: np.ndarray,
    y_hat: np.ndarray,
    z_hat: np.ndarray,
    area: float,
    chord: float,
    rho: float,
    *,
    cl_0: float,
    cl_alpha: float,
    cd0: float,
    induced_k: float,
    d_alpha: float = 0.0,
    cl_extra: float = 0.0,
    cm_att: float = 0.0,
    stall_alpha_rad: float = math.radians(16.0),
    stall_sharpness: float = 18.0,
    flat_plate_cn: float = 1.9,
    dx_cp: float = 0.25,
) -> tuple[np.ndarray, np.ndarray, float, float]:
    """Evaluate 3D strip force & quarter-chord moment in local airflow over (-pi, pi]."""
    u_k = float(np.dot(v_loc, x_hat))
    w_k = float(np.dot(v_loc, z_hat))
    v_k = math.hypot(u_k, w_k)
    if v_k <= 1e-6 or area <= 0.0:
        zero = np.zeros(3, dtype=np.float64)
        return zero, zero, 0.0, 0.0

    alpha_raw = math.atan2(w_k, u_k)
    alpha_eff = alpha_raw + d_alpha
    sigma = 1.0 - (
        _sigmoid(stall_sharpness * (stall_alpha_rad - alpha_raw))
        * _sigmoid(stall_sharpness * (stall_alpha_rad + alpha_raw))
    )

    sa_eff = math.sin(alpha_eff)
    ca_eff = math.cos(alpha_eff)
    cl_att = cl_0 + cl_alpha * alpha_eff + cl_extra
    cl_fp = flat_plate_cn * sa_eff * abs(sa_eff) * ca_eff
    cl = (1.0 - sigma) * cl_att + sigma * cl_fp
    cd = (
        cd0
        + (1.0 - sigma) * induced_k * (cl_att * cl_att)
        + sigma * flat_plate_cn * (abs(sa_eff) ** 3)
    )

    qbar_k = 0.5 * max(rho, 0.1) * v_k * v_k
    lift = qbar_k * area * cl
    drag = qbar_k * area * cd
    f_k = (lift / v_k) * (w_k * x_hat - u_k * z_hat) - (drag / v_k) * (u_k * x_hat + w_k * z_hat)

    sa_raw = math.sin(alpha_raw)
    cm = (1.0 - sigma) * cm_att - sigma * dx_cp * flat_plate_cn * sa_raw * abs(sa_raw)
    tau_k = (qbar_k * area * chord * cm) * y_hat
    return f_k, tau_k, sigma, alpha_raw


@dataclass(frozen=True)
class VTOLDynamics:
    """Continuous component-based 6-DOF VTOL dynamics across hover, transition, and cruise.

    Evaluates every rotor, wing strip, horizontal tail, and vertical fin in its local airflow
    (including ``omega x r_i``, momentum-theory rotor induced slipstream, nacelle tilt vectoring,
    and post-stall flat-plate blending) and sums forces and moments without artificial ``lambda``
    force/moment blending.

    State: hover-frame x (13 + n_lift_rotors).
    Input: u = [u_lift (n_rotors), da, de, dr, pusher_throttle, nacelle_tilt_cmd in [0, 1]].
    """

    hover: MulticopterDynamics
    cruise: FixedWingDynamics
    vtol_type: str = "standard"
    rotor_radius_m: float | None = None
    wing_immersion: float | None = None
    pusher_tail_immersion: float | None = None
    stall_alpha_rad: float = math.radians(16.0)
    stall_sharpness: float = 18.0
    flat_plate_cn: float = 1.9
    post_stall_dx_cp: float = 0.25

    @classmethod
    def from_vtol_physical(cls, phys: VTOLPhysical) -> VTOLDynamics:
        return cls(
            hover=MulticopterDynamics.from_physical(phys.hover),
            cruise=FixedWingDynamics.from_fw_physical(phys.cruise),
            vtol_type=phys.vtol_type,
        )

    @property
    def has_servo_states(self) -> bool:
        return self.cruise.has_servo_states

    @property
    def state_dim(self) -> int:
        return self.hover.state_dim + (3 if self.has_servo_states else 0)

    @property
    def input_dim(self) -> int:
        return self.hover.n_rotors + 5

    def _effective_rotor_radius(self) -> float:
        if self.rotor_radius_m is not None and self.rotor_radius_m > 0.0:
            return float(self.rotor_radius_m)
        radii = np.hypot(self.hover.rotors_x, self.hover.rotors_y)
        arm = float(np.median(radii)) if len(radii) else 0.25
        return min(max(0.45 * arm, 0.10), 0.35)

    def _effective_wing_immersion(self) -> float:
        if self.wing_immersion is not None:
            return float(np.clip(self.wing_immersion, 0.0, 1.0))
        if self.vtol_type == "tailsitter":
            return 0.70
        if self.vtol_type == "tiltrotor":
            r_rot = self._effective_rotor_radius()
            disk_area_tot = self.hover.n_rotors * math.pi * r_rot * r_rot
            return min(0.15, 0.25 * disk_area_tot / max(self.cruise.wing_area_m2, 1e-6))
        return 0.0

    def _effective_tail_immersion(self) -> float:
        if self.pusher_tail_immersion is not None:
            return float(np.clip(self.pusher_tail_immersion, 0.0, 1.0))
        return 0.25 if self.vtol_type == "standard" else 0.0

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
        u_lift_cmd = np.clip(u_arr[:n_r], 0.0, 1.0)
        da_cmd = float(np.clip(u_arr[n_r], -1.0, 1.0))
        de_cmd = float(np.clip(u_arr[n_r + 1], -1.0, 1.0))
        dr_cmd = float(np.clip(u_arr[n_r + 2], -1.0, 1.0))
        thr_p = float(np.clip(u_arr[n_r + 3], 0.0, 1.0))
        tilt_cmd = float(np.clip(u_arr[n_r + 4], 0.0, 1.0))
        if self.has_servo_states:
            delta_cmd = np.array([da_cmd, de_cmd, dr_cmd], dtype=np.float64)
            delta_act = np.clip(
                np.asarray(x[13 + n_r : 16 + n_r], dtype=np.float64), -1.0, 1.0
            )
            delta_dot = (delta_cmd - delta_act) / self.cruise.tau_servo
            da, de, dr = float(delta_act[0]), float(delta_act[1]), float(delta_act[2])
        else:
            delta_dot = None
            da, de, dr = da_cmd, de_cmd, dr_cmd

        vel_ned = np.asarray(x[3:6], dtype=np.float64)
        q = np.asarray(x[6:10], dtype=np.float64)
        omega = np.asarray(x[10:13], dtype=np.float64)
        u_mot = np.asarray(x[13 : 13 + n_r], dtype=np.float64)
        w_ned = np.zeros(3, dtype=np.float64) if wind_ned is None else np.asarray(wind_ned, float)

        qn, r_bn = _quat_to_dcm(q)
        v_air_mc = r_bn.T @ (vel_ned - w_ned)
        rho_eff = max(float(rho), 0.1)
        rho_scale = math.sqrt(rho_eff / RHO_SEA_LEVEL)

        # 1. Lift / tilting rotor lag & thrust
        u_eff = np.clip(u_mot, 0.0, 1.0)
        tau_vec = np.where(u_lift_cmd > u_eff, self.hover.tau_m_up, self.hover.tau_m_down)
        u_mot_dot = np.zeros(n_r, dtype=np.float64)
        active_lag = tau_vec > 1e-6
        u_mot_dot[active_lag] = (u_lift_cmd[active_lag] - u_eff[active_lag]) / tau_vec[active_lag]
        u_eff = np.where(active_lag, u_eff, u_lift_cmd)

        v_scale = (
            max(float(v_ratio), 0.1) ** self.hover.voltage_exponent
            if self.hover.voltage_exponent
            else 1.0
        )
        f_r = ((1.0 - self.hover.a) * u_eff + self.hover.a * u_eff * u_eff) * v_scale
        t_r = self.hover.t_max_n * f_r
        f_hover_ref = (self.hover.mass_kg * G) / max(n_r * self.hover.t_max_n, 1e-9)

        # Nacelle tilt axis e_i(chi) in hover MC FRD frame
        chi = 0.5 * math.pi * tilt_cmd if self.vtol_type == "tiltrotor" else 0.0
        e_rotor = np.array([math.sin(chi), 0.0, -math.cos(chi)], dtype=np.float64)

        r_rotor = self._effective_rotor_radius()
        disk_area = math.pi * r_rotor * r_rotor
        f_rotors = np.zeros(3, dtype=np.float64)
        tau_rotors = np.zeros(3, dtype=np.float64)
        nu_rotors = np.zeros(n_r, dtype=np.float64)
        n_norm = np.zeros(n_r, dtype=np.float64)

        for i in range(n_r):
            ri = np.array(
                [float(self.hover.rotors_x[i]), float(self.hover.rotors_y[i]), 0.0],
                dtype=np.float64,
            )
            ti = float(t_r[i])
            si = float(self.hover.rotors_spin[i])
            n_i = min(math.sqrt(max(float(f_r[i]), 0.0) / max(f_hover_ref, 1e-9)), 1.5)
            n_norm[i] = n_i

            v_loc_i = v_air_mc + np.cross(omega, ri)
            v_par = float(np.dot(v_loc_i, e_rotor))
            v_perp = v_loc_i - v_par * e_rotor
            v_perp_norm = float(np.linalg.norm(v_perp))
            nu_i = _induced_velocity(ti, v_par, v_perp_norm, rho_eff, disk_area)
            nu_rotors[i] = nu_i

            f_th_i = ti * e_rotor
            # Rotor in-plane H-force (momentum drag) proportional to active rotor speed
            h_i = -(self.hover.mass_kg / max(n_r, 1)) * self.hover.mcoef * rho_scale * n_i * v_perp
            f_i = f_th_i + h_i
            f_rotors += f_i

            # Reaction torque: at chi=0 (e=[0,0,-1]), -si*kappa*T*e = [0,0,+si*kappa*T]
            q_inert_i = (
                float(self.hover.inertia[2]) * self.hover.yaw_inertia * float(u_mot_dot[i])
                if self.hover.yaw_inertia != 0.0
                else 0.0
            )
            tau_q_i = -si * (self.hover.kappa_m * ti + q_inert_i) * e_rotor
            # Rotor blade-flapping speed moment in disk plane (scales with active rotor speed)
            tau_flap_i = (
                n_i
                / max(n_r, 1)
                * np.array(
                    [
                        float(self.hover.speed_moment[0]) * float(v_perp[1])
                        + float(self.hover.speed_moment_cross[0]) * float(v_perp[0]),
                        float(self.hover.speed_moment[1]) * float(v_perp[0])
                        + float(self.hover.speed_moment_cross[1]) * float(v_perp[1]),
                        0.0,
                    ],
                    dtype=np.float64,
                )
            )
            tau_rotors += np.cross(ri, f_i) + tau_q_i + tau_flap_i

        # Active lift-rotor axial inflow damping (mu_z) and rotational damping
        mean_n = float(np.mean(n_norm)) if n_r else 0.0
        v_par_mean = float(np.dot(v_air_mc, e_rotor))
        f_rotors += -self.hover.mass_kg * self.hover.mu_z * mean_n * v_par_mean * e_rotor
        tau_rotors += -self.hover.damping * mean_n * omega

        # Frame-only bluff drag beyond wing CD0*S (prevents double-counting in cruise)
        cd0_s_over_m = (self.cruise.cd0 * self.cruise.wing_area_m2) / max(self.hover.mass_kg, 1e-9)
        dk_x = max(0.0, float(self.hover.k_drag[0]) - cd0_s_over_m)
        dk_y = max(0.0, float(self.hover.k_drag[1]) - cd0_s_over_m)
        ux, uy, uz = float(v_air_mc[0]), float(v_air_mc[1]), float(v_air_mc[2])
        v_mc_norm = math.sqrt(ux * ux + uy * uy + uz * uz)
        v_xy = math.hypot(ux, uy)
        if v_xy > 1e-6 and (dk_x > 0.0 or dk_y > 0.0):
            k_eff = math.hypot(dk_x * ux, dk_y * uy) / v_xy
            f_rotors += self.hover.mass_kg * np.array(
                [-0.5 * rho_eff * k_eff * ux * v_mc_norm,
                 -0.5 * rho_eff * k_eff * uy * v_mc_norm, 0.0],
                dtype=np.float64,
            )

        # 2. Cruise/transition component aerodynamics in cruise FW FRD frame
        rot = _R_MC_TO_FW_TAILSITTER if self.vtol_type == "tailsitter" else np.eye(3)
        v_air_fw = rot @ v_air_mc
        omega_fw = rot @ omega
        e_rotor_fw = rot @ e_rotor

        fw = self.cruise
        s_wing = float(fw.wing_area_m2)
        b_wing = float(fw.wing_span_m)
        c_wing = (
            float(fw.mean_chord_m) if fw.mean_chord_m is not None else s_wing / max(b_wing, 1e-6)
        )
        i_fw = rot @ (self.hover.inertia if self.vtol_type == "tailsitter" else fw.inertia)
        # Note: diagonal inertia transformation for tailsitter swaps xx <-> zz cleanly
        i_fw = np.abs(i_fw)

        # Pusher propeller thrust & induced velocity (airspeed-dependent when V_0 is known)
        if fw.v_zero_thrust_m_s is not None and fw.v_zero_thrust_m_s > 0.0:
            v_fwd_fw = max(float(v_air_fw[0]), 0.0)
            t_push = (
                float(fw.t_max_n)
                * thr_p
                * max(0.0, 1.0 - v_fwd_fw / float(fw.v_zero_thrust_m_s))
            )
        else:
            t_push = float(fw.t_max_n) * thr_p
        e_push_fw = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        nu_push = _induced_velocity(
            t_push, float(v_air_fw[0]), math.hypot(float(v_air_fw[1]), float(v_air_fw[2])),
            rho_eff, disk_area,
        )
        f_fw = t_push * e_push_fw
        tau_fw = np.zeros(3, dtype=np.float64)

        # Wing and tail strip geometry
        x_hat = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        y_hat = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        z_hat = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        l_tail = 0.45 * b_wing
        s_ht = 0.0 if self.vtol_type == "tailsitter" else 0.20 * s_wing
        s_vt = 0.12 * s_wing

        cl_alpha_ht = min(2.0, 0.4 * max(fw.cl_alpha, 0.5)) if s_ht > 0.0 else 0.0
        cl_alpha_vt = min(2.0, 0.4 * max(fw.cl_alpha, 0.5))
        # Split total aircraft CL_alpha cleanly between wing and tail without double-counting
        cl_alpha_wing = max(0.5, fw.cl_alpha - (s_ht / max(s_wing, 1e-6)) * cl_alpha_ht)

        # Target dimensionless cruise derivatives
        cl_da_t = float(fw.ctrl_eff[0]) * float(i_fw[0]) / max(s_wing * b_wing, 1e-9)
        cm_de_t = float(fw.ctrl_eff[1]) * float(i_fw[1]) / max(s_wing * c_wing, 1e-9)
        cn_dr_t = float(fw.ctrl_eff[2]) * float(i_fw[2]) / max(s_wing * b_wing, 1e-9)
        cl_p_t = -2.0 * float(fw.damping_per_pa[0]) * float(i_fw[0]) / max(
            s_wing * b_wing * b_wing, 1e-9
        )
        cm_q_t = -2.0 * float(fw.damping_per_pa[1]) * float(i_fw[1]) / max(
            s_wing * c_wing * c_wing, 1e-9
        )
        cn_r_t = -2.0 * float(fw.damping_per_pa[2]) * float(i_fw[2]) / max(
            s_wing * b_wing * b_wing, 1e-9
        )
        cm_alpha_t = float(fw.pitch_alpha) * float(i_fw[1]) / max(s_wing * c_wing, 1e-9)

        # 2a. 4 spanwise wing strips with rotor propwash slipstream
        eta_w = self._effective_wing_immersion()
        y_stations = (-0.375 * b_wing, -0.125 * b_wing, 0.125 * b_wing, 0.375 * b_wing)
        s_strip = 0.25 * s_wing
        mean_abs_y = 0.25 * b_wing
        tau_ail_coeff = -(b_wing * cl_da_t) / (cl_alpha_wing * max(mean_abs_y, 1e-6))
        slip_acc = 1.0 + 1.0 / math.sqrt(2.0)  # d ~ R_rotor -> 1 + 1/sqrt(2) ~ 1.707

        left_idx = [i for i in range(n_r) if self.hover.rotors_y[i] < 0.0] or list(range(n_r))
        right_idx = [i for i in range(n_r) if self.hover.rotors_y[i] > 0.0] or list(range(n_r))
        nu_left = float(np.mean(nu_rotors[left_idx])) if n_r else 0.0
        nu_right = float(np.mean(nu_rotors[right_idx])) if n_r else 0.0

        sigma_sum = 0.0
        for y_k in y_stations:
            r_k = np.array([0.0, y_k, 0.0], dtype=np.float64)
            v_ak = v_air_fw + np.cross(omega_fw, r_k)
            d_ail = tau_ail_coeff * (1.0 if y_k > 0.0 else -1.0) * da
            # Tailsitter elevons pitch directly on the wing strips; conventional wings add cl_de
            d_ele = (
                (cm_de_t / max(cl_alpha_wing, 0.5)) * 0.0 if s_ht > 0.0 else 0.0
            )
            cm_wing_att = fw.cm_0 + (
                cm_de_t * de if self.vtol_type == "tailsitter" else 0.0
            )
            cl_extra_w = fw.cl_de * de

            f_free, t_free, sig_free, _ = _strip_aero(
                v_ak, x_hat, y_hat, z_hat, s_strip, c_wing, rho_eff,
                cl_0=fw.cl_0, cl_alpha=cl_alpha_wing, cd0=fw.cd0, induced_k=fw.induced_k,
                d_alpha=d_ail + d_ele, cl_extra=cl_extra_w, cm_att=cm_wing_att,
                stall_alpha_rad=self.stall_alpha_rad, stall_sharpness=self.stall_sharpness,
                flat_plate_cn=self.flat_plate_cn, dx_cp=self.post_stall_dx_cp,
            )
            if eta_w > 0.0:
                nu_side = nu_left if y_k < 0.0 else nu_right
                dv_slip = slip_acc * nu_side * e_rotor_fw
                f_slip, t_slip, sig_slip, _ = _strip_aero(
                    v_ak + dv_slip, x_hat, y_hat, z_hat, s_strip, c_wing, rho_eff,
                    cl_0=fw.cl_0, cl_alpha=cl_alpha_wing, cd0=fw.cd0, induced_k=fw.induced_k,
                    d_alpha=d_ail + d_ele, cl_extra=cl_extra_w, cm_att=cm_wing_att,
                    stall_alpha_rad=self.stall_alpha_rad, stall_sharpness=self.stall_sharpness,
                    flat_plate_cn=self.flat_plate_cn, dx_cp=self.post_stall_dx_cp,
                )
                f_k = eta_w * f_slip + (1.0 - eta_w) * f_free
                tau_k = eta_w * t_slip + (1.0 - eta_w) * t_free
                sigma_sum += eta_w * sig_slip + (1.0 - eta_w) * sig_free
            else:
                f_k = f_free
                tau_k = t_free
                sigma_sum += sig_free

            f_fw += f_k
            tau_fw += np.cross(r_k, f_k) + tau_k

        sigma_mean = 0.25 * sigma_sum

        # 2b. Horizontal tail strip (standard & tiltrotor)
        eta_t = self._effective_tail_immersion()
        if s_ht > 0.0:
            r_ht = np.array([-l_tail, 0.0, 0.0], dtype=np.float64)
            v_a_ht = v_air_fw + np.cross(omega_fw, r_ht)
            # Positive elevator de > 0 -> nose-up +tau_y -> downward lift (-L_ht) at -l_tail
            tau_ele_ht = -(s_wing * c_wing * cm_de_t) / (
                s_ht * l_tail * max(cl_alpha_ht, 0.5)
            )
            f_ht_free, t_ht_free, _, _ = _strip_aero(
                v_a_ht, x_hat, y_hat, z_hat, s_ht, 0.6 * c_wing, rho_eff,
                cl_0=0.0, cl_alpha=cl_alpha_ht, cd0=0.0, induced_k=0.0,
                d_alpha=tau_ele_ht * de, cm_att=0.0,
                stall_alpha_rad=self.stall_alpha_rad, stall_sharpness=self.stall_sharpness,
                flat_plate_cn=self.flat_plate_cn, dx_cp=self.post_stall_dx_cp,
            )
            if eta_t > 0.0 and nu_push > 0.0:
                dv_p = slip_acc * nu_push * e_push_fw
                f_ht_slip, t_ht_slip, _, _ = _strip_aero(
                    v_a_ht + dv_p, x_hat, y_hat, z_hat, s_ht, 0.6 * c_wing, rho_eff,
                    cl_0=0.0, cl_alpha=cl_alpha_ht, cd0=0.0, induced_k=0.0,
                    d_alpha=tau_ele_ht * de, cm_att=0.0,
                    stall_alpha_rad=self.stall_alpha_rad, stall_sharpness=self.stall_sharpness,
                    flat_plate_cn=self.flat_plate_cn, dx_cp=self.post_stall_dx_cp,
                )
                f_ht = eta_t * f_ht_slip + (1.0 - eta_t) * f_ht_free
                tau_ht = eta_t * t_ht_slip + (1.0 - eta_t) * t_ht_free
            else:
                f_ht = f_ht_free
                tau_ht = t_ht_free
            f_fw += f_ht
            tau_fw += np.cross(r_ht, f_ht) + tau_ht

        # 2c. Vertical fin strip (placed on fuselage centerline; dihedral/rudder roll via 2d)
        r_vt = np.array([-l_tail, 0.0, 0.0], dtype=np.float64)
        v_a_vt = v_air_fw + np.cross(omega_fw, r_vt)
        x_vt = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        y_vt = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        z_vt = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        tau_rud_vt = (s_wing * b_wing * cn_dr_t) / (
            s_vt * l_tail * max(cl_alpha_vt, 0.5)
        )
        f_vt_free, t_vt_free, _, _ = _strip_aero(
            v_a_vt, x_vt, y_vt, z_vt, s_vt, 0.6 * c_wing, rho_eff,
            cl_0=0.0, cl_alpha=cl_alpha_vt, cd0=0.0, induced_k=0.0,
            d_alpha=tau_rud_vt * dr, cm_att=0.0,
            stall_alpha_rad=self.stall_alpha_rad, stall_sharpness=self.stall_sharpness,
            flat_plate_cn=self.flat_plate_cn, dx_cp=self.post_stall_dx_cp,
        )
        if eta_t > 0.0 and nu_push > 0.0:
            dv_p = slip_acc * nu_push * e_push_fw
            f_vt_slip, t_vt_slip, _, _ = _strip_aero(
                v_a_vt + dv_p, x_vt, y_vt, z_vt, s_vt, 0.6 * c_wing, rho_eff,
                cl_0=0.0, cl_alpha=cl_alpha_vt, cd0=0.0, induced_k=0.0,
                d_alpha=tau_rud_vt * dr, cm_att=0.0,
                stall_alpha_rad=self.stall_alpha_rad, stall_sharpness=self.stall_sharpness,
                flat_plate_cn=self.flat_plate_cn, dx_cp=self.post_stall_dx_cp,
            )
            f_vt = eta_t * f_vt_slip + (1.0 - eta_t) * f_vt_free
            tau_vt = eta_t * t_vt_slip + (1.0 - eta_t) * t_vt_free
        else:
            f_vt = f_vt_free
            tau_vt = t_vt_free
        f_fw += f_vt
        tau_fw += np.cross(r_vt, f_vt) + tau_vt

        # 2d. Attached-flow residual stability & cross-coupling derivatives (calibrates cruise)
        v_fw_mag = float(np.linalg.norm(v_air_fw))
        if v_fw_mag > 1e-6 and sigma_mean < 0.999:
            v_safe = max(v_fw_mag, 1.0)
            qbar_fw = 0.5 * rho_eff * v_fw_mag * v_fw_mag
            alpha_fw = math.atan2(float(v_air_fw[2]), max(float(v_air_fw[0]), 0.5))
            beta_fw = (
                math.asin(min(max(float(v_air_fw[1]) / v_safe, -1.0), 1.0))
                if v_fw_mag > 0.5
                else 0.0
            )
            p_hat = float(omega_fw[0]) * b_wing / (2.0 * v_safe)
            q_hat = float(omega_fw[1]) * c_wing / (2.0 * v_safe)
            r_hat = float(omega_fw[2]) * b_wing / (2.0 * v_safe)
            att_w = 1.0 - sigma_mean

            # Geometric strip derivatives already generated by wing + tail + fin
            cl_p_geom = -2.0 * (5.0 / 64.0) * cl_alpha_wing
            cm_q_geom = -2.0 * (
                s_ht * l_tail * l_tail / max(s_wing * c_wing * c_wing, 1e-9)
            ) * cl_alpha_ht
            cn_r_geom = -2.0 * (
                s_vt * l_tail * l_tail / max(s_wing * b_wing * b_wing, 1e-9)
            ) * cl_alpha_vt
            cm_a_geom = -(s_ht * l_tail / max(s_wing * c_wing, 1e-9)) * cl_alpha_ht
            cn_b_geom = (s_vt * l_tail / max(s_wing * b_wing, 1e-9)) * cl_alpha_vt
            cy_b_geom = -(s_vt / max(s_wing, 1e-9)) * cl_alpha_vt

            d_cy = (
                ((fw.cy_beta - cy_b_geom) if fw.cy_beta != 0.0 else 0.0) * beta_fw
                + fw.cy_p * p_hat + fw.cy_r * r_hat + fw.cy_dr * dr
            )
            d_cl_q = fw.cl_q * q_hat
            d_cd_b = fw.cd_beta * beta_fw * beta_fw
            ca_fw, sa_fw = math.cos(alpha_fw), math.sin(alpha_fw)
            l_res = qbar_fw * s_wing * d_cl_q
            d_res = qbar_fw * s_wing * d_cd_b
            f_fw += att_w * np.array(
                [
                    l_res * sa_fw - d_res * ca_fw,
                    qbar_fw * s_wing * d_cy,
                    -l_res * ca_fw - d_res * sa_fw,
                ],
                dtype=np.float64,
            )

            d_cl = (
                ((cl_p_t - cl_p_geom) if fw.damping_per_pa[0] != 0.0 else 0.0) * p_hat
                + fw.cl_beta * beta_fw + fw.cl_r * r_hat + fw.cl_dr * dr
            )
            d_cm = (
                ((cm_alpha_t - cm_a_geom) if fw.pitch_alpha != 0.0 else 0.0) * alpha_fw
                + ((cm_q_t - cm_q_geom) if fw.damping_per_pa[1] != 0.0 else 0.0) * q_hat
            )
            d_cn = (
                ((cn_r_t - cn_r_geom) if fw.damping_per_pa[2] != 0.0 else 0.0) * r_hat
                + ((fw.cn_beta - cn_b_geom) if fw.cn_beta != 0.0 else 0.0) * beta_fw
                + fw.cn_p * p_hat + fw.cn_da * da
            )
            tau_fw += att_w * qbar_fw * s_wing * np.array(
                [b_wing * d_cl, c_wing * d_cm, b_wing * d_cn], dtype=np.float64
            )

        # 3. Sum all component forces & moments in hover MC FRD frame
        f_total = f_rotors + (rot.T @ f_fw)
        tau_total = tau_rotors + (rot.T @ tau_fw)

        accel_body = f_total / self.hover.mass_kg
        vel_dot = r_bn @ accel_body + np.array([0.0, 0.0, G], dtype=np.float64)
        qdot = _quat_dot(qn, omega)
        omega_dot = (tau_total - np.cross(omega, self.hover.inertia * omega)) / self.hover.inertia
        if delta_dot is not None:
            xdot = np.concatenate([vel_ned, vel_dot, qdot, omega_dot, u_mot_dot, delta_dot])
        else:
            xdot = np.concatenate([vel_ned, vel_dot, qdot, omega_dot, u_mot_dot])
        return xdot, accel_body, omega_dot

    def blended_derivatives(
        self,
        x: np.ndarray,
        u: np.ndarray,
        wind_ned: np.ndarray | None = None,
        rho: float = RHO_SEA_LEVEL,
        v_ratio: float = 1.0,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Blended hover/cruise 6-DOF VTOL dynamics matching the scalar-blend MATLAB export.

        Input: ``u = [u_lift (n_rotors), da, de, dr, throttle_pusher, blend in [0, 1]]``.
        """
        n_r = self.hover.n_rotors
        u_arr = np.asarray(u, dtype=np.float64)
        u_lift_cmd = np.clip(u_arr[:n_r], 0.0, 1.0)
        da_cmd = float(np.clip(u_arr[n_r], -1.0, 1.0))
        de_cmd = float(np.clip(u_arr[n_r + 1], -1.0, 1.0))
        dr_cmd = float(np.clip(u_arr[n_r + 2], -1.0, 1.0))
        thr_p = float(np.clip(u_arr[n_r + 3], 0.0, 1.0))
        blend = float(np.clip(u_arr[n_r + 4], 0.0, 1.0))
        if self.has_servo_states:
            delta_cmd = np.array([da_cmd, de_cmd, dr_cmd], dtype=np.float64)
            delta_act = np.clip(
                np.asarray(x[13 + n_r : 16 + n_r], dtype=np.float64), -1.0, 1.0
            )
            delta_dot = (delta_cmd - delta_act) / self.cruise.tau_servo
            da, de, dr = float(delta_act[0]), float(delta_act[1]), float(delta_act[2])
        else:
            delta_dot = None
            da, de, dr = da_cmd, de_cmd, dr_cmd

        vel_ned = np.asarray(x[3:6], dtype=np.float64)
        q = np.asarray(x[6:10], dtype=np.float64)
        omega = np.asarray(x[10:13], dtype=np.float64)
        u_mot = np.asarray(x[13 : 13 + n_r], dtype=np.float64)
        w_ned = np.zeros(3, dtype=np.float64) if wind_ned is None else np.asarray(wind_ned, float)

        qn, r_bn = _quat_to_dcm(q)

        # Hover lift rotors & asymmetric lag
        u_eff = np.clip(u_mot, 0.0, 1.0)
        tau_vec = np.where(u_lift_cmd > u_eff, self.hover.tau_m_up, self.hover.tau_m_down)
        u_mot_dot = np.zeros(n_r, dtype=np.float64)
        active = tau_vec > 1e-6
        u_mot_dot[active] = (u_lift_cmd[active] - u_eff[active]) / tau_vec[active]
        u_eff = np.where(active, u_eff, u_lift_cmd)

        v_scale = (
            max(float(v_ratio), 0.1) ** self.hover.voltage_exponent
            if self.hover.voltage_exponent
            else 1.0
        )
        f_r = ((1.0 - self.hover.a) * u_eff + self.hover.a * u_eff * u_eff) * v_scale
        wrench = self.hover.mixer @ (self.hover.t_max_n * f_r)
        f_hover = np.array([0.0, 0.0, -float(wrench[0])], dtype=np.float64)

        v_air_mc = r_bn.T @ (vel_ned - w_ned)
        ux, uy, uz = float(v_air_mc[0]), float(v_air_mc[1]), float(v_air_mc[2])
        tau_speed_mc = np.array(
            [
                float(self.hover.speed_moment[0]) * uy
                + float(self.hover.speed_moment_cross[0]) * ux,
                float(self.hover.speed_moment[1]) * ux
                + float(self.hover.speed_moment_cross[1]) * uy,
                0.0,
            ],
            dtype=np.float64,
        )
        tau_hover = wrench[1:4] + (1.0 - blend) * (tau_speed_mc - self.hover.damping * omega)
        if self.hover.yaw_inertia != 0.0:
            tau_hover = tau_hover.copy()
            tau_hover[2] += (
                float(self.hover.inertia[2])
                * self.hover.yaw_inertia
                * float(np.dot(self.hover.rotors_spin, u_mot_dot))
            )

        v_norm = math.sqrt(ux * ux + uy * uy + uz * uz)
        v_xy = math.hypot(ux, uy)
        if v_xy > 1e-6:
            k_eff = math.hypot(
                float(self.hover.k_drag[0]) * ux, float(self.hover.k_drag[1]) * uy
            ) / v_xy
        else:
            k_eff = 0.0
        rho_scale = math.sqrt(max(float(rho), 0.1) / RHO_SEA_LEVEL)
        f_drag_mc = self.hover.mass_kg * np.array(
            [
                -0.5 * rho * k_eff * ux * v_norm - self.hover.mcoef * rho_scale * ux,
                -0.5 * rho * k_eff * uy * v_norm - self.hover.mcoef * rho_scale * uy,
                -self.hover.mu_z * uz,
            ],
            dtype=np.float64,
        )

        # Cruise FW aerodynamics & pusher
        rot = _R_MC_TO_FW_TAILSITTER if self.vtol_type == "tailsitter" else np.eye(3)
        v_air_fw = rot @ v_air_mc
        omega_fw = rot @ omega
        f_cruise_fw, tau_cruise_fw = self.cruise.aero_wrench(
            v_air_fw, omega_fw, np.array([da, de, dr, thr_p], dtype=np.float64), rho=rho
        )

        f_total = f_hover + (1.0 - blend) * f_drag_mc + blend * (rot.T @ f_cruise_fw)
        tau_total = tau_hover + blend * (rot.T @ tau_cruise_fw)

        accel_body = f_total / self.hover.mass_kg
        vel_dot = r_bn @ accel_body + np.array([0.0, 0.0, G], dtype=np.float64)
        qdot = _quat_dot(qn, omega)
        omega_dot = (tau_total - np.cross(omega, self.hover.inertia * omega)) / self.hover.inertia
        if delta_dot is not None:
            xdot = np.concatenate([vel_ned, vel_dot, qdot, omega_dot, u_mot_dot, delta_dot])
        else:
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
    """Integrate `dyn` from `x0` over `[0, duration_s]` using RK4 with fixed step `dt`.

    When the model carries a non-zero motor transport delay ``tau_d`` (multicopter or VTOL
    hover rotors), motor commands are delayed by ``tau_d`` via linear interpolation of the
    command history (holding the initial command ``u(0)`` for ``t <= 0`` so trim stays exact).
    """
    steps = max(1, int(round(duration_s / dt)))
    t_arr = np.arange(steps + 1, dtype=np.float64) * dt
    x_hist = np.empty((steps + 1, len(x0)), dtype=np.float64)
    acc_hist = np.empty((steps + 1, 3), dtype=np.float64)
    wdot_hist = np.empty((steps + 1, 3), dtype=np.float64)
    x_cur = np.array(x0, dtype=np.float64, copy=True)
    x_hist[0] = x_cur

    if isinstance(dyn, MulticopterDynamics):
        tau_d, n_delay = float(dyn.tau_d), dyn.n_rotors
    elif isinstance(dyn, VTOLDynamics):
        tau_d, n_delay = float(dyn.hover.tau_d), dyn.hover.n_rotors
    else:
        tau_d, n_delay = 0.0, 0

    use_delay = tau_d > 1e-9 and n_delay > 0
    u_hist = np.empty((steps + 1, dyn.input_dim), dtype=np.float64) if use_delay else None

    def _delayed_u(t_stage: float, u_now: np.ndarray, k_written: int) -> np.ndarray:
        assert u_hist is not None
        t_del = t_stage - tau_d
        u_eff = np.array(u_now, dtype=np.float64, copy=True)
        if t_del <= 0.0:
            u_eff[:n_delay] = u_hist[0, :n_delay]
            return u_eff
        pos = t_del / dt
        if pos >= k_written:
            u_eff[:n_delay] = u_hist[k_written, :n_delay]
            return u_eff
        i0 = int(math.floor(pos))
        i1 = min(i0 + 1, k_written)
        frac = pos - i0
        u_eff[:n_delay] = (1.0 - frac) * u_hist[i0, :n_delay] + frac * u_hist[i1, :n_delay]
        return u_eff

    for k in range(steps):
        tk = float(t_arr[k])
        uk = np.asarray(u(tk, x_cur) if callable(u) else u, dtype=np.float64)
        if use_delay:
            assert u_hist is not None
            u_hist[k] = uk
            u1 = _delayed_u(tk, uk, k)
            u_mid = _delayed_u(tk + 0.5 * dt, uk, k)
            u4 = _delayed_u(tk + dt, uk, k)
            k1, acc_k, wdot_k = dyn.derivatives(
                x_cur, u1, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio
            )
            k2, _, _ = dyn.derivatives(
                x_cur + 0.5 * dt * k1, u_mid, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio
            )
            k3, _, _ = dyn.derivatives(
                x_cur + 0.5 * dt * k2, u_mid, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio
            )
            k4, _, _ = dyn.derivatives(
                x_cur + dt * k3, u4, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio
            )
            x_next = x_cur + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
            q_norm = float(np.linalg.norm(x_next[6:10]))
            if q_norm > 1e-9:
                x_next[6:10] /= q_norm
        else:
            x_next, acc_k, wdot_k = step_rk4(
                dyn, x_cur, uk, dt, wind_ned=wind_ned, rho=rho, v_ratio=v_ratio
            )
        acc_hist[k] = acc_k
        wdot_hist[k] = wdot_k
        x_cur = x_next
        x_hist[k + 1] = x_cur

    t_end = float(t_arr[-1])
    u_end = np.asarray(u(t_end, x_cur) if callable(u) else u, dtype=np.float64)
    if use_delay:
        assert u_hist is not None
        u_hist[steps] = u_end
        u_end = _delayed_u(t_end, u_end, steps)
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
            ("p.tau_d", dyn.tau_d),
            ("p.tau_m_up", dyn.tau_m_up),
            ("p.tau_m_down", dyn.tau_m_down),
            ("p.yaw_inertia", dyn.yaw_inertia),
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
            ("p.servo_lag_s", dyn.tau_servo),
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


@dataclass(frozen=True)
class OctaveConsistencyReport:
    """Result of executing an exported MATLAB `_dynamics.m` in GNU Octave vs `dynamics.py`."""

    ok: bool
    n_samples: int
    max_rel_err: float
    max_abs_err: float
    rtol: float
    details: str = ""


def _random_test_cases(
    dyn: MulticopterDynamics | FixedWingDynamics | VTOLDynamics,
    n_samples: int,
    seed: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Generate `n_samples` random valid `(x, u, wind_ned, rho)` tuples for `dyn`."""
    rng = np.random.default_rng(seed)
    xs = np.zeros((n_samples, dyn.state_dim), dtype=np.float64)
    us = np.zeros((n_samples, dyn.input_dim), dtype=np.float64)
    winds = rng.uniform(-6.0, 6.0, size=(n_samples, 3))
    rhos = rng.uniform(0.95, 1.30, size=(n_samples,))

    xs[:, 0:3] = rng.uniform(-50.0, 50.0, size=(n_samples, 3))
    if isinstance(dyn, FixedWingDynamics):
        xs[:, 3] = rng.uniform(10.0, 28.0, size=n_samples)
        xs[:, 4:6] = rng.uniform(-4.0, 4.0, size=(n_samples, 2))
    else:
        xs[:, 3:6] = rng.uniform(-12.0, 12.0, size=(n_samples, 3))
    quats = rng.normal(size=(n_samples, 4))
    quats /= np.linalg.norm(quats, axis=1, keepdims=True)
    xs[:, 6:10] = quats
    xs[:, 10:13] = rng.uniform(-2.0, 2.0, size=(n_samples, 3))

    if isinstance(dyn, MulticopterDynamics):
        xs[:, 13:] = rng.uniform(0.05, 0.95, size=(n_samples, dyn.n_rotors))
        us[:, :] = rng.uniform(0.05, 0.95, size=(n_samples, dyn.n_rotors))
    elif isinstance(dyn, FixedWingDynamics):
        if dyn.has_servo_states:
            xs[:, 13:16] = rng.uniform(-0.8, 0.8, size=(n_samples, 3))
        us[:, 0:3] = rng.uniform(-0.8, 0.8, size=(n_samples, 3))
        us[:, 3] = rng.uniform(0.0, 1.0, size=n_samples)
    else:
        nr = dyn.hover.n_rotors
        xs[:, 13 : 13 + nr] = rng.uniform(0.05, 0.95, size=(n_samples, nr))
        if dyn.has_servo_states:
            xs[:, 13 + nr : 16 + nr] = rng.uniform(-0.8, 0.8, size=(n_samples, 3))
        us[:, :nr] = rng.uniform(0.05, 0.95, size=(n_samples, nr))
        us[:, nr : nr + 3] = rng.uniform(-0.8, 0.8, size=(n_samples, 3))
        us[:, nr + 3] = rng.uniform(0.0, 1.0, size=n_samples)
        us[:, nr + 4] = rng.uniform(0.0, 1.0, size=n_samples)

    return xs, us, winds, rhos


def check_octave_consistency(
    model: ModelFile,
    *,
    n_samples: int = 200,
    seed: int = 0,
    rtol: float = 1e-9,
    mass_kg: float | None = None,
    octave_bin: str | None = None,
    mutate_dynamics: Callable[[str], str] | None = None,
    vtol_mode: str = "blended",
) -> OctaveConsistencyReport:
    """Execute the exported MATLAB `_dynamics.m` in GNU Octave at `n_samples` random states and
    compare `[xdot, accel_body, omega_dot]` against `dynamics_from_model(model)`.

    Raises `FileNotFoundError` if `octave` is not installed.
    """
    exe = octave_bin or shutil.which("octave") or shutil.which("octave-cli")
    if not exe:
        raise FileNotFoundError("GNU Octave executable ('octave' or 'octave-cli') not found")

    dyn = dynamics_from_model(model, mass_kg=mass_kg)
    exp = matlab.export(
        model, ExportOptions(mass_kg=mass_kg, name="oct_check", vtol_model=vtol_mode)
    )
    xs, us, winds, rhos = _random_test_cases(dyn, n_samples, seed)

    with tempfile.TemporaryDirectory(prefix="spectra_octave_") as tmp:
        tmp_dir = Path(tmp)
        for fname, content in exp.files.items():
            if fname == "oct_check_dynamics.m" and mutate_dynamics is not None:
                content = mutate_dynamics(content)
            (tmp_dir / fname).write_text(content, encoding="utf-8")

        nx, nu = dyn.state_dim, dyn.input_dim
        inputs = np.hstack([xs, us, winds, rhos[:, None]])
        np.savetxt(tmp_dir / "inputs.csv", inputs, delimiter=",", fmt="%.17g")

        driver = f"""p = oct_check_params();
data = dlmread('inputs.csv', ',');
N = size(data, 1);
nx = {nx};
nu = {nu};
out = zeros(N, nx + 6);
for k = 1:N
    row = data(k, :).';
    x = row(1:nx);
    u = row(nx + 1 : nx + nu);
    wind = row(nx + nu + 1 : nx + nu + 3);
    rho = row(nx + nu + 4);
    [xdot, acc, wdot] = oct_check_dynamics(x, u, wind, rho, p);
    out(k, :) = [xdot(:).', acc(:).', wdot(:).'];
end
fid = fopen('outputs.csv', 'w');
fmt = [repmat('%.17g,', 1, size(out, 2) - 1), '%.17g\\n'];
for k = 1:N
    fprintf(fid, fmt, out(k, :));
end
fclose(fid);
"""
        (tmp_dir / "run_check.m").write_text(driver, encoding="utf-8")
        proc = subprocess.run(
            [exe, "--no-gui", "--quiet", "--eval", "run_check"],
            cwd=str(tmp_dir),
            capture_output=True,
            text=True,
            timeout=120,
            check=False,
        )
        if proc.returncode != 0:
            return OctaveConsistencyReport(
                ok=False,
                n_samples=n_samples,
                max_rel_err=math.inf,
                max_abs_err=math.inf,
                rtol=rtol,
                details=f"octave failed (rc={proc.returncode}): {proc.stderr.strip()}",
            )
        oct_out = np.loadtxt(tmp_dir / "outputs.csv", delimiter=",", ndmin=2)

    py_out = np.empty_like(oct_out)
    for k in range(n_samples):
        if isinstance(dyn, VTOLDynamics) and vtol_mode == "blended":
            xd, acc, wd = dyn.blended_derivatives(xs[k], us[k], wind_ned=winds[k], rho=rhos[k])
        else:
            xd, acc, wd = dyn.derivatives(xs[k], us[k], wind_ned=winds[k], rho=rhos[k])
        py_out[k] = np.concatenate([xd, acc, wd])

    diff = np.abs(oct_out - py_out)
    max_abs = float(np.max(diff))
    denom = np.maximum(np.linalg.norm(py_out, axis=1), 1e-12)
    rel_per_sample = np.linalg.norm(oct_out - py_out, axis=1) / denom
    max_rel = float(np.max(rel_per_sample))
    worst_idx = int(np.argmax(rel_per_sample))
    ok = math.isfinite(max_rel) and max_rel < rtol
    details = (
        f"max_rel_err={max_rel:.3e} (sample {worst_idx}), "
        f"max_abs_err={max_abs:.3e}, rtol={rtol:.1e}"
    )
    return OctaveConsistencyReport(
        ok=ok,
        n_samples=n_samples,
        max_rel_err=max_rel,
        max_abs_err=max_abs,
        rtol=rtol,
        details=details,
    )
