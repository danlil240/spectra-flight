"""The vehicle model's samples: motor commands, body rates, angular acceleration, body z
specific force and the body air velocity on the angular-velocity topic's own time base.

The motor command is the ESC command: PX4 (1.14 on) logs in actuator_motors the linear thrust
demand u and applies THR_MDL_FAC after it (mixer_module, FunctionMotors::updateValues), sending
the ESC c = f_FAC^-1(u) with f_FAC(c) = (1 - a_FAC) c + a_FAC c^2, a_FAC = THR_MDL_FAC; the
samples undo that (esc_command), so the fitted thrust curve is the vehicle's own.

Samples come from the in-air spans less EDGE_TRIM_S at each end, above the drag job's minimum
height (ground effect). Motor commands are interpolated onto the angular-velocity times. A gap
over GAP_S (or GAP_PERIODS of the topic's periods) in either topic drops the samples within it.
Samples where a used motor is pinned at 0 or 1 for more than SATURATION_S are dropped, and so
is any sample with a non-finite value: nothing is zero-filled. Any dropped sample starts a new
stretch after it (filters and the motor lag restart there, rather than carry the command from
before the hole across it), as does a gap in the angular velocity's own time base. Whether the
flight excited the model is the fit's business, not this module's.

The rate setpoints (vehicle_rates_setpoint), the fit's instruments against closed-loop bias,
are held from each logged sample to the next (as the rate controller holds them) onto the same
times; None when the log has none.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np

from ... import topic_map
from ...air_velocity import body_air_velocity
from ...rotors import GeometryError, hover_rotor_geometry, rotor_geometry
from ...signals import parse_ref
from .._common import air, sig
from ..base import AnalysisContext, NotApplicable
from ..drag.samples import EDGE_TRIM_S, _quaternion_at, min_height, stacked

MIN_DYNAMIC_RATE_HZ = 100.0
MIN_ESC_RPM_RATE_HZ = 50.0  # minimum per-motor ESC RPM rate for RPM-driven thrust/torque fits
RPM_TO_RAD_S = 2.0 * math.pi / 60.0
GAP_S = 0.1  # floor of the gap threshold: a longer gap in a topic splits a stretch
GAP_PERIODS = 2.5  # a topic's gap threshold is at least this many of its sample periods
SATURATION_S = 0.05  # a motor pinned at 0 or 1 for longer than this drops its samples
MAX_ROTORS = 12  # motors.output0..11
HOLDOUT_GUARD_S = 0.1  # the fit keeps this far from a hold-out span (interpolation)
HOLDOUT_BLOCK_S = 20.0  # the hold-out is cut from the in-air time in blocks of this length

_AXES = ("roll", "pitch", "yaw")


@dataclass(frozen=True, eq=False)
class ModelSamples:
    """The kept samples, one row each, in time order. Body FRD."""

    t: np.ndarray  # (n,) s, the angular-velocity topic's times
    u: np.ndarray  # (n, N) the ESC command (actuator_motors through PX4's THR_MDL_FAC inverse)
    w: np.ndarray  # (n, 3) rad/s, body rates
    wdot: np.ndarray  # (n, 3) rad/s^2, PX4's filtered rate derivative
    f_z: np.ndarray  # (n,) m/s^2, body z specific force
    w_z: np.ndarray  # (n,) m/s, body z air velocity (see w_z_source)
    voltage: np.ndarray | None  # (n,) V, the battery's
    stretch: np.ndarray  # (n,) int, consecutive from 0: gap-free pieces
    rate_hz: float  # the angular-velocity topic's rate
    motor_rate_hz: float  # the motor topic's rate
    dynamic: bool  # both rates reach MIN_DYNAMIC_RATE_HZ
    dgyro_cutoff_hz: float | None  # IMU_DGYRO_CUTOFF
    accel_cutoff_hz: float | None  # IMU_ACCEL_CUTOFF
    w_z_source: str  # "ground velocity" | "wind"
    thr_mdl_fac: float  # THR_MDL_FAC, the autopilot's thrust curve factor
    hover_thrust: float | None  # median of the valid estimates within the kept stretches
    w_sp: np.ndarray | None = None  # (n, 3) rad/s, the rate setpoints held; None: not logged
    # (n, 2) m/s, body x and y air velocity, as w_z; None for a VTOL, whose wing and tail give
    # moments with the speed that are not the rotors'
    v_xy: np.ndarray | None = None
    # Optional ESC telemetry (esc_status), interpolated onto t in rotor order; None when absent
    # or not reported (e.g. bidirectional DShot leaves voltage/current/temperature at 0).
    esc_rpm: np.ndarray | None = None  # (n, N) RPM
    esc_voltage: np.ndarray | None = None  # (n, N) V
    esc_current: np.ndarray | None = None  # (n, N) A
    esc_temperature: np.ndarray | None = None  # (n, N) degC
    esc_rate_hz: float = 0.0  # minimum per-motor ESC RPM update rate (Hz); 0 when absent
    esc_topic_rate_hz: float = 0.0  # esc_status topic publication rate (Hz); 0 when absent


def holdout_spans(
    in_air: Sequence[tuple[float, float]], every: int, block_s: float = HOLDOUT_BLOCK_S
) -> list[tuple[float, float]]:
    """The hold-out: the in-air time, span after span, cut into consecutive blocks of block_s
    (a block ends early at the end of an in-air span; the last may be short), numbered from 1;
    the blocks whose number is a multiple of `every`, in log time."""
    if every < 2:
        raise ValueError(f"hold out every {every}th block: needs at least 2 (1 holds out all)")
    out = []
    number = 0
    for t0, t1 in in_air:
        k = 0
        while t0 + k * block_s < t1:
            number += 1
            if number % every == 0:
                out.append((float(t0 + k * block_s), float(min(t0 + (k + 1) * block_s, t1))))
            k += 1
    return out


def _pick(s: ModelSamples, keep: np.ndarray) -> ModelSamples:
    """The samples where `keep`; a new stretch starts wherever the kept samples are not
    consecutive in s (or were in different stretches)."""
    index = np.flatnonzero(keep)
    new = np.concatenate([[True], (np.diff(index) > 1) | (np.diff(s.stretch[index]) != 0)])[
        : len(index)]
    pick = {name: None if getattr(s, name) is None else getattr(s, name)[keep]
            for name in ("t", "u", "w", "wdot", "f_z", "w_z", "voltage", "w_sp", "v_xy",
                         "esc_rpm", "esc_voltage", "esc_current", "esc_temperature")}
    return dataclasses.replace(s, **pick, stretch=(np.cumsum(new) - 1).astype(np.int64))


def _in_spans(t: np.ndarray, spans: Sequence[tuple[float, float]]) -> np.ndarray:
    inside = np.zeros(len(t), dtype=bool)
    for t0, t1 in spans:
        inside |= (t >= t0) & (t < t1)
    return inside


def within(s: ModelSamples, spans: Sequence[tuple[float, float]]) -> ModelSamples:
    """The samples with t0 <= t < t1 for some span."""
    return _pick(s, _in_spans(s.t, spans))


def without(s: ModelSamples, spans: Sequence[tuple[float, float]]) -> ModelSamples:
    """The samples with t0 <= t < t1 for no span."""
    return _pick(s, ~_in_spans(s.t, spans))


def _gz_esc_normalized(
    um: np.ndarray,
    motor_indices: Sequence[int],
    params: Mapping[str, float],
) -> np.ndarray:
    """Convert Gazebo ESC commands into true fractional rotor speed ``omega / omega_max``.

    PX4's ``GZMixingInterfaceESC`` maps normalized motor command ``c in [0, 1]`` linearly onto
    ``[SIM_GZ_EC_MINk, SIM_GZ_EC_MAXk]`` rad/s when ``SIM_GZ_EN == 1``. Flights logged with a
    non-zero idle floor (e.g. default ``SIM_GZ_EC_MIN = 150``, ``MAX = 1000``) therefore command
    higher rotor speed at a given ``c`` than flights logged with ``SIM_GZ_EC_MIN = 0``. Rescaling
    ``c -> (MIN + (MAX - MIN) * c) / MAX`` restores consistent fractional rotor speed across logs
    and is an exact identity when ``SIM_GZ_EN != 1`` or ``SIM_GZ_EC_MIN == 0``.
    """
    if float(params.get("SIM_GZ_EN", 0.0)) != 1.0:
        return um
    func_to_ch: dict[int, int] = {}
    for ch in range(1, 13):
        fn = params.get(f"SIM_GZ_EC_FUNC{ch}")
        if fn is not None and math.isfinite(float(fn)):
            func_to_ch[int(round(float(fn)))] = ch
    out: np.ndarray | None = None
    for col, m_idx in enumerate(motor_indices):
        ch = func_to_ch.get(101 + int(m_idx))
        if ch is None:
            continue
        ec_min = float(params.get(f"SIM_GZ_EC_MIN{ch}", 0.0))
        ec_max = float(params.get(f"SIM_GZ_EC_MAX{ch}", 0.0))
        if (
            math.isfinite(ec_min)
            and math.isfinite(ec_max)
            and ec_max > 0.0
            and 0.0 < ec_min < ec_max
        ):
            if out is None:
                out = um.copy()
            frac_min = ec_min / ec_max
            out[:, col] = frac_min + (1.0 - frac_min) * um[:, col]
    return um if out is None else out


def esc_command(u: np.ndarray, thr_mdl_fac: float) -> np.ndarray:
    """The ESC command c whose (1 - a) c + a c^2 is the logged thrust demand u, a = THR_MDL_FAC
    (PX4's inverse, applied after actuator_motors); u itself when a is 0. The stable root
    2u / ((1 - a) + sqrt((1 - a)^2 + 4 a u)); u clipped to [0, 1] first, so 0 stays 0 and 1
    stays 1. NaN stays NaN."""
    u = np.clip(np.asarray(u, dtype=np.float64), 0.0, 1.0)
    a = float(thr_mdl_fac)
    if not math.isfinite(a) or a <= 0.0:
        return u
    a = min(a, 1.0)
    root = (1.0 - a) + np.sqrt((1.0 - a) ** 2 + 4.0 * a * u)
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(u > 0.0, 2.0 * u / root, u)


def _rate_hz(t: np.ndarray) -> float:
    if len(t) < 2:
        return 0.0
    step = float(np.median(np.diff(t)))
    return 1.0 / step if step > 0.0 else 0.0


def _gap_s(t: np.ndarray) -> float:
    """The step over which a topic counts as having a gap: GAP_S, or 2.5 of its own periods
    when it is logged slower than that allows (a 10 Hz topic steps 0.1 s every sample)."""
    return max(GAP_S, GAP_PERIODS * float(np.median(np.diff(t)))) if len(t) > 1 else GAP_S


def _gaps(t: np.ndarray) -> list[tuple[float, float]]:
    return [
        (float(t[i]), float(t[i + 1])) for i in np.nonzero(np.diff(t) > _gap_s(t))[0]
    ]


def _cutoff(params: dict[str, float], name: str) -> float | None:
    value = params.get(name)
    return float(value) if value is not None and np.isfinite(value) and value > 0 else None


def _finite(s) -> tuple[np.ndarray, np.ndarray]:
    t, y = np.asarray(s.t, dtype=np.float64), np.asarray(s.y, dtype=np.float64)
    ok = np.isfinite(t) & np.isfinite(y)
    return t[ok], y[ok]


def held(t_sample: np.ndarray, y: np.ndarray, t: np.ndarray) -> np.ndarray:
    """y (m, ...) sampled at t_sample, held from each sample to the next, at the times t; the
    first sample before it."""
    i = np.searchsorted(t_sample, t, side="right") - 1
    return y[np.maximum(i, 0)]


def saturated_spans(t: np.ndarray, u: np.ndarray) -> list[tuple[float, float]]:
    """[start, end) of each run of motor samples with any command at 0 or 1 that lasts longer
    than SATURATION_S."""
    pinned = np.any((u >= 1.0) | (u <= 0.0), axis=1)
    if not pinned.any():
        return []
    dt = float(np.median(np.diff(t)))
    edges = np.diff(np.concatenate([[0], pinned.astype(np.int8), [0]]))
    out = []
    for i, j in zip(np.nonzero(edges == 1)[0], np.nonzero(edges == -1)[0] - 1, strict=True):
        if t[j] - t[i] + dt > SATURATION_S:
            out.append((float(t[i]), float(t[j] + dt)))
    return out


def esc_slot_map(log, motor_indices: Sequence[int] | None = None) -> dict[int, int]:
    """Map PX4 motor index (0..11) -> esc_status.esc[slot] index.

    Uses ``esc[slot].actuator_function`` (PX4 OutputFunction 101..112 -> motors 0..11) when
    logged so permuted DShot/CAN wiring aligns with ``actuator_motors.control[m]``, falling
    back to direct slot index ``m = slot`` when ``actuator_function`` is absent or 0.
    """
    count_sig = topic_map.get(log, "esc.count")
    max_slots = MAX_ROTORS
    if count_sig is not None and len(count_sig.y):
        vals = np.asarray(count_sig.y, dtype=np.float64)
        fin = vals[np.isfinite(vals) & (vals > 0)]
        if len(fin):
            max_slots = min(MAX_ROTORS, int(round(float(np.max(fin)))))

    explicit: dict[int, int] = {}
    fallback_slots: list[int] = []
    for slot in range(max_slots):
        if topic_map.resolve(log, f"esc.rpm{slot}") is None:
            continue
        af_sig = topic_map.get(log, f"esc.actuator_function{slot}")
        mapped = False
        if af_sig is not None and len(af_sig.y):
            af = np.asarray(af_sig.y, dtype=np.float64)
            valid = af[np.isfinite(af) & (af >= 101.0) & (af <= 100.0 + MAX_ROTORS)]
            if len(valid):
                m_idx = int(round(float(np.median(valid)))) - 101
                if 0 <= m_idx < MAX_ROTORS and m_idx not in explicit:
                    explicit[m_idx] = slot
                    mapped = True
        if not mapped:
            fallback_slots.append(slot)

    mapping = dict(explicit)
    for slot in fallback_slots:
        if slot not in mapping:
            mapping[slot] = slot
    if motor_indices is not None:
        return {int(m): mapping[int(m)] for m in motor_indices if int(m) in mapping}
    return mapping


def esc_channel_series(
    log, canonical_prefix: str, slot: int,
) -> tuple[np.ndarray, np.ndarray, float] | None:
    """Extract fresh ``(t_s, values, topic_rate_hz)`` for ``esc_status.esc[slot]``.

    When ``esc[slot].timestamp`` is logged and varies, retains only rows where that ESC
    published a new packet (avoiding DroneCAN round-robin zero-order-hold staircasing) while
    keeping ``t_s`` on ``esc_status.timestamp``'s log-relative seconds clock.
    """
    s = topic_map.get(log, f"{canonical_prefix}{slot}")
    if s is None or len(s.t) < 2:
        return None
    t_raw = np.asarray(s.t, dtype=np.float64)
    y_raw = np.asarray(s.y, dtype=np.float64)
    topic_hz = _rate_hz(t_raw)
    ok = np.isfinite(t_raw) & np.isfinite(y_raw)

    ts_sig = topic_map.get(log, f"esc.timestamp{slot}")
    if ts_sig is not None and len(ts_sig.y) == len(t_raw):
        ts_i = np.asarray(ts_sig.y, dtype=np.float64)
        valid_ts = np.isfinite(ts_i) & (ts_i > 0.0)
        if int(valid_ts.sum()) >= 2:
            changed = np.concatenate([[True], np.diff(ts_i) != 0.0])
            fresh = ok & valid_ts & changed
            if int(fresh.sum()) >= 2:
                ok = fresh

    t_u, y_u = t_raw[ok], y_raw[ok]
    if len(t_u) < 2:
        return None
    inc = np.concatenate([[True], np.diff(t_u) > 0.0])
    t_u, y_u = t_u[inc], y_u[inc]
    if len(t_u) < 2:
        return None
    return t_u, y_u, topic_hz


def _rate_in_window(t_u: np.ndarray, t0: float, t1: float) -> float:
    in_win = (t_u >= t0 - 0.5) & (t_u <= t1 + 0.5)
    t_sel = t_u[in_win] if int(in_win.sum()) >= 2 else t_u
    return _rate_hz(t_sel)


def _ingest_esc_telemetry(
    log, motor_indices: Sequence[int], t: np.ndarray,
) -> tuple[
    np.ndarray | None,
    np.ndarray | None,
    np.ndarray | None,
    np.ndarray | None,
    float,
    float,
]:
    """Interpolate ESC RPM (and optional V/I/T) onto kept times ``t`` in ``motor_indices`` order."""
    if len(t) == 0 or not motor_indices:
        return None, None, None, None, 0.0, 0.0
    slots = esc_slot_map(log, motor_indices)
    if len(slots) != len(motor_indices):
        return None, None, None, None, 0.0, 0.0

    t0, t1 = float(t[0]), float(t[-1])
    rpm_cols: list[np.ndarray] = []
    per_motor_rates: list[float] = []
    topic_rates: list[float] = []
    for m in motor_indices:
        got = esc_channel_series(log, "esc.rpm", slots[int(m)])
        if got is None:
            return None, None, None, None, 0.0, 0.0
        tu, yu, thz = got
        # Require the ESC stream to actually span the kept flight window
        if tu[0] > t1 or tu[-1] < t0:
            return None, None, None, None, 0.0, 0.0
        interp = np.interp(t, tu, yu, left=np.nan, right=np.nan)
        # Mark large ESC telemetry gaps (> max(0.5 s, 5 * period)) as NaN
        rate_i = _rate_in_window(tu, t0, t1)
        gap_thr = max(0.5, 5.0 / rate_i) if rate_i > 0.0 else 0.5
        for gi in np.nonzero(np.diff(tu) > gap_thr)[0]:
            interp[(t > tu[gi]) & (t < tu[gi + 1])] = np.nan
        rpm_cols.append(interp)
        per_motor_rates.append(rate_i)
        topic_rates.append(thz)

    esc_rpm = np.stack(rpm_cols, axis=1)
    if not np.isfinite(esc_rpm).any() or float(np.nanmax(esc_rpm)) <= 0.0:
        return None, None, None, None, 0.0, 0.0

    def _optional_matrix(prefix: str) -> np.ndarray | None:
        cols: list[np.ndarray] = []
        for m in motor_indices:
            got = esc_channel_series(log, prefix, slots[int(m)])
            if got is None:
                return None
            tu, yu, _ = got
            cols.append(np.interp(t, tu, yu, left=np.nan, right=np.nan))
        mat = np.stack(cols, axis=1)
        fin = mat[np.isfinite(mat)]
        if len(fin) == 0 or float(np.max(np.abs(fin))) <= 0.0:
            return None
        return mat

    esc_v = _optional_matrix("esc.voltage")
    esc_i = _optional_matrix("esc.current")
    esc_temp = _optional_matrix("esc.temperature")
    esc_rate_hz = float(min(per_motor_rates)) if per_motor_rates else 0.0
    esc_topic_rate_hz = float(max(topic_rates)) if topic_rates else 0.0
    return esc_rpm, esc_v, esc_i, esc_temp, esc_rate_hz, esc_topic_rate_hz


def model_samples(
    ctx: AnalysisContext, wind_ne: tuple[float, float] | np.ndarray | None = None
) -> ModelSamples:
    """The model's samples, or NotApplicable with the reason there are none."""
    log = ctx.log
    try:
        if ctx.vehicle.vtol_type is not None:
            geometry, motor_indices, _ = hover_rotor_geometry(log.params, ctx.vehicle_data)
        else:
            geometry = rotor_geometry(log.params, ctx.vehicle_data)
            motor_indices = tuple(range(geometry.count))
    except GeometryError as error:
        raise NotApplicable(str(error)) from error
    n_rotors = geometry.count
    if max(motor_indices, default=-1) >= MAX_ROTORS or n_rotors > MAX_ROTORS:
        raise NotApplicable(f"{n_rotors} rotors: the log names at most {MAX_ROTORS} motor outputs")

    # --- inputs -------------------------------------------------------------------------
    ref = topic_map.resolve(log, "motors.output0")
    if ref is None or parse_ref(ref)[1] != "actuator_motors":
        fallback = "" if ref is None else (
            f"; {parse_ref(ref)[1]} (PWM) is not usable, its units are not the command's")
        raise NotApplicable(f"the log has no actuator_motors (normalised motor commands){fallback}")
    motors = [topic_map.get(log, f"motors.output{i}") for i in motor_indices]
    if any(m is None for m in motors):
        raise NotApplicable(f"actuator_motors does not log {n_rotors} motor channels")
    tm = np.asarray(motors[0].t, dtype=np.float64)
    params = log.params
    thr_mdl_fac = float(params.get("THR_MDL_FAC", 0.0))
    um_raw = esc_command(np.stack([np.asarray(m.y, dtype=np.float64) for m in motors], axis=1),
                         thr_mdl_fac)
    um = _gz_esc_normalized(um_raw, motor_indices, params)
    if len(tm) < 2:
        raise NotApplicable("actuator_motors holds too few samples")

    rates = [sig(ctx, f"rate.{axis}.measured") for axis in _AXES]
    if any(r is None for r in rates):
        raise NotApplicable("the log has no angular velocity")
    accels = [sig(ctx, f"angular_accel.{axis}") for axis in "xyz"]
    if any(a is None for a in accels):
        raise NotApplicable(
            "the log has no angular acceleration (vehicle_angular_velocity.xyz_derivative)")
    rate_stack = stacked(ctx, [f"rate.{axis}.measured" for axis in _AXES]
                          + [f"angular_accel.{axis}" for axis in "xyz"])
    if rate_stack is None:
        raise NotApplicable("the angular velocity holds no finite samples")
    t_av, values = rate_stack
    force_s = sig(ctx, "specific_force.z")
    if force_s is None:
        raise NotApplicable("the log has no specific force")
    att = stacked(ctx, [f"attitude.q{i}" for i in range(4)])
    if att is None:
        raise NotApplicable("the log has no attitude")
    vel = stacked(ctx, [f"velocity.{axis}" for axis in "xyz"])
    height_ned = stacked(ctx, ["position.z"])
    if vel is None or height_ned is None:
        raise NotApplicable("the log has no local position")

    # --- the time base: trimmed in-air spans, above the minimum height ---------------------
    h_min = min_height(ctx)
    no_air = f"no in-air time above {h_min:g} m"
    spans = air(ctx)
    if not spans:
        raise NotApplicable(no_air)
    takeoff = ctx.segments.in_air[0].t0 if ctx.segments.in_air else spans[0][0]
    z0 = float(np.interp(takeoff, height_ned[0], height_ned[1][:, 0]))
    span_id = np.full(len(t_av), -1)
    for k, (t0, t1) in enumerate(spans):
        span_id[(t_av >= t0 + EDGE_TRIM_S) & (t_av <= t1 - EDGE_TRIM_S)] = k
    height = -(np.interp(t_av, height_ned[0], height_ned[1][:, 0]) - z0)

    u = np.stack([np.interp(t_av, tm, um[:, i]) for i in range(n_rotors)], axis=1)
    keep = (span_id >= 0) & (height >= h_min) & (t_av >= tm[0]) & (t_av <= tm[-1])
    keep &= np.isfinite(u).all(axis=1)  # a NaN command drops the samples it touches
    for a, b in _gaps(tm):  # (a hole in t_av holds no sample of its own)
        keep &= ~((t_av > a) & (t_av < b))
    for a, b in saturated_spans(tm, um_raw):
        keep &= ~((t_av >= a) & (t_av < b))

    tf, yf = _finite(force_s)
    if len(tf) == 0:
        raise NotApplicable("the specific force holds no finite samples")
    f_z = np.interp(t_av, tf, yf)
    if not keep.any():
        raise NotApplicable(no_air + " with the motor commands in range and finite")

    index = np.flatnonzero(keep)
    t = t_av[index]
    span_kept = span_id[index]
    new = np.concatenate([[True], (np.diff(index) > 1) | (np.diff(t) > _gap_s(t_av))
                          | (span_kept[1:] != span_kept[:-1])])
    stretch = np.cumsum(new) - 1

    # --- body air velocity ---------------------------------------------------------------
    v = np.stack([np.interp(t, vel[0], vel[1][:, i]) for i in range(3)], axis=1)
    v_body = body_air_velocity(v, _quaternion_at(att[0], att[1], t), wind_ne)

    volt = sig(ctx, "battery.voltage")
    voltage = None
    if volt is not None:
        tv, yv = _finite(volt)
        voltage = np.interp(t, tv, yv) if len(tv) else None

    setpoints = stacked(ctx, [f"rate.{axis}.setpoint" for axis in _AXES])
    w_sp = None if setpoints is None else held(setpoints[0], setpoints[1], t)

    hover = None
    estimate, valid = sig(ctx, "hover_thrust"), sig(ctx, "hover_thrust.valid")
    if estimate is not None:
        te, ye = np.asarray(estimate.t, np.float64), np.asarray(estimate.y, np.float64)
        ok = np.isfinite(ye)
        if valid is not None:
            ok &= np.interp(te, valid.t, np.asarray(valid.y, np.float64)) > 0.5
        starts = t[new]
        ends = t[np.concatenate([new[1:], [True]])]
        inside = np.zeros(len(te), dtype=bool)
        for a, b in zip(starts, ends, strict=True):
            inside |= (te >= a) & (te <= b)
        picked = ye[ok & inside]
        hover = float(np.median(picked)) if len(picked) else None

    esc_rpm, esc_v, esc_i, esc_temp, esc_rate_hz, esc_topic_rate_hz = _ingest_esc_telemetry(
        log, motor_indices, t
    )

    return ModelSamples(
        t=t,
        u=u[keep],
        w=values[keep, :3],
        wdot=values[keep, 3:],
        f_z=f_z[keep],
        w_z=v_body[:, 2],
        voltage=voltage,
        stretch=stretch.astype(np.int64),
        rate_hz=_rate_hz(t_av),
        motor_rate_hz=_rate_hz(tm),
        dynamic=min(_rate_hz(t_av), _rate_hz(tm)) >= MIN_DYNAMIC_RATE_HZ,
        dgyro_cutoff_hz=_cutoff(params, "IMU_DGYRO_CUTOFF"),
        accel_cutoff_hz=_cutoff(params, "IMU_ACCEL_CUTOFF"),
        w_z_source="wind" if wind_ne is not None else "ground velocity",
        thr_mdl_fac=thr_mdl_fac,
        hover_thrust=hover,
        w_sp=w_sp,
        v_xy=None if ctx.vehicle.vtol_type is not None else v_body[:, :2],
        esc_rpm=esc_rpm,
        esc_voltage=esc_v,
        esc_current=esc_i,
        esc_temperature=esc_temp,
        esc_rate_hz=esc_rate_hz,
        esc_topic_rate_hz=esc_topic_rate_hz,
    )
