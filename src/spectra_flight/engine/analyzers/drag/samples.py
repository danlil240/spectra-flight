"""The drag fit's samples: body specific force, velocity and attitude on a FIT_RATE_HZ grid.

Samples come from the in-air spans less EDGE_TRIM_S at each end, above a minimum height (ground
effect), without fast rotation (the accelerometer sits away from the centre of gravity), and
never across a gap in the velocity or the attitude. The specific force is the mean of the raw
samples in each bin, which also filters vibration; velocity and attitude are interpolated at the
bin centres. Whether the flight was fast or varied enough is the grade's business, not this
module's: it returns samples whenever there is in-air time to take them from.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ... import topic_map
from ...signals import parse_ref
from .._common import air, sig
from ..base import AnalysisContext

FIT_RATE_HZ = 10.0
EDGE_TRIM_S = 3.0  # s left out at each end of an in-air span
MIN_HEIGHT_M = 3.0  # above takeoff, when the vehicle file gives no propeller diameter
MIN_HEIGHT_PROP_DIAMETERS = 2.0  # with one: this many diameters, but at least MIN_HEIGHT_FLOOR_M
MIN_HEIGHT_FLOOR_M = 1.0
MAX_RATE_RAD_S = 1.0  # bins holding a faster body rotation are dropped
GAP_S = 0.5  # a velocity or attitude gap longer than this splits a stretch
RHO_DEFAULT = 1.225  # kg/m^3, ISA sea level, when the log has no air density

_BIN_S = 1.0 / FIT_RATE_HZ


@dataclass(frozen=True, eq=False)
class DragSamples:
    """The kept bins, one row each, in time order. NED and body FRD; r_bn rotates body to NED."""

    t: np.ndarray  # (n,) s, bin centres
    v_ned: np.ndarray  # (n, 3) m/s
    r_bn: np.ndarray  # (n, 3, 3)
    yaw: np.ndarray  # (n,) rad
    f_xy: np.ndarray  # (n, 2) m/s^2, body x and y specific force
    f_z: np.ndarray  # (n,) m/s^2, body z specific force
    rho: np.ndarray  # (n,) kg/m^3
    tilt: np.ndarray  # (n,) rad, between body z and down
    rho_source: str  # "logged" | "default"
    accel_source: str  # "vehicle_acceleration" | "sensor_combined"
    stretches: list[tuple[float, float]]  # the in-air pieces kept (trimmed, high, gap-free)
    autopilot_wind: np.ndarray | None  # (n, 2) m/s north, east: the estimator's, when logged
    wind_fusion: str | None  # "airspeed" | "drag" | None: what EKF2 estimated the wind from


def min_height(ctx: AnalysisContext) -> float:
    """The minimum height above takeoff for a sample, m."""
    data = ctx.vehicle_data
    if data is not None and data.prop_diameter_m:
        return max(MIN_HEIGHT_FLOOR_M, MIN_HEIGHT_PROP_DIAMETERS * data.prop_diameter_m)
    return MIN_HEIGHT_M


def wind_fusion(params: dict[str, float], has_airspeed: bool) -> str | None:
    """What EKF2 fused the wind from: airspeed (EKF2_ARSP_THR > 0 and airspeed data in the
    log: the parameter alone does not mean there was a sensor), else drag
    (EKF2_DRAG_CTRL > 0), else None."""
    if params.get("EKF2_ARSP_THR", 0.0) > 0 and has_airspeed:
        return "airspeed"
    if params.get("EKF2_DRAG_CTRL", 0.0) > 0:
        return "drag"
    return None


def _stacked(ctx: AnalysisContext, names: list[str]) -> tuple[np.ndarray, np.ndarray] | None:
    """Times and values (n, len(names)) of canonical signals sampled together, rows with any
    non-finite value left out, sorted, the last of a repeated time kept; None when one is
    missing."""
    found = [sig(ctx, name) for name in names]
    if any(s is None for s in found):
        return None
    t = np.asarray(found[0].t, dtype=np.float64)
    cols = []
    for s in found:
        y = np.asarray(s.y, dtype=np.float64)
        same = len(s.t) == len(t) and np.array_equal(s.t, t)
        cols.append(y if same else np.interp(t, np.asarray(s.t, np.float64), y))
    values = np.stack(cols, axis=1)
    ok = np.isfinite(values).all(axis=1) & np.isfinite(t)
    t, values = t[ok], values[ok]
    order = np.argsort(t, kind="stable")
    t, values = t[order], values[order]
    keep = np.append(t[1:] != t[:-1], True)
    t, values = t[keep], values[keep]
    return (t, values) if len(t) else None


def _outside(t: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> np.ndarray:
    """Bins [lo, hi) within GAP_S of a gap longer than GAP_S in the sample times t, or beyond
    their ends."""
    out = (lo < t[0]) | (hi > t[-1])
    for i in np.nonzero(np.diff(t) > GAP_S)[0]:
        out |= (hi > t[i] - GAP_S) & (lo < t[i + 1] + GAP_S)
    return out


def _bin_of(t: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The bin each time falls in, and whether it falls in one."""
    idx = np.searchsorted(lo, t, side="right") - 1
    inside = idx >= 0
    inside[inside] = t[inside] < hi[idx[inside]]
    return idx, inside


def _quaternion_at(t: np.ndarray, q: np.ndarray, at: np.ndarray) -> np.ndarray:
    """Quaternions (n, 4) at `at`: componentwise interpolation after putting neighbours in one
    hemisphere, normalised."""
    dots = (q[1:] * q[:-1]).sum(axis=1)
    sign = np.concatenate([[1.0], np.cumprod(np.where(dots < 0.0, -1.0, 1.0))])
    q = q * sign[:, None]
    out = np.stack([np.interp(at, t, q[:, i]) for i in range(4)], axis=1)
    return out / np.linalg.norm(out, axis=1, keepdims=True)


def _dcm(q: np.ndarray) -> np.ndarray:
    """Body-to-NED rotations (n, 3, 3) from PX4 quaternions [w, x, y, z], (n, 4)."""
    w, x, y, z = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], axis=-1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], axis=-1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], axis=-1),
    ], axis=1)


def _rotation_rate(
    ctx: AnalysisContext, att: tuple[np.ndarray, np.ndarray]
) -> tuple[np.ndarray, np.ndarray]:
    """|angular rate| (rad/s) and its times: the measured rate when logged, else the angle
    between consecutive attitude samples over their spacing."""
    rate = _stacked(ctx, [f"rate.{axis}.measured" for axis in topic_map.AXES])
    if rate is not None:
        return rate[0], np.linalg.norm(rate[1], axis=1)
    t, q = att
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    dots = np.clip(np.abs((q[1:] * q[:-1]).sum(axis=1)), 0.0, 1.0)
    return (t[1:] + t[:-1]) / 2.0, 2.0 * np.arccos(dots) / np.diff(t)


def _runs(in_piece: np.ndarray, span: np.ndarray) -> list[tuple[int, int]]:
    """First and last bin index of each run of in_piece bins within one span."""
    start = in_piece & ~np.concatenate([[False], in_piece[:-1] & (span[1:] == span[:-1])])
    end = in_piece & ~np.concatenate([in_piece[1:] & (span[1:] == span[:-1]), [False]])
    return list(zip(np.nonzero(start)[0].tolist(), np.nonzero(end)[0].tolist(), strict=True))


def prepare_samples(ctx: AnalysisContext) -> tuple[DragSamples | None, str]:
    """The drag fit's samples, or None and the reason: "no attitude", "no specific force", or
    "no in-air time above N m", followed by a qualifier when the in-air time is there but the
    local position is missing or every bin rotates too fast."""
    h_min = min_height(ctx)
    no_air = f"no in-air time above {h_min:g} m"
    att = _stacked(ctx, [f"attitude.q{i}" for i in range(4)])
    if att is None:
        return None, "no attitude"
    force = _stacked(ctx, [f"specific_force.{axis}" for axis in "xyz"])
    if force is None:
        return None, "no specific force"
    vel = _stacked(ctx, [f"velocity.{axis}" for axis in "xyz"])
    height_ned = _stacked(ctx, ["position.z"])
    if vel is None or height_ned is None:
        return None, f"{no_air}: the log has no local position"
    spans = air(ctx)
    if not spans:
        return None, no_air
    takeoff = ctx.segments.in_air[0].t0 if ctx.segments.in_air else spans[0][0]
    z0 = float(np.interp(takeoff, height_ned[0], height_ned[1][:, 0]))

    # --- the bins: FIT_RATE_HZ over each trimmed span -----------------------------------
    los, span_ids = [], []
    for k, (t0, t1) in enumerate(spans):
        a, b = t0 + EDGE_TRIM_S, t1 - EDGE_TRIM_S
        count = int(math.floor((b - a) * FIT_RATE_HZ + 1e-9))
        if count > 0:
            los.append(a + np.arange(count) * _BIN_S)
            span_ids.append(np.full(count, k))
    if not los:
        return None, no_air
    lo = np.concatenate(los)
    span = np.concatenate(span_ids)
    hi = lo + _BIN_S
    centre = lo + _BIN_S / 2.0
    n_bins = len(lo)

    height = -(np.interp(centre, height_ned[0], height_ned[1][:, 0]) - z0)
    gap = _outside(vel[0], lo, hi) | _outside(att[0], lo, hi)
    in_piece = (height >= h_min) & ~gap

    idx, inside = _bin_of(force[0], lo, hi)
    counts = np.bincount(idx[inside], minlength=n_bins)
    with np.errstate(invalid="ignore", divide="ignore"):
        f_bin = np.stack([
            np.bincount(idx[inside], weights=force[1][inside, i], minlength=n_bins) / counts
            for i in range(3)
        ], axis=1)

    rate_t, rate = _rotation_rate(ctx, att)
    rate_bin = np.interp(centre, rate_t, rate)
    idx, inside = _bin_of(rate_t, lo, hi)
    np.maximum.at(rate_bin, idx[inside], rate[inside])

    keep = in_piece & (counts > 0) & (rate_bin <= MAX_RATE_RAD_S)
    if not keep.any():
        if not in_piece.any():
            return None, no_air
        return None, f"{no_air} with rotation under {MAX_RATE_RAD_S:g} rad/s"
    stretches = [
        (float(lo[i]), float(hi[j])) for i, j in _runs(in_piece, span) if keep[i:j + 1].any()
    ]

    t = centre[keep]
    v_ned = np.stack([np.interp(t, vel[0], vel[1][:, i]) for i in range(3)], axis=1)
    r_bn = _dcm(_quaternion_at(att[0], att[1], t))
    rho_sig = _stacked(ctx, ["air.rho"])
    if rho_sig is not None and np.any(rho_sig[1][:, 0] > 0):
        good = rho_sig[1][:, 0] > 0
        rho = np.interp(t, rho_sig[0][good], rho_sig[1][good, 0])
        rho_source = "logged"
    else:
        rho, rho_source = np.full(len(t), RHO_DEFAULT), "default"
    ref = topic_map.resolve(ctx.log, "specific_force.x")
    accel_source = parse_ref(ref)[1] if ref is not None else "vehicle_acceleration"
    wind = _stacked(ctx, ["wind.north", "wind.east"])
    airspeed = _stacked(ctx, ["air.true_airspeed"])  # its rows are finite: there was data
    autopilot_wind = None if wind is None else np.stack(
        [np.interp(t, wind[0], wind[1][:, i]) for i in range(2)], axis=1)

    return DragSamples(
        t=t,
        v_ned=v_ned,
        r_bn=r_bn,
        yaw=np.arctan2(r_bn[:, 1, 0], r_bn[:, 0, 0]),
        f_xy=f_bin[keep, :2],
        f_z=f_bin[keep, 2],
        rho=rho,
        tilt=np.arccos(np.clip(r_bn[:, 2, 2], -1.0, 1.0)),
        rho_source=rho_source,
        accel_source=accel_source,
        stretches=stretches,
        autopilot_wind=autopilot_wind,
        wind_fusion=wind_fusion(ctx.log.params, airspeed is not None),
    ), ""
