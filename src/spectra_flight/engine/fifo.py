"""PX4's batched raw gyro (`sensor_gyro_fifo`) as one time series, and board-to-body rotation.

A `sensor_gyro_fifo` message holds up to 32 samples per axis (`x[k]`, `y[k]`, `z[k]`, int16
counts in the FRD board frame), of which only the first `samples` are valid; `scale` turns
counts into rad/s and `dt` is the time between samples in microseconds.

Which sample `timestamp_sample` belongs to: the LAST (newest) one of the message. PX4's
`SensorGyroFifo.msg` does not say (its `timestamp_sample` line has no comment), so it was settled
from the drivers (`src/drivers/imu/invensense/icm42688p/ICM42688P.cpp`, the same pattern in the
other InvenSense drivers): `timestamp_sample` is the time of the FIFO watermark's data-ready
interrupt (or the read time when that interrupt is stale), i.e. when the last sample of the
batch arrived; the samples are copied in FIFO order, oldest first; and when the FIFO holds one
sample more than the driver reads, it moves `timestamp_sample` back by one sample period, which
only makes sense if it marks the newest sample read. On the public logs every message holds the
same count (3 on the quads, 4 on the octo), so the data cannot tell the two conventions apart
(consecutive messages tile time at `dt` either way); the ordering within a message is what the
convention fixes.
"""

from __future__ import annotations

import math

import numpy as np

_MAX_SAMPLES = 32
_US = 1e-6


def _matrix(name: str, fields: dict[str, np.ndarray], m: int, k: int) -> np.ndarray:
    return np.stack([fields[f"{name}[{i}]"] for i in range(k)], axis=1) if k else np.empty((m, 0))


def unroll_fifo(fields: dict[str, np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    """Times (s, shape (n,)) and angular rate (rad/s, shape (3, n), board frame) of every valid
    sample of a `sensor_gyro_fifo` topic, in time order.

    Only the first `samples` values of each message are used. Sample k of a message holding N
    lies at `timestamp_sample - (N - 1 - k) · dt` (timestamp_sample marks the last sample: see
    the module docstring). Each message's own `scale` and `dt` are used.
    """
    stamps = fields.get("timestamp_sample", fields["timestamp"])
    t_last = np.asarray(stamps, dtype=np.float64)
    m = len(t_last)
    k_max = 0
    while k_max < _MAX_SAMPLES and f"x[{k_max}]" in fields:
        k_max += 1
    n = np.clip(np.asarray(fields["samples"], dtype=np.int64), 0, k_max)
    dt = np.asarray(fields["dt"], dtype=np.float64) * _US
    scale = np.asarray(fields["scale"], dtype=np.float64)

    k = np.arange(k_max)
    valid = k[None, :] < n[:, None]  # (m, k_max); row-major order is message then sample
    times = (t_last[:, None] - (n[:, None] - 1 - k[None, :]) * dt[:, None])[valid]
    gain = np.broadcast_to(scale[:, None], (m, k_max))[valid]
    xyz = np.stack([
        _matrix(axis, fields, m, k_max)[valid].astype(np.float64) * gain for axis in "xyz"
    ])
    order = np.argsort(times, kind="stable")
    return times[order], xyz[:, order]


def _rotation_matrix(rotation: int) -> np.ndarray | None:
    """PX4's board rotation (`SENS_BOARD_ROT`) as a matrix taking board to body coordinates:
    0..7 yaw 0..315 degrees in 45 degree steps, 8..15 roll 180 degrees then the same yaw
    (PX4 `get_rot_matrix`: Euler roll, pitch, yaw, so R = Rz(yaw) · Rx(roll)). None otherwise."""
    if not 0 <= rotation <= 15:
        return None
    yaw = math.radians(45.0 * (rotation % 8))
    c, s = math.cos(yaw), math.sin(yaw)
    # Exact zeros and ones at the right angles, so a 90 degree rotation is a pure axis swap.
    c, s = (0.0 if abs(v) < 1e-12 else v for v in (c, s))
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    rx = np.diag([1.0, -1.0, -1.0]) if rotation >= 8 else np.eye(3)
    return rz @ rx


def board_to_body(xyz: np.ndarray, rotation: int) -> np.ndarray | None:
    """`xyz` (shape (3, n), board frame) in the body frame for PX4 board rotation `rotation`;
    None for a rotation other than 0 to 15. The fine trims SENS_BOARD_{X,Y,Z}_OFF (a degree
    or so) are not applied: they do not move noise between axes measurably."""
    matrix = _rotation_matrix(int(rotation))
    if matrix is None:
        return None
    return matrix @ np.asarray(xyz, dtype=np.float64)
