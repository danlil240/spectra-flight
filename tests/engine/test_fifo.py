import numpy as np
import pytest

from spectra_flight.engine.fifo import board_to_body, unroll_fifo
from spectra_flight.engine.reader import load_ulog
from tests.synth import quad_hover_log

SCALE = 0.001
DT_US = 500.0
JUNK = 32767  # in the slots past `samples`: must never reach the output


def _fields(samples: list[int], last_sample_s: list[float]) -> dict[str, np.ndarray]:
    """A sensor_gyro_fifo topic: message i holds samples[i] valid values, x counts
    100·i + k, y = -x, z = 2·x, timestamp_sample[i] the time of its last valid sample."""
    m = len(samples)
    x = np.full((m, 32), JUNK, dtype=np.int16)
    for i, n in enumerate(samples):
        x[i, :n] = 100 * i + np.arange(n)
    ts = np.asarray(last_sample_s, dtype=np.float64)
    fields = {
        "timestamp": ts + 50e-6,
        "timestamp_sample": ts,
        "device_id": np.full(m, 7, np.uint32),
        "dt": np.full(m, DT_US, np.float32),
        "scale": np.full(m, SCALE, np.float32),
        "samples": np.asarray(samples, np.uint8),
    }
    for k in range(32):
        fields[f"x[{k}]"] = x[:, k]
        fields[f"y[{k}]"] = np.where(x[:, k] == JUNK, JUNK, -x[:, k]).astype(np.int16)
        fields[f"z[{k}]"] = np.where(x[:, k] == JUNK, JUNK, 2 * x[:, k]).astype(np.int16)
    return fields


def _contiguous(samples: list[int], t0: float = 1.0) -> list[float]:
    """Last-sample times of messages that tile time at DT_US with no gap or overlap."""
    dt = DT_US * 1e-6
    ends = np.cumsum(samples)
    return list(t0 + (ends - 1) * dt)


def test_unroll_uses_only_valid_samples():
    samples = [2, 0, 3, 32]
    t, xyz = unroll_fifo(_fields(samples, _contiguous(samples)))
    assert t.shape == (37,) and xyz.shape == (3, 37)
    assert np.all(np.abs(xyz) < JUNK * SCALE * 0.5)  # no junk slot got through
    counts = np.concatenate([100 * i + np.arange(n) for i, n in enumerate(samples)])
    assert xyz[0] == pytest.approx(counts * SCALE, rel=1e-6)
    assert xyz[1] == pytest.approx(-counts * SCALE, rel=1e-6)
    assert xyz[2] == pytest.approx(2 * counts * SCALE, rel=1e-6)


def test_a_message_with_zero_samples_contributes_nothing():
    t, xyz = unroll_fifo(_fields([0, 0], [1.0, 1.001]))
    assert t.shape == (0,) and xyz.shape == (3, 0)


def test_unrolled_times_are_increasing_at_dt():
    samples = [4, 4, 2, 4, 3, 1, 4]
    t, _ = unroll_fifo(_fields(samples, _contiguous(samples)))
    assert len(t) == sum(samples)
    assert np.diff(t) == pytest.approx(np.full(len(t) - 1, DT_US * 1e-6), abs=1e-9)


def test_timestamp_sample_is_the_time_of_the_last_sample():
    t, xyz = unroll_fifo(_fields([3], [2.0]))
    assert t == pytest.approx([2.0 - 2 * DT_US * 1e-6, 2.0 - DT_US * 1e-6, 2.0])
    assert xyz[0] == pytest.approx(np.array([0, 1, 2]) * SCALE)  # oldest first


def test_scale_is_taken_per_message():
    fields = _fields([2, 2], _contiguous([2, 2]))
    fields["scale"] = np.array([SCALE, 2 * SCALE], np.float32)
    _, xyz = unroll_fifo(fields)
    assert xyz[0] == pytest.approx(np.array([0, 1, 200, 202]) * SCALE, rel=1e-6)


def test_board_rotation_yaw_90_swaps_axes():
    board = np.array([[1.0, 0.0], [0.0, 1.0], [0.0, 0.0]])  # columns: board x, board y
    body = board_to_body(board, 2)  # ROTATION_YAW_90
    assert body[:, 0] == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)  # board x is body y
    assert body[:, 1] == pytest.approx([-1.0, 0.0, 0.0], abs=1e-12)  # board y is body -x


def test_board_rotation_none_is_the_identity():
    xyz = np.arange(12.0).reshape(3, 4)
    assert board_to_body(xyz, 0) == pytest.approx(xyz)


@pytest.mark.parametrize(
    ("rotation", "expected"),
    [
        (4, [-1.0, -2.0, 3.0]),  # YAW_180
        (6, [2.0, -1.0, 3.0]),  # YAW_270
        (8, [1.0, -2.0, -3.0]),  # ROLL_180
        (10, [2.0, 1.0, -3.0]),  # ROLL_180_YAW_90 (PX4 rotate_3f: x = y, y = x, z = -z)
        (12, [-1.0, 2.0, -3.0]),  # ROLL_180_YAW_180
    ],
)
def test_board_rotations_match_px4(rotation, expected):
    body = board_to_body(np.array([[1.0], [2.0], [3.0]]), rotation)
    assert body[:, 0] == pytest.approx(expected, abs=1e-12)


def test_board_rotation_yaw_45_keeps_the_norm():
    body = board_to_body(np.array([[1.0], [0.0], [0.0]]), 1)
    assert body[:, 0] == pytest.approx([np.sqrt(0.5), np.sqrt(0.5), 0.0], abs=1e-12)


@pytest.mark.parametrize("rotation", [-1, 16, 34, 100])
def test_unsupported_board_rotation_is_none(rotation):
    assert board_to_body(np.zeros((3, 2)), rotation) is None


def test_synthetic_fifo_unrolls_into_a_contiguous_2_khz_series():
    log = quad_hover_log(gyro_fifo=True)
    fifo = log.topics[("sensor_gyro_fifo", 0)]
    assert set(np.unique(fifo["samples"])) == {2, 4}
    t, xyz = unroll_fifo(fifo)
    assert np.diff(t) == pytest.approx(np.full(len(t) - 1, 5e-4), abs=1e-9)
    assert np.all(np.abs(xyz) < 10.0)  # the junk past `samples` never got through
    # raw = measured rate (interpolated) + the 120 Hz line, to the count quantisation
    rate = log.topics[("vehicle_angular_velocity", 0)]
    expected = np.interp(t, rate["timestamp"], rate["xyz[0]"]) + 0.05 * np.sin(
        2 * np.pi * 120.0 * t
    )
    scale = float(fifo["scale"][0])
    assert np.max(np.abs(xyz[0] - expected)) <= scale


@pytest.mark.reallog
def test_quad_fifo_tiles_time_at_dt(fifo_clean_path):
    log = load_ulog(fifo_clean_path, ["sensor_gyro_fifo"])
    fifo = log.topics[("sensor_gyro_fifo", 0)]
    t, xyz = unroll_fifo(fifo)
    assert len(t) == int(np.sum(fifo["samples"]))
    steps = np.diff(t)
    # Consecutive messages neither overlap nor leave a gap: the steps sit at dt (500 us) up to
    # the driver's interrupt-time jitter, except across logging dropouts.
    assert np.median(steps) == pytest.approx(5e-4, abs=1e-6)
    assert np.mean(np.abs(steps - 5e-4) < 60e-6) > 0.99
    assert np.min(steps) > 0.0
    assert np.all(np.isfinite(xyz)) and np.max(np.abs(xyz)) < 35.0
