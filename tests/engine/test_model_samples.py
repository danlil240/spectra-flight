"""The vehicle model's samples: what model_samples keeps from a flight, and why it gives none."""

import dataclasses

import numpy as np
import pytest

from spectra_flight.engine.analyzers.base import AnalysisContext, NotApplicable
from spectra_flight.engine.analyzers.drag.samples import EDGE_TRIM_S, min_height
from spectra_flight.engine.analyzers.model import ANALYZERS
from spectra_flight.engine.analyzers.model.samples import (
    esc_command,
    holdout_spans,
    model_samples,
    within,
    without,
)
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import quad_hover_log


def with_force(log):
    """quad_hover_log logs no specific force: add a vehicle_acceleration at 100 Hz."""
    t = np.arange(0.0, log.duration_s, 0.01)
    topics = dict(log.topics)
    topics[("vehicle_acceleration", 0)] = {
        "timestamp": t,
        "xyz[0]": np.zeros_like(t), "xyz[1]": np.zeros_like(t),
        "xyz[2]": -9.8 - 0.5 * np.sin(t),
    }
    return dataclasses.replace(log, topics=topics)


def context(log):
    return AnalysisContext(log, detect_vehicle(log), segment_flight(log))


def edit_topic(log, name, **fields):
    topics = dict(log.topics)
    topics[(name, 0)] = {**topics[(name, 0)], **fields}
    return dataclasses.replace(log, topics=topics)


@pytest.fixture(scope="module")
def log():
    return with_force(quad_hover_log())


@pytest.fixture(scope="module")
def samples(log):
    return model_samples(context(log))


def test_package_holds_the_vehicle_model_analyzer():
    assert [a.name for a in ANALYZERS] == ["vehicle_model", "fw_vehicle_model"]


def test_samples_lie_in_the_trimmed_air_above_the_minimum_height(log, samples):
    ctx = context(log)
    spans = [(s.t0 + EDGE_TRIM_S, s.t1 - EDGE_TRIM_S) for s in ctx.segments.in_air]
    inside = np.zeros(len(samples.t), dtype=bool)
    for t0, t1 in spans:
        inside |= (samples.t >= t0) & (samples.t <= t1)
    assert inside.all()
    pos = log.signal("vehicle_local_position.z")
    z0 = np.interp(ctx.segments.in_air[0].t0, pos.t, pos.y)
    height = -(np.interp(samples.t, pos.t, pos.y) - z0)
    assert (height >= min_height(ctx) - 1e-9).all()
    assert len(samples.t) > 1000


def test_shapes_and_metadata(samples):
    n = len(samples.t)
    assert samples.u.shape == (n, 4)  # 12 controls logged, 4 rotors
    assert samples.w.shape == samples.wdot.shape == (n, 3)
    assert samples.f_z.shape == samples.w_z.shape == samples.stretch.shape == (n,)
    assert samples.voltage is not None and samples.voltage.shape == (n,)
    assert np.isfinite(samples.u).all() and np.isfinite(samples.wdot).all()
    assert samples.rate_hz == pytest.approx(250.0, rel=0.01)
    assert samples.motor_rate_hz == pytest.approx(250.0, rel=0.01)
    assert samples.dynamic is True
    assert samples.dgyro_cutoff_hz == 20.0
    assert samples.accel_cutoff_hz is None
    assert samples.w_z_source == "ground velocity"
    assert samples.thr_mdl_fac == 0.0
    assert samples.hover_thrust is None
    assert np.all(np.diff(samples.t) > 0)


def test_wind_changes_the_source_and_w_z(log, samples):
    windy = model_samples(context(log), wind_ne=(5.0, 0.0))
    assert windy.w_z_source == "wind"
    assert not np.allclose(windy.w_z, samples.w_z)


def test_nan_in_a_used_control_drops_its_samples(log, samples):
    t = log.topics[("actuator_motors", 0)]["timestamp"]
    bad = (t >= 30.0) & (t < 31.0)
    control = log.topics[("actuator_motors", 0)]["control[2]"].copy()
    control[bad] = np.nan
    found = model_samples(context(edit_topic(log, "actuator_motors", **{"control[2]": control})))
    assert not ((found.t > 30.01) & (found.t < 30.99)).any()
    assert np.isfinite(found.u).all()
    assert len(found.t) < len(samples.t)


def test_nan_in_an_unused_control_is_ignored(log, samples):
    t = log.topics[("actuator_motors", 0)]["timestamp"]
    nans = np.full(len(t), np.nan)
    found = model_samples(context(edit_topic(log, "actuator_motors", **{"control[7]": nans})))
    assert len(found.t) == len(samples.t)


def test_hole_in_angular_velocity_splits_a_stretch(log, samples):
    av = log.topics[("vehicle_angular_velocity", 0)]
    keep = ~((av["timestamp"] >= 40.0) & (av["timestamp"] < 40.2))
    holed = dataclasses.replace(log, topics={
        **log.topics,
        ("vehicle_angular_velocity", 0): {k: v[keep] for k, v in av.items()},
    })
    found = model_samples(context(holed))
    assert len(np.unique(found.stretch)) == len(np.unique(samples.stretch)) + 1
    before = found.stretch[found.t < 40.0]
    after = found.stretch[found.t > 40.2]
    assert before[-1] != after[0]
    assert (np.diff(found.stretch) >= 0).all()


def test_motors_pinned_at_one_drop_samples_when_long_only():
    long_pin = model_samples(context(with_force(quad_hover_log(motor_saturation_s=0.1))))
    short_pin = model_samples(context(with_force(quad_hover_log(motor_saturation_s=0.03))))
    base = model_samples(context(with_force(quad_hover_log())))
    assert not ((long_pin.t >= 30.0) & (long_pin.t < 30.1)).any()
    window = (short_pin.t >= 30.0) & (short_pin.t < 30.03)
    assert window.sum() == ((base.t >= 30.0) & (base.t < 30.03)).sum() > 0


def test_a_short_drop_splits_a_stretch():
    """66 ms of a motor pinned at 1 at 250 Hz: over SATURATION_S, so its samples are dropped,
    under the 0.1 s gap floor, yet the samples either side are not consecutive: the stretch
    splits there (else the lag would hold the command from before the hole across it and the
    filters would see a jump)."""
    pinned = model_samples(context(with_force(quad_hover_log(motor_saturation_s=0.066))))
    base = model_samples(context(with_force(quad_hover_log())))
    assert not ((pinned.t >= 30.0) & (pinned.t < 30.066)).any()
    before = pinned.stretch[pinned.t < 30.0][-1]
    after = pinned.stretch[pinned.t >= 30.066][0]
    assert after == before + 1
    assert len(np.unique(pinned.stretch)) == len(np.unique(base.stretch)) + 1
    # a stretch is a run of consecutive samples of the angular velocity's time base
    for k in np.unique(pinned.stretch):
        steps = np.diff(pinned.t[pinned.stretch == k])
        assert steps.max() < 1.5 * np.median(steps), k


def test_motors_at_10_hz_give_long_stretches(log):
    motors = log.topics[("actuator_motors", 0)]
    every = slice(None, None, 25)  # 250 Hz -> 10 Hz
    slow = dataclasses.replace(log, topics={
        **log.topics, ("actuator_motors", 0): {k: v[every] for k, v in motors.items()}})
    found = model_samples(context(slow))
    assert found.motor_rate_hz == pytest.approx(10.0, rel=0.01)
    assert found.dynamic is False
    lengths = np.bincount(found.stretch)
    spans = len(context(slow).segments.in_air)
    assert len(lengths) < 3 * spans
    assert lengths.max() / found.rate_hz > 10.0


def test_low_rate_is_not_dynamic():
    log = with_force(quad_hover_log(rate_hz=50.0))
    found = model_samples(context(log))
    assert found.dynamic is False
    assert found.rate_hz == pytest.approx(50.0, rel=0.01)
    assert found.motor_rate_hz == pytest.approx(50.0, rel=0.01)


def test_no_actuator_motors_names_it(log):
    bare = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "actuator_motors"})
    with pytest.raises(NotApplicable, match="actuator_motors"):
        model_samples(context(bare))


def test_pwm_fallback_is_not_a_model_input(log):
    topics = dict(log.topics)
    motors = topics.pop(("actuator_motors", 0))
    topics[("actuator_outputs", 0)] = {k.replace("control", "output"): v for k, v in motors.items()}
    with pytest.raises(NotApplicable, match="actuator_motors.*PWM|PWM.*actuator_motors"):
        model_samples(context(dataclasses.replace(log, topics=topics)))


def test_no_angular_velocity_or_derivative(log):
    bare = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "vehicle_angular_velocity"})
    with pytest.raises(NotApplicable, match="angular velocity"):
        model_samples(context(bare))
    av = {k: v for k, v in log.topics[("vehicle_angular_velocity", 0)].items()
          if "derivative" not in k}
    nod = dataclasses.replace(log, topics={**log.topics, ("vehicle_angular_velocity", 0): av})
    with pytest.raises(NotApplicable, match="angular acceleration"):
        model_samples(context(nod))


def test_geometry_error_is_not_applicable(log):
    params = {**log.params, "CA_ROTOR0_AX": 0.3}
    with pytest.raises(NotApplicable, match="tilted"):
        model_samples(context(dataclasses.replace(log, params=params)))


def test_hover_thrust_is_the_median_of_valid_estimates_in_kept_stretches(log, samples):
    t = np.arange(0.0, log.duration_s, 0.1)
    kept0, kept1 = samples.t[0], samples.t[-1]
    # 0.5 only where valid and kept (about 22 s); 0.9 where invalid inside the kept time (about
    # 75 s); 0.1, valid, outside it (about 24 s): either mask left out moves the median
    value = np.where((t < kept0) | (t > kept1), 0.1, np.where(t < 85.0, 0.9, 0.5))
    valid = ((t >= 85.0) | (t < kept0) | (t > kept1)).astype(np.int8)
    topics = {**log.topics, ("hover_thrust_estimate", 0): {
        "timestamp": t, "hover_thrust": value, "valid": valid}}
    found = model_samples(context(dataclasses.replace(log, topics=topics)))
    assert found.hover_thrust == pytest.approx(0.5)


def test_values_of_the_samples(log, samples):
    t = samples.t
    motors = log.topics[("actuator_motors", 0)]
    for i in range(4):
        expected = np.interp(t, motors["timestamp"], motors[f"control[{i}]"])
        assert np.allclose(samples.u[:, i], expected)
    assert np.allclose(samples.f_z, -9.8 - 0.5 * np.sin(t), atol=1e-3)
    av = log.topics[("vehicle_angular_velocity", 0)]
    idx = np.searchsorted(av["timestamp"], t)
    assert np.allclose(samples.w[:, 1], av["xyz[1]"][idx])
    assert np.allclose(samples.wdot[:, 2], av["xyz_derivative[2]"][idx])


def test_w_z_is_the_body_z_component_of_the_air_velocity(log, samples):
    ctx = context(log)
    att = log.topics[("vehicle_attitude", 0)]
    vel = log.topics[("vehicle_local_position", 0)]
    t = samples.t
    q = np.stack([np.interp(t, att["timestamp"], att[f"q[{i}]"]) for i in range(4)], axis=1)
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    v = np.stack([np.interp(t, vel["timestamp"], vel[f"v{a}"]) for a in "xyz"], axis=1)
    w, x, y, z = q.T
    # body z axis in NED (third column of R_bn), written out independently of the module
    bz = np.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], axis=1)
    assert np.allclose(samples.w_z, (bz * v).sum(axis=1), atol=1e-6)
    windy = model_samples(ctx, wind_ne=(3.0, -2.0))
    v[:, 0] -= 3.0
    v[:, 1] += 2.0
    assert np.allclose(windy.w_z, (bz * v).sum(axis=1), atol=1e-6)
    # level flight: w_z is the vertical velocity
    level = bz[:, 2] > 0.999999
    assert level.any()
    assert np.allclose(samples.w_z[level], vel_z(vel, t)[level], atol=2e-2)


def test_v_xy_is_the_body_x_and_y_air_velocity(log, samples):
    """With w_z it is the whole air velocity, turned into the body axes."""
    att = log.topics[("vehicle_attitude", 0)]
    vel = log.topics[("vehicle_local_position", 0)]
    t = samples.t
    q = np.stack([np.interp(t, att["timestamp"], att[f"q[{i}]"]) for i in range(4)], axis=1)
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    v = np.stack([np.interp(t, vel["timestamp"], vel[f"v{a}"]) for a in "xyz"], axis=1)
    bx = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)], axis=1)
    by = np.stack([2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)], axis=1)
    for got, wind in ((samples, (0.0, 0.0)), (model_samples(context(log), (3.0, -2.0)),
                                              (3.0, -2.0))):
        air = v - np.array([*wind, 0.0])
        assert np.allclose(got.v_xy[:, 0], (bx * air).sum(axis=1), atol=1e-6)
        assert np.allclose(got.v_xy[:, 1], (by * air).sum(axis=1), atol=1e-6)


def vel_z(vel, t):
    return np.interp(t, vel["timestamp"], vel["vz"])


def test_esc_command_undoes_thr_mdl_fac():
    c = np.linspace(0.0, 1.0, 101)
    for fac in (0.0, 0.3, 1.0):
        demand = (1 - fac) * c + fac * c * c
        assert esc_command(demand, fac) == pytest.approx(c, abs=1e-12), fac
    assert esc_command(np.array([-0.2, 1.3, np.nan]), 0.3)[:2].tolist() == [0.0, 1.0]
    assert np.isnan(esc_command(np.array([np.nan]), 0.3)[0])


def test_samples_hold_the_esc_command(log):
    plain = model_samples(context(log))
    params = {**log.params, "THR_MDL_FAC": 0.3}
    through = model_samples(context(dataclasses.replace(log, params=params)))
    assert through.u == pytest.approx(esc_command(plain.u, 0.3))
    assert (through.u >= plain.u - 1e-12).all()  # the inverse lifts every command


def test_cutoffs_and_thr_mdl_fac_come_from_the_parameters(log):
    params = {**log.params, "IMU_ACCEL_CUTOFF": 30.0, "THR_MDL_FAC": 0.3}
    del params["IMU_DGYRO_CUTOFF"]
    found = model_samples(context(dataclasses.replace(log, params=params)))
    assert found.accel_cutoff_hz == 30.0
    assert found.dgyro_cutoff_hz is None
    assert found.thr_mdl_fac == 0.3


# --- hold-out ---------------------------------------------------------------------------------


def test_holdout_spans_every_fourth():
    assert holdout_spans([(10.0, 110.0)], 4) == [(70.0, 90.0)]
    assert holdout_spans([(10.0, 50.0), (100.0, 190.0)], 2) == [
        (30.0, 50.0), (120.0, 140.0), (160.0, 180.0)]
    with pytest.raises(ValueError):
        holdout_spans([(10.0, 110.0)], 1)


def test_holdout_block_ends_early_at_the_end_of_a_span():
    # blocks: (0,20) 1, (20,30) 2 (cut by the span's end), (50,70) 3, (70,80) 4
    assert holdout_spans([(0.0, 30.0), (50.0, 80.0)], 2) == [(20.0, 30.0), (70.0, 80.0)]


def test_within_and_without_partition():
    from tests.synth import model_flight_log

    s = model_samples(context(model_flight_log(duration_s=150.0)))
    spans = holdout_spans([(float(s.t[0]), float(s.t[-1]))], 3)
    assert spans
    inside, outside = within(s, spans), without(s, spans)
    assert len(inside.t) + len(outside.t) == len(s.t)
    assert 0 < len(inside.t) < len(s.t)
    assert all(any(a <= t < b for a, b in spans) for t in inside.t)
    assert not any(any(a <= t < b for a, b in spans) for t in outside.t)
    position = {float(t): i for i, t in enumerate(s.t)}
    for part in (inside, outside):
        assert part.stretch[0] == 0 and (np.diff(part.stretch) >= 0).all()
        assert len(part.u) == len(part.w) == len(part.wdot) == len(part.f_z) == len(part.t)
        assert len(part.w_z) == len(part.stretch) == len(part.t)
        assert part.v_xy.shape == (len(part.t), 2)
        assert np.array_equal(part.v_xy, s.v_xy[[position[float(t)] for t in part.t]])
        if part.w_sp is not None:
            assert len(part.w_sp) == len(part.t)
        index = np.array([position[float(t)] for t in part.t])
        for k in np.unique(part.stretch):
            run = index[part.stretch == k]
            assert (np.diff(run) == 1).all()  # consecutive in s
        # a stretch ends wherever the kept samples are not consecutive in s
        assert (part.stretch[1:] != part.stretch[:-1])[np.diff(index) != 1].all()
    assert outside.thr_mdl_fac == s.thr_mdl_fac and outside.rate_hz == s.rate_hz
