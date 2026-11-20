import numpy as np
import pytest
from scipy.signal import cont2discrete, correlate, lfilter

from spectra_flight.engine.topic_map import get, resolve
from tests.synth import ACRO_RATE_SCALE, EVENTS, TILT_SCALE, quad_hover_log


def first_time(sig, predicate):
    return float(sig.t[np.nonzero(predicate(sig.y))[0][0]])


@pytest.fixture(scope="module")
def log():
    return quad_hover_log()


def test_time_is_strictly_increasing_in_every_topic(log):
    for key, data in log.topics.items():
        t = data["timestamp"]
        assert t.dtype == np.float64, key
        assert np.all(np.diff(t) > 0), key
        assert t[0] >= 0.0 and t[-1] <= log.duration_s, key
        assert {len(v) for v in data.values()} == {len(t)}, key


def test_declared_events_happen_at_the_declared_times(log):
    arming = get(log, "status.arming_state")
    assert first_time(arming, lambda y: y == 2) == EVENTS["arm"] == 5.0
    assert first_time(arming, lambda y: (y == 1) & (arming.t > 6)) == EVENTS["disarm"] == 112.0
    landed = get(log, "land.landed")
    assert first_time(landed, lambda y: y == 0) == EVENTS["takeoff"] == 8.0
    assert first_time(landed, lambda y: (y == 1) & (landed.t > 9)) == EVENTS["land"] == 110.0
    nav = get(log, "status.nav_state")
    assert set(np.unique(nav.y)) == {2, 3}
    assert first_time(nav, lambda y: y == 3) == EVENTS["mission"] == 60.0


def test_log_metadata(log):
    assert log.duration_s == 120.0
    assert log.path is None
    assert log.start_time_utc is not None
    assert log.params["CA_ROTOR_COUNT"] == 4.0
    assert {"SYS_AUTOSTART", "MAV_TYPE", "CA_ROTOR0_PX", "CA_ROTOR0_PY", "CA_ROTOR3_PX",
            "CA_ROTOR3_PY"} <= set(log.params)
    assert all(type(v) is float for v in log.params.values())
    assert "ver_sw_release" in log.info and log.info["sys_name"] == "PX4"
    assert set(log.logged_topics) == set(log.topics)
    assert [m.t for m in log.messages] == sorted(m.t for m in log.messages)


def test_battery_sags_from_16v4_to_14v9(log):
    v = get(log, "battery.voltage").y
    assert v[0] == pytest.approx(16.4, abs=0.05)
    assert v[-1] == pytest.approx(14.9, abs=0.05)
    assert np.all(np.diff(np.convolve(v, np.ones(50) / 50, "valid")) < 0)


def test_motors_hover_around_half_throttle(log):
    t = get(log, "motors.output0").t
    hover = (t > 20) & (t < 100)
    for i in range(4):
        y = get(log, f"motors.output{i}").y
        assert 0.4 < y[hover].mean() < 0.6
    assert np.isnan(get(log, "motors.output4").y).all()


def test_position_is_consistent_with_velocity(log):
    for axis in "xyz":
        pos, vel = get(log, f"position.{axis}"), get(log, f"velocity.{axis}")
        assert np.allclose(np.gradient(pos.y, pos.t), vel.y, atol=0.1)
    z = get(log, "position.z")
    assert z.y.min() < -9.0  # NED: climbs to about 10 m
    assert z.y[-1] == pytest.approx(0.0, abs=0.05)  # back on the ground


def estimated_delay(log):
    sp = get(log, "rate.roll.setpoint")
    meas = get(log, "rate.roll.measured")
    dt = float(np.median(np.diff(sp.t)))
    a, b = sp.y - sp.y.mean(), meas.y - meas.y.mean()
    corr = correlate(b, a, mode="full", method="fft")
    return (np.argmax(corr) - (len(a) - 1)) * dt


def test_rate_delay_override_shifts_the_response():
    base = estimated_delay(quad_hover_log(rate_delay_s=0.0))
    delayed = estimated_delay(quad_hover_log(rate_delay_s=0.040))
    assert delayed - base == pytest.approx(0.040, abs=0.005)
    assert 0.0 < base < 0.06  # the second-order lag alone


def test_rate_response_tracks_setpoint(log):
    sp = get(log, "rate.roll.setpoint")
    meas = get(log, "rate.roll.measured")
    assert np.abs(sp.y).max() > 0.3
    assert np.corrcoef(sp.y, meas.y)[0, 1] > 0.8


def test_same_seed_is_reproducible_and_seeds_differ():
    a, b, c = quad_hover_log(seed=3), quad_hover_log(seed=3), quad_hover_log(seed=4)

    def pitch(lg):
        return get(lg, "rate.pitch.measured").y

    assert np.array_equal(pitch(a), pitch(b))
    assert not np.array_equal(pitch(a), pitch(c))


def test_end_in_air_has_no_landing_or_disarm():
    log = quad_hover_log(end_in_air=True)
    assert get(log, "status.arming_state").y[-1] == 2
    assert get(log, "land.landed").y[-1] == 0
    assert get(log, "position.z").y[-1] < -9.0


def test_vehicle_type_override():
    log = quad_hover_log(vehicle_type=2, is_vtol=True)
    assert set(get(log, "status.vehicle_type").y) == {2}
    assert set(get(log, "status.is_vtol").y) == {1}


def test_unknown_override_is_rejected():
    with pytest.raises(TypeError):
        quad_hover_log(not_a_knob=1)


def test_duration_and_rate_arguments():
    log = quad_hover_log(duration_s=120.0, rate_hz=100.0)
    assert len(log.topics[("vehicle_angular_velocity", 0)]["timestamp"]) == 12000
    assert resolve(log, "rate.roll.measured") is not None


def _rate_through_g(setpoint, lag, wn=40.0, zeta=0.6, dt=0.004):
    num, den, _ = cont2discrete(([wn * wn], [1.0, 2 * zeta * wn, wn * wn]), dt, method="zoh")
    delayed = np.concatenate([np.zeros(lag), setpoint[:-lag]]) if lag else setpoint
    return lfilter(num.ravel(), den, delayed)


def _closed_loop_rates(log):
    rate = log.topics[("vehicle_angular_velocity", 0)]
    sp = log.topics[("vehicle_rates_setpoint", 0)]
    return (
        [rate[f"xyz[{i}]"] for i in range(3)],
        [sp[name] for name in ("roll", "pitch", "yaw")],
    )


def _roll(q):
    return np.arctan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))


def _quaternions(log, topic, prefix):
    data = log.topics[(topic, 0)]
    return [data[f"{prefix}[{i}]"] for i in range(4)]


def test_closed_loop_rate_follows_its_setpoint_through_the_generator():
    log = quad_hover_log(closed_loop=True, rate_noise=0.0)
    rate, sp = _closed_loop_rates(log)
    for axis in range(3):
        assert np.max(np.abs(sp[axis])) > 0.1
        expected = _rate_through_g(sp[axis], lag=5)
        assert np.max(np.abs(rate[axis] - expected)) < 1e-9
    disturbed = quad_hover_log(closed_loop=True, rate_noise=0.0, rate_disturbance=0.3)
    rate, sp = _closed_loop_rates(disturbed)
    for axis in range(3):
        residual = rate[axis] - _rate_through_g(sp[axis], lag=5)
        assert residual.std() == pytest.approx(0.3, rel=0.10)


def test_closed_loop_rate_setpoint_is_the_attitude_controller():
    log = quad_hover_log(closed_loop=True)
    _, sp = _closed_loop_rates(log)
    theta = _roll(_quaternions(log, "vehicle_attitude", "q"))
    theta_sp = _roll(_quaternions(log, "vehicle_attitude_setpoint", "q_d"))
    assert np.max(np.abs(theta_sp)) > 0.1
    assert np.max(np.abs(sp[0] - 6.5 * (theta_sp - theta))) < 1e-9


def test_closed_loop_flies_altctl_with_a_stick_topic():
    log = quad_hover_log(closed_loop=True)
    assert set(get(log, "status.nav_state").y) == {1}
    assert not any("AUTO_MISSION" in m.text for m in log.messages)
    stick = log.topics[("manual_control_setpoint", 0)]
    assert np.allclose(np.diff(stick["timestamp"]), 0.02)
    assert np.max(np.abs(stick["roll"])) <= 1.0
    assert np.max(np.abs(stick["roll"])) > 0.25
    yaw = stick["yaw"]
    first = np.flatnonzero(yaw)[0]
    assert np.all(yaw[first:first + 75] == yaw[first])
    assert yaw[first + 75] == -yaw[first]
    assert log.params["MC_ROLL_P"] == 6.5 and log.params["MC_YAW_WEIGHT"] == 0.4


def test_closed_loop_with_mode_flicker_keeps_one_blip_on_altctl():
    log = quad_hover_log(closed_loop=True, mode_flicker=True)
    nav = get(log, "status.nav_state").y
    assert set(nav) == {1, 4} and np.count_nonzero(nav == 4) == 1


def test_closed_loop_needs_a_whole_sample_delay():
    with pytest.raises(ValueError):
        quad_hover_log(closed_loop=True, rate_delay_s=0.021)


def test_stick_end_stops_the_doublets():
    log = quad_hover_log(closed_loop=True, stick_end_s=30.0)
    stick = log.topics[("manual_control_setpoint", 0)]
    last = stick["timestamp"][np.flatnonzero(stick["roll"] + stick["pitch"] + stick["yaw"])[-1]]
    assert 30.0 < last < 36.0


def test_acro_stick_reproduces_the_rate_setpoint():
    log = quad_hover_log(acro=True)
    stick = log.topics[("manual_control_setpoint", 0)]
    sp = log.topics[("vehicle_rates_setpoint", 0)]
    assert set(get(log, "status.nav_state").y) == {10}
    for name in ("roll", "pitch", "yaw"):
        held = np.repeat(stick[name], 5)[: len(sp[name])]
        assert np.array_equal(held * ACRO_RATE_SCALE, sp[name])
    assert np.max(np.abs(sp["roll"])) > 0.3


def test_pilot_feedback_moves_the_stick_with_the_attitude():
    plain = quad_hover_log(closed_loop=True)
    fed = quad_hover_log(closed_loop=True, pilot_feedback=1.0)
    a = plain.topics[("manual_control_setpoint", 0)]["roll"]
    b = fed.topics[("manual_control_setpoint", 0)]["roll"]
    assert np.all(np.isfinite(b)) and np.max(np.abs(a - b)) > 0.01
    assert TILT_SCALE == pytest.approx(np.radians(35))


def test_pilot_feedback_needs_the_closed_loop():
    with pytest.raises(ValueError):
        quad_hover_log(pilot_feedback=1.0)
