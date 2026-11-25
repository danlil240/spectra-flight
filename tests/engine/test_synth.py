import numpy as np
import pytest
from scipy.signal import butter, cont2discrete, correlate, lfilter, sosfilt, sosfiltfilt

from spectra_flight.engine.topic_map import get, resolve
from tests.synth import (
    ACRO_RATE_SCALE,
    DRAG_EVENTS,
    EVENTS,
    GRAVITY,
    MODEL_KNOBS,
    TILT_SCALE,
    drag_flight_log,
    model_events,
    model_flight_log,
    quad_hover_log,
)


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


# --- the drag flight ---------------------------------------------------------------------

def _dcm(q: np.ndarray) -> np.ndarray:
    """Body-to-NED rotation matrices (n, 3, 3) from PX4 quaternions [w, x, y, z], shape (4, n)."""
    w, x, y, z = q / np.sqrt((q * q).sum(axis=0))
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
    ], axis=1)


@pytest.fixture(scope="module")
def drag_log():
    return drag_flight_log(noise=0.0)


def _drag_model_error(log, bcoef, mcoef):
    """Max |logged body x/y specific force - EKF2's drag model| over the airborne 50 Hz
    instants, the model computed from the logged attitude and velocity and the true wind, and
    the model's largest value."""
    # EKF2's model (v1.15.4 drag_fusion.cpp): a_i = b_i - 0.5 rho k_eff u_i |u|
    # - mu sqrt(rho / 1.225) u_i, |u| the 3D norm, k_eff = |(k_x u_x, k_y u_y)| / |(u_x, u_y)|
    # with k_i = 1/BCOEF_i (both BCOEF above 1 here)
    rho, k, mu = 1.18, 1.0 / np.asarray(bcoef, dtype=float), mcoef
    wind = np.array([3.0, -2.0, 0.0])
    pos = log.topics[("vehicle_local_position", 0)]
    att = log.topics[("vehicle_attitude", 0)]
    acc = log.topics[("vehicle_acceleration", 0)]
    t = pos["timestamp"]
    t = t[(t > DRAG_EVENTS["takeoff"] + 0.5) & (t < DRAG_EVENTS["land"] - 0.5)]
    i_pos = np.searchsorted(pos["timestamp"], t)
    i_att = np.searchsorted(att["timestamp"], t)
    assert np.array_equal(att["timestamp"][i_att], t)
    assert np.array_equal(acc["timestamp"][i_att], t)
    r = _dcm(np.stack([att[f"q[{i}]"][i_att] for i in range(4)]))
    v = np.stack([pos[a][i_pos] for a in ("vx", "vy", "vz")], axis=1)
    u3 = np.einsum("nji,nj->ni", r, v - wind)
    u = u3[:, :2]
    speed = np.linalg.norm(u3, axis=1)[:, None]
    k_eff = (np.linalg.norm(k * u, axis=1) / np.linalg.norm(u, axis=1))[:, None]
    model = -0.5 * rho * k_eff * u * speed - mu * np.sqrt(rho / 1.225) * u
    measured = np.stack([acc[f"xyz[{i}]"][i_att] for i in range(2)], axis=1)
    return float(np.abs(measured - model).max()), float(np.abs(model).max())


def test_drag_flight_specific_force_is_the_drag(drag_log):
    error, largest = _drag_model_error(drag_log, (40.0, 50.0), 0.15)
    assert error < 1e-3
    assert largest > 3.0  # the fast legs are really there


@pytest.mark.parametrize("bcoef, mcoef", [((25.0, 30.0), 0.15), ((15.0, 15.0), 0.5)])
def test_strong_drag_flight_still_follows_the_model(bcoef, mcoef):
    log = drag_flight_log(noise=0.0, bcoef=bcoef, mcoef=mcoef)
    error, largest = _drag_model_error(log, bcoef, mcoef)
    assert error < 1e-3
    assert largest > 5.0


def test_impossible_drag_raises():
    # with EKF2's 3D |u| (no body z drag), BCOEF 10 and MCOEF 0.8 are balanced at up to 71 deg
    # of tilt, the air along body z; BCOEF 5 and MCOEF 1.0 would need the vehicle past 80 deg
    with pytest.raises(RuntimeError, match="too strong"):
        drag_flight_log(bcoef=(5.0, 5.0), mcoef=1.0)


def test_drag_flight_shape(drag_log):
    assert 500.0 <= drag_log.duration_s <= 600.0
    landed = get(drag_log, "land.landed")
    assert first_time(landed, lambda y: y == 0) == DRAG_EVENTS["takeoff"]
    assert get(drag_log, "status.vehicle_type").y[0] == 1
    assert set(np.unique(get(drag_log, "status.nav_state").y)) == {14}
    assert resolve(drag_log, "specific_force.x") == "vehicle_acceleration.xyz[0]"
    assert resolve(drag_log, "air.rho") == "vehicle_air_data.rho"
    assert resolve(drag_log, "wind.north") is None
    for key, data in drag_log.topics.items():
        assert np.all(np.diff(data["timestamp"]) > 0), key
        assert {len(v) for v in data.values()} == {len(data["timestamp"])}, key


def test_drag_flight_knobs():
    log = drag_flight_log(accel_topic="sensor_combined", log_rho=False, autopilot_wind="airspeed",
                          params={"EKF2_MCOEF": 0.2})
    assert resolve(log, "specific_force.x") == "sensor_combined.accelerometer_m_s2[0]"
    assert resolve(log, "air.rho") is None
    assert log.params["EKF2_ARSP_THR"] > 0 and log.params["EKF2_DRAG_CTRL"] == 0
    assert log.params["EKF2_MCOEF"] == 0.2
    assert get(log, "wind.north").y == pytest.approx(3.0)
    with pytest.raises(TypeError):
        drag_flight_log(no_such_knob=1)


def test_drag_flight_runs_through_the_pipeline(drag_log):
    from spectra_flight.engine.pipeline import analyze_log

    results, _ = analyze_log(drag_log)
    assert results.vehicle["vehicle_class"] == "multicopter"
    assert not [f.id for f in results.findings if f.id.endswith(".error")]


# --- the model flight --------------------------------------------------------------------
#
# The truth is rebuilt here from the logged commands, rates, attitude, velocity and voltage
# with the model's equations, written out independently of the generator:
#     tau_m dub/dt = u(t - tau_d) - ub,  f = (1 - a) ub + a ub^2,  g = f (V / V_ref)^c
#     f_z = -(T_max/m) sum g - mu_z w_z
#     wdot = (T_max/I) (sum -y g, sum x g, kappa sum s g) - d w + b


def _in_air(log):
    landed = get(log, "land.landed")
    takeoff = first_time(landed, lambda y: y == 0)
    land = first_time(landed, lambda y: (y == 1) & (landed.t > takeoff))
    return takeoff, land


def _hover_command(knobs):
    a = knobs["a"]
    need = GRAVITY * knobs["mass_kg"] / (len(knobs["positions"]) * knobs["t_max_n"])
    return (-(1 - a) + np.sqrt((1 - a) ** 2 + 4 * a * need)) / (2 * a)


def _hover_demand(knobs):
    """The hover ESC command through THR_MDL_FAC: what actuator_motors and PX4's hover
    estimate show."""
    c, f = _hover_command(knobs), knobs["thr_mdl_fac_param"]
    return (1 - f) * c + f * c * c


def _esc(motors, n, knobs):
    """The ESC commands (samples, n) behind the logged thrust demands."""
    from spectra_flight.engine.analyzers.model.samples import esc_command

    u = np.stack([motors[f"control[{i}]"] for i in range(n)], axis=1)
    return esc_command(u, knobs["thr_mdl_fac_param"])


def _model_truth(log, **overrides):
    """True wdot (n, 3) and body z specific force (n,) at the angular-velocity times."""
    k = {**MODEL_KNOBS, **overrides}
    av = log.topics[("vehicle_angular_velocity", 0)]
    t = av["timestamp"]
    motors = log.topics[("actuator_motors", 0)]
    assert np.array_equal(motors["timestamp"], t)
    n = len(k["positions"])
    u = _esc(motors, n, k)
    dt = 1.0 / k["rate_hz"]
    lag = int(round(k["tau_d"] / dt))
    assert abs(lag * dt - k["tau_d"]) < 1e-12  # the commands are held on the log's grid
    u_del = np.vstack([np.zeros((lag, n)), u[:len(u) - lag]])
    e = np.exp(-dt / k["tau_m"])
    ub = lfilter([0.0, 1.0 - e], [1.0, -e], u_del, axis=0)
    g = (1 - k["a"]) * ub + k["a"] * ub ** 2
    if k["voltage"]:
        battery = log.topics[("battery_status", 0)]
        takeoff, land = _in_air(log)
        tb, vb = battery["timestamp"], battery["voltage_v"]
        v_ref = np.median(vb[(tb >= takeoff) & (tb < land)])
        g = g * ((np.interp(t, tb, vb) / v_ref) ** k["volt_exp"])[:, None]
    x = np.array([p[0] for p in k["positions"]])
    y = np.array([p[1] for p in k["positions"]])
    s = np.array(k["spins"], dtype=float)
    ixx, iyy, izz = k["inertia"]
    w = np.stack([av[f"xyz[{i}]"] for i in range(3)], axis=1)
    torque = np.stack([k["t_max_n"] / ixx * (g @ -y), k["t_max_n"] / iyy * (g @ x),
                       k["t_max_n"] * k["kappa"] / izz * (g @ s)], axis=1)
    wdot = torque - np.asarray(k["damping"]) * w + np.asarray(k["trim"])
    att = log.topics[("vehicle_attitude", 0)]
    assert np.array_equal(att["timestamp"], t)
    r = _dcm(np.stack([att[f"q[{i}]"] for i in range(4)]))
    pos = log.topics[("vehicle_local_position", 0)]
    v = np.stack([np.interp(t, pos["timestamp"], pos[f"v{a}"]) for a in "xyz"], axis=1)
    w_z = np.einsum("ni,ni->n", r[:, :, 2], v)
    f_z = -k["t_max_n"] / k["mass_kg"] * g.sum(axis=1) - k["mu_z"] * w_z
    return t, wdot, f_z


def _window(log, t):
    takeoff, land = _in_air(log)
    return (t >= takeoff + 3.0) & (t <= land - 3.0)


@pytest.fixture(scope="module")
def model_log():
    return model_flight_log()


@pytest.fixture(scope="module")
def clean_model_log():
    return model_flight_log(wdot_noise=0.0, fz_noise=0.0, gyro_feedback_noise=0.0)


@pytest.fixture(scope="module")
def quiet_model_log():
    """Without the gyro noise fed back: the logged rates and their derivative are the truth's
    (plus the white wdot_noise)."""
    return model_flight_log(gyro_feedback_noise=0.0)


def _filtered(wdot, knobs):
    sos = butter(2, knobs["dgyro_cutoff_hz"], fs=knobs["rate_hz"], output="sos")
    return sosfilt(sos, wdot, axis=0)


def test_model_flight_logs_the_true_angular_acceleration_through_the_dgyro_filter(
        clean_model_log, quiet_model_log):
    for log, noise in ((clean_model_log, 0.0), (quiet_model_log, MODEL_KNOBS["wdot_noise"])):
        t, wdot, _ = _model_truth(log)
        av = log.topics[("vehicle_angular_velocity", 0)]
        logged = np.stack([av[f"xyz_derivative[{i}]"] for i in range(3)], axis=1)
        inside = _window(log, t)
        error = (logged - _filtered(wdot, MODEL_KNOBS))[inside]
        rms = np.sqrt((error ** 2).mean(axis=0))
        if noise == 0.0:
            assert rms.max() < 1e-6, rms
        else:
            assert (rms < 4 * noise).all() and (rms > 0.5 * noise).all(), rms
    # the doublets drive every axis well above the noise (yaw has the least authority)
    assert (np.abs(wdot[inside]).max(axis=0) > 4 * MODEL_KNOBS["wdot_noise"]).all()
    assert (np.abs(wdot[inside]).max(axis=0)[:2] > 20 * MODEL_KNOBS["wdot_noise"]).all()


def test_model_flight_specific_force_is_the_vertical_model(clean_model_log):
    t, _, f_z = _model_truth(clean_model_log)
    acc = clean_model_log.topics[("vehicle_acceleration", 0)]
    assert np.array_equal(acc["timestamp"], t)
    inside = _window(clean_model_log, t)
    assert np.abs(acc["xyz[2]"] - f_z)[inside].max() < 0.01


def test_model_flight_hovers_at_the_true_hover_command(quiet_model_log):
    # (the gyro noise fed back jitters the commands, and the curve's convexity lifts the mean
    # demand by 2 %: the calibration is checked without it)
    motors = quiet_model_log.topics[("actuator_motors", 0)]
    t = motors["timestamp"]
    takeoff, land = _in_air(quiet_model_log)
    inside = (t >= takeoff + 8.0) & (t <= land - 10.0)
    summed = _esc(motors, 4, MODEL_KNOBS).sum(axis=1)[inside]
    assert summed.mean() / 4 == pytest.approx(_hover_command(MODEL_KNOBS), rel=0.01)
    demand = sum(motors[f"control[{i}]"] for i in range(4))[inside]
    assert demand.mean() / 4 == pytest.approx(_hover_demand(MODEL_KNOBS), rel=0.01)
    assert np.isnan(motors["control[4]"]).all() and np.isnan(motors["control[11]"]).all()


def test_model_flight_stays_level_and_high(model_log):
    att = model_log.topics[("vehicle_attitude", 0)]
    q = np.stack([att[f"q[{i}]"] for i in range(4)])
    tilt = np.degrees(np.arccos(np.clip(_dcm(q)[:, 2, 2], -1.0, 1.0)))
    assert tilt.max() < 30.0
    assert tilt.max() > 5.0  # the doublets do tilt it
    pos = model_log.topics[("vehicle_local_position", 0)]
    takeoff, land = _in_air(model_log)
    between = (pos["timestamp"] >= takeoff + 6.0) & (pos["timestamp"] <= land - 8.0)
    assert (-pos["z"][between] > 3.0).all()
    assert np.hypot(pos["x"], pos["y"]).max() < 5.0
    assert land - takeoff > 200.0


def test_model_flight_battery_sags_and_can_be_left_out(model_log):
    battery = model_log.topics[("battery_status", 0)]
    v = battery["voltage_v"]
    assert v[0] == pytest.approx(MODEL_KNOBS["v_start"], abs=0.01)
    assert v[-1] == pytest.approx(MODEL_KNOBS["v_end"], abs=0.01)
    assert np.all(np.diff(v) < 0)
    bare = model_flight_log(voltage=False, duration_s=60.0, wdot_noise=0.0,
                            gyro_feedback_noise=0.0)
    assert ("battery_status", 0) not in bare.topics
    t, wdot, _ = _model_truth(bare, voltage=False)
    av = bare.topics[("vehicle_angular_velocity", 0)]
    logged = np.stack([av[f"xyz_derivative[{i}]"] for i in range(3)], axis=1)
    assert np.abs(logged - _filtered(wdot, MODEL_KNOBS))[_window(bare, t)].max() < 1e-6


def test_model_flight_hover_thrust_estimate(model_log):
    for log, error in ((model_log, 0.0),
                       (model_flight_log(hover_thrust_error=0.2, duration_s=60.0), 0.2)):
        est = log.topics[("hover_thrust_estimate", 0)]
        valid = est["valid"] == 1
        takeoff, land = _in_air(log)
        assert np.array_equal(valid, (est["timestamp"] >= takeoff) & (est["timestamp"] < land))
        assert est["hover_thrust"][valid] == pytest.approx(
            _hover_demand(MODEL_KNOBS) * (1 + error), rel=1e-12)


def test_model_flight_parameters(model_log):
    p = model_log.params
    assert p["CA_ROTOR_COUNT"] == 4.0
    for i, ((x, y), s) in enumerate(zip(MODEL_KNOBS["positions"], MODEL_KNOBS["spins"],
                                        strict=True)):
        assert (p[f"CA_ROTOR{i}_PX"], p[f"CA_ROTOR{i}_PY"], p[f"CA_ROTOR{i}_PZ"]) == (x, y, 0.0)
        assert (p[f"CA_ROTOR{i}_AX"], p[f"CA_ROTOR{i}_AY"], p[f"CA_ROTOR{i}_AZ"]) == (0, 0, -1)
        assert p[f"CA_ROTOR{i}_KM"] == s * 0.05
    assert p["THR_MDL_FAC"] == MODEL_KNOBS["thr_mdl_fac_param"]
    assert p["IMU_DGYRO_CUTOFF"] == MODEL_KNOBS["dgyro_cutoff_hz"]
    assert p["MPC_THR_HOVER"] == 0.5
    assert all(type(v) is float for v in p.values())
    for key, data in model_log.topics.items():
        assert np.all(np.diff(data["timestamp"]) > 0), key
        assert {len(v) for v in data.values()} == {len(data["timestamp"])}, key


def _samples(log):
    from spectra_flight.engine.analyzers.base import AnalysisContext
    from spectra_flight.engine.analyzers.model.samples import model_samples
    from spectra_flight.engine.segments import segment_flight
    from spectra_flight.engine.vehicle import detect_vehicle

    return model_samples(AnalysisContext(log, detect_vehicle(log), segment_flight(log)))


def test_model_flight_gives_dynamic_samples(model_log):
    found = _samples(model_log)
    assert found.dynamic is True
    assert found.u.shape == (len(found.t), 4)
    assert found.voltage is not None
    assert found.hover_thrust == pytest.approx(_hover_demand(MODEL_KNOBS))
    assert found.thr_mdl_fac == MODEL_KNOBS["thr_mdl_fac_param"]
    assert found.dgyro_cutoff_hz == MODEL_KNOBS["dgyro_cutoff_hz"]
    assert found.t[-1] - found.t[0] > 200.0


def test_model_flight_coaxial_x8():
    quad = MODEL_KNOBS["positions"]
    positions = tuple(p for p in quad for _ in range(2))
    spins = tuple(s * sign for s in MODEL_KNOBS["spins"] for sign in (1, -1))
    knobs = {"positions": positions, "spins": spins, "mass_kg": 2.0}
    log = model_flight_log(**knobs, duration_s=60.0, wdot_noise=0.0, gyro_feedback_noise=0.0)
    assert log.params["CA_ROTOR_COUNT"] == 8.0
    assert log.params["CA_ROTOR1_PX"] == log.params["CA_ROTOR0_PX"]
    assert log.params["CA_ROTOR1_KM"] == -log.params["CA_ROTOR0_KM"]
    found = _samples(log)
    assert found.dynamic is True and found.u.shape[1] == 8
    t, wdot, _ = _model_truth(log, **knobs)
    av = log.topics[("vehicle_angular_velocity", 0)]
    logged = np.stack([av[f"xyz_derivative[{i}]"] for i in range(3)], axis=1)
    assert np.abs(logged - _filtered(wdot, MODEL_KNOBS))[_window(log, t)].max() < 1e-6


def test_model_flight_knobs():
    with pytest.raises(TypeError):
        model_flight_log(no_such_knob=1)
    with pytest.raises(ValueError):
        model_flight_log(positions=((0.2, 0.2), (-0.2, -0.2)), spins=(1, 1, -1))
    calm = model_flight_log(doublets=False, vertical_steps=False, duration_s=60.0,
                            wdot_noise=0.0, rate_hz=125.0, motor_rate_hz=50.0,
                            gyro_feedback_noise=0.0)
    av = calm.topics[("vehicle_angular_velocity", 0)]
    assert np.median(np.diff(av["timestamp"])) == pytest.approx(1 / 125.0)
    motors = calm.topics[("actuator_motors", 0)]
    assert np.median(np.diff(motors["timestamp"])) == pytest.approx(1 / 50.0)
    takeoff, land = _in_air(calm)
    inside = (av["timestamp"] > takeoff + 8.0) & (av["timestamp"] < land - 10.0)
    assert np.abs(av["xyz_derivative[0]"][inside]).max() < 1.0  # no doublets


def test_model_flight_feeds_its_gyro_noise_back():
    """gyro_feedback_noise: the logged rates carry the gyro's noise (through its 40 Hz
    low-pass), xyz_derivative carries its differences through the derivative filter, as PX4's
    does, and the rate loop flies on them, so the noise reaches the motor commands. The rate
    setpoints are logged at the controller's rate."""
    noisy = model_flight_log(duration_s=60.0, wdot_noise=0.0)
    quiet = model_flight_log(duration_s=60.0, wdot_noise=0.0, gyro_feedback_noise=0.0)
    band = butter(2, 8.0, fs=MODEL_KNOBS["rate_hz"], output="sos")

    def rates(log):
        av = log.topics[("vehicle_angular_velocity", 0)]
        t = av["timestamp"]
        inside = _window(log, t)
        w = np.stack([av[f"xyz[{i}]"] for i in range(3)], axis=1)
        d = np.stack([av[f"xyz_derivative[{i}]"] for i in range(3)], axis=1)
        return t, w, d, inside

    t, w, d, inside = rates(noisy)
    above = (w - sosfiltfilt(band, w, axis=0))[inside].std(axis=0)  # above the 8 Hz band
    std = np.asarray(MODEL_KNOBS["gyro_feedback_noise"])
    assert (above > 0.3 * std).all() and (above < 1.5 * std).all(), above
    _, w_q, _, inside_q = rates(quiet)
    assert ((w_q - sosfiltfilt(band, w_q, axis=0))[inside_q].std(axis=0)[:2] < 0.1 * std[:2]).all()
    # the derivative is the logged rates' differences through the dgyro filter: the noise's
    # exactly, the true rate's to its differences' half-sample delay (about 14 % on roll)
    differences = np.diff(w, axis=0, prepend=w[:1]) * MODEL_KNOBS["rate_hz"]
    error = (d - _filtered(differences, MODEL_KNOBS))[inside]
    assert (error.std(axis=0) < 0.2 * d[inside].std(axis=0)).all()
    # the noise reaches the motor commands: their jitter above the band is several times the
    # quiet flight's
    def jitter(log):
        motors = log.topics[("actuator_motors", 0)]
        u = np.stack([motors[f"control[{i}]"] for i in range(4)], axis=1)
        inside = _window(log, motors["timestamp"])
        return (u - sosfiltfilt(band, u, axis=0))[inside].std()

    assert jitter(noisy) > 3.0 * jitter(quiet)
    sp = noisy.topics[("vehicle_rates_setpoint", 0)]
    assert np.median(np.diff(sp["timestamp"])) == pytest.approx(1.0 / 250.0)
    assert set(sp) == {"timestamp", "roll", "pitch", "yaw"}
    flying = _window(noisy, sp["timestamp"])
    assert np.abs(sp["roll"][flying]).max() >= 1.0  # the doublets are in the setpoint
    assert (sp["roll"][sp["timestamp"] < _in_air(noisy)[0]] == 0.0).all()


def test_model_flight_runs_through_the_pipeline(model_log):
    from spectra_flight.engine.pipeline import analyze_log

    results, _ = analyze_log(model_log)
    assert results.vehicle["vehicle_class"] == "multicopter"
    assert not [f.id for f in results.findings if f.id.endswith(".error")]


def test_model_flight_logs_its_attitude_setpoint(model_log):
    """vehicle_attitude_setpoint at the controller's rate: q_d the attitude the attitude loop
    tracks (yaw 0) and thrust_body (0, 0, -collective), the collective the mean thrust demand
    before the THR_MDL_FAC inversion: at the hover, the hover thrust per rotor."""
    sp = model_log.topics[("vehicle_attitude_setpoint", 0)]
    assert np.median(np.diff(sp["timestamp"])) == pytest.approx(1.0 / 250.0)
    q_d = np.stack([sp[f"q_d[{i}]"] for i in range(4)])
    assert np.allclose(np.linalg.norm(q_d, axis=0), 1.0)
    takeoff, land = _in_air(model_log)
    flying = (sp["timestamp"] > takeoff + 8.0) & (sp["timestamp"] < land - 10.0)
    assert (sp["thrust_body[0]"] == 0.0).all() and (sp["thrust_body[1]"] == 0.0).all()
    hover = GRAVITY * MODEL_KNOBS["mass_kg"] / (4 * MODEL_KNOBS["t_max_n"])
    assert -np.median(sp["thrust_body[2]"][flying]) == pytest.approx(hover, rel=0.02)
    # the position loop's tilt, within its limit, yaw 0; level on the ground
    w, x, y, z = q_d
    roll_sp = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    assert np.abs(roll_sp[flying]).max() < 0.3 + 1e-9
    assert np.abs(z[flying]).max() < 0.05  # yaw 0: only the roll-pitch product
    ground = sp["timestamp"] < takeoff
    assert (w[ground] == 1.0).all() and (sp["thrust_body[2]"][ground] == 0.0).all()


def test_model_flight_angle_doublets():
    """angle_doublets: steps of the attitude setpoint in place of the rate doublets, with the
    same timing; they are in the logged q_d and the rate setpoint carries no doublet."""
    log = model_flight_log(duration_s=60.0, angle_doublets=(0.2, 0.0, 0.3))
    sp = log.topics[("vehicle_attitude_setpoint", 0)]
    t = sp["timestamp"]
    q = np.stack([sp[f"q_d[{i}]"] for i in range(4)])
    roll = np.arctan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
    yaw = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    start = model_events(60.0)["programme"]
    # the first doublet, on roll: steps of +0.2, -0.4 and +0.2 rad at its edges, on top of the
    # position loop's own (slowly moving) roll command
    for edge, step in ((0.0, 0.2), (0.5, -0.4), (1.0, 0.2)):
        i = np.searchsorted(t, start + edge - 1e-9)
        assert roll[i] - roll[i - 1] == pytest.approx(step, abs=0.01), edge
    third = (t >= start + 12.05) & (t < start + 12.45)  # the third: yaw
    assert np.median(yaw[third]) == pytest.approx(0.3, abs=1e-9)
    assert np.abs(yaw[t < start]).max() < 1e-12  # yaw 0 outside the doublets
