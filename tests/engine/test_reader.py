import numpy as np
import pytest

from spectra_flight.engine import reader
from spectra_flight.engine.reader import ensure_topics, load_ulog
from spectra_flight.engine.signals import FlightLog, LogMessage
from spectra_flight.engine.topic_map import CANONICAL, resolve, topics_for
from tests.synth import quad_hover_log

# Known flight lengths of the two public logs (last minus start timestamp), seconds.
QUAD_DURATION_S = 1285.675
OCTO_DURATION_S = 1795.201


# --- errors -----------------------------------------------------------------------------------

def test_missing_file_raises_file_not_found(tmp_path):
    with pytest.raises(FileNotFoundError):
        load_ulog(tmp_path / "nope.ulg")


def test_garbage_file_raises_value_error_with_path(tmp_path):
    path = tmp_path / "garbage.ulg"
    path.write_bytes(b"this is not a ulog file" * 100)
    with pytest.raises(ValueError, match="garbage.ulg"):
        load_ulog(path)


def test_empty_file_raises_value_error(tmp_path):
    path = tmp_path / "empty.ulg"
    path.write_bytes(b"")
    with pytest.raises(ValueError, match="empty.ulg"):
        load_ulog(path)


# --- real logs --------------------------------------------------------------------------------

@pytest.mark.reallog
def test_quad_log_loads(quad_log, quad_log_path):
    assert isinstance(quad_log, FlightLog)
    assert quad_log.path == quad_log_path
    assert quad_log.duration_s == pytest.approx(QUAD_DURATION_S, abs=1.0)
    stamps = quad_log.topics[("vehicle_angular_velocity", 0)]["timestamp"]
    assert stamps.dtype == np.float64
    assert 0.0 <= stamps[0] < 5.0
    assert stamps[-1] == pytest.approx(QUAD_DURATION_S, abs=1.0)
    assert np.all(np.diff(stamps) >= 0)


@pytest.mark.reallog
def test_quad_log_metadata(quad_log):
    assert quad_log.params["SYS_AUTOSTART"] == 4019.0
    assert quad_log.params["CA_ROTOR_COUNT"] == 4.0
    assert all(type(v) is float for v in quad_log.params.values())
    assert quad_log.default_params  # the log carries firmware defaults
    assert all(type(v) is float for v in quad_log.default_params.values())
    assert quad_log.info["sys_name"] == "PX4"
    assert all(isinstance(v, str) for v in quad_log.info.values())
    assert quad_log.messages
    assert all(isinstance(m, LogMessage) for m in quad_log.messages)
    assert {m.level for m in quad_log.messages} <= {
        "emergency", "alert", "critical", "error", "warning", "notice", "info", "debug"}
    assert any("Armed" in m.text for m in quad_log.messages)
    assert quad_log.dropouts and all(d > 0 for _, d in quad_log.dropouts)
    assert quad_log.start_time_utc is not None
    assert quad_log.start_time_utc.startswith("2026-11-18T04:0")


@pytest.mark.reallog
def test_octo_changed_parameters_are_in_log_time(octo_log_path):
    log = load_ulog(octo_log_path, ["vehicle_status"])
    assert len(log.changed_params) == 3
    for t, name, value in log.changed_params:
        assert 0.0 <= t <= OCTO_DURATION_S
        assert isinstance(name, str) and type(value) is float


@pytest.mark.reallog
def test_octo_log_loads_filtered(octo_log_path):
    log = load_ulog(octo_log_path, ["vehicle_status", "vehicle_angular_velocity"])
    assert log.duration_s == pytest.approx(OCTO_DURATION_S, abs=1.0)
    assert log.topics.keys() == {("vehicle_status", 0), ("vehicle_angular_velocity", 0)}
    assert log.params["CA_ROTOR_COUNT"] == 8.0
    assert ("battery_status", 3) in log.logged_topics
    assert log.start_time_utc is not None and log.start_time_utc.startswith("2026-11-12")
    stamps = log.topics[("vehicle_angular_velocity", 0)]["timestamp"]
    assert 0.0 <= stamps[0] < 5.0


@pytest.mark.reallog
def test_every_minimum_canonical_name_resolves_on_a_public_log(
    quad_log, octo_log_path, fifo_clean_path
):
    octo = load_ulog(octo_log_path, topics_for(CANONICAL))
    # The raw gyro FIFO is only logged with SDLOG_PROFILE bit 8, which these two lack.
    fifo = load_ulog(fifo_clean_path, ["sensor_gyro_fifo"])
    none = [
        name for name in CANONICAL
        if all(resolve(log, name) is None for log in (quad_log, octo, fifo))
    ]
    # No public log flies Offboard, so none holds offboard_control_mode. EKF2 publishes `wind`
    # only while it fuses airspeed or drag, which none of them does (the format is there).
    # Nor does any have an airspeed sensor. `estimator_event_flags` is event-driven and only
    # logged when an EKF2 fault/reset event fires, which these clean logs never trigger.
    offboard_only = {"offboard.heartbeat"}
    wind_only = {"wind.north", "wind.east", "air.true_airspeed"}
    event_only = {
        "estimator.gps_data_stopped",
        "estimator.gps_fusion_timeout",
        "estimator.stopping_mag_use",
        "estimator.emergency_yaw_reset",
    }
    fixed_wing_only = {
        "air.indicated_airspeed",
        "air.calibrated_airspeed",
        "air.airspeed_source",
        "tecs.altitude_sp",
        "tecs.height_rate_sp",
        "tecs.height_rate",
        "tecs.airspeed_sp",
        "tecs.airspeed_filtered",
        "tecs.throttle_integ",
        "tecs.throttle_trim",
        "tecs.pitch_integ",
        *(f"servos.output{i}" for i in range(8)),
    }
    vtol_only = {
        "vtol.state",
        "vtol.fw_system_failure",
        "tiltrotor.tilt",
    }
    assert set(none) == offboard_only | wind_only | event_only | fixed_wing_only | vtol_only
    # The quad logs all 12 motor slots too (unused ones are NaN), so they resolve there.
    fifo_only = {"gyro_fifo.dt"}
    assert all(
        resolve(quad_log, name) is not None
        for name in set(CANONICAL) - fifo_only - offboard_only - wind_only - event_only
        - fixed_wing_only - vtol_only
    )


@pytest.mark.reallog
def test_filtered_load_matches_full_load(quad_log_path):
    filtered = load_ulog(quad_log_path, ["vehicle_rates_setpoint"])
    full = load_ulog(quad_log_path)
    assert filtered.topics.keys() == {("vehicle_rates_setpoint", 0)}
    a = filtered.topics[("vehicle_rates_setpoint", 0)]
    b = full.topics[("vehicle_rates_setpoint", 0)]
    assert a.keys() == b.keys()
    for field in a:
        assert np.array_equal(a[field], b[field]), field
    assert filtered.logged_topics == full.logged_topics
    assert ("vehicle_imu_status", 2) in filtered.logged_topics
    assert filtered.params == full.params
    assert filtered.messages == full.messages
    assert filtered.start_time_utc == full.start_time_utc
    assert filtered.duration_s == pytest.approx(full.duration_s, abs=1.0)


def test_logged_factory_is_none_when_pyulog_has_no_such_class():
    assert reader._logged_factory(object) is None
    assert reader._logged_factory() is not None  # the installed pyulog has it


@pytest.mark.reallog
def test_without_the_pyulog_hook_the_log_loads_and_lists_the_topics_that_carry_data(
    quad_log_path, monkeypatch
):
    monkeypatch.setattr(reader, "_logged_factory", lambda owner=None: None)
    names = ["vehicle_rates_setpoint", "vehicle_imu_status"]
    log = load_ulog(quad_log_path, names)  # used to raise AttributeError: every log failed
    assert set(log.topics) >= {("vehicle_rates_setpoint", 0), ("vehicle_imu_status", 0)}
    assert log.logged_topics == sorted(log.topics)
    assert log.duration_s == pytest.approx(QUAD_DURATION_S, abs=1.0)
    assert len(log.messages) > 0 and log.params


@pytest.mark.reallog
def test_ensure_topics_merges_missing_topics(quad_log_path):
    log = load_ulog(quad_log_path, ["vehicle_status"])
    assert not log.has("vehicle_rates_setpoint")
    ensure_topics(log, ["vehicle_status", "vehicle_rates_setpoint", "no_such_topic"])
    assert log.has("vehicle_rates_setpoint")
    assert log.has("vehicle_status")
    assert ("no_such_topic", 0) not in log.topics
    reference = load_ulog(quad_log_path, ["vehicle_rates_setpoint"])
    assert np.array_equal(
        log.topics[("vehicle_rates_setpoint", 0)]["roll"],
        reference.topics[("vehicle_rates_setpoint", 0)]["roll"],
    )


@pytest.mark.reallog
def test_ensure_topics_is_a_noop_when_present(quad_log_path):
    log = load_ulog(quad_log_path, ["vehicle_status"])
    before = log.topics[("vehicle_status", 0)]
    ensure_topics(log, ["vehicle_status"])
    assert log.topics[("vehicle_status", 0)] is before


def test_ensure_topics_without_a_path_raises():
    log = quad_hover_log()
    ensure_topics(log, ["vehicle_status"])  # present: fine without a path
    log.logged_topics.append(("extra_topic", 0))
    with pytest.raises(ValueError, match="path"):
        ensure_topics(log, ["extra_topic"])


@pytest.mark.reallog
def test_truncated_log_still_loads(quad_log_path, tmp_path):
    data = quad_log_path.read_bytes()[: 8 * 1024 * 1024]
    cut = tmp_path / "cut.ulg"
    cut.write_bytes(data)
    log = load_ulog(cut, ["vehicle_angular_velocity"])
    assert log.has("vehicle_angular_velocity")
    assert 0.0 < log.duration_s < QUAD_DURATION_S / 2
    assert log.params["SYS_AUTOSTART"] == 4019.0
    assert ("vehicle_status", 0) in log.logged_topics
