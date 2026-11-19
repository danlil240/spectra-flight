import numpy as np
import pytest

from spectra_flight.engine.signals import FlightLog, Signal, parse_ref


def make_log(topics):
    return FlightLog(
        path=None,
        duration_s=10.0,
        start_time_utc=None,
        topics=topics,
        logged_topics=list(topics),
        params={},
        default_params={},
        changed_params=[],
        messages=[],
        info={},
        dropouts=[],
    )


def test_window_selects_inclusive_range():
    s = Signal("a.b", np.arange(0.0, 5.0), np.arange(0.0, 50.0, 10.0), "m")
    w = s.window(1.0, 3.0)
    np.testing.assert_array_equal(w.t, [1.0, 2.0, 3.0])
    np.testing.assert_array_equal(w.y, [10.0, 20.0, 30.0])
    assert w.name == "a.b" and w.unit == "m"


def test_window_outside_is_empty():
    s = Signal("a.b", np.arange(0.0, 5.0), np.zeros(5))
    w = s.window(10.0, 20.0)
    assert len(w.t) == 0 and len(w.y) == 0


def test_at_interpolates_and_is_nan_outside():
    s = Signal("a.b", np.array([0.0, 1.0, 2.0]), np.array([0.0, 10.0, 0.0]))
    out = s.at(np.array([-0.5, 0.0, 0.5, 1.5, 2.0, 2.5]))
    np.testing.assert_allclose(out, [np.nan, 0.0, 5.0, 5.0, 0.0, np.nan])


def test_at_accepts_unsorted_query():
    s = Signal("a.b", np.array([0.0, 1.0, 2.0]), np.array([0.0, 10.0, 20.0]))
    out = s.at(np.array([1.5, 0.5, 3.0, 0.0]))
    np.testing.assert_allclose(out, [15.0, 5.0, np.nan, 0.0])


def test_parse_ref_instance_zero():
    assert parse_ref("vehicle_angular_velocity.xyz[0]") == (
        "topic",
        "vehicle_angular_velocity",
        0,
        "xyz[0]",
    )


def test_parse_ref_other_instance():
    assert parse_ref("battery_status#1.voltage_v") == ("topic", "battery_status", 1, "voltage_v")


def test_parse_ref_derived():
    kind, topic, multi_id, field = parse_ref("derived:roll_rate.filtered")
    assert (kind, topic, multi_id, field) == ("derived", "", 0, "roll_rate.filtered")


@pytest.mark.parametrize(
    "ref", ["", "nodot", ".field", "topic.", "topic#x.field", "topic#.field", "derived:", "#1.f"]
)
def test_parse_ref_malformed(ref):
    with pytest.raises(ValueError):
        parse_ref(ref)


def test_flightlog_signal_instance_zero_and_one():
    log = make_log(
        {
            ("battery_status", 0): {
                "timestamp": np.array([0.0, 1.0]),
                "voltage_v": np.array([16.0, 15.9]),
            },
            ("battery_status", 1): {
                "timestamp": np.array([0.0, 0.5, 1.0]),
                "voltage_v": np.array([12.0, 11.9, 11.8]),
            },
        }
    )
    s0 = log.signal("battery_status.voltage_v")
    s1 = log.signal("battery_status#1.voltage_v")
    np.testing.assert_array_equal(s0.y, [16.0, 15.9])
    np.testing.assert_array_equal(s1.t, [0.0, 0.5, 1.0])
    np.testing.assert_array_equal(s1.y, [12.0, 11.9, 11.8])
    assert s1.name == "battery_status#1.voltage_v"


@pytest.mark.parametrize("ref", ["a.nope", "b.x", "a#2.x", "derived:foo"])
def test_flightlog_signal_missing_raises_keyerror_with_ref(ref):
    log = make_log({("a", 0): {"timestamp": np.array([0.0]), "x": np.array([1.0])}})
    with pytest.raises(KeyError) as e:
        log.signal(ref)
    assert ref in str(e.value)


def test_has_and_fields():
    log = make_log(
        {
            ("a", 0): {"timestamp": np.array([0.0]), "x": np.array([1.0])},
            ("empty", 0): {"timestamp": np.array([]), "x": np.array([])},
        }
    )
    assert log.has("a")
    assert not log.has("a", 1)
    assert not log.has("empty")
    assert log.fields("a") == ["timestamp", "x"]
    assert log.fields("missing") == []
