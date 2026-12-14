import dataclasses
import json

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers import summary
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import Segment
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.signals import LogMessage
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import EVENTS, _velocity_profile, quad_hover_log


def _edit(log, topic, multi_id=0, **fields):
    data = dict(log.topics[(topic, multi_id)])
    data.update(fields)
    return dataclasses.replace(log, topics={**log.topics, (topic, multi_id): data})


def _without(log, *names):
    return dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] not in names}
    )


def _analyze(log, segments=None):
    ctx = AnalysisContext(log, detect_vehicle(log), segments or segment_flight(log))
    out, not_applicable = run_analyzers(ctx, [summary.ANALYZER])
    assert not_applicable == []
    return out


def _finding(out, fid):
    return next(f for f in out.findings if f.id == fid)


def _battery(log, k=0):
    return log.topics[("battery_status", k)]


def _in_air_minimum_voltage(log, k=0):
    bat = _battery(log, k)
    t = bat["timestamp"]
    return float(bat["voltage_v"][(t >= EVENTS["takeoff"]) & (t <= EVENTS["land"])].min())


def _drawn_between(log, field, k, t0, t1):
    bat = _battery(log, k)
    return float(np.interp(t1, bat["timestamp"], bat[field]) - np.interp(
        t0, bat["timestamp"], bat[field]))


@pytest.fixture(scope="module")
def synth_out():
    return _analyze(quad_hover_log())


# --- headline numbers on the synthetic flight --------------------------------------------------
def test_flight_time_and_minimum_voltage(synth_out):
    assert synth_out.summary["flight_time"]["value"] == pytest.approx(102.0, abs=0.2)
    assert synth_out.measures["summary.flight_time_s"] == pytest.approx(102.0, abs=0.2)
    low = _in_air_minimum_voltage(quad_hover_log())
    assert synth_out.summary["battery_min_v"]["value"] == pytest.approx(low, abs=1e-9)
    assert synth_out.measures["summary.battery_min_v"] == pytest.approx(low, abs=1e-9)
    assert synth_out.summary["battery_min_v"]["label"] == "Minimum battery voltage under load"
    assert low > 14.95  # the generator's overall minimum is after landing


def test_distance_speed_and_altitude_match_the_trajectory(synth_out):
    t = np.arange(EVENTS["takeoff"], EVENTS["land"], 0.001)
    vx, vy, vz = _velocity_profile(t, False)
    speed = np.hypot(vx, vy)
    assert synth_out.measures["summary.distance_m"] == pytest.approx(speed.sum() * 0.001, rel=0.02)
    assert synth_out.measures["summary.max_speed_m_s"] == pytest.approx(speed.max(), rel=0.02)
    climb = -np.cumsum(vz) * 0.001
    assert synth_out.measures["summary.max_altitude_m"] == pytest.approx(climb.max(), rel=0.02)


def test_max_tilt_matches_the_integrated_attitude(synth_out):
    log = quad_hover_log()
    rates = log.topics[("vehicle_angular_velocity", 0)]
    t = rates["timestamp"]
    roll, pitch = (np.cumsum(rates[f"xyz[{i}]"]) / 250.0 for i in range(2))
    tilt = np.degrees(np.arccos(np.cos(roll) * np.cos(pitch)))
    in_air = (t >= EVENTS["takeoff"]) & (t <= EVENTS["land"])
    assert synth_out.measures["summary.max_tilt_deg"] == pytest.approx(tilt[in_air].max(), rel=0.02)


def test_summary_entries_carry_label_value_and_unit(synth_out):
    entry = synth_out.summary["flight_time"]
    assert set(entry) == {"label", "value", "unit"}
    assert entry["unit"] == "s"
    assert synth_out.summary["vehicle_class"]["value"] == "multicopter"
    assert synth_out.summary["firmware"]["value"].startswith("v")
    assert synth_out.summary["hardware"]["value"] == "SYNTHETIC"
    assert synth_out.summary["airframe_id"]["value"] == 4001
    assert synth_out.summary["battery_used_mah"]["value"] > 0
    assert 0 < synth_out.summary["battery_used_pct"]["value"] < 100
    assert synth_out.summary["duration"]["value"] == 120.0
    assert "not_checked" not in synth_out.summary


def test_everything_is_plain_json(synth_out):
    json.dumps(
        [dataclasses.asdict(f) for f in synth_out.findings]
        + [dataclasses.asdict(p) for p in synth_out.plots]
        + [synth_out.measures, synth_out.summary, synth_out.events],
        allow_nan=False,
    )
    assert all(type(v) is float for v in synth_out.measures.values())
    assert set(synth_out.measures) >= {
        "summary.flight_time_s", "summary.distance_m", "summary.max_speed_m_s",
        "summary.max_altitude_m", "summary.max_tilt_deg", "summary.battery_min_v",
        "summary.vibration_max_m_s2", "summary.accel_clip_count", "summary.dropout_total_s",
    }


def test_clean_flight_has_no_warning(synth_out):
    assert {f.level for f in synth_out.findings} <= {"pass", "info"}
    vibration = _finding(synth_out, "summary.vibration")
    assert vibration.level == "pass"
    assert vibration.unit == "m/s^2"
    assert vibration.limit == 30.0 and vibration.limit_kind == "max"
    assert vibration.signals == ["vehicle_imu_status.accel_vibration_metric"]
    clipping = _finding(synth_out, "summary.accel_clipping")
    assert clipping.level == "pass" and clipping.value == 0.0
    assert synth_out.measures["summary.accel_clip_count"] == 0.0


def test_every_finding_plot_exists_and_signals_are_raw_references(synth_out):
    plot_ids = {p.id for p in synth_out.plots}
    for finding in synth_out.findings:
        if finding.plot is not None:
            assert finding.plot in plot_ids
    refs = {s for f in synth_out.findings for s in f.signals}
    assert "battery_status.voltage_v" in refs
    assert all(not r.startswith("derived:") for r in refs)


def test_overview_plot_and_derived_signals(synth_out):
    overview = next(p for p in synth_out.plots if p.id == "summary.overview")
    assert [panel.signals for panel in overview.panels] == [
        ["derived:altitude_above_takeoff"],
        ["derived:horizontal_speed"],
        ["battery_status.voltage_v"],
    ]
    assert overview.window == pytest.approx((EVENTS["takeoff"], EVENTS["land"]), abs=0.1)
    assert set(synth_out.derived) == {"altitude_above_takeoff", "horizontal_speed"}
    assert synth_out.derived["altitude_above_takeoff"].unit == "m"


def test_events_timeline(synth_out):
    by_text = {e["text"]: e for e in synth_out.events if e["kind"] == "event"}
    for text, key in (
        ("Armed", "arm"), ("Takeoff", "takeoff"), ("Landing", "land"), ("Disarmed", "disarm"),
    ):
        assert by_text[text]["t"] == pytest.approx(EVENTS[key], abs=0.1)
    modes = [e for e in synth_out.events if e["kind"] == "mode"]
    assert [m["text"] for m in modes] == ["POSCTL", "AUTO_MISSION"]
    assert modes[1]["t"] == pytest.approx(EVENTS["mission"], abs=0.1)
    times = [e["t"] for e in synth_out.events]
    assert times == sorted(times)


def test_messages_of_level_warning_or_worse_are_events():
    log = quad_hover_log()
    log = dataclasses.replace(log, messages=[
        *log.messages,
        LogMessage(30.0, "warning", "[gps] jamming"),
        LogMessage(31.0, "critical", "[commander] bad"),
    ])
    messages = [e for e in _analyze(log).events if e["kind"] == "message"]
    assert [(m["t"], m["text"], m["level"]) for m in messages] == [
        (30.0, "[gps] jamming", "warning"), (31.0, "[commander] bad", "critical"),
    ]


def _messages(*items):
    log = quad_hover_log()
    log = dataclasses.replace(log, messages=[LogMessage(t, lv, text) for t, lv, text in items])
    return [e for e in _analyze(log).events if e["kind"] == "message"]


def test_a_run_of_the_same_message_is_one_event_with_count_and_last_time():
    events = _messages(*[(20.0 + 5 * i, "warning", "NTRIP: timeout") for i in range(5)])
    assert events == [{
        "t": 20.0, "kind": "message", "text": "NTRIP: timeout", "level": "warning",
        "count": 5, "t_last": 40.0,
    }]


def test_a_gap_of_a_minute_starts_a_new_run():
    gap = summary.MESSAGE_MERGE_GAP_S
    events = _messages(
        (10.0, "warning", "a"), (20.0, "warning", "a"),
        (20.0 + gap, "warning", "a"),  # exactly the gap: not merged
        (30.0 + gap, "warning", "a"),
    )
    assert [(e["t"], e["count"], e["t_last"]) for e in events] == [
        (10.0, 2, 20.0), (20.0 + gap, 2, 30.0 + gap)]


def test_different_level_or_text_does_not_merge_and_singles_carry_no_count():
    events = _messages(
        (10.0, "warning", "a"), (11.0, "error", "a"), (12.0, "warning", "b"),
        (13.0, "warning", "a"),  # other messages in between do not break a run
    )
    by = {(e["text"], e["level"]): e for e in events}
    assert by[("a", "warning")]["count"] == 2 and by[("a", "warning")]["t_last"] == 13.0
    for key in (("a", "error"), ("b", "warning")):
        assert "count" not in by[key] and "t_last" not in by[key]


def test_failsafe_rising_while_armed_is_an_event():
    log = quad_hover_log()
    t = log.topics[("vehicle_status", 0)]["timestamp"]
    failsafe = ((t >= 50.0) & (t < 60.0)).astype(np.int8)
    events = _analyze(_edit(log, "vehicle_status", failsafe=failsafe)).events
    hits = [e for e in events if e["text"] == "Failsafe activated"]
    assert [e["t"] for e in hits] == [pytest.approx(50.0, abs=0.1)]


# --- health findings ---------------------------------------------------------------------------
def test_clipping_warns_with_a_window_around_the_first_clip():
    out = _analyze(quad_hover_log(accel_clip_s=40.0))
    finding = _finding(out, "summary.accel_clipping")
    assert finding.level == "warning"
    assert finding.value == 7.0
    assert finding.window[0] <= 40.0 <= finding.window[1]
    assert out.measures["summary.accel_clip_count"] == 7.0
    assert finding.signals[0] == "vehicle_imu_status.accel_clipping[0]"


def test_clipping_before_takeoff_is_not_counted():
    out = _analyze(quad_hover_log(accel_clip_s=6.0))
    assert _finding(out, "summary.accel_clipping").value == 0


def test_vibration_levels():
    log = quad_hover_log()
    n = len(log.topics[("vehicle_imu_status", 0)]["timestamp"])
    for peak, level, limit in ((35.0, "warning", 30.0), (65.0, "fail", 60.0)):
        metric = np.full(n, 1.0)
        metric[400] = peak  # 40 s
        out = _analyze(_edit(log, "vehicle_imu_status", accel_vibration_metric=metric))
        finding = _finding(out, "summary.vibration")
        assert (finding.level, finding.value, finding.limit) == (level, peak, limit)
        assert finding.window[0] <= 40.0 <= finding.window[1]
        assert out.measures["summary.vibration_max_m_s2"] == peak


def test_vibration_takes_the_worst_imu_instance():
    log = quad_hover_log()
    second = dict(log.topics[("vehicle_imu_status", 0)])
    second["accel_vibration_metric"] = np.full_like(second["accel_vibration_metric"], 45.0)
    log = dataclasses.replace(log, topics={**log.topics, ("vehicle_imu_status", 1): second})
    finding = _finding(_analyze(log), "summary.vibration")
    assert finding.level == "warning" and finding.value == 45.0
    assert finding.signals == [
        "vehicle_imu_status.accel_vibration_metric", "vehicle_imu_status#1.accel_vibration_metric",
    ]


def test_dropouts():
    log = quad_hover_log()
    small = _analyze(dataclasses.replace(log, dropouts=[(20.0, 0.2)]))
    assert _finding(small, "summary.dropouts").level == "pass"
    big = _analyze(dataclasses.replace(log, dropouts=[(20.0, 0.4), (50.0, 0.3)]))
    finding = _finding(big, "summary.dropouts")
    assert finding.level == "warning"
    assert finding.value == pytest.approx(0.7)
    assert finding.window[0] <= 20.0 <= finding.window[1]
    assert big.measures["summary.dropout_total_s"] == pytest.approx(0.7)


def _reset_log(topic, field, *times):
    """The synthetic flight with `field` of `topic` stepping by one at each of `times` (s)."""
    log = quad_hover_log()
    t = log.topics[(topic, 0)]["timestamp"]
    counter = np.zeros(len(t), np.uint8)
    for when in times:
        counter[t >= when] += 1
    return _edit(log, topic, **{field: counter})


def test_estimator_resets_count_only_in_the_air_and_are_info():
    out = _analyze(_reset_log("vehicle_attitude", "quat_reset_counter", 2.0, 30.0))
    finding = _finding(out, "summary.estimator_resets")
    assert finding.level == "info" and finding.value == 1.0  # the reset at 2 s was on the ground
    assert finding.window[0] <= 30.0 <= finding.window[1]
    assert "vehicle_attitude.quat_reset_counter" in finding.signals
    assert "1 quat" in finding.detail and "0 xy" in finding.detail


def test_horizontal_reset_far_from_takeoff_and_landing_is_a_warning():
    log = _reset_log("vehicle_local_position", "xy_reset_counter", 50.0)
    out = _analyze(log)
    finding = _finding(out, "summary.estimator_resets")
    assert finding.level == "warning" and finding.value == 1.0
    assert finding.window[0] <= 50.0 <= finding.window[1]
    assert "1 xy" in finding.detail and "50.0 s" in finding.detail
    far = _analyze(_reset_log("vehicle_local_position", "vxy_reset_counter", 70.0))
    assert _finding(far, "summary.estimator_resets").level == "warning"


def test_resets_near_takeoff_or_landing_stay_info():
    limit = EVENTS["takeoff"] + summary.RESET_ROUTINE_S  # exactly at the limit is still routine
    near = _reset_log("vehicle_local_position", "xy_reset_counter", limit)
    assert _finding(_analyze(near), "summary.estimator_resets").level == "info"
    landing = _reset_log("vehicle_local_position", "vxy_reset_counter", 105.0)
    assert _finding(_analyze(landing), "summary.estimator_resets").level == "info"


def test_vertical_and_heading_resets_never_warn_however_far_from_the_ends():
    for field in ("z_reset_counter", "vz_reset_counter", "heading_reset_counter"):
        out = _analyze(_reset_log("vehicle_local_position", field, 60.0))
        assert _finding(out, "summary.estimator_resets").level == "info", field


def test_no_resets_is_info_with_zero_counts():
    finding = _finding(_analyze(quad_hover_log()), "summary.estimator_resets")
    assert finding.level == "info" and finding.value == 0.0


def test_gps_quality():
    log = quad_hover_log()
    n = len(log.topics[("vehicle_gps_position", 0)]["timestamp"])
    out = _analyze(_edit(
        log, "vehicle_gps_position",
        fix_type=np.full(n, 2, np.uint8), satellites_used=np.full(n, 4, np.uint8),
        eph=np.full(n, 3.5),
    ))
    for key, value in (("fix_type", 2.0), ("satellites", 4.0), ("eph", 3.5)):
        finding = _finding(out, f"summary.gps.{key}")
        assert finding.level == "warning" and finding.value == value
    good = _analyze(log)
    levels = {_finding(good, f"summary.gps.{k}").level for k in ("fix_type", "satellites", "eph")}
    assert levels == {"pass"}


def test_gps_eph_of_zero_means_not_reported():
    log = quad_hover_log()
    n = len(log.topics[("vehicle_gps_position", 0)]["timestamp"])
    out = _analyze(_edit(log, "vehicle_gps_position", eph=np.zeros(n)))
    assert "summary.gps.eph" not in {f.id for f in out.findings}


def test_rc_and_data_link_loss_in_the_air():
    log = quad_hover_log()
    t_rc = log.topics[("input_rc", 0)]["timestamp"]
    t_status = log.topics[("vehicle_status", 0)]["timestamp"]
    log_rc = _edit(log, "input_rc", rc_lost=((t_rc >= 40.0) & (t_rc < 43.0)).astype(np.int8))
    out = _analyze(_edit(
        log_rc, "vehicle_status", gcs_connection_lost=(t_status < 4.0).astype(np.int8)
    ))
    rc = _finding(out, "summary.rc_loss")
    assert rc.level == "warning" and rc.value == pytest.approx(3.0, abs=0.2)
    assert rc.window[0] <= 40.0 <= rc.window[1]
    assert _finding(out, "summary.data_link_loss").level == "pass"  # lost on the ground only
    assert _finding(_analyze(log), "summary.rc_loss").level == "pass"


def test_minimum_voltage_finding_window_surrounds_the_minimum():
    finding = _finding(_analyze(quad_hover_log()), "summary.battery_min_voltage")
    assert finding.level == "info"
    assert finding.title == "Minimum battery voltage under load"
    assert finding.value == pytest.approx(_in_air_minimum_voltage(quad_hover_log()), abs=1e-9)
    assert finding.window[0] < EVENTS["land"] - 4.0 and finding.window[1] <= EVENTS["land"] + 5.0
    assert finding.signals == ["battery_status.voltage_v"]
    assert "battery instance" not in finding.detail


def test_changed_parameters_only_when_defaults_are_present():
    log = quad_hover_log()
    assert "summary.params_changed" not in {f.id for f in _analyze(log).findings}
    defaults = {f"P_{i:02d}": 1.0 for i in range(25)}
    params = {**log.params, **{k: 2.0 for k in defaults}}
    params["P_24"] = 1.0  # one parameter at its default
    out = _analyze(dataclasses.replace(log, params=params, default_params=defaults))
    finding = _finding(out, "summary.params_changed")
    assert finding.level == "info" and finding.value == 24.0
    assert "P_00" in finding.detail and "P_19" in finding.detail
    assert "P_20" not in finding.detail and "and 4 more" in finding.detail
    assert "P_24" not in finding.detail


def test_abnormal_end_is_an_info_finding_with_its_window():
    log = quad_hover_log(end_in_air=True)
    segments = segment_flight(log)
    finding = _finding(_analyze(log), "summary.abnormal_end")
    assert finding.level == "info"
    assert finding.window == (segments.abnormal_end.t0, segments.abnormal_end.t1)
    assert finding.plot == "summary.overview"
    assert "summary.abnormal_end" not in {f.id for f in _analyze(quad_hover_log()).findings}


# --- battery -----------------------------------------------------------------------------------
def test_battery_rows_have_distinct_labels(synth_out):
    assert synth_out.summary["battery_used_mah"]["label"] == "Battery used (charge)"
    assert synth_out.summary["battery_used_pct"]["label"] == "Battery used (capacity)"


def test_battery_used_matches_the_generator(synth_out):
    log = quad_hover_log()
    mah = _drawn_between(log, "discharged_mah", 0, EVENTS["takeoff"], EVENTS["land"])
    assert synth_out.summary["battery_used_mah"]["value"] == pytest.approx(mah, rel=1e-6)


def test_battery_used_is_not_zero_when_the_log_ends_in_the_air():
    log = quad_hover_log(end_in_air=True)
    out = _analyze(log)
    mah = _drawn_between(log, "discharged_mah", 0, EVENTS["takeoff"], 119.9)
    assert out.summary["battery_used_mah"]["value"] == pytest.approx(mah, rel=1e-3)
    assert out.summary["battery_used_mah"]["value"] > 100
    assert out.summary["battery_used_pct"]["value"] > 1
    assert out.summary["battery_min_v"]["label"] == "Minimum battery voltage under load"


def test_two_packs_sum_the_charge_and_report_the_worst_pack():
    log = quad_hover_log(battery_packs=2)
    assert {k for k in log.topics if k[0] == "battery_status"} == {
        ("battery_status", 0), ("battery_status", 1)}
    out = _analyze(log)
    t0, t1 = EVENTS["takeoff"], EVENTS["land"]
    mah = [_drawn_between(log, "discharged_mah", k, t0, t1) for k in (0, 1)]
    assert out.summary["battery_used_mah"]["value"] == pytest.approx(sum(mah), rel=1e-6)
    pct = [-100.0 * _drawn_between(log, "remaining", k, t0, t1) for k in (0, 1)]
    assert pct[1] > pct[0]
    assert out.summary["battery_used_pct"]["value"] == pytest.approx(pct[1], rel=1e-6)
    assert out.summary["battery_min_v"]["value"] == pytest.approx(
        _in_air_minimum_voltage(log, 1), abs=1e-9)
    finding = _finding(out, "summary.battery_min_voltage")
    assert finding.signals == ["battery_status#1.voltage_v"]
    assert "battery instance 1 of 2" in finding.detail


def test_a_pack_that_reports_no_battery_is_ignored():
    log = quad_hover_log(battery_packs=2)
    second = dict(_battery(log, 1))
    second["voltage_v"] = np.zeros_like(second["voltage_v"])
    out = _analyze(dataclasses.replace(
        log, topics={**log.topics, ("battery_status", 1): second}))
    single = _analyze(quad_hover_log())
    assert out.summary["battery_used_mah"]["value"] == pytest.approx(
        single.summary["battery_used_mah"]["value"])
    assert out.summary["battery_min_v"]["value"] == single.summary["battery_min_v"]["value"]
    assert "battery instance" not in _finding(out, "summary.battery_min_voltage").detail


def test_battery_used_is_not_available_when_no_sample_overlaps_the_flight():
    log = quad_hover_log()
    bat = _battery(log)
    early = bat["timestamp"] < 6.0  # the battery log stops before takeoff
    out = _analyze(_edit(log, "battery_status", **{k: v[early] for k, v in bat.items()}))
    assert "battery_used_mah" not in out.summary
    assert "battery_used_pct" not in out.summary


def test_minimum_voltage_without_flight_is_over_the_whole_log_and_not_under_load():
    log = quad_hover_log(never_armed=True)
    entry = _analyze(log).summary["battery_min_v"]
    assert entry["label"] == "Minimum battery voltage"
    assert entry["value"] == pytest.approx(float(_battery(log)["voltage_v"].min()))


# --- missing data and special logs -------------------------------------------------------------
def test_missing_imu_topic_does_not_raise_and_is_noted():
    out = _analyze(_without(quad_hover_log(), "vehicle_imu_status"))
    ids = {f.id for f in out.findings}
    assert "summary.vibration" not in ids and "summary.accel_clipping" not in ids
    assert "summary.gps.fix_type" in ids
    note = out.summary["not_checked"]["value"]
    assert "vibration" in note and "clipping" in note
    assert "summary.vibration_max_m_s2" not in out.measures


def test_all_nan_signals_count_as_absent():
    log = quad_hover_log()
    n = len(log.topics[("vehicle_imu_status", 0)]["timestamp"])
    out = _analyze(_edit(log, "vehicle_imu_status", accel_vibration_metric=np.full(n, np.nan)))
    assert "summary.vibration" not in {f.id for f in out.findings}


def test_log_without_position_or_battery_still_summarises():
    out = _analyze(_without(quad_hover_log(), "vehicle_local_position", "battery_status"))
    assert out.summary["flight_time"]["value"] == pytest.approx(102.0, abs=0.2)
    assert "distance" not in out.summary and "battery_min_v" not in out.summary
    assert "summary.battery_min_voltage" not in {f.id for f in out.findings}
    assert out.derived == {}
    assert "not_checked" in out.summary


def test_an_inferred_flight_is_said_to_be():
    stateless = _without(quad_hover_log(), "vehicle_status", "vehicle_land_detected")
    out = _analyze(stateless)
    assert out.summary["flight_time"]["value"] == pytest.approx(102.0, abs=3.0)
    assert "no arming or land detector data" in out.summary["flight_source"]["value"]
    assert "flight_source" not in _analyze(quad_hover_log()).summary


def test_log_without_a_flight():
    out = _analyze(quad_hover_log(never_armed=True))
    assert out.summary["flight_time"]["value"] == 0.0
    assert out.measures["summary.flight_time_s"] == 0.0
    assert "summary.vibration" not in {f.id for f in out.findings}
    assert _finding(out, "summary.dropouts").level == "pass"
    assert not [e for e in out.events if e["text"] in ("Takeoff", "Landing")]
    overview = next(p for p in out.plots if p.id == "summary.overview")
    assert overview.window == (0.0, 120.0)


def test_several_in_air_segments_are_one_flight_time():
    log = quad_hover_log()
    two = dataclasses.replace(
        segment_flight(log),
        in_air=[Segment("in_air", "in_air", 8.0, 50.0), Segment("in_air", "in_air", 70.0, 110.0)],
    )
    out = _analyze(log, two)
    assert out.measures["summary.flight_time_s"] == pytest.approx(82.0)
    overview = next(p for p in out.plots if p.id == "summary.overview")
    assert overview.window == (8.0, 110.0)
    landings = [e for e in out.events if e["text"] == "Landing"]
    assert [e["t"] for e in landings] == [50.0, 110.0]
    # the 20 s between the flights is not flown distance
    assert out.measures["summary.distance_m"] < _analyze(log).measures["summary.distance_m"]


def test_registered_for_all_vehicle_classes():
    assert summary.ANALYZER in analyzers.ALL
    assert summary.ANALYZER.vehicle_classes == ("*",)


# --- real logs ---------------------------------------------------------------------------------
def _real(path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    return _analyze(load_ulog(path, topics))


# Values measured when the analyzer was written (see the task 4 report); tolerance 2%.
QUAD_EXPECTED = {
    "summary.flight_time_s": 1276.4, "summary.distance_m": 35.78, "summary.max_speed_m_s": 0.2743,
    "summary.max_altitude_m": 9.907, "summary.max_tilt_deg": 4.427, "summary.battery_min_v": 18.95,
    "summary.vibration_max_m_s2": 10.55, "summary.accel_clip_count": 0.0,
    "summary.dropout_total_s": 0.034,
}
OCTO_EXPECTED = {
    "summary.flight_time_s": 884.7, "summary.distance_m": 1151.2, "summary.max_speed_m_s": 3.383,
    "summary.max_altitude_m": 5.398, "summary.max_tilt_deg": 9.922, "summary.battery_min_v": 78.4,
    "summary.vibration_max_m_s2": 34.05, "summary.accel_clip_count": 0.0,
    "summary.dropout_total_s": 0.0,
}
# Four battery instances, each about 10.7 Ah used: the vehicle drew the sum. The percentage is
# that of the worst pack.
OCTO_USED_MAH = 43092
OCTO_USED_PCT = 31.0


@pytest.mark.reallog
def test_quad_log_summary(quad_log_path):
    out = _real(quad_log_path)
    for name, expected in QUAD_EXPECTED.items():
        assert out.measures[name] == pytest.approx(expected, rel=0.02, abs=1e-6), name
    assert out.summary["battery_used_mah"]["value"] == pytest.approx(9400, rel=0.02)
    assert out.summary["battery_used_pct"]["value"] == pytest.approx(79.3, rel=0.02)
    levels = {f.id: f.level for f in out.findings}
    assert levels["summary.vibration"] == "pass"
    assert levels["summary.accel_clipping"] == "pass"
    assert levels["summary.estimator_resets"] == "info"
    assert levels["summary.data_link_loss"] == "warning"
    assert "summary.gps.eph" not in levels  # the RTK receiver reports eph 0
    assert out.summary["vehicle_class"]["value"] == "multicopter"
    assert sum(1 for e in out.events if e["text"] == "Failsafe activated") == 3
    json.dumps(
        [out.measures, out.summary, out.events, [dataclasses.asdict(f) for f in out.findings]],
        allow_nan=False,
    )


@pytest.mark.reallog
def test_octo_log_summary_covers_both_flights(octo_log_path):
    out = _real(octo_log_path)
    for name, expected in OCTO_EXPECTED.items():
        assert out.measures[name] == pytest.approx(expected, rel=0.02, abs=1e-6), name
    assert out.summary["battery_used_mah"]["value"] == pytest.approx(OCTO_USED_MAH, rel=0.02)
    assert out.summary["battery_used_pct"]["value"] == pytest.approx(OCTO_USED_PCT, rel=0.02)
    levels = {f.id: f.level for f in out.findings}
    assert levels["summary.vibration"] == "warning"
    assert levels["summary.estimator_resets"] == "info"
    assert levels["summary.gps.eph"] == "pass"
    assert levels["summary.rc_loss"] == "pass"
    takeoffs = [e["t"] for e in out.events if e["text"] == "Takeoff"]
    landings = [e["t"] for e in out.events if e["text"] == "Landing"]
    assert takeoffs == pytest.approx([347.05, 1417.37], abs=0.1)
    assert landings == pytest.approx([1062.37, 1586.73], abs=0.1)
