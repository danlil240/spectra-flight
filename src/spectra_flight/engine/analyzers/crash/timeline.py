"""Pre-incident chronological timeline: modes, flags, commands, estimator events, and messages."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ... import topic_map
from .._common import sig
from ..base import AnalysisContext
from .onset import Onset

TIMELINE_PRE_S = 15.0
TIMELINE_POST_S = 3.0
_BAD_LEVELS = ("warning", "error", "critical", "alert", "emergency")
_SWITCH_ON = 1

_FLAG_LABELS: tuple[tuple[str, str, str], ...] = (
    ("status.failsafe", "failsafe", "Failsafe activated"),
    ("failsafe.battery_warning", "failsafe", "Battery warning flag raised"),
    ("failsafe.battery_unhealthy", "failsafe", "Battery unhealthy flag raised"),
    ("failsafe.attitude_invalid", "estimator", "Attitude invalid flag raised"),
    ("failsafe.angular_velocity_invalid", "estimator", "Angular velocity invalid flag raised"),
    ("failsafe.local_position_invalid", "estimator", "Local position invalid flag raised"),
    ("failsafe.local_velocity_invalid", "estimator", "Local velocity invalid flag raised"),
    ("failsafe.offboard_lost", "command", "Offboard control signal lost"),
    ("failsafe.fd_critical", "hardware", "Critical failure detector flag raised"),
    ("failsafe.fd_motor", "hardware", "Motor failure detector flag raised"),
    ("failsafe.fd_imbalanced_prop", "hardware", "Imbalanced prop flag raised"),
    ("failure_detector.motor", "hardware", "Failure detector: motor failure"),
    ("failure_detector.imbalanced_prop", "hardware", "Failure detector: imbalanced prop"),
    ("failure_detector.battery", "hardware", "Failure detector: battery failure"),
    ("rc.signal_lost", "failsafe", "RC signal lost"),
    ("link.gcs_lost", "failsafe", "GCS / data link lost"),
    ("armed.manual_lockdown", "hardware", "Manual lockdown engaged"),
    ("land.freefall", "hardware", "Freefall detected"),
    ("estimator.cs_mag_fault", "estimator", "EKF magnetometer fault"),
    ("estimator.cs_mag_field_disturbed", "estimator", "EKF magnetic field disturbed"),
    ("estimator.cs_inertial_dead_reckoning", "estimator", "EKF fell back to dead reckoning"),
    ("estimator.fs_bad_acc_clipping", "hardware", "EKF accelerometer clipping fault"),
    ("estimator.gps_data_stopped", "estimator", "EKF GPS data stopped"),
    ("estimator.gps_fusion_timeout", "estimator", "EKF GPS fusion timeout"),
    ("estimator.stopping_mag_use", "estimator", "EKF stopped using magnetometer"),
    ("estimator.emergency_yaw_reset", "estimator", "EKF emergency yaw reset"),
    ("vtol.fw_system_failure", "failsafe", "VTOL fixed-wing / transition failure flag raised"),
)

_RESET_LABELS: tuple[tuple[str, str], ...] = (
    ("estimator.xy_reset_counter", "EKF horizontal position reset"),
    ("estimator.z_reset_counter", "EKF altitude reset"),
    ("estimator.vxy_reset_counter", "EKF horizontal velocity reset"),
    ("estimator.heading_reset_counter", "EKF heading reset"),
    ("estimator.quat_reset_counter", "EKF attitude quaternion reset"),
)


@dataclass(frozen=True)
class TimelineEntry:
    t: float
    dt_onset: float
    category: str  # mode | failsafe | estimator | command | message | hardware | onset
    text: str


def _rising_times(t: np.ndarray, active: np.ndarray, t0: float, t1: float) -> list[float]:
    if len(t) == 0:
        return []
    a = np.asarray(active, dtype=bool)
    in_win = (t >= t0) & (t <= t1)
    if not np.any(in_win):
        return []
    out: list[float] = []
    # Rising edges (0 -> 1) inside window
    edges = np.flatnonzero((~a[:-1]) & a[1:]) + 1
    for i in edges:
        if t0 <= t[i] <= t1:
            out.append(float(t[i]))
    # If already active at the very start of the log inside window
    if a[0] and t0 <= t[0] <= t1:
        out.insert(0, float(t[0]))
    return out


def build_timeline(ctx: AnalysisContext, onset: Onset) -> list[TimelineEntry]:
    """Chronological timeline of notable events in `[t_onset - 15 s, t_event + 3 s]`."""
    t0 = max(0.0, onset.t_onset - TIMELINE_PRE_S)
    t1 = min(float(ctx.log.duration_s), max(onset.t_event, onset.t_onset) + TIMELINE_POST_S)
    entries: list[TimelineEntry] = []

    def add(t: float, category: str, text: str) -> None:
        entries.append(TimelineEntry(float(t), float(t - onset.t_onset), category, text))

    # 1. Mode and VTOL phase transitions
    nav = sig(ctx, "status.nav_state")
    if nav is not None and len(nav.t) > 1:
        vals = nav.y.astype(np.int64)
        changes = np.flatnonzero(np.diff(vals) != 0) + 1
        for i in changes:
            if t0 <= nav.t[i] <= t1:
                old = topic_map.nav_state_name(int(vals[i - 1]))
                new = topic_map.nav_state_name(int(vals[i]))
                add(float(nav.t[i]), "mode", f"Mode changed: {old} -> {new}")

    vtol_st = sig(ctx, "vtol.state")
    if vtol_st is not None and len(vtol_st.t) > 1:
        vvals = vtol_st.y.astype(np.int64)
        vchanges = np.flatnonzero(np.diff(vvals) != 0) + 1
        for i in vchanges:
            if t0 <= vtol_st.t[i] <= t1:
                old = topic_map.vtol_state_name(int(vvals[i - 1]))
                new = topic_map.vtol_state_name(int(vvals[i]))
                if old != new:
                    add(float(vtol_st.t[i]), "mode", f"VTOL phase changed: {old} -> {new}")

    # 2. Boolean / bitmask rising-edge flags
    for cname, cat, label in _FLAG_LABELS:
        s = sig(ctx, cname)
        if s is None:
            continue
        for t_rise in _rising_times(s.t, s.y.astype(np.int64) > 0, t0, t1)[:2]:
            add(t_rise, cat, label)

    # 3. Kill switch (ManualControlSwitches: 1 = ON, 2 = OFF)
    ks = sig(ctx, "switches.kill_switch")
    if ks is not None:
        for t_rise in _rising_times(ks.t, ks.y.astype(np.int64) == _SWITCH_ON, t0, t1)[:2]:
            add(t_rise, "hardware", "Kill switch switched ON")

    # 4. Estimator reset counters
    for cname, label in _RESET_LABELS:
        s = sig(ctx, cname)
        if s is None or len(s.t) < 2:
            continue
        step = np.diff(s.y.astype(np.int64)) % 256
        for i in np.flatnonzero(step > 0) + 1:
            if t0 <= s.t[i] <= t1:
                add(float(s.t[i]), "estimator", label)

    # 5. Rejected commands
    ack_id = sig(ctx, "command_ack.id")
    ack_res = sig(ctx, "command_ack.result")
    if ack_id is not None and ack_res is not None:
        n = min(len(ack_id.t), len(ack_res.y))
        for i in range(n):
            # 0 = ACCEPTED, 5 = IN_PROGRESS
            if t0 <= ack_id.t[i] <= t1 and int(ack_res.y[i]) not in (0, 5):
                add(float(ack_id.t[i]), "command",
                    f"Command {int(ack_id.y[i])} rejected (result {int(ack_res.y[i])})")

    # 6. Warning-or-worse log messages (deduplicate identical texts within window)
    seen_msgs: set[str] = set()
    for msg in sorted(ctx.log.messages, key=lambda m: m.t):
        if msg.level in _BAD_LEVELS and t0 <= msg.t <= t1 and msg.text not in seen_msgs:
            seen_msgs.add(msg.text)
            add(float(msg.t), "message", f"[{msg.level}] {msg.text}")

    # 7. Onset and trigger anchors
    why = f" ({onset.backtracked_from})" if onset.backtracked_from else ""
    add(onset.t_onset, "onset", f"Incident onset{why}")
    if abs(onset.t_event - onset.t_onset) > 0.05:
        primary = next(
            (tr for tr in onset.triggers if tr.severity == onset.severity), onset.triggers[0]
        )
        add(onset.t_event, "onset", f"Incident trigger: {primary.detail}")

    entries.sort(key=lambda e: (e.t, 0 if e.category != "onset" else 1))
    return entries
