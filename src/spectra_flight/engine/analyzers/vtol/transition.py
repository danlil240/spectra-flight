"""VTOL transition quality analyzer: front (MC -> FW) and back (FW -> MC) transitions.

Reports transition counts, durations, aborted/failsafe transitions, front-transition handoff
airspeed against VT_ARSP_TRANS, altitude loss/excursion, gimbal-lock-free lateral wing tilt
(for tailsitters) or roll/pitch excursions (for standard & tiltrotor frames), and nacelle tilt
progress when logged on tiltrotors.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec, Segment
from ...signals import Signal
from .._common import sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ..summary.flight import _altitude, _calibrated_airspeed, _horizontal_speed
from ..tuning.attitude import quat_to_euler

PAD_S = 3.0  # plot padding before/after transition window
HANDOFF_TAIL_S = 0.5  # end of transition_to_fw used for handoff airspeed
HANDOFF_CRUISE_S = 2.0  # early cruise window checked for post-transition airspeed dip
CONTIGUOUS_GAP_S = 1.0  # max gap between transition end and next phase to link outcome

CANONICALS: tuple[str, ...] = (
    "vtol.state",
    "vtol.fw_system_failure",
    "tiltrotor.tilt",
    "air.calibrated_airspeed",
    "air.indicated_airspeed",
    "air.true_airspeed",
    "air.rho",
    "velocity.x",
    "velocity.y",
    "velocity.z",
    "position.z",
    *(f"attitude.q{i}" for i in range(4)),
    *(f"motors.output{i}" for i in range(12)),
    *(f"servos.output{i}" for i in range(8)),
)


@dataclass(frozen=True)
class _Episode:
    kind: str  # "front" | "back"
    t0: float
    t1: float
    duration_s: float
    completed: bool
    aborted: bool
    failsafe: bool
    v_start: float | None
    v_end: float | None
    v_handoff_min: float | None
    alt_loss_m: float | None
    alt_excursion_m: float | None
    alt_change_m: float | None
    max_roll_deg: float | None
    max_pitch_deg: float | None
    pitch_sweep_deg: float | None
    tilt_start: float | None
    tilt_end: float | None


def _slice_finite(s: Signal | None, t0: float, t1: float) -> tuple[np.ndarray, np.ndarray]:
    if s is None or len(s.t) == 0:
        return np.array([]), np.array([])
    t = np.asarray(s.t, dtype=np.float64)
    y = np.asarray(s.y, dtype=np.float64)
    m = (t >= t0) & (t <= t1) & np.isfinite(y)
    return t[m], y[m]


def _attitude_series(
    ctx: AnalysisContext,
) -> tuple[Signal, Signal] | None:
    """(roll_or_wing_tilt_deg, pitch_deg) derived signals.

    For tailsitters, lateral wing tilt is computed via arcsin(R_21) = arcsin(2*(y*z + w*x)),
    which stays smooth and gimbal-lock-free through the -90 deg pitch-over.
    """
    qs = [sig(ctx, f"attitude.q{i}") for i in range(4)]
    if any(q is None for q in qs):
        return None
    t = np.asarray(qs[0].t, dtype=np.float64)
    q = np.stack([np.asarray(s.y, dtype=np.float64) for s in qs], axis=0)
    norm = np.sqrt(np.sum(q * q, axis=0))
    ok = norm > 1e-12
    q_u = np.where(ok, q / np.where(ok, norm, 1.0), np.nan)
    euler = quat_to_euler(q_u)
    pitch_deg = np.degrees(euler[1])
    if ctx.vehicle.vtol_type == "tailsitter":
        w, x, y, z = q_u
        r21 = np.clip(2.0 * (y * z + w * x), -1.0, 1.0)
        roll_deg = np.degrees(np.arcsin(r21))
    else:
        roll_deg = np.degrees(euler[0])
    return (
        Signal("derived:vtol.transition.roll_deg", t, roll_deg, "deg"),
        Signal("derived:vtol.transition.pitch_deg", t, pitch_deg, "deg"),
    )


def _flag_active(s: Signal | None, t0: float, t1: float) -> bool:
    _, y = _slice_finite(s, t0, t1)
    return bool(len(y) and np.any(y > 0))


def _evaluate_episode(
    seg: Segment,
    next_seg: Segment | None,
    airspeed: Signal | None,
    speed: Signal | None,
    alt: Signal | None,
    roll: Signal | None,
    pitch: Signal | None,
    tilt: Signal | None,
    fw_fail: Signal | None,
) -> _Episode:
    kind = "front" if seg.name == "transition_to_fw" else "back"
    t0, t1 = float(seg.t0), float(seg.t1)
    linked = next_seg is not None and (next_seg.t0 - t1) <= CONTIGUOUS_GAP_S
    if kind == "front":
        completed = bool(linked and next_seg is not None and next_seg.name == "cruise")
        returned = bool(linked and next_seg is not None and next_seg.name == "hover")
    else:
        completed = bool(linked and next_seg is not None and next_seg.name == "hover")
        returned = bool(linked and next_seg is not None and next_seg.name == "cruise")

    failsafe = _flag_active(fw_fail, t0, t1 + 1.0)
    aborted = returned or (kind == "front" and failsafe and not completed)

    vel_sig = airspeed if airspeed is not None else speed
    _, vy = _slice_finite(vel_sig, t0, t1)
    v_start = float(vy[0]) if len(vy) else None
    _, v_tail = _slice_finite(vel_sig, max(t0, t1 - HANDOFF_TAIL_S), t1)
    v_end = float(np.median(v_tail)) if len(v_tail) else (float(vy[-1]) if len(vy) else None)

    v_handoff_min: float | None = None
    if kind == "front" and airspeed is not None:
        h_end = t1 + HANDOFF_CRUISE_S
        if completed and next_seg is not None:
            h_end = min(h_end, float(next_seg.t1))
        _, vh = _slice_finite(airspeed, max(t0, t1 - HANDOFF_TAIL_S), h_end)
        if len(vh):
            v_handoff_min = float(np.min(vh))

    alt_loss = alt_exc = alt_change = None
    _, ay = _slice_finite(alt, t0, t1)
    if len(ay) >= 2:
        a0 = float(ay[0])
        alt_loss = float(max(0.0, a0 - float(np.min(ay))))
        alt_exc = float(np.max(np.abs(ay - a0)))
        alt_change = float(ay[-1] - a0)

    max_roll = max_pitch = pitch_sweep = None
    _, ry = _slice_finite(roll, t0, t1)
    if len(ry):
        max_roll = float(np.max(np.abs(ry)))
    _, py = _slice_finite(pitch, t0, t1)
    if len(py):
        max_pitch = float(np.max(np.abs(py)))
        pitch_sweep = float(np.max(py) - np.min(py))

    tilt_start = tilt_end = None
    _, ty = _slice_finite(tilt, t0, t1)
    if len(ty):
        tilt_start, tilt_end = float(ty[0]), float(ty[-1])

    return _Episode(
        kind=kind,
        t0=t0,
        t1=t1,
        duration_s=t1 - t0,
        completed=completed,
        aborted=aborted,
        failsafe=failsafe,
        v_start=v_start,
        v_end=v_end,
        v_handoff_min=v_handoff_min,
        alt_loss_m=alt_loss,
        alt_excursion_m=alt_exc,
        alt_change_m=alt_change,
        max_roll_deg=max_roll,
        max_pitch_deg=max_pitch,
        pitch_sweep_deg=pitch_sweep,
        tilt_start=tilt_start,
        tilt_end=tilt_end,
    )


def _transition_plot(
    plot_id: str,
    title: str,
    ep: _Episode,
    duration_s: float,
    airspeed: Signal | None,
    speed: Signal | None,
    alt: Signal | None,
    roll: Signal | None,
    pitch: Signal | None,
    tilt: Signal | None,
    vtol_state: Signal | None,
) -> PlotSpec | None:
    win = (max(0.0, ep.t0 - PAD_S), min(duration_s, ep.t1 + PAD_S))
    panels: list[PlotPanel] = []
    vel_refs, vel_lbls = [], []
    if airspeed is not None:
        vel_refs.append(airspeed.name)
        vel_lbls.append("airspeed")
    if speed is not None:
        vel_refs.append(speed.name)
        vel_lbls.append("groundspeed")
    if vel_refs:
        panels.append(PlotPanel("Speed [m/s]", vel_refs, vel_lbls))
    if alt is not None:
        panels.append(PlotPanel("Altitude [m]", [alt.name], ["altitude"]))
    if roll is not None and pitch is not None:
        panels.append(
            PlotPanel("Attitude [deg]", [roll.name, pitch.name], ["roll/wing tilt", "pitch"])
        )
    if tilt is not None:
        panels.append(PlotPanel("Nacelle tilt [0..1]", [tilt.name], ["tilt"]))
    elif vtol_state is not None:
        panels.append(PlotPanel("VTOL state", [vtol_state.name], ["state"]))
    if not panels:
        return None
    return PlotSpec(plot_id, "tuning", title, panels, win)


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    phases = ctx.segments.phases
    if not phases:
        raise NotApplicable("the log has no VTOL phase segments")

    airspeed = _calibrated_airspeed(ctx)
    speed = _horizontal_speed(ctx)
    alt = _altitude(ctx)
    att = _attitude_series(ctx)
    roll = att[0] if att is not None else None
    pitch = att[1] if att is not None else None
    tilt = sig(ctx, "tiltrotor.tilt")
    fw_fail = sig(ctx, "vtol.fw_system_failure")
    vtol_state = sig(ctx, "vtol.state")

    episodes: list[_Episode] = []
    for i, seg in enumerate(phases):
        if seg.name not in ("transition_to_fw", "transition_to_mc"):
            continue
        nxt = phases[i + 1] if i + 1 < len(phases) else None
        episodes.append(_evaluate_episode(
            seg, nxt, airspeed, speed, alt, roll, pitch, tilt, fw_fail,
        ))

    front = [e for e in episodes if e.kind == "front"]
    back = [e for e in episodes if e.kind == "back"]
    aborted = [e for e in episodes if e.aborted]

    out = AnalyzerOutput()
    out.measures["vtol.transition.front_count"] = float(len(front))
    out.measures["vtol.transition.back_count"] = float(len(back))
    out.measures["vtol.transition.aborted_count"] = float(len(aborted))

    if not episodes:
        out.findings.append(Finding(
            id="tuning.transition.none",
            job="tuning",
            level="info",
            title="VTOL transitions",
            detail="No forward or back transitions occurred in this flight.",
            value=0.0,
            unit="",
            measures={"vtol.transition.aborted_count": 1.0},
        ))
        return out

    # Save derived signals referenced by transition plots.
    for s in (airspeed, speed, alt, roll, pitch):
        if s is not None and s.name.startswith("derived:"):
            out.derived[s.name.removeprefix("derived:")] = s

    end = float(ctx.log.duration_s)
    v_trans = float(ctx.log.params.get("VT_ARSP_TRANS", 0.0))
    if not (v_trans > 0):
        v_trans = float(ctx.log.params.get("FW_AIRSPD_MIN", 0.0))
    is_ts = ctx.vehicle.vtol_type == "tailsitter"

    # 1. Front transition(s): duration, handoff airspeed, altitude loss
    if front:
        worst_dur = max(front, key=lambda e: e.duration_s)
        max_dur = worst_dur.duration_s
        out.measures["vtol.transition.front_max_duration_s"] = max_dur
        f_plot = _transition_plot(
            "vtol.transition.front", "Front transition (MC -> FW)", worst_dur, end,
            airspeed, speed, alt, roll, pitch, tilt, vtol_state,
        )
        if f_plot is not None:
            out.plots.append(f_plot)
        f_signals = [r for p in f_plot.panels for r in p.signals] if f_plot else []
        f_win = f_plot.window if f_plot else (worst_dur.t0, worst_dur.t1)

        parts = [
            f"{len(front)} front transition{'s' if len(front) > 1 else ''}: "
            f"longest {max_dur:.1f} s ({worst_dur.t0:.1f}–{worst_dur.t1:.1f} s)"
        ]
        if worst_dur.v_end is not None:
            parts.append(f"ended at {worst_dur.v_end:.1f} m/s")
        if worst_dur.alt_change_m is not None:
            parts.append(f"altitude change {worst_dur.alt_change_m:+.1f} m")
        if is_ts and worst_dur.pitch_sweep_deg is not None:
            parts.append(f"pitch swept {worst_dur.pitch_sweep_deg:.0f} deg")
        if worst_dur.tilt_start is not None and worst_dur.tilt_end is not None:
            parts.append(f"nacelle tilt {worst_dur.tilt_start:.2f} -> {worst_dur.tilt_end:.2f}")
        out.findings.append(Finding(
            id="tuning.transition.front",
            job="tuning",
            level="info",
            title="Front transition duration",
            detail=", ".join(parts) + ".",
            value=max_dur,
            unit="s",
            window=f_win,
            signals=f_signals,
            plot=f_plot.id if f_plot else None,
            measures={"vtol.transition.front_max_duration_s": 1.0},
        ))

        # Handoff airspeed check
        handoffs = [(e, e.v_end) for e in front if e.v_end is not None]
        if handoffs and airspeed is not None:
            ep_lo, v_lo = min(handoffs, key=lambda x: x[1])
            min_h = min(
                (e.v_handoff_min for e in front if e.v_handoff_min is not None),
                default=v_lo,
            )
            out.measures["vtol.transition.front_min_handoff_airspeed_m_s"] = float(min_h)
            shown: dict[str, float] = {}
            if v_trans > 0:
                ratio = v_lo / v_trans
                out.measures["vtol.transition.front_end_airspeed_ratio"] = float(ratio)
                shown["vtol.transition.front_end_airspeed_ratio"] = v_trans
                ref_name = (
                    "VT_ARSP_TRANS"
                    if ctx.log.params.get("VT_ARSP_TRANS", 0.0) > 0
                    else "FW_AIRSPD_MIN"
                )
                detail = (
                    f"Front transition completed at {v_lo:.1f} m/s airspeed "
                    f"({ratio * 100:.0f} % of {ref_name} {v_trans:g} m/s); "
                    f"minimum handoff airspeed was {min_h:.1f} m/s."
                )
            else:
                detail = (
                    f"Front transition completed at {v_lo:.1f} m/s airspeed "
                    f"(minimum handoff {min_h:.1f} m/s; VT_ARSP_TRANS not in log)."
                )
            out.findings.append(Finding(
                id="tuning.transition.airspeed",
                job="tuning",
                level="info",
                title="Front transition handoff airspeed",
                detail=detail,
                value=float(v_lo),
                unit="m/s",
                window=(max(0.0, ep_lo.t0 - PAD_S), min(end, ep_lo.t1 + PAD_S)),
                signals=f_signals,
                plot=f_plot.id if f_plot else None,
                measures=shown,
            ))

        # Altitude loss during front transition
        losses = [(e, e.alt_loss_m) for e in front if e.alt_loss_m is not None]
        if losses:
            ep_alt, max_loss = max(losses, key=lambda x: x[1])
            out.measures["vtol.transition.front_max_alt_loss_m"] = float(max_loss)
            out.findings.append(Finding(
                id="tuning.transition.front_alt_loss",
                job="tuning",
                level="info",
                title="Front transition altitude loss",
                detail=(
                    f"Largest altitude drop during front transition was {max_loss:.1f} m "
                    f"({ep_alt.t0:.1f}–{ep_alt.t1:.1f} s)."
                ),
                value=float(max_loss),
                unit="m",
                window=(max(0.0, ep_alt.t0 - PAD_S), min(end, ep_alt.t1 + PAD_S)),
                signals=f_signals,
                plot=f_plot.id if f_plot else None,
                measures={"vtol.transition.front_max_alt_loss_m": 1.0},
            ))

    # 2. Back transition(s): duration & altitude excursion
    if back:
        worst_b = max(back, key=lambda e: e.duration_s)
        max_b_dur = worst_b.duration_s
        out.measures["vtol.transition.back_max_duration_s"] = max_b_dur
        b_plot = _transition_plot(
            "vtol.transition.back", "Back transition (FW -> MC)", worst_b, end,
            airspeed, speed, alt, roll, pitch, tilt, vtol_state,
        )
        if b_plot is not None:
            out.plots.append(b_plot)
        b_signals = [r for p in b_plot.panels for r in p.signals] if b_plot else []
        b_win = b_plot.window if b_plot else (worst_b.t0, worst_b.t1)

        parts = [
            f"{len(back)} back transition{'s' if len(back) > 1 else ''}: "
            f"longest {max_b_dur:.1f} s ({worst_b.t0:.1f}–{worst_b.t1:.1f} s)"
        ]
        if worst_b.v_start is not None and worst_b.v_end is not None:
            parts.append(f"decelerated {worst_b.v_start:.1f} -> {worst_b.v_end:.1f} m/s")
        if worst_b.alt_change_m is not None:
            parts.append(f"altitude change {worst_b.alt_change_m:+.1f} m")
        if worst_b.tilt_start is not None and worst_b.tilt_end is not None:
            parts.append(f"nacelle tilt {worst_b.tilt_start:.2f} -> {worst_b.tilt_end:.2f}")
        out.findings.append(Finding(
            id="tuning.transition.back",
            job="tuning",
            level="info",
            title="Back transition duration",
            detail=", ".join(parts) + ".",
            value=max_b_dur,
            unit="s",
            window=b_win,
            signals=b_signals,
            plot=b_plot.id if b_plot else None,
            measures={"vtol.transition.back_max_duration_s": 1.0},
        ))

        excs = [(e, e.alt_excursion_m) for e in back if e.alt_excursion_m is not None]
        if excs:
            ep_exc, max_exc = max(excs, key=lambda x: x[1])
            out.measures["vtol.transition.back_max_alt_excursion_m"] = float(max_exc)
            out.findings.append(Finding(
                id="tuning.transition.back_alt_excursion",
                job="tuning",
                level="info",
                title="Back transition altitude excursion",
                detail=(
                    f"Largest altitude excursion during back transition was {max_exc:.1f} m "
                    f"(net {ep_exc.alt_change_m:+.1f} m at {ep_exc.t0:.1f}–{ep_exc.t1:.1f} s)."
                    if ep_exc.alt_change_m is not None
                    else f"Largest altitude excursion during back transition was {max_exc:.1f} m."
                ),
                value=float(max_exc),
                unit="m",
                window=(max(0.0, ep_exc.t0 - PAD_S), min(end, ep_exc.t1 + PAD_S)),
                signals=b_signals,
                plot=b_plot.id if b_plot else None,
                measures={"vtol.transition.back_max_alt_excursion_m": 1.0},
            ))

    # 3. Attitude excursion across transitions
    rolls = [(e, e.max_roll_deg) for e in episodes if e.max_roll_deg is not None]
    pitches = [(e, e.max_pitch_deg) for e in episodes if e.max_pitch_deg is not None]
    if rolls:
        ep_r, max_r = max(rolls, key=lambda x: x[1])
        out.measures["vtol.transition.max_roll_deg"] = float(max_r)
        if not is_ts and pitches:
            out.measures["vtol.transition.max_pitch_deg"] = float(
                max(p for _, p in pitches)
            )
        lbl = "wing lateral tilt" if is_ts else "roll angle"
        pitch_txt = ""
        if is_ts and ep_r.pitch_sweep_deg is not None:
            pitch_txt = f" (pitch sweep {ep_r.pitch_sweep_deg:.0f} deg)"
        elif pitches:
            pitch_txt = f", peak pitch {max(p for _, p in pitches):.1f} deg"
        plot_id = "vtol.transition.front" if ep_r.kind == "front" else "vtol.transition.back"
        has_plot = any(p.id == plot_id for p in out.plots)
        out.findings.append(Finding(
            id="tuning.transition.attitude",
            job="tuning",
            level="info",
            title="Transition roll excursion",
            detail=(
                f"Peak {lbl} during transitions was {max_r:.1f} deg{pitch_txt} "
                f"({ep_r.t0:.1f}–{ep_r.t1:.1f} s)."
            ),
            value=float(max_r),
            unit="deg",
            window=(max(0.0, ep_r.t0 - PAD_S), min(end, ep_r.t1 + PAD_S)),
            signals=[s.name for s in (roll, pitch) if s is not None],
            plot=plot_id if has_plot else None,
            measures={"vtol.transition.max_roll_deg": 1.0},
        ))

    # 4. Aborted / failsafe transition status
    if aborted:
        first_ab = aborted[0]
        reasons = [
            f"{e.kind} at {e.t0:.1f} s "
            f"({'FW failsafe' if e.failsafe else 'returned to prior phase'})"
            for e in aborted
        ]
        plot_id = "vtol.transition.front" if first_ab.kind == "front" else "vtol.transition.back"
        has_plot = any(p.id == plot_id for p in out.plots)
        out.findings.append(Finding(
            id="tuning.transition.aborted",
            job="tuning",
            level="warning",
            title="Aborted or failed VTOL transition",
            detail=(
                f"{len(aborted)} transition{'s' if len(aborted) > 1 else ''} did not complete: "
                + "; ".join(reasons) + "."
            ),
            value=float(len(aborted)),
            unit="count",
            window=(max(0.0, first_ab.t0 - PAD_S), min(end, first_ab.t1 + PAD_S)),
            plot=plot_id if has_plot else None,
            measures={"vtol.transition.aborted_count": 1.0},
        ))
    else:
        out.findings.append(Finding(
            id="tuning.transition.aborted",
            job="tuning",
            level="info",
            title="VTOL transition completion",
            detail=(
                f"All {len(episodes)} transition{'s' if len(episodes) > 1 else ''} "
                "completed cleanly."
            ),
            value=0.0,
            unit="count",
            window=(episodes[0].t0, episodes[-1].t1),
            measures={"vtol.transition.aborted_count": 1.0},
        ))

    return out


def _flight(name: str, unit: str, description: str) -> MeasureInfo:
    return MeasureInfo(name, unit, description, selection="flight")


MEASURES: tuple[MeasureInfo, ...] = (
    _flight("vtol.transition.front_count", "count",
            "Number of forward transitions (hover to fixed-wing)"),
    _flight("vtol.transition.back_count", "count",
            "Number of back transitions (fixed-wing to hover)"),
    _flight("vtol.transition.aborted_count", "count",
            "Number of aborted or failsafe-interrupted VTOL transitions"),
    _flight("vtol.transition.front_max_duration_s", "s",
            "Longest forward transition duration"),
    _flight("vtol.transition.back_max_duration_s", "s",
            "Longest back transition duration"),
    _flight("vtol.transition.front_end_airspeed_ratio", "",
            "Lowest forward-transition completion airspeed over VT_ARSP_TRANS (or FW_AIRSPD_MIN)"),
    _flight("vtol.transition.front_min_handoff_airspeed_m_s", "m/s",
            "Lowest airspeed during forward-transition handoff into cruise"),
    _flight("vtol.transition.front_max_alt_loss_m", "m",
            "Largest altitude drop during a forward transition"),
    _flight("vtol.transition.back_max_alt_excursion_m", "m",
            "Largest altitude excursion during a back transition"),
    _flight("vtol.transition.max_roll_deg", "deg",
            "Largest roll (or tailsitter lateral wing tilt) angle during VTOL transitions"),
    _flight("vtol.transition.max_pitch_deg", "deg",
            "Largest pitch angle during standard/tiltrotor VTOL transitions"),
)

ANALYZER = Analyzer("vtol_transition", "tuning", ("vtol",), CANONICALS, run, MEASURES)
