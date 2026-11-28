"""Limits reached in the air: motors at the end of their range, torque the allocator could not
deliver, and rate integrators near their limits.

Each item is the fraction of in-air samples (in %) with the condition; above LIMIT_PCT it is a
warning. Each finding points at the 5 s window where its worst signal meets the condition
most, or at the in-air hull when it never does. A missing topic or parameter costs only its
item.
"""

from __future__ import annotations

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, labels, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from .loops import AXES, N_MOTORS, clean, hull, median_rate, motor_number, split_spans

MOTOR_LOW = 0.01  # normalised motor command at or below this: at the bottom of its range
MOTOR_HIGH = 0.99  # at or above this: at full
MOTOR_LIST_PCT = 1.0  # motors at a limit for longer than this are named in the detail
SERVO_LIMIT = 0.98  # normalised servo command |y| >= this: control surface at its travel stop
N_SERVOS = 8
TORQUE_LIMIT = 0.05  # |unallocated torque| above this (normalised) counts as unallocated
INTEG_FRACTION = 0.9  # an integrator at or above this share of its limit counts as near it
WINDOW_S = 5.0
INT_LIM_PARAMS = {"roll": "MC_RR_INT_LIM", "pitch": "MC_PR_INT_LIM", "yaw": "MC_YR_INT_LIM"}
FW_INT_LIM_PARAMS = {"roll": "FW_RR_IMAX", "pitch": "FW_PR_IMAX", "yaw": "FW_YR_IMAX"}

CANONICALS = (
    *(f"motors.output{i}" for i in range(N_MOTORS)),
    *(f"servos.output{i}" for i in range(N_SERVOS)),
    *(f"allocator.unallocated_torque{i}" for i in range(len(AXES))),
    *(f"rate_ctrl.{axis}_integ" for axis in AXES),
)


def _pct(flag: np.ndarray, valid: np.ndarray) -> float | None:
    """Share of the valid samples that are flagged, in %; None when there are none."""
    n = int(np.count_nonzero(valid))
    return None if n == 0 else 100.0 * int(np.count_nonzero(flag & valid)) / n


def _busiest_window(t: np.ndarray, flag: np.ndarray, spans: list[Span], hull: Span) -> Span:
    """The WINDOW_S window inside one span holding the most flagged samples (a span shorter
    than the window is taken whole); the hull when no sample is flagged."""
    csum = np.concatenate([[0], np.cumsum(flag.astype(np.int64))])
    best: tuple[Span, int] | None = None
    for t0, t1 in spans:
        i0 = int(np.searchsorted(t, t0, side="left"))
        i1 = int(np.searchsorted(t, t1, side="right"))
        if i1 <= i0:
            continue
        if t1 - t0 <= WINDOW_S:
            candidate = ((float(t0), float(t1)), int(csum[i1] - csum[i0]))
        else:
            starts = np.append(t[i0:i1][t[i0:i1] <= t1 - WINDOW_S], t1 - WINDOW_S)
            first = np.searchsorted(t, starts, side="left")
            # [start, start + W): a microsecond short, so float rounding of the end never
            # lets one window hold an extra sample
            ends = np.searchsorted(t, starts + WINDOW_S - 1e-6, side="left")
            counts = csum[ends] - csum[first]
            j = int(np.argmax(counts))
            w0 = float(starts[j])
            candidate = ((w0, w0 + WINDOW_S), int(counts[j]))
        if best is None or candidate[1] > best[1]:
            best = candidate
    return hull if best is None or best[1] == 0 else best[0]


def _no_number(
    fid: str, title: str, why: str, refs: list[str], hull: Span, measure: str
) -> Finding:
    return Finding(fid, "tuning", "info", title, f"{title}: {why}.", None, "%", None, None,
                   hull, refs, measures={measure: 100.0})


def _plot(fid: str, title: str, ylabel: str, refs: list[str], names: list[str], window: Span):
    return PlotSpec(fid, "tuning", title, [PlotPanel(ylabel, refs, names)], window)


def _motors(motors: list[Signal], spans: list[Span], hull: Span):
    fid, title = "tuning.limits.motors", "Motors at their limits"
    measure = "limits.motors.at_limit_fraction"
    refs = [m.name for m in motors]
    rows = []  # (pct, pct at full, pct at zero, t, flag, signal)
    for m in motors:
        t, y = clean(m)
        valid = (labels(t, spans) >= 0) & np.isfinite(y)
        high, low = valid & (y >= MOTOR_HIGH), valid & (y <= MOTOR_LOW)
        pct = _pct(high | low, valid)
        if pct is not None:
            rows.append((pct, _pct(high, valid), _pct(low, valid), t, high | low, m))
    fs = median_rate(motors[0].t)
    rate = f"commands logged at {fs:.0f} Hz" if np.isfinite(fs) else "commands logged"
    if not rows:
        why = f"no motor command in the air ({rate})"
        return _no_number(fid, title, why, refs, hull, measure), None, {}
    pct, at_full, at_zero, t, flag, worst = max(rows, key=lambda r: r[0])
    if pct == 0.0:
        detail = (f"No motor reaches a limit (≤ {MOTOR_LOW} or ≥ {MOTOR_HIGH}) in the air; "
                  f"{rate}.")
        window = hull
    else:
        listed = [f"motor {motor_number(r[5].name)} {r[0]:.1f} %"
                  for r in rows if r[0] > MOTOR_LIST_PCT]
        detail = (
            f"Motor {motor_number(worst.name)} is at a limit for {pct:.1f} % of the air time "
            f"({at_full:.1f} % at full, {at_zero:.1f} % at zero); "
            + (f"above {MOTOR_LIST_PCT:.0f} %: {', '.join(listed)}" if listed
               else f"no motor above {MOTOR_LIST_PCT:.0f} %")
            + f"; {rate}."
        )
        window = _busiest_window(t, flag, spans, hull)
    finding = Finding(fid, "tuning", "info", title, detail, float(pct), "%", None, None,
                      window, refs, fid, measures={measure: 100.0})
    names = [f"motor {motor_number(r)}" for r in refs]
    plot = _plot(fid, title, "Motor command [normalised]", refs, names, window)
    return finding, plot, {measure: float(pct) / 100.0}


def _torque(axes: list[tuple[str, Signal]], spans: list[Span], hull: Span):
    fid, title = "tuning.limits.torque", "Unallocated torque"
    measure = "limits.torque.unallocated_fraction"
    refs = [s.name for _, s in axes]
    t, _ = clean(axes[0][1])
    valid = labels(t, spans) >= 0
    flags = []
    for _, s in axes:  # one topic, so one clock; held onto the first axis's times regardless
        ts, ys = clean(s)
        held = ys[np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(ts) - 1)]
        flags.append(np.isfinite(held) & (np.abs(held) > TORQUE_LIMIT))
    any_flag = np.logical_or.reduce(flags)
    pct = _pct(any_flag, valid)
    if pct is None:
        why = "no allocator status in the air"
        return _no_number(fid, title, why, refs, hull, measure), None, {}
    per_axis = ", ".join(f"{axis} {_pct(flag, valid):.1f} %"
                         for (axis, _), flag in zip(axes, flags, strict=True))
    detail = (f"Torque left unallocated (|torque| > {TORQUE_LIMIT}) for {pct:.1f} % of the air "
              f"time: {per_axis}.")
    window = _busiest_window(t, any_flag & valid, spans, hull)
    finding = Finding(fid, "tuning", "info", title, detail, float(pct), "%", None, None,
                      window, refs, fid, measures={measure: 100.0})
    plot = _plot(fid, title, "Unallocated torque [normalised]", refs, [a for a, _ in axes],
                 window)
    return finding, plot, {measure: float(pct) / 100.0}


def _integrator(axis: str, integ: Signal, param: str, limit: float, spans: list[Span],
                hull: Span):
    fid = f"tuning.limits.integrator.{axis}"
    title = f"{axis.capitalize()} rate integrator"
    measure = f"limits.integrator.{axis}.near_limit_fraction"
    refs = [integ.name]
    if not limit > 0:
        why = f"its limit {param} is {limit:g}, so there is no limit to reach"
        return _no_number(fid, title, why, refs, hull, measure), None, {}
    t, y = clean(integ)
    valid = (labels(t, spans) >= 0) & np.isfinite(y)
    flag = valid & (np.abs(y) >= INTEG_FRACTION * limit)
    pct = _pct(flag, valid)
    if pct is None:
        why = "no integrator sample in the air"
        return _no_number(fid, title, why, refs, hull, measure), None, {}
    detail = (f"{title} is at or above {INTEG_FRACTION * 100:.0f} % of its limit "
              f"({param} {limit:.2f}) for {pct:.1f} % of the air time.")
    window = _busiest_window(t, flag, spans, hull)
    finding = Finding(fid, "tuning", "info", title, detail, float(pct), "%", None, None,
                      window, refs, fid, measures={measure: 100.0})
    plot = _plot(fid, title, f"{title} [normalised]", refs, [axis], window)
    return finding, plot, {measure: float(pct) / 100.0}


def _servos(servos: list[Signal], spans: list[Span], hull: Span):
    fid, title = "tuning.limits.servos", "Control surfaces at their limits"
    measure = "limits.servos.at_limit_fraction"
    refs = [s.name for s in servos]
    rows = []
    for s in servos:
        t, y = clean(s)
        valid = (labels(t, spans) >= 0) & np.isfinite(y)
        at_stop = valid & (np.abs(y) >= SERVO_LIMIT)
        pct = _pct(at_stop, valid)
        if pct is not None:
            rows.append((pct, t, at_stop, s))
    fs = median_rate(servos[0].t)
    rate = f"commands logged at {fs:.0f} Hz" if np.isfinite(fs) else "commands logged"
    if not rows:
        why = f"no control surface command in the air ({rate})"
        return _no_number(fid, title, why, refs, hull, measure), None, {}
    pct, t, flag, worst = max(rows, key=lambda r: r[0])
    if pct == 0.0:
        detail = (f"No control surface reaches its travel limit (|command| >= {SERVO_LIMIT}) "
                  f"in the air; {rate}.")
        window = hull
    else:
        listed = [f"servo {motor_number(r[3].name)} {r[0]:.1f} %"
                  for r in rows if r[0] > MOTOR_LIST_PCT]
        detail = (
            f"Servo {motor_number(worst.name)} is at its travel limit for {pct:.1f} % of the air "
            f"time; "
            + (f"above {MOTOR_LIST_PCT:.0f} %: {', '.join(listed)}" if listed
               else f"no servo above {MOTOR_LIST_PCT:.0f} %")
            + f"; {rate}."
        )
        window = _busiest_window(t, flag, spans, hull)
    finding = Finding(fid, "tuning", "info", title, detail, float(pct), "%", None, None,
                      window, refs, fid, measures={measure: 100.0})
    names = [f"servo {motor_number(r)}" for r in refs]
    plot = _plot(fid, title, "Control surface command [normalised]", refs, names, window)
    return finding, plot, {measure: float(pct) / 100.0}


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """One finding for the actuators (motors or servos), one for the torque, one per integrator
    axis; the items the log cannot feed are listed as not applicable. Raises NotApplicable when
    none can run."""
    reasons: list[str] = []
    jobs = []
    is_fw = ctx.vehicle.vehicle_class == "fixed_wing"

    if is_fw:
        servos = [
            s for i in range(N_SERVOS)
            if (s := sig(ctx, f"servos.output{i}")) is not None and np.isfinite(s.y).any()
        ]
        if servos:
            jobs.append(lambda spans, hull: _servos(servos, spans, hull))
        else:
            reasons.append(f"servos: the log has no servos.output0..{N_SERVOS - 1}")
    else:
        motors = [m for i in range(N_MOTORS) if (m := sig(ctx, f"motors.output{i}")) is not None]
        normalised = [m for m in motors if m.name.startswith("actuator_motors.")]
        if normalised:
            jobs.append(lambda spans, hull: _motors(normalised, spans, hull))
        elif motors:
            reasons.append("motors: commands are logged only as actuator_outputs (raw output "
                           "values), not as normalised actuator_motors")
        else:
            reasons.append(f"motors: the log has no motors.output0..{N_MOTORS - 1}")

    torque = [(axis, s) for i, axis in enumerate(AXES)
              if (s := sig(ctx, f"allocator.unallocated_torque{i}")) is not None]
    if torque:
        jobs.append(lambda spans, hull: _torque(torque, spans, hull))
    else:
        reasons.append("torque: the log has no allocator.unallocated_torque0..2")

    int_params = FW_INT_LIM_PARAMS if is_fw else INT_LIM_PARAMS
    for axis in AXES:
        integ = sig(ctx, f"rate_ctrl.{axis}_integ")
        param = int_params[axis]
        missing = []
        if integ is None:
            missing.append(f"rate_ctrl.{axis}_integ")
        if param not in ctx.log.params:
            missing.append(f"parameter {param}")
        if missing:
            reasons.append(f"{axis} integrator: the log has no {' and no '.join(missing)}")
            continue
        limit = float(ctx.log.params[param])
        jobs.append(lambda spans, hull, a=axis, s=integ, p=param, lim=limit:
                    _integrator(a, s, p, lim, spans, hull))

    if not jobs:
        raise NotApplicable("; ".join(reasons))
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    out = AnalyzerOutput()
    for job in jobs:
        finding, plot, measures = job(spans, hull(spans))
        out.findings.append(finding)
        if plot is not None:
            out.plots.append(plot)
        out.measures.update(measures)
    out.not_applicable = reasons
    return out


MEASURES = (
    MeasureInfo("limits.motors.at_limit_fraction", "fraction",
                "Share of the air time the busiest motor spends at zero or full command"),
    MeasureInfo("limits.servos.at_limit_fraction", "fraction",
                "Share of the air time the busiest control surface spends at its travel limit"),
    MeasureInfo("limits.torque.unallocated_fraction", "fraction",
                "Share of the air time with torque the allocator could not deliver"),
    *(
        MeasureInfo(f"limits.integrator.{axis}.near_limit_fraction", "fraction",
                    f"Share of the air time the {axis} rate integrator is near its limit")
        for axis in AXES
    ),
)

ANALYZER = Analyzer("limits", "tuning", ("multicopter", "fixed_wing"), CANONICALS, run, MEASURES)
