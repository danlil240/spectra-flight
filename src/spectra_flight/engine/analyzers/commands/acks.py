"""Commands against their acknowledgements: accepted, rejected, unanswered, and how long the
answer took.

Only commands that change what the vehicle does are judged (FLIGHT_COMMANDS). Requests for
information that a ground station repeats (message requests, home position, camera information)
are counted apart: a denied one is normal and says nothing about the flight.

The logger does not keep every command and acknowledgement (the public logs hold answers to
commands they never recorded), so a command without an answer in the log may still have been
answered. Rejections are counted from the acknowledgements alone for the same reason.
"""

from __future__ import annotations

from collections import Counter

import numpy as np

from ...results import Finding
from .._common import in_selection, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ._shared import around

# MAVLink command ids (MAV_CMD) that change what the vehicle does.
FLIGHT_COMMANDS: dict[int, str] = {
    20: "return to launch",
    21: "land",
    22: "takeoff",
    34: "orbit",
    84: "VTOL takeoff",
    85: "VTOL land",
    92: "offboard enable",
    176: "set mode",
    178: "change speed",
    179: "set home",
    185: "flight termination",
    192: "reposition",
    193: "pause or continue",
    300: "mission start",
    400: "arm or disarm",
    3000: "VTOL transition",
}
# vehicle_command_ack.result (MAV_RESULT).
RESULTS: dict[int, str] = {
    0: "accepted",
    1: "temporarily rejected",
    2: "denied",
    3: "unsupported",
    4: "failed",
    5: "in progress",
    6: "cancelled",
}
REJECTED = frozenset({1, 2, 3, 4})
# How long after a command its acknowledgement is looked for. On the public logs the commander
# answers within 10 ms; a ground station gives up and resends after about a second.
ACK_TIMEOUT_S = 1.0
MAX_LISTED = 5

CANONICALS = ("command.id", "command.from_external", "command_ack.id", "command_ack.result")


def command_name(command: int) -> str:
    return FLIGHT_COMMANDS.get(int(command), f"command {int(command)}")


def _events(ctx: AnalysisContext, id_name: str, other: str | None) -> list[tuple[float, int, int]]:
    """(time, command id, other field) of an event topic, inside the log's own time: a message
    stamped before the log started was published earlier and only replayed into it. While the
    analyzers rerun for a check's `when`, only the events in the selection."""
    ids = sig(ctx, id_name)
    if ids is None:
        return []
    extra = sig(ctx, other) if other is not None else None
    values = np.zeros(len(ids.t)) if extra is None else np.asarray(extra.y, dtype=np.float64)
    keep = (ids.t >= 0.0) & (ids.t <= ctx.log.duration_s) & np.isfinite(values)
    keep &= in_selection(ctx, ids.t)
    return sorted(
        (float(t), int(c), int(v))
        for t, c, v in zip(ids.t[keep], ids.y[keep], values[keep], strict=True)
    )


def _listed(items: list[str]) -> str:
    counts = Counter(items)
    parts = [f"{n} x {what}" if n > 1 else what for what, n in counts.most_common(MAX_LISTED)]
    if len(counts) > MAX_LISTED:
        parts.append(f"{len(counts) - MAX_LISTED} more kinds")
    return ", ".join(parts)


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    commands = _events(ctx, "command.id", None)
    acks = _events(ctx, "command_ack.id", "command_ack.result")
    if sig(ctx, "command.id") is None and sig(ctx, "command_ack.id") is None:
        raise NotApplicable("the log has no vehicle_command and no vehicle_command_ack")
    duration = float(ctx.log.duration_s)

    flight = [(t, c) for t, c, _ in commands if c in FLIGHT_COMMANDS]
    used: set[int] = set()
    delays: list[float] = []
    unanswered: list[tuple[float, int]] = []
    events: list[dict] = []
    for t, command in flight:
        match = next(
            (i for i, (ta, ca, _) in enumerate(acks)
             if i not in used and ca == command and -1e-3 <= ta - t <= ACK_TIMEOUT_S),
            None,
        )
        if match is None:
            unanswered.append((t, command))
            events.append({"t": t, "kind": "event",
                           "text": f"Command {command_name(command)}: no answer in the log"})
            continue
        used.add(match)
        delays.append(max(0.0, acks[match][0] - t))
        result = RESULTS.get(acks[match][2], f"result {acks[match][2]}")
        events.append({"t": t, "kind": "event",
                       "text": f"Command {command_name(command)}: {result}"})

    rejected = [(t, c, r) for t, c, r in acks if c in FLIGHT_COMMANDS and r in REJECTED]
    other_rejected = [(t, c, r) for t, c, r in acks if c not in FLIGHT_COMMANDS and r in REJECTED]
    for i, (t, c, r) in enumerate(acks):  # a rejection whose command the log never recorded
        if c in FLIGHT_COMMANDS and r in REJECTED and i not in used:
            events.append({"t": t, "kind": "event",
                           "text": f"Command {command_name(c)}: {RESULTS[r]}"})

    measures = {
        "commands.sent_count": float(len(flight)),
        "commands.rejected_count": float(len(rejected)),
        "commands.unanswered_count": float(len(unanswered)),
        "commands.other_rejected_count": float(len(other_rejected)),
    }
    if delays:
        measures["commands.ack_delay_max_s"] = max(delays)

    if not flight and not rejected:
        detail = "The log holds no command that changes what the vehicle does"
    else:
        detail = f"{len(flight)} flight commands in the log"
        if flight:
            detail += f" ({_listed([command_name(c) for _, c in flight])})"
        if rejected:
            what = _listed([f"{command_name(c)} {RESULTS[r]}" for _, c, r in rejected])
            detail += f"; {len(rejected)} rejected: {what}, first at {rejected[0][0]:.1f} s"
        elif delays:
            detail += "; none rejected"
        if delays:
            detail += f"; slowest answer {max(delays) * 1000:.0f} ms"
    if other_rejected:
        what = _listed([f"command {c} {RESULTS[r]}" for _, c, r in other_rejected])
        detail += (
            f". Requests for information are not counted: {len(other_rejected)} were refused "
            f"({what})"
        )
    detail += "."
    refs = [s.name for name in ("command_ack.result", "command.id")
            if (s := sig(ctx, name)) is not None]
    window = around(rejected[0][0], duration) if rejected else (0.0, duration)
    findings = [Finding(
        "commands.acks", "commands", "info", "Commands and acknowledgements", detail,
        float(len(rejected)), "rejected", None, None, window, refs,
        measures={"commands.rejected_count": 1.0},
    )]
    if unanswered:
        what = ", ".join(f"{command_name(c)} at {t:.1f} s" for t, c in unanswered[:MAX_LISTED])
        if len(unanswered) > MAX_LISTED:
            what += f" and {len(unanswered) - MAX_LISTED} more"
        findings.append(Finding(
            "commands.unanswered", "commands", "info", "Commands without an answer",
            f"{len(unanswered)} flight commands have no acknowledgement within "
            f"{ACK_TIMEOUT_S:g} s in the log: {what}. The logger does not keep every "
            "acknowledgement, so the command may still have been answered.",
            float(len(unanswered)), "commands", None, None,
            around(unanswered[0][0], duration), refs,
            measures={"commands.unanswered_count": 1.0},
        ))
    return AnalyzerOutput(findings=findings, measures=measures, events=events)


MEASURES = (
    MeasureInfo("commands.sent_count", "commands",
                "Commands in the log that change what the vehicle does",
                "event"),
    MeasureInfo("commands.rejected_count", "rejected",
                "Acknowledgements that refuse such a command (rejected, denied, unsupported, "
                "failed)",
                "event"),
    MeasureInfo("commands.unanswered_count", "commands",
                "Such commands with no acknowledgement in the log within 1 s",
                "event"),
    MeasureInfo("commands.other_rejected_count", "rejected",
                "Refused requests for information, which are not flight commands",
                "event"),
    MeasureInfo("commands.ack_delay_max_s", "s",
                "Longest time between a flight command and its acknowledgement",
                "event"),
)

ANALYZER = Analyzer("command_acks", "commands", ("*",), CANONICALS, run, MEASURES)
