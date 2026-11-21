# The commands job: design record

2026-11-21. The analyzers behind "were the commands followed", the job the
[check-file milestone](2026-11-21-check-files.md) left for next. Built in one pass on Daniel's
"go ahead, no stops", so this is a record of what was built and why, not a design that was
approved first. The calls in it are Claude's; each is listed under "Calls to review".

## What the job answers

From the [main design](design.md), "Command checks":

| Question | Analyzer | Vehicles |
|---|---|---|
| Commands against acknowledgements | `command_acks` | all |
| Requested mode against actual mode | `requested_mode` | all |
| Setpoints against response | `setpoint_response` | multicopter |
| Offboard stream: rate, gaps, jumps | `offboard_stream` | all |
| Speed, tilt, climb rate and acceleration within the configured limits | `configured_limits` | multicopter |

They live in `engine/analyzers/commands/`, publish 24 measures under `commands.` and add
seven checks to the built-in file.

## What the public logs showed first

The seven public logs were read before anything was written, and three facts shaped the job.

- The logger does not keep every command. Five logs hold acknowledgements of command 512
  without one command 512, and one of them holds 74.
- Most of what is logged is not about the flight: requests for messages, home position and
  camera information from the ground station, and gimbal manager traffic. A denied request is
  normal. Counted as rejections, they would warn on six of the seven flights.
- Messages stamped before the log started are replayed into it. One log's only mode command is
  one of these, 23 s before the log's first sample.

No public log flies Offboard, and none holds a refused flight command.

## The analyzers

Commands and acknowledgements. Only commands that change what the vehicle does are judged: a
table of 16 MAVLink commands (arm, takeoff, land, return, set mode, reposition, mission start,
and so on). A command is answered when an acknowledgement of the same id follows within 1 s.
Rejections are counted from the acknowledgements alone, with or without the command in the
log, because the log drops commands. A command without an answer gets a finding of its own that
says the log may have dropped the answer; it has no built-in check. Messages from before the
log started are left out. Each judged command becomes a timeline event.

Requested mode against actual mode. PX4 1.14 and later log the mode asked for
(`nav_state_user_intention`) beside the mode flown (`nav_state`). The measure is the air time
they differ, in stretches. On the public quadrotor log it finds 17.5 s in three stretches, each
with POSCTL requested and hold, then return or land, flown; the log's own messages put a
failsafe at the start of each (critical battery, emergency battery, ground station lost).

Setpoints against response. Horizontal position, altitude, horizontal velocity and vertical
velocity: the distance from the setpoint as RMS and as the worst moment, with the RMS per
flight mode in the detail. Only samples with a setpoint count: PX4 leaves it NaN on an axis it
does not control, and a setpoint older than 0.5 s is no longer held. The tuning job already
gives RMS per axis; this adds the horizontal error as one distance, the worst moment, and the
split by mode.

Offboard stream. In Offboard mode: the longest time without a setpoint (counted from entering
the mode and up to leaving it), the rate in the log, and the largest move of the position
setpoint between two logged samples. The stream is timed by `offboard_control_mode`, or by
`trajectory_setpoint` when that is not logged.

Configured limits. Each measure is a ratio: the largest value in the air over the parameter
that limits it, sample by sample against the limit of the mode flown then.

| Measure | Parameter | Modes |
|---|---|---|
| speed | `MPC_XY_VEL_MAX` | position-controlled |
| tilt | `MPC_TILTMAX_AIR`, or `MPC_MAN_TILT_MAX` on the sticks | position-controlled; Manual, Stabilized, Altitude |
| climb, descent | `MPC_Z_VEL_MAX_UP`, `MPC_Z_VEL_MAX_DN` | position-controlled and Altitude |
| horizontal acceleration | `MPC_ACC_HOR_MAX` | position-controlled |

The finding shows the value in its own unit, and a check on the ratio shows as a limit in that
unit, through the factor the check-file design gave findings.

## Built-in checks

| Check | Limit | Source |
|---|---|---|
| Flight commands accepted | 0 refused | any refusal of a flight command is worth a look |
| Requested mode flown | 0 s out of it | a failsafe or a refused mode change |
| Offboard setpoint stream | longest gap 0.5 s | PX4 needs offboard setpoints at more than 2 Hz |
| Speed, tilt, climb and descent within their limits | ratio 1.1 | see below |

All are warnings. No check on the setpoint errors: there is no sourced bound for them, and
they depend on the vehicle and the wind. No check on acceleration either.

The 1.1 is not a PX4 number. A controller limits what it asks for, not what the vehicle does,
so the vehicle passes its limit by its tracking error. On the seven public logs the largest of
the four ratios is 0.99, so 1.1 warns on none of them. Horizontal acceleration reaches 1.44 on
the public octorotor in a flight that is otherwise fine, which is why it is measured and not
judged.

## Verification

- Synthetic flights with known answers: 35 tests in `tests/engine/test_commands.py`. The
  generator gained a `commands` option (requested mode, three accepted commands, 20 s of
  Offboard at 10 Hz, acceleration, the MPC limits).
- Public logs: every level of every finding that existed before is unchanged, on the seven
  logs and the synthetic flights; the pinned levels were extended, not rewritten. Two tests
  pin the commands numbers on the quadrotor log, the failsafe stretches against its own log
  messages.
- Two rules were broken on purpose (counting denials, counting mismatches on the ground) and
  the tests failed; then restored.

## Calls to review

- The table of flight commands is from the MAVLink command ids as remembered, not checked
  against PX4's source. A command missing from it is not judged.
- The 1 s to wait for an acknowledgement, and the 0.5 s after which a setpoint is no longer
  held, are chosen, not derived. The public logs answer within 10 ms and publish setpoints at
  10 Hz or faster.
- The 1.1 margin on the limits, as above.
- A mode mismatch is a warning. It is right on the one public log that has any. A flight where
  a mode completes by itself, such as a takeoff that ends in hold, may also show one; no public
  log tests that.
- Acro and Offboard are outside the limits. An offboard computer that commands position or
  velocity is bound by the MPC limits, and this job does not check it.
- The octorotor's horizontal position error is 0.84 m RMS in Position mode against 0.04 m on
  the quadrotor. It was not looked into: it may be the vehicle, the wind, or the setpoint
  running ahead while the vehicle brakes.

## Not done

- Offboard on a real log: no public log has it.
- Limits and setpoint errors for fixed-wing and VTOL.
- Acknowledgement results by who sent the command (ground station, companion, onboard).
- The `when` clause, so a check could bound an error in one mode. The per-mode RMS is in the
  finding's text only.
