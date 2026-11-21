# Check selection and the SITL gate: design

2026-11-21. The part of the command-checks milestone that
[check-files](2026-11-21-check-files.md) ("Not done, and open") and the
[commands job](2026-11-21-commands-job.md) left: the `when` clause, `min_duration_s`, and a
simulation run that proves the gate. Approved choices from Daniel carry over from the first
command-checks design (written before those two records were merged; kept on the local
branch `command-checks`): the hybrid `when`, and the acceptance test with two deliberate bad
changes, run locally only.

## Intent

Let a check hold a measure over part of a flight, such as "position error while hovering in
Position mode", and prove that the gate catches a bad parameter change in PX4 SITL.

## Goals

- `when` and `min_duration_s` on a check, in the merged check-file format (`defaults:
  extend|replace`, `required`, `level`, findings carrying `measures`).
- The hybrid reach (Daniel's choice): every measure that is computed over the air time
  accepts a selection by flight mode; conditions on samples (a speed setpoint, a height) are
  accepted only by the commands job's setpoint-response measures, which are per sample.
- A SITL example that flies PX4 SIH in Docker, gates on the exit code, passes with stock
  parameters and fails on each of two bad changes: the roll and pitch rate P gains tripled,
  and `MPC_XY_P` weakened.

## Non-goals

- Running anything on GitHub (Daniel's choice: the repository is private and the package is
  not on PyPI). The workflow file ships; done means local runs under Docker.
- Validating a check file in the app without a log (still open in the check-files record).
- `or`, parentheses, arithmetic, or conditions on raw signals.

## Anti-goals

- A selected check that passes because nothing was selected or measured: it is "not measured"
  (or, with `required: true`, takes its level), never "pass".
- A selected check that changes the whole-flight finding it shares a measure with. The
  whole-flight value and the selected value are different numbers.

## The design

### `when`

`clause (and clause)*`; a clause is `name op value` (`== != < <= > >=`) or `name in [a, b]`.

| Name | Kind | Meaning |
|---|---|---|
| `mode` | span | the flight mode flown (`nav_state`) |
| `in_air` | span | `true` or `false`; `false` (outside the in-air spans) only for event measures |
| `speed_setpoint` | sample | horizontal velocity setpoint magnitude, m/s |
| `speed` | sample | horizontal ground speed, m/s |
| `height_m` | sample | height above the takeoff point, m |
| `climb_setpoint` | sample | vertical velocity setpoint, m/s, up positive |

Mode values are `topic_map.NAV_STATES` names, plus `POSITION`, `ALTITUDE`, `STABILIZED`,
`MISSION`, `HOLD`, `LOITER`, `RTL`, `LAND`, `TAKEOFF` mapped to them. Unknown names, unknown
keys and a sample clause on a measure that does not take one are check-file errors (exit 2).
`min_duration_s` (default 0) is the least selected time for the check to count.

### Which measures take what

`MeasureInfo` gains `selection`: `"flight"` (no `when`), `"mode"` (span clauses), `"sample"`
(span and sample clauses) or `"event"` (span clauses including `in_air == false`; counts of
things that happen at an instant). Declared per measure: `summary.*` flight; tuning measures
mode; `commands.position.*`, `commands.altitude_*`, `commands.velocity.*` sample;
`commands.mode_mismatch_*`, `commands.offboard.*`, `commands.limits.*` mode;
`commands.sent_count`, `rejected_count`, `unanswered_count`, `other_rejected_count`,
`ack_delay_max_s` event.

### Evaluation

The selection becomes time spans: mode clauses give mode spans (intersected with the air,
except for event measures, where they cover the whole log so a ground command counts), sample
clauses keep the stretches where the condition holds on the signal's own samples. For each
distinct selection, the analyzers that publish the selected checks' measures run again with
`AnalysisContext.selection` set; `_common.air` returns the selection, and the analyzers that
pick their own spans (acknowledgements, offboard) intersect with it. The rerun's measures feed
only the selected checks; its findings and plots are discarded.

Each selected check gets a finding of its own, `check.<slug of its name>`, in the measure's
job: the value over the selection, the limit, the level from the check's outcome, a detail
naming the selection and its selected seconds, the selection's hull as the window, and the
signals and plot of the whole-flight finding that carries the measure. Its row in the results
file's `checks.results` gains `when` and `selected_s`. Checks without `when` work exactly as
today.

### SITL gate

`examples/sitl-gate/`: a script that runs PX4 SIH headless in the PX4 development container,
flies a MAVSDK mission (take off, 30 s hover in Position mode with centred sticks, a
four-waypoint mission, 20 s offboard, return, land), copies the log out and runs
`spectra-flight analyze --checks checks.yaml`; the exit code is the result. A parameter file
argument applies the bad changes. Its logs are kept outside git, like the public logs, and
feed `sitllog` regression tests that skip when absent.

## Left to the builder

- Span arithmetic and the conversion of sample conditions to spans.
- The PX4 tag, container image and MAVSDK version (pinned, recorded).
- Fault sizes, if the starting ones do not separate stock from bad runs, and the example's
  limits, set from the stock runs with margin.
