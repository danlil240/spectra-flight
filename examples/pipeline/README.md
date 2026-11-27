# Gating a pipeline on a flight log

A simulated flight leaves a ULog. `spectra-flight analyze` reads it, holds its measures against
a check file and returns an exit code a pipeline can act on, so a firmware or parameter change
that makes the vehicle fly worse stops the run.

Files here:

- `checks.yaml`: checks for a quadrotor's test flight. Copy it beside the vehicle's parameters
  and set the limits for that vehicle.
- `check_log.sh`: runs the analysis on one log and passes the exit code on.
- `github-workflow.yml`: the same as a GitHub Actions workflow with two jobs, one that flies
  and one that checks.

```
./check_log.sh flight.ulg results/
```

## Where the log comes from

PX4 simulation (SITL) writes a ULog for every armed flight under
`build/px4_sitl_default/rootfs/log/<date>/<time>.ulg`. Fly the same scripted flight each time,
so the numbers of two runs can be compared. For the step-response checks the flight needs stick
or setpoint steps on each axis that is checked, and the high-rate logging profile
(`SDLOG_PROFILE` with bit 4 set); see [Logging for tuning and system identification](../../docs/guide/getting-started.md#logging-for-tuning-and-system-identification).

This example does not start the simulation. That step depends on the simulator and the mission.

## Exit codes

| Code | Meaning | What the pipeline should do |
|---|---|---|
| 0 | No check of level `fail` is broken. Warnings do not change the code. | Continue |
| 1 | At least one check of level `fail` does not hold. | Stop; the table printed names it |
| 2 | The log or the check file cannot be used. | Stop; fix the input |
| 3 | An internal error in spectra-flight. | Stop; report it |

The results file (`<log name>.results.json`) holds every check with its value and outcome under
`checks`, for a later step that wants more than the exit code.

## Checks that must have been measured

A measure the flight did not give, such as a step response on an axis the flight never
exercised, is reported as "not measured" and does not fail a check. Add `required: true` to a
check to make that a failure, as `checks.yaml` does for roll and pitch.
