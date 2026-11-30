# Check files & CI gates

Every warning and failure threshold in `spectra-flight` lives in a YAML check file rather than
hard-coded constants. A built-in default set runs automatically whenever you open a log in the
desktop app (`spectra-flight-app`). Select your own file with **File → Checks file...** in the
desktop app (remembered across sessions, with results cached per check file), or pass
`--checks FILE` on the headless CLI to gate CI pipelines through exit code `1`.

## Check file format

Keep a `checks.yaml` beside your airframe's parameters, load it via **File → Checks file...** in
`spectra-flight-app` (or compare flights against it via **Tools → Compare two flights...**), or
run `spectra-flight analyze flight.ulg --checks checks.yaml` in CI:

```yaml
vehicle: quad_x500        # optional, shown in the report
defaults: extend          # extend (default): run built-in checks too; replace: only these
checks:
  - name: Roll rate overshoot
    measure: rate.roll.overshoot
    max: 0.20             # in the measure's unit; `min` works the same way
    level: fail           # fail (default) or warning

  - name: Roll step response was measured
    measure: rate.roll.overshoot
    required: true        # fail if the flight did not produce this measure
```

Rules:

- `spectra-flight measures` lists every published measure, its unit, and its selection kind.
  `spectra-flight measures LOG` adds the measured values on that log (or `not measured`).
- A whole-flight check (without `when`) on a measure that the built-in file already checks
  replaces the built-in check, so you relax a default limit simply by restating it. Built-in
  checks live in
  [`src/spectra_flight/engine/checks_default.yaml`](../../src/spectra_flight/engine/checks_default.yaml).
- A measure the flight did not produce is `not measured` and breaks no check unless
  `required: true` is set.
- Unknown keys, unknown measure names, or non-numeric limits exit `2` naming the file, check,
  and reason.
- Only checks with `level: fail` return exit code `1`. Every built-in check is a `warning`
  except vibration above 60 m/s².
- Limits on speed, tilt, climb rate, and descent rate are ratios against the log's own `MPC_*`
  parameters (built-in warning at `1.1`, shown in the finding in the signal's own unit).

## Selecting parts of a flight: `when`

A check can restrict measurement to specific flight modes or conditions with `when` and
`min_duration_s`:

```yaml
checks:
  - name: Roll overshoot while hovering in Position mode
    measure: rate.roll.overshoot
    max: 0.15
    when: mode == POSITION
    min_duration_s: 20    # fewer selected seconds than this -> not measured

  - name: Hover position hold
    measure: commands.position.horizontal_error_rms_m
    max: 0.5
    when: mode == POSITION and speed_setpoint < 0.2
    min_duration_s: 15

  - name: Commands sent on the ground
    measure: commands.sent_count
    max: 4
    when: in_air == false
```

`when` joins one or more conditions with `and` (no `or`, `not`, or parentheses):

| Name | Kind | Meaning |
|---|---|---|
| `mode` | span | Flight mode flown: `==`, `!=`, or `in [MISSION, HOLD]` |
| `in_air` | span | `==` or `!=` with `true` or `false` (`false` allowed for `event` measures only) |
| `speed_setpoint` | sample | Horizontal speed demand (`trajectory_setpoint` velocity), m/s |
| `speed` | sample | Horizontal ground speed, m/s |
| `height_m` | sample | Height above the takeoff point, m |
| `climb_setpoint` | sample | Vertical speed demand (`trajectory_setpoint` velocity), m/s, up positive |

Details:

- `speed_setpoint` and `climb_setpoint` read the *demand* (`trajectory_setpoint`), not the
  position controller's internal velocity setpoint (`vehicle_local_position_setpoint`), so a
  hover check never hides position error corrections. Where PX4 leaves velocity unset (Hold or
  position-only Offboard), those samples are not matched by `speed_setpoint`—select them with
  `mode ==` alone.
- Sample fields compare with `==`, `!=`, `<`, `<=`, `>`, `>=` against a number. Modes accept
  PX4 `nav_state` names (`POSCTL`, `ALTCTL`, `AUTO_MISSION`, `OFFBOARD`, ...) or aliases
  (`POSITION`, `ALTITUDE`, `STABILIZED`, `MISSION`, `HOLD`, `LOITER`, `RTL`, `LAND`,
  `TAKEOFF`).
- Each measure's allowed `when` conditions come from the `selection` column of
  `spectra-flight measures`:
  - `flight`: whole flight only (`summary.*`, `validation.*`).
  - `mode`: span conditions inside in-air time (tuning measures, mode mismatch, offboard,
    limits).
  - `sample`: span and sample conditions (`commands.position.*`, `commands.altitude_*`,
    `commands.velocity.*`).
  - `event`: span conditions over the full log including `in_air == false` (`commands.*_count`).
- A `when` check re-runs the relevant analyzer on the selected time only and emits its own
  finding named after the check (leaving whole-flight findings and built-in checks untouched).
  Empty selections or durations under `min_duration_s` report `not measured` with the reason,
  never pass; with `required: true` they take the check's level.

## Gating CI pipelines

Two ready-to-copy examples ship in the repository:

- [`examples/pipeline/`](../../examples/pipeline/README.md): gates an existing simulated ULog
  with `checks.yaml`, `check_log.sh`, and a GitHub Actions workflow template.
- [`examples/sitl-gate/`](../../examples/sitl-gate/README.md): end-to-end PX4 v1.15.4 SITL
  gate in Docker (SIH or Gazebo), applying a `.params` file, flying a scripted hover/mission/
  offboard pattern, verifying parameter readback from the log, and gating on `checks.yaml`
  (stock parameters exit `0`; tripled rate gains or a third of `MPC_XY_P` exit `1`).
