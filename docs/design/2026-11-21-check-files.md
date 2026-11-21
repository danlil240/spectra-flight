# Check files: design

2026-11-21. The "Command checks" step in the order of work of the
[main design](design.md), read as the check-file mechanism only. The analyzers of the
commands job (acknowledgements, requested against actual mode, setpoint bounds per mode,
offboard stream, configured limits) are the milestone after this one; they add measures that
these files can then check.

## Intent

Keep the judgment about a flight in a file. A check file is a few lines of YAML that name a
measure, a limit and a level. It lives in the vehicle's own repository beside its parameters,
and it reruns on every log, so a regression shows up without anyone looking for it. The same
file gates a simulation run through the command line's exit code.

Today the judgment is in the code: 19 findings compare a value with a constant inside an
analyzer, and nothing a user writes can change a limit or add one. The command line already
returns 1 on a failing finding, but only vibration above 60 m/s² can fail, so in practice it
never gates anything.

The user is Daniel, on his own vehicles and simulation runs.

## Goals, non-goals, anti-goals

Goals

- A check file format, validated strictly: a wrong key, a wrong type or a measure name that
  does not exist is an input error with the file, the check and the reason, never a check that
  silently does not run.
- One source of limits. Every warning and failure level on a finding comes from a check. The
  limits that are constants in the analyzers today move into a default check file that ships
  with the package and runs when no file is given.
- With the default file, a log gets the same warnings and failures as today, apart from the
  changes listed under "What changes for today's findings".
- `spectra-flight analyze LOG --checks FILE` returns 1 when a check of level fail does not hold.
- A way to see what can be checked: the list of measures with units, and their values on a log.
- An example of gating a pipeline on a log, with a test that proves the exit codes.

Non-goals for this milestone

- The `when` clause and `min_duration_s`. Measures are whole-flight numbers today and no default
  check needs a selection. A file that uses either key is rejected with "not supported yet".
- The commands job's analyzers and measures.
- Expressions over raw signals, or arithmetic between measures. A new measure is a new analyzer
  function, as the main design says.
- Comparing two logs.
- Running PX4 simulation. The example starts from a log file that a simulation produced.
- Editing checks in the app.

Anti-goals

- Two verdicts on one number: a finding that an analyzer calls a warning while a check calls it
  a pass, or the app and the command line disagreeing about the same log.
- A check that passes because its measure is missing. A measure the flight did not give is
  reported as not measured, and a check can demand that it be there.

## Constraints

- The results file stays readable by the app as it is. New fields are optional additions, so
  `SCHEMA_VERSION` stays 1, as with the `count` and `t_last` event keys.
- PyYAML is already a dependency. No new dependency.
- Exit codes keep their meaning: 0 no failing finding, 1 at least one finding of level fail,
  2 usage or input error, 3 internal error. A bad check file is 2.
- Public data only, as in the main design: the default limits come from PX4's own documented
  defaults and guidance, or from the earlier milestones' designs, each with its source in a
  comment.

## Approaches

Where the limits live once check files exist.

Checks on top. Analyzers keep their constants and levels. A check file adds findings of its own
beside them. Smallest change. The same limit then appears twice, an analyzer's warning cannot be
relaxed for a vehicle where it is wrong, and there are two sources of verdict.

Checks decide the exit code only. Analyzers keep their levels for the app; the command line's
verdict comes from the check file alone. Small. The app and the command line can then disagree
about one log, which is the anti-goal.

Checks are the only source of limits. Analyzers measure and describe. A finding names the
measure it shows, and the check on that measure sets the finding's level and limit. Today's
constants move to the default file. More work: each of the 19 findings has to name a measure,
and five of them have no measure yet. One place holds the judgment, a user's file can tighten,
relax or drop any limit, and the app needs no change to show the result.

Chosen: checks are the only source of limits. Claude's call, on Daniel's "go ahead"; it is the
only one of the three that gives the main design's "keep the judgment in saved checks".

## The design

### The check file

```yaml
vehicle: quad_x500        # optional free text, shown with the results
defaults: extend          # extend (default) | replace
checks:
  - name: Roll rate overshoot
    measure: rate.roll.overshoot
    max: 0.20

  - name: Vibration
    measure: summary.vibration_max_m_s2
    max: 30
    level: warning

  - name: Roll step response was measured
    measure: rate.roll.overshoot
    required: true
```

Keys of a check:

- `name`: required, unique in the file.
- `measure`: required, a name in the measure catalogue.
- `max`, `min`: numbers, in the measure's own unit. At least one of `max`, `min` or
  `required: true`. Both may be given. The value passes when `min <= value <= max`.
- `level`: `fail` (default) or `warning`. What the finding becomes when the check does not hold.
- `required`: default false. See "A measure that is missing".
- `job`: not a key. The job is the job of the analyzer that publishes the measure. The main
  design's example carried it; it could only ever disagree with the catalogue.

`defaults: extend` runs the default file's checks as well. A check in the user's file replaces
every default check on the same measure, so a limit is relaxed by restating it. `defaults:
replace` runs only the file's own checks.

Unknown keys at either level, `when`, `min_duration_s`, a repeated name, a measure not in the
catalogue, a non-number limit, `min` above `max`: each is an error naming the file, the check
and the problem. The command line prints it and returns 2.

### The measure catalogue

Measures are a flat `name -> float` today, produced at run time, with no declared list, so a
typo in a check file could not be told from a measure the flight did not give. Each analyzer
therefore declares what it can publish: name, unit, one line of description. Names with an axis
or a loop are declared once per member (`rate.roll.overshoot`, `rate.pitch.overshoot`, ...),
not as a pattern, so the catalogue is a plain list. A test runs the analyzers on the synthetic
flights and on the public logs and asserts that every published measure is declared.

Measure names and units stay as they are today (`rate.roll.overshoot` is a fraction). The names
in the main design's example were written before the analyzers existed; that example is
corrected.

`spectra-flight measures` prints the catalogue: name, unit, job, description.
`spectra-flight measures LOG` adds the value on that log, or "not measured".

### How a check reaches a finding

`Finding` gains an optional `measure`: the catalogue name of the number in its `value`. An
analyzer sets it and no longer sets `limit`, `limit_kind` or a level of warning or fail from a
comparison. It still writes the title, the detail, the window, the signals and the plot.

After the analyzers run, the checks are evaluated against the measures:

- A check whose measure is shown by a finding sets that finding's `level`, `limit` and
  `limit_kind`, converted to the finding's display unit where that differs from the measure's
  (overshoot is a fraction as a measure and a percentage on the finding). The finding records
  the check's name in a new optional `check` field.
- A check whose measure no finding shows produces a finding of its own, in the measure's job,
  titled with the check's name, with the value and the limit and no plot.
- Several checks on one measure (the vibration warning at 30 and failure at 60): the finding
  takes the worst outcome, and shows the limit of the check that set it.
- A finding with a measure and no check on it has level `info`.
- A finding without a measure keeps the level its analyzer gave it. These are the ones that are
  not a comparison: parameters changed, estimator resets judged by where they happen, an
  abnormal end, an analyzer that raised.

Levels: a check that holds gives `pass`; one that does not gives its `level`.

The results file also gains an optional `checks` block: the path of the file used or
"default", the `vehicle` text, and one entry per check with its name, measure, value, outcome
(`pass`, `warning`, `fail`, `not measured`) and the id of the finding that carries it.

### A measure that is missing

A flight may not give a measure: no stick input for a step response, a refused fit, a topic
not logged. The check then has outcome `not measured`. Its finding, if an analyzer made one,
keeps the analyzer's level and its reason. With `required: true` the outcome is the check's
level instead, with the detail "not measured" and the analyzer's reason when there is one. A
simulation gate wants this: a test flight that was supposed to exercise the roll axis and did
not must not pass.

### What changes for today's findings

- Tuning findings under their limit are `info` today; with a check on them they become `pass`.
  Claude's call: a number that was compared with a limit and met it has passed.
- Five findings compare a value that is not a measure yet (GPS horizontal accuracy, fix type and
  satellite count, RC loss, data-link loss). Each gets a measure.
- The dropouts finding shows one number against its limit and the catalogue holds
  `summary.dropout_total_s`; the builder checks they are the same quantity and adds a measure
  if not.
- The vibration finding shows the limit it crossed; that stays true through the two checks.
- Levels that come from a refusal or a reason (a step response that was withheld) are unchanged.

Everything else about the default file must give the levels the constants give today. A test
pins this on the public logs: the levels of all findings before the change, recorded once, and
after.

### Command line

```
spectra-flight analyze LOG [--checks FILE] [--out DIR] [--quiet | --progress-json]
spectra-flight measures [LOG]
```

Without `--checks` the default file runs. The table of findings is as today, with the limit
column filled from the checks; after it comes one line per check that is not carried by a
finding in the table, and a last line with the counts: passed, warnings, failed, not measured.

The app runs the engine through `--progress-json` and needs no change to show levels and
limits. It gets one addition: a "Checks file..." entry in the File menu that remembers a path
in its settings and passes it as `--checks`, with a "Use default checks" entry to clear it. An
invalid file shows the error text in the place an unreadable log's error shows today.

### Pipeline example

`examples/pipeline/`: a check file for a quadrotor, a short shell script that runs
`spectra-flight analyze "$1" --checks checks.yaml --quiet` and passes the exit code on, and a
GitHub Actions workflow file that runs it on a log produced by an earlier job. A README says
where the log comes from in a PX4 simulation run (the `.ulg` the simulated flight writes) and
what each exit code means for the job.

The test of it runs the command on two logs with the example's check file: one that meets the
limits (exit 0) and one that does not (exit 1), plus a broken check file (exit 2).

### Engine layout

- `engine/checks.py`: the file's types, loading and validation, evaluation against measures
  and findings.
- `engine/checks_default.yaml`: the default checks, each with its source in a comment. Package
  data, so it is found from an installed wheel.
- `engine/analyzers/base.py`: `Analyzer` gains the measures it declares; the catalogue is
  built from `ALL`.
- `engine/results.py`: `Finding.measure`, `Finding.check`, `Results.checks`.
- `engine/pipeline.py`: `analyze` and `analyze_log` take the checks and apply them after the
  analyzers.
- `cli.py`: `--checks`, `measures`, the check lines in the report.

## Left to the builder

- The order of the migration. Suggested: catalogue and declarations first with no change in
  behaviour, then the check evaluation behind the default file, then moving the constants one
  analyzer at a time with the levels test green throughout.
- How the two logs of the pipeline test are made: the synthetic flights are built in memory
  and the command line reads a file, so either the test goes through the same seam the current
  command-line tests use, or the synthetic generator learns to write a ULog.
- How the display-unit conversion between a measure and its finding is declared.
- The wording of the check lines in the report and of the validation errors.
- Whether `measures` without a log needs the vehicle class to filter the list.
