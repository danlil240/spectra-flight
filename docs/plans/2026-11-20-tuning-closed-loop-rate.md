# Closed-loop rate step response: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Rate-loop step responses (delay, rise, overshoot) from Stabilized and Altitude
flights, separated from the attitude controller's reaction through the stick input.

**Architecture:** Two-stage least squares. Stage one regresses the rate setpoint on the stick's
changes and level in Stabilized and Altitude windows, giving x-hat, the stick's part of the
setpoint. Stage two is today's covariance-method deconvolution with x-hat as the input; Acro
windows enter with the setpoint itself. A path selector in `step_response.py` picks the new
path or today's, per axis, from the flight-mode segments. Gates, bootstrap and fit are shared.

**Tech Stack:** Python 3.10+, NumPy, SciPy (`signal`, `optimize`), pyulog.

**Spec:** `docs/design/2026-11-20-tuning-closed-loop-rate.md` (binding). It builds on
`docs/design/2026-11-20-tuning-multicopter.md` and that plan's Amendments
(`docs/plans/2026-11-20-tuning-multicopter.md`), which describe the code this plan changes.

## Global Constraints

- Everything in the multicopter plan's Global Constraints still holds: the engine never
  imports the app; canonical names go through `engine/topic_map.py`; SI units; ruff clean; no
  new dependencies; tools run through `.venv/Scripts/python.exe`; commit only the files a task
  names, never `git add -A`; `SCHEMA_VERSION` stays 1; no gain suggestions anywhere.
- Every existing gate stays with its constant unchanged: `MIN_WINDOWS` 5, `MIN_VAF` 0.5,
  `MIN_SKILL` 0.5, `MAX_NRMSE` 0.1, `MIN_RISE_SAMPLES` 5, `MAX_INVERSE` 0.2,
  `MAX_DELAY_SPREAD` 1.0, `MAX_RISE_SPREAD` 0.5.
- New constants (starting points; Tasks 6 and 7 may move them, with the evidence recorded
  under Amendments): `MIN_INSTRUMENT` 0.2, `STICK_MIN_INPUT` 0.02 (stick units, full stick 1),
  `MAX_GAIN_ERROR` 0.25, `STICK_HOLD_S` 0.5, `STAGE1_S` 0.5, `STAGE1_RIDGE` 1e-6 (times the
  mean diagonal).
- Mode classes, by `topic_map.NAV_STATES` name: open loop `{"ACRO"}`; stick-separated
  `{"MANUAL", "STAB", "ALTCTL"}`; every other name, and time with no mode segment, is "other".
- Today's path must give **bit-identical** results on any flight with no Acro, Stabilized or
  Altitude time. Every existing synthetic test (POSCTL and AUTO_MISSION) and the pins on the
  48 Hz quad (`47d788e6`) and the 286 Hz octo (`34d336ff`) stay unchanged, except where the
  steady-gain gate changes them (recorded).
- Synthetic tolerances (spec): delay within 2 ms, rise within 10 %, overshoot within
  5 points, and each within two bootstrap spreads of the truth.
- The full suite takes about 5 minutes: `.venv/Scripts/python.exe -m pytest -q`. Public logs
  are in the main checkout's `spike/logs/`; from the worktree set
  `SPECTRA_FLIGHT_TEST_LOGS=C:/Users/daniel/projects/FlightAnalysisApp/spike/logs`.

## Review Focus

1. **Stick published on change with a 200 ms heartbeat.** A held stick must never count as
   missing below `STICK_HOLD_S`, and a gap above it must cut the window. Pinned in Task 2
   (`stick_gaps`) and Task 4 (`test_a_stick_gap_longer_than_the_hold_cuts_the_window`).
2. **Acro without a stick topic.** The open-loop path needs no stick; it must not be refused
   for a missing `manual_control_setpoint`. Pinned in Task 4
   (`test_acro_needs_no_stick_topic`).
3. **A brief mode flicker inside an ALTCTL flight** (the synthetic `mode_flicker` knob,
   AUTO_LOITER for 0.1 s at 30 s). Windows touching the flicker are dropped, and nothing
   raises. Pinned in Task 4 (`test_a_mode_flicker_drops_only_the_windows_it_touches`).
4. **A held yaw stick** (yaw-rate command). Stage one must represent a steady rate setpoint.
   Pinned in Task 6 (yaw in the tolerance test).
5. **Dropouts on a Stabilized or Altitude flight** (the octo FIFO logs). The dropout reason
   must come before any stick reason. Pinned in Task 4
   (`test_the_dropout_reason_leads_the_stick_reasons`) and Task 7 (octo FIFO pins).

## Shared facts

- Target logs, both ALTCTL throughout, `MC_ROLL_P` = `MC_PITCH_P` 6.5, `MC_YAW_P` 2.8,
  `MC_YAW_WEIGHT` 0.4: `bf15f2d3` (fixture `fifo_clean_path`) and `fe53b4ce`
  (`fifo_vibrating_path`). `0e913883` (`fifo_unstable_path`) is ALTCTL with the stick moving.
  `34d336ff` (`octo_log_path`) is POSCTL throughout and `47d788e6` (`quad_log_path`) is POSCTL
  and AUTO: both stay on today's path. `e8a25ffb` and `5bb11f24` (octo FIFO) are STAB and
  ALTCTL but have no window between dropouts.
- Stick: `manual_control_setpoint.roll`, `.pitch`, `.yaw`, -1 to 1. Median period 22 ms on
  `bf15f2d3` and 62 ms on `fe53b4ce`, heartbeat 200 ms, gaps up to 0.44 s.
- Spike (throwaway, not to be copied; the full numbers are in the design's Approaches): on
  `bf15f2d3` stage-one strength was 0.50 (roll) and 0.36 (pitch); the two-stage roll curve
  reached 90 % at about 125 ms, pitch at about 170 ms; final values 1.22 and 0.90.
- The generator's known answers: overshoot `exp(-ζπ/√(1-ζ²))`; rise from
  `_true_rise_time(zeta)` in `tests/engine/test_tuning_step_response.py` (scipy step on a
  fine grid). Delay is the knob `rate_delay_s`.

## File structure

```
src/spectra_flight/engine/
  topic_map.py                      Task 2  stick.roll/pitch/yaw
  analyzers/tuning/
    loops.py                        Task 2  Loop.instrument, mode classes, stick_gaps
    step_response.py                Tasks 3, 4  shared pooling; stage one; estimate()
    step.py                         Task 5  path wording, measures, gain gate
tests/
  synth.py                          Task 1  closed_loop, rate_disturbance, pilot_feedback, acro
  engine/test_synth.py              Task 1
  engine/test_tuning_loops.py       Task 2
  engine/test_tuning_step_response.py  Tasks 3, 4, 6
  engine/test_tuning_step.py        Tasks 5, 7
docs/plans/2026-11-20-tuning-closed-loop-rate.md   Amendments, Tasks 6 and 7
```

---

### Task 1: Closed-loop synthetic flight

**Files:**
- Modify: `tests/synth.py`
- Test: `tests/engine/test_synth.py`

**Interfaces:**
- Produces new `DEFAULTS` keys, all off by default: `closed_loop: False`,
  `rate_disturbance: 0.0` (rad/s std), `pilot_feedback: 0.0`, `acro: False`,
  `stick_end_s: 0.0`. Module constants
  `TILT_SCALE` (rad per unit stick, `math.radians(35)`), `YAW_RATE_SCALE`
  (`math.radians(150)` rad/s per unit stick), `ACRO_RATE_SCALE` (1.0 rad/s per unit stick),
  `ATTITUDE_P = (6.5, 6.5, 2.8 * 0.4)` (roll, pitch, yaw gains), `PILOT_DELAY_S` 0.25,
  `STICK_HZ` 50.0, `DISTURBANCE_CORNER_HZ` 1.0.
- With `closed_loop` or `acro`, the log holds `("manual_control_setpoint", 0)` with fields
  `roll`, `pitch`, `yaw` at `STICK_HZ`, and params `MC_ROLL_P` 6.5, `MC_PITCH_P` 6.5,
  `MC_YAW_P` 2.8, `MC_YAW_WEIGHT` 0.4.

Behaviour:

- `closed_loop`: `nav_state` is ALTCTL (1) for the whole log, with no mission switch and no
  "Switched to AUTO_MISSION" message. The stick has doublets on one axis at a time, every 3 s
  from 12 s, amplitude `rng.uniform(0.3, 0.5)` with alternating sign as today. Roll and pitch
  halves are 0.5 s, yaw halves 1.5 s (a held yaw-rate command). The stick is sampled at
  `STICK_HZ` and held onto the 250 Hz grid.
  - Attitude setpoint θ_sp: roll and pitch are stick × `TILT_SCALE`; yaw is the cumulative
    sum of stick × `YAW_RATE_SCALE` × dt.
  - Rate setpoint: ω_sp = `ATTITUDE_P[axis]` × (θ_sp − θ), plus stick × `YAW_RATE_SCALE` on
    yaw (PX4's yaw feedforward).
  - Rate and attitude: ω = G(ω_sp) + d, where G is today's zoh second-order response with
    the delay `rate_delay_s`. In closed loop the delay must be a whole number of samples:
    raise `ValueError` otherwise. θ = cumsum(ω) × dt, and the measured rate is ω + noise.
  - Vectorise with `lfilter`. With G = z^-L N/D, I = dt / (1 − z^-1), feedforward f (yaw
    only, else 0) and pilot feedback g z^-P on the attitude (P = `PILOT_DELAY_S` × rate_hz;
    g = 0 unless `pilot_feedback`), r the stick's attitude command:
    ω · [D (1 − z^-1) + K dt z^-L N (1 + g z^-P)]
      = K z^-L N (1 − z^-1) r + z^-L N (1 − z^-1) f + D (1 − z^-1) d.
    Then θ = cumsum(ω) dt, θ_sp = r − g θ delayed by P samples, and
    ω_sp = K (θ_sp − θ) + f.
  - The attitude topics come from θ and θ_sp, as today from the integrals.
- `rate_disturbance`: d is white noise through a first-order low-pass at
  `DISTURBANCE_CORNER_HZ`, scaled to the given std, independent per axis, from the flight's
  `rng`. It is 0 when the knob is 0.
- `pilot_feedback` g (requires `closed_loop`): on roll and pitch the attitude setpoint is
  r − g × θ(t − `PILOT_DELAY_S`), and the logged stick is that value over `TILT_SCALE`
  (formula above). Yaw has no pilot feedback.
- `stick_end_s` (float, default 0.0): when > 0, no stick doublets start after this time (quiet
  hover with the disturbance still acting). Task 6 uses it.
- `acro`: `nav_state` ACRO (10) throughout, with no mission switch. The rate setpoint is
  today's doublets. The stick is that setpoint over `ACRO_RATE_SCALE`, sampled at `STICK_HZ`.
  Today's doublet edges lie on the 50 Hz grid, so the held stick reproduces the setpoint
  exactly. The response is computed as today.

- [ ] **Step 1: Write the failing tests** in `tests/engine/test_synth.py`:
  - `test_closed_loop_rate_follows_its_setpoint_through_the_generator`: with
    `closed_loop=True, rate_noise=0.0`, for each axis the logged rate equals the logged rate
    setpoint through G (same `cont2discrete`, integer delay, `lfilter`) within 1e-9. With
    `rate_disturbance=0.3` added, the residual `rate − G(rate_sp)` has a std within 10 % of
    0.3.
  - `test_closed_loop_rate_setpoint_is_the_attitude_controller`: on roll,
    `rate_sp == 6.5 * (theta_sp - theta)` within 1e-9, using the logged quaternions.
  - `test_closed_loop_flies_altctl_with_a_stick_topic`: `nav_state` all 1; the
    `manual_control_setpoint` topic exists at 50 Hz with `abs(roll) <= 1`; the yaw stick
    holds a non-zero value for 1.5 s.
  - `test_closed_loop_needs_a_whole_sample_delay`: `rate_delay_s=0.021` raises `ValueError`.
  - `test_acro_stick_reproduces_the_rate_setpoint`: `acro=True`; the held stick on the
    250 Hz grid times `ACRO_RATE_SCALE` equals the rate setpoint exactly; `nav_state` all 10.
  - `test_pilot_feedback_moves_the_stick_with_the_attitude`: with `pilot_feedback=1.0`, the
    logged roll stick differs from the run without it, with no NaN.
- [ ] **Step 2:** Run `.venv/Scripts/python.exe -m pytest tests/engine/test_synth.py -q`.
  Expected: the new tests FAIL (unknown override).
- [ ] **Step 3:** Implement the knobs in `tests/synth.py` as above. Keep the module's rule:
  vectorised, with Python loops only over doublets.
- [ ] **Step 4:** Run `tests/engine/test_synth.py` and `tests/engine/test_tuning_step.py -m "not reallog"`.
  Expected: all PASS, and the existing tests are unchanged.
- [ ] **Step 5:** Commit `tests/synth.py tests/engine/test_synth.py`: "Synth: closed attitude
  loop, rate disturbance, pilot feedback and Acro with a stick topic".

### Task 2: Stick canonicals, loop instrument, mode classes, stick gaps

**Files:**
- Modify: `src/spectra_flight/engine/topic_map.py`, `src/spectra_flight/engine/analyzers/tuning/loops.py`
- Test: `tests/engine/test_tuning_loops.py`

**Interfaces:**
- `topic_map`: canonicals `stick.roll`, `stick.pitch`, `stick.yaw` →
  `manual_control_setpoint.roll`, `.pitch`, `.yaw`.
- `Loop.instrument: tuple[str, ...] | None = None`: one canonical per axis, in the order of
  `axes`. Only `LOOPS["rate"]` sets it, to `("stick.roll", "stick.pitch", "stick.yaw")`.
- `loops.OPEN_LOOP_MODES = frozenset({"ACRO"})`, `loops.STICK_MODES = frozenset({"MANUAL",
  "STAB", "ALTCTL"})`.
- `loops.mode_spans(spans: list[Span], modes: list[Segment], names: frozenset[str] | None)
  -> list[Span]`: the parts of `spans` inside mode segments whose name is in `names`. With
  `names=None`, the parts outside every `OPEN_LOOP_MODES | STICK_MODES` segment ("other"),
  including time with no segment. Sorted, non-overlapping. Adjacent segments of the same class
  (MANUAL then ALTCTL) merge.
- `loops.STICK_HOLD_S = 0.5`; `loops.stick_gaps(t: np.ndarray, spans: list[Span]) ->
  list[tuple[float, float]]`: (start, duration) for `split_spans`. Covers before the first
  sample, after the last plus `STICK_HOLD_S`, and every gap longer than `STICK_HOLD_S` from
  last sample + `STICK_HOLD_S` to the next sample. Unbounded ends are clipped just outside the
  spans, as in `step_response._setpoint_gaps`.
- `loop_instrument(ctx, loop, axis) -> Signal | None`: the axis's stick signal, or None when
  the loop has no instrument or the log lacks it.

- [ ] **Step 1: Write the failing tests:**
  - `test_mode_spans_split_the_air_time_by_class`: modes ALTCTL 0–10, POSCTL 10–20, ACRO 20–30,
    MANUAL 30–35, ALTCTL 35–40; spans `[(2, 38)]`. `STICK_MODES` gives `[(2, 10), (30, 38)]`,
    `OPEN_LOOP_MODES` gives `[(20, 30)]`, and `None` gives `[(10, 20)]`.
  - `test_mode_spans_without_segments_are_all_other`.
  - `test_a_held_stick_is_not_a_gap`: samples every 0.2 s with one 0.44 s step gives only the
    two ends; one 1.0 s step adds `(t_last + 0.5, 0.5)`.
  - `test_the_rate_loop_reads_the_stick` on `quad_hover_log(closed_loop=True)`:
    `loop_instrument` gives `manual_control_setpoint.roll` for roll; on the default log it
    gives None.
- [ ] **Step 2:** Run `tests/engine/test_tuning_loops.py -q`. Expected: FAIL (names
  undefined).
- [ ] **Step 3:** Implement the interfaces above.
- [ ] **Step 4:** Run `tests/engine/test_tuning_loops.py` and `tests/engine/test_topic_map*.py`.
  Expected: PASS.
- [ ] **Step 5:** Commit the two source files and the test: "Tuning: stick canonicals, rate
  loop instrument, mode classes".

### Task 3: Share the pooling of `deconvolve` (no behaviour change)

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/tuning/step_response.py`
- Test: `tests/engine/test_tuning_step_response.py`

**Interfaces:**
- `_Pool`, a private accumulator that owns what `deconvolve` sums today: block normal
  equations for the bootstrap, the gate totals (`yty`, `y_sum`, `rows`, `identity_sse`), and
  `windows` and `inputs`. Its constructor is `_Pool(n_resp: int, n_candidates: int)`.
  - `add(self, regressor: np.ndarray, target: np.ndarray, setpoint: np.ndarray, window: Span,
    spread: float) -> None` accumulates the regressor's normal equations into the block, and
    the structural residual's totals from `setpoint` (equal to `regressor` on today's path).
  - `curve(self, loop: Loop, sp_clean, meas_clean, fs) -> StepCurve | str` runs the
    `MIN_WINDOWS`, block, VAF and skill checks and the bootstrap, as today.
  - The structural residual needs the setpoint's own totals: an N × N `setpoint_a`, a
    `setpoint_b` (sum of Xᵀy) and `setpoint_yty`. Today they equal the regressor's.
- `StepCurve` gains, with defaults so every existing constructor call works:
  `path: str = "setpoint"` ("setpoint" today, "stick", or "acro"), `mode: str | None = None`
  (the flight mode the kept windows spend most time in, for the new path), and
  `instrument: float = math.nan`.

- [ ] **Step 1: Write the test** `test_deconvolve_is_unchanged_by_the_shared_pooling`. On the
  roll `StepCurve` of `quad_hover_log()` (the `default_curve` fixture), assert
  `hashlib.sha1(np.concatenate([curve.mean, curve.std, curve.curves.ravel(), [curve.vaf,
  curve.skill]]).tobytes()).hexdigest()` equals a constant. Take the constant from today's
  code, before the refactor.
- [ ] **Step 2:** Run it. Expected: PASS before the refactor (it pins today's values).
- [ ] **Step 3:** Refactor `deconvolve` to use `_Pool`. The VAF residual
  `yty − 2 hᵀb + hᵀ A h` now uses the setpoint totals.
- [ ] **Step 4:** Run `tests/engine/test_tuning_step_response.py` and
  `tests/engine/test_tuning_step.py` (including `reallog`, with `SPECTRA_FLIGHT_TEST_LOGS`
  set). Expected: all PASS, with the pinned values bit-identical.
- [ ] **Step 5:** Commit: "Tuning: share the step deconvolution's pooling (no change)".

### Task 4: Stage one and the path selector

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/tuning/step_response.py`
- Test: `tests/engine/test_tuning_step_response.py`

**Interfaces:**
- Consumes: Task 2's `mode_spans`, `stick_gaps`, `STICK_MODES`, `OPEN_LOOP_MODES`; Task 3's
  `_Pool` and `StepCurve` fields.
- Produces:
  ```python
  def estimate(
      sp: Signal, meas: Signal, stick: Signal | None, spans: list[Span], loop: Loop,
      fs: float, modes: list[Segment], in_air: list[Span] | None = None,
  ) -> StepCurve | str
  ```
  and constants `MIN_INSTRUMENT = 0.2`, `STICK_MIN_INPUT = 0.02`, `STAGE1_S = 0.5`,
  `STAGE1_RIDGE = 1e-6`.

Path selection (spec, "Which windows"):

1. `covered` = spans cut at the setpoint gaps, as in `deconvolve`. `acro = mode_spans(covered,
   modes, OPEN_LOOP_MODES)`. `stick_t` = `mode_spans(covered, modes, STICK_MODES)`, also cut
   at `stick_gaps` when a stick exists, and with `STAGE1_S` taken off each span's start (the
   stick history stage one needs). `other = mode_spans(covered, modes, None)`.
2. New path: lay windows on `acro` and on `stick_t`, and feed `_Pool`.
   - Acro windows: regressor = target's setpoint, as today, judged on the setpoint's std.
   - Stick windows: stage one below. The regressor is x-hat, the target is the measured rate
     minus its window mean, and the setpoint passed for the gate totals is the setpoint minus
     its window mean. A window is kept when std(x-hat) ≥ `loop.min_input`.
   - If the pool reaches `MIN_WINDOWS`, return its curve, with `path` "stick" when any stick
     window is kept (else "acro"), `mode`, and `instrument`.
3. Otherwise, when `other` holds windows, return today's estimate on `other` only: call
   `deconvolve(sp, meas, other, loop, fs, in_air)`, unchanged.
4. Otherwise, refuse, choosing the reason in this order:
   - `no_room(...)` when no window fits at all, as `deconvolve` words it;
   - the missing-setpoint reason, as today;
   - then, when there is stick-mode time:
     - no stick topic: `"the log has no stick input (manual_control_setpoint) to separate
       the rate response from the attitude controller's reaction in {modes}"`;
     - no stick window with std ≥ `STICK_MIN_INPUT`: `"the stick does not move in {modes},
       so the rate response cannot be separated from the attitude controller's reaction;
       fly with stick inputs"`;
     - strength under `MIN_INSTRUMENT`: `"the stick explains {percent(s)} of the rate
       setpoint, under {percent(MIN_INSTRUMENT)}: the response cannot be separated from the
       attitude controller's reaction; fly with sharper stick inputs"`;
     - else `"only {n} windows of {window_s:g} s in {modes} have enough stick input (the
       stick's part of the setpoint moving at least {min_input:g} {unit}); {MIN_WINDOWS}
       are needed"`;
   - else today's input reason.

   `{modes}` lists the stick-mode names flown, in time order, joined by " and " (for example
   "ALTCTL", or "STAB and ALTCTL").

Stage one (per axis, over the stick windows; this is the algorithm the signature leaves open):

- Each window's grid runs from w0 − `STAGE1_S` − 1/fs to w1 at fs. Setpoint and stick are held
  (`pair_on_grid`'s hold rule), and the measured rate is interpolated.
- M = round(`STAGE1_S` × fs). Row k (grid points inside [w0, w1]) holds the stick changes
  s[k] − s[k−1] … s[k−M+1] − s[k−M], then s[k−M] minus its mean over the window's rows. The
  target is x[k] minus its mean over the window's rows.
- Pool the stage-one normal equations over all stick windows: one (M+1) × (M+1) matrix, not
  per block. Solve with a ridge of `STAGE1_RIDGE` times the mean diagonal. x-hat is the
  prediction on each window's rows.
- Strength is 1 − SSE / Σ target² over the rows of the windows whose stick std ≥
  `STICK_MIN_INPUT`. Below `MIN_INSTRUMENT` the stick windows are refused, not dropped.
- Stage one is solved once; the bootstrap resamples stage two only (spec, "The spread").

- [ ] **Step 1: Write the failing tests.** Use `_ctx(log).segments.modes` for the modes and
  `RATE`'s roll signals; `estimate` + `fit_step(curve, fs, "rate", curve.mode)`.
  - `test_todays_estimate_is_biased_in_closed_loop`: `closed_loop=True, rate_disturbance=0.3`.
    `deconvolve` + `fit_step` is either a str containing "first moves the wrong way", or
    misses the generator by more than the tolerances.
  - `test_the_stick_separates_the_closed_loop`: the same log. `estimate` gives
    `curve.path == "stick"` and `curve.mode == "ALTCTL"`. The fit is within the tolerances
    of delay 0.020, `_true_rise_time(0.6)` and 9.48 % overshoot (spec tolerances).
  - `test_acro_is_todays_estimate`: `acro=True`. `curve.path == "acro"`; `mean` and `vaf`
    equal `deconvolve`'s on the same windows within 1e-12.
  - `test_acro_needs_no_stick_topic`: `acro=True` with `manual_control_setpoint` removed from
    `log.topics`, giving the same curve.
  - `test_a_flight_with_no_stick_modes_takes_todays_path`: default log; the curve equals
    `deconvolve(sp, meas, spans, RATE, fs)` exactly, with `path == "setpoint"`.
  - `test_a_short_altctl_takeoff_leaves_todays_path_on_the_rest`: default log, modes relabelled
    ALTCTL 5–14 s and POSCTL after (no stick topic). Today's path runs, and every window
    starts at or after 14 s.
  - `test_a_mixed_flight_uses_only_the_stick_windows`: `closed_loop=True`, modes relabelled
    ALTCTL until 60 s and POSCTL after. Every kept window ends by 60 s.
  - `test_altctl_without_a_stick_topic_is_refused`: `closed_loop=True` with the stick topic
    removed. The str starts "the log has no stick input (manual_control_setpoint)" and ends
    "in ALTCTL".
  - `test_a_still_stick_is_refused`: `closed_loop=True` with the stick topic's fields zeroed.
    The str contains "the stick does not move in ALTCTL".
  - `test_a_weak_stick_is_refused`: `closed_loop=True, rate_disturbance=0.3` with
    `step_response.MIN_INSTRUMENT` monkeypatched to 0.99. The str matches
    `r"the stick explains \d+ % of the rate setpoint, under 99 %"`.
  - `test_a_stick_gap_longer_than_the_hold_cuts_the_window`: remove the stick samples between
    40 and 41.2 s. No kept window overlaps (40.5, 41.2).
  - `test_a_mode_flicker_drops_only_the_windows_it_touches`: `closed_loop=True,
    mode_flicker=True`. No kept window contains 30.0 s, and the path is still "stick".
  - `test_the_dropout_reason_leads_the_stick_reasons`: `closed_loop=True` with the stick topic
    removed and dropouts every 0.1 s over the flight. The str starts with "no in-air span
    between logging dropouts holds".
- [ ] **Step 2:** Run the new tests. Expected: FAIL (`estimate` undefined).
- [ ] **Step 3:** Implement `estimate` and stage one as above. `deconvolve` stays as it is for
  today's path.
- [ ] **Step 4:** Run `tests/engine/test_tuning_step_response.py -m "not reallog"`. Expected:
  PASS. If `test_the_stick_separates_the_closed_loop` misses only on the bootstrap check, go
  to Task 6's sweep before changing anything, and record what it shows.
- [ ] **Step 5:** Commit: "Tuning: separate the rate step through the stick (two-stage least
  squares)".

### Task 5: Analyzer wiring, reading, measures and the steady-gain gate

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/tuning/step.py`,
  `src/spectra_flight/engine/analyzers/tuning/step_response.py` (`fit_step`, `_closed_loop`)
- Test: `tests/engine/test_tuning_step.py`, `tests/engine/test_tuning_step_response.py`

**Interfaces:**
- Consumes: `estimate` (Task 4), `loop_instrument` (Task 2).
- `step.CANONICALS` includes `loop.instrument` names, so `required_topics` loads the stick.
- `step._axis` gains `stick: Signal | None`. It calls `estimate` when `loop.instrument` is set
  and `deconvolve` otherwise, passing `modes`.
- `fit_step` adds `"gain"` to the bootstrap spread keys (std dict: `delay_s`, `rise_time_s`,
  `overshoot`, `zeta`, `wn`, `gain`). When `curve.path == "stick"`, `_closed_loop` returns
  `("even separated through the stick, an oscillation or a pilot reacting to the motion
  masks the response", "fly with sharp stick inputs")`, and the reason reads "the step
  response first moves the wrong way (to -0.43 of its final value): even separated through
  the stick, ...".
- `step.MAX_GAIN_ERROR = 0.25`; `step.UNIT_GAIN_LOOPS = frozenset({"rate"})`;
  `step._gain_off(fit: StepFit) -> str | None`. It returns "the response settles at
  {gain:.2f} of its setpoint, where a rate loop settles at 1: the estimate is biased" when
  `abs(gain − 1) > MAX_GAIN_ERROR + std.get("gain", nan→0)`. It runs before `_too_spread`, on
  both paths.
- Reading: on the new path the window count part reads "({n} windows, separated through the
  stick in {mode}, model explains ...)", or "({n} windows, in ACRO, model explains ...)".
  Today's path is unchanged.
- Measures: `rate.<axis>.step_gain`, `step_gain_std` (via `_STD_NAMES["gain"] =
  "step_gain"`), and `rate.<axis>.step_instrument` when `curve.path == "stick"`.

- [ ] **Step 1: Write the failing tests:**
  - `test_a_closed_loop_flight_reads_through_the_stick`: `_synth(closed_loop=True,
    rate_disturbance=0.3)`, run as a whole analyzer. For roll and pitch the detail matches
    `r"\(\d+ windows, separated through the stick in ALTCTL, model explains \d+ % of what
    the setpoint alone does not\)\.$"`, `step_instrument` is ≥ 0.2, and `step_gain` is
    within 0.1 of 1.
  - `test_a_gain_off_one_is_refused`: monkeypatch `fit_step` to return a fit with gain 1.48,
    std gain 0.05. The finding reads "... not measured: the response settles at 1.48 of its
    setpoint, where a rate loop settles at 1: the estimate is biased.", and the curve is
    still plotted.
  - `test_a_gain_within_its_spread_is_kept`: gain 1.3 with std gain 0.1 gives no refusal.
  - `test_an_acro_flight_reads_in_acro`: `_synth(acro=True)` matches "in ACRO".
  - Update `test_fit_recovers_the_generator_system`'s key set to include `"gain"`, and
    `SPREAD` in `test_tuning_step.py` to include `"step_gain_std"`.
- [ ] **Step 2:** Run them. Expected: FAIL.
- [ ] **Step 3:** Implement the interfaces.
- [ ] **Step 4:** Run `tests/engine/test_tuning_step.py tests/engine/test_tuning_step_response.py
  -m "not reallog"`. Expected: PASS, with every existing synthetic test unchanged.
- [ ] **Step 5:** Commit: "Tuning: read the stick-separated rate step; steady-gain gate".

### Task 6: Known answers, robustness and the spread's calibration

**Files:**
- Test: `tests/engine/test_tuning_step_response.py`
- Modify (only if a test shows the need, with an Amendment):
  `src/spectra_flight/engine/analyzers/tuning/step_response.py`
- Modify: this plan's Amendments

- [ ] **Step 1: Write the tests** (all on `estimate` + `fit_step`):
  - `test_the_stick_recovers_the_generator` parametrised over `(damping, rate_delay_s)` in
    `(0.6, 0.020), (0.4, 0.020), (0.6, 0.012), (0.8, 0.032)` and axes roll, pitch and yaw,
    with `closed_loop=True, rate_disturbance=0.3`. Each must be within the spec tolerances,
    including within two bootstrap spreads.
  - `test_a_pilot_reacting_to_the_motion_does_not_bias_the_estimate`: `pilot_feedback=1.0`,
    roll, same tolerances.
  - `test_the_spread_covers_the_truth_across_seeds`: seeds 1 to 8, roll, `closed_loop=True,
    rate_disturbance=0.3`. For each of delay, rise and overshoot, the truth lies within two
    spreads in at least 7 of 8 seeds.
  - `test_quiet_hover_does_not_dilute_the_instrument`: `closed_loop=True,
    rate_disturbance=0.3, end_in_air=True`, 120 s against 300 s with `stick_end_s=117`. The
    curves' `instrument` values differ by less than 0.1, and both are ≥ 0.2.
- [ ] **Step 2:** Run them.
  - Expected: PASS.
  - If the seed sweep fails, the spread underestimates. Refit stage one per resample on a grid
    decimated to at most 250 Hz, as the spec allows, and rerun.
  - If yaw fails, check the level term first (spec, stage one).
  - Record what was done under Amendments.
- [ ] **Step 3:** Time the suite subset (`tests/engine/test_tuning_step_response.py`). If it
  grows by more than 60 s, cache the logs with `functools.cache` as `_roll` does, and reduce
  the sweep to roll only.
- [ ] **Step 4:** Commit the tests (and any fix): "Tuning: known answers and spread
  calibration for the stick-separated rate step".

### Task 7: Real logs and the record

**Files:**
- Test: `tests/engine/test_tuning_step.py`
- Modify: this plan's Amendments; the multicopter plan's Deferred (the closed-loop item points
  here); `README` only if it lists the tuning measures.

- [ ] **Step 1:** Run `.venv/Scripts/python.exe -m pytest tests/engine/test_tuning_step.py -m
  reallog -q` with `SPECTRA_FLIGHT_TEST_LOGS` set. Note every failing pin.
- [ ] **Step 2:** For `bf15f2d3`, `fe53b4ce` and `0e913883`, print per rate axis: path,
  strength, kept windows, the gates' values (VAF, skill, inverse fraction, gain), and the
  fit with spread or the reason. Record them under Amendments.
- [ ] **Step 3:** Replace `test_fifo_clean_log_rate_steps_move_the_wrong_way_first` and the
  quad parts of `test_vibrating_and_unstable_quad_rate_steps_are_refused`. The new tests are
  `test_fifo_clean_log_rate_steps_through_the_stick`,
  `test_fifo_vibrating_log_rate_steps_through_the_stick` and
  `test_fifo_unstable_log_rate_steps_through_the_stick`. Each pins:
  - the outcome per axis, with values and tolerances as the other reallog pins have
    (published: rise, overshoot, delay, gain and strength with tolerances; refused: the
    reason's start and its number);
  - clean quad yaw refused with "the stick does not move in ALTCTL" (expected; record if not).
- [ ] **Step 4:** Check that every other public-log pin is unchanged. The 48 Hz quad and the
  286 Hz octo are on today's path. The octo FIFO logs keep their dropout reasons. Any pin
  moved by the steady-gain gate gets its new value and an Amendment line.
- [ ] **Step 5:** Run the full suite `.venv/Scripts/python.exe -m pytest -q` and `ruff check`.
  Expected: all pass, with the count above 584. `graphify update .` is skipped: no
  `graphify-out/` (Ruling 4 of the multicopter plan).
- [ ] **Step 6:** Update the multicopter plan's Deferred item 1, "Closed-loop
  identification", to point at this plan, and list what remains: POSCTL, AUTO, and the
  attitude loop in POSCTL.
- [ ] **Step 7:** Commit the tests and docs: "Tuning: stick-separated rate steps on the public
  logs; record".

## Amendments made during execution

These supersede the task text above where they differ.

### Stage two

- Ruling H (Task 4): stage two is solved as **instrumental variables**, not as plain two-stage
  least squares. The stick windows add (X̂ᵀX, X̂ᵀy) to the bootstrap blocks: x-hat's lags are
  the instruments, the actual setpoint's lags the regressors (`_iv_equations`), and the solve is
  (X̂ᵀX) h = X̂ᵀy with a ridge of `REGULARISATION` times the mean |diagonal| (the matrix is not
  symmetric). The bootstrap resamples blocks of X̂ᵀX and X̂ᵀy. Plain 2SLS with x-hat's lags as
  the regressors is consistent only if stage one's residual is orthogonal to every lag of x-hat,
  which a stage one of finite horizon does not give: on the synthetic closed loop with no
  disturbance it put the delay at 20.81 ± 0.26 ms against a true 20 ms (3 spreads off), and a
  longer horizon made it worse (21.94 ms at `STAGE1_S` 1.5 s). The IV solve gave 19.74 ms and
  cut the delay's seed-to-seed sd from 3.1 to 2.4 ms at 100 s. It needs only x-hat to be
  exogenous, which it is, being a function of the stick alone. Still approach A; the anti-goal
  outranked the design's "the regressor rows hold x-hat" detail, as the Wiener to time-domain
  amendment of the multicopter plan did. Acro windows still add XᵀX and Xᵀy (the degenerate case).
- Task 6: **an intercept per window** in the IV equations. `_iv_equations` demeans the
  setpoint's lag columns and the measured rate over the regression rows; `estimate`'s
  whole-window demeaning is no longer relied on. Demeaned over the whole 1.5 s window, y and x
  left a constant per window in the structural error (y lags x, so y's window mean is not the
  gain times x's), and x-hat's lags correlate with it. A held yaw-rate stick makes it large: yaw,
  ζ 0.8, delay 32 ms, no disturbance, gave gain 1.117, delay −9.37 ms (sd 0.06 ms) and rise
  +17.2 %; with the intercept, gain 1.000, delay −0.07 ms, rise +0.1 %. Roll at no disturbance
  moved from −0.55 ms (about 10 spreads) to −0.05 ms. Cost: two column means per window.
  Unchanged: today's path and Acro windows (the sha1 pin passes), the gates' setpoint totals,
  stage one, the bootstrap and every constant.
  `test_a_pool_mixing_setpoint_and_split_windows_judges_the_setpoint` was rewritten: its 1e-12
  equality with `deconvolve` no longer holds by construction (the curves differ by at most
  2.3e-4); it now checks the curve within 1e-3, and VAF and skill against an independent
  recomputation from the pool's own impulse response.
- Task 6, **yaw and the level term**: the level term is needed for instrument strength, not
  against bias. Yaw's strength on the synthetic closed loop is 0.67 even with no disturbance
  (roll and pitch about 0.93), and 0.29 with the level column zeroed, close to the 0.2 gate.
  The limit is the 0.5 s stage-one horizon against the yaw attitude loop's time constant
  (P 2.8 × 0.4 = 1.12, about 0.9 s); `STAGE1_S` 1.5 s did not raise it (0.64). The IV solve does
  not need stage one to be complete, and yaw recovers the truth at no disturbance.
- Ruling G (Task 4): one `_Pool` takes both Acro windows (regressor is the setpoint) and stick
  windows. Every window adds to the setpoint totals (`setpoint_a`, `setpoint_b`,
  `setpoint_yty`); a non-split window adds its own A and b again, so nothing is recomputed. The
  pool becomes `split` on the first stick window, and only then the VAF and skill residual uses
  the totals. A pool with no split window computes the residual from the block sums exactly as
  before (Ruling B), so today's path is bit-identical. Windows enter in time order, so bootstrap
  blocks hold consecutive windows.

### Windows and the path selector

- Ruling E (Task 4): each stick-mode span loses `STAGE1_S` + 1/fs from its start (the history
  stage one needs plus the sample its first change needs), so stage one's history never crosses
  a span edge. Cost: one sample per span. Pinned in Task 6
  (`test_stage_one_history_never_crosses_a_span_edge`).
- Ruling L (Task 5): a window may span a switch between two stick-separated modes (STAB to
  ALTCTL, say). Task 2's `mode_spans` merges adjacent segments of the same class, and the rate
  setpoint law is the same in every stick mode, so the design's "a window that spans a mode
  change" means a change of class.
- Ruling C (Task 4): step 3 passes `mode_spans` of the uncut spans to `deconvolve`, so a flight
  with no Acro, Stabilized or Altitude time calls it with exactly today's spans (bit-identical,
  the missing-setpoint wording kept). `estimate` short-circuits to `deconvolve` on the spans for
  such a flight and for a loop with no instrument.
- Ruling D (Task 4): "other holds windows" means `deconvolve` on `other` returned a curve. When it
  returns a reason and the flight has stick-mode time, step 4's order applies; with no
  stick-mode time its reason is returned unchanged.
- Ruling J (Task 4): an empty `other` falls to step 4's order (no "the longest is 0 s" reason
  from `deconvolve` on nothing); with stick-mode time but no stick candidate window at all (every
  one cut by stick gaps or too short) the reason is "only 0 windows ...", since "the stick does
  not move" would be untrue; the strength percent is clamped at 0, as the VAF reason is; the
  mode-flicker test writes its segments by hand, because `segment_flight` merges the 0.1 s
  AUTO_LOITER blip (`MIN_SEGMENT_S` 0.2 s) and through the analyzer it never reaches `estimate`.
- Ruling M (Task 5): the stick path's two setpoint-worded refusals ("fill one block" and the
  missing-setpoint branch, plus the "only N windows" one inside the pool) say "stick input" and
  "(the stick's part of the setpoint moving at least 0.05 rad/s)" when a stick window was kept
  (`_Pool.stick`). Today's wording is byte-identical. The module docstring no longer holds
  measured numbers; they are here (Ruling H).
- Ruling F (Task 2): `test_topic_map`'s "every canonical resolves" test runs on
  `quad_hover_log(closed_loop=True, ...)`, since the stick canonicals exist only on a log with a
  stick topic. That test no longer covers the default log's resolution.

### Known answers and the spread

- Ruling I (Task 4): the closed-loop known-answer tests fly **300 s** with `end_in_air`
  (about 2.7 times the doublets of the 120 s flight); the tolerances are the spec's. At 100 s
  the IV delay's sd across seeds was 2.4 ms, so seeds missed the 2 ms tolerance on variance
  alone: the flight has about 10 roll doublets in 100 s against a 0.3 rad/s, 1 Hz disturbance.
- Ruling K (Task 4), **a departure from the design's test wording**: each known-answer case
  asserts the absolute tolerances only (delay 2 ms, rise 10 %, overshoot 5 points). The spec's
  "each also within two spreads" is asserted statistically by the seed sweep: the truth within
  two spreads in at least 7 of 8 seeds per quantity. A deterministic per-seed two-spread check on
  three quantities fails about 14 % of cases by construction even with a calibrated spread,
  which would push toward inflating spreads or picking seeds. Cost: one seed's 2 to 3 sigma miss
  goes unflagged; a systematic miscalibration is still caught.
- Task 6, **known answers** (seed 1, 300 s, disturbance 0.3 rad/s): all 12 cases, (ζ, delay)
  in (0.6, 20 ms), (0.4, 20 ms), (0.6, 12 ms), (0.8, 32 ms) on roll, pitch and yaw, are within
  the tolerances. Delay errors +0.03 to +0.89 ms (spread 0.73 to 1.56 ms), rise −4.5 to +4.8 %,
  overshoot −1.91 to +0.94 points, gain 0.980 to 1.030, instrument 0.93 (roll, pitch) and 0.66
  (yaw), 224 windows (roll, pitch) and 374 to 382 (yaw). Within two spreads: 34 of 36 checks
  (the misses are pitch rise at ζ 0.4 and 0.6/12 ms; pitch is 8/8 on rise in the sweep). Pilot
  feedback 1.0 on roll: delay 20.99 ± 0.55 ms (+0.99), rise 46.16 ± 0.64 ms (−0.4 %), overshoot
  8.39 ± 0.83 % (−1.09 points), gain 1.011, 774 windows. Quiet hover: 120 s and 300 s with
  `stick_end_s` 117 both give instrument 0.936 from 84 windows. The tests also require the
  fitted gain within 0.1 of 1 (the generator's gain, not a gate).
- Task 6, **the seed sweep** (spec, "The spread"), seeds 1 to 8, roll, 300 s: the truth is within
  two spreads in 8/8 seeds on delay, rise and overshoot. RMS of error over spread: delay 0.67,
  rise 0.95, overshoot 1.12 (calibrated is about 1). A probe on the other axes: pitch 7/8/8
  (RMS z 1.17 / 0.72 / 0.87), yaw 7/8/7 (1.12 / 0.81 / 1.17). Holding stage one fixed in the
  bootstrap does not make the spread too small, so the refit per resample at a decimated grid
  was not needed and not added. Roll's rise is long on 7 of 8 seeds (mean +0.72 ms, +1.6 %),
  well inside its spread.
- Ruling O (Task 6): the delay error's sd across seeds is 0.78 ms on roll, 1.34 ms on pitch and
  1.89 ms on yaw at 300 s, so some seeds exceed the 2 ms tolerance on pitch (+2.04, +2.26 ms)
  and yaw (+2.16, +2.67, +2.03, −2.75 ms; yaw seed 3 also misses overshoot by 5.05 points). This
  is accepted: the sweep shows the spread is calibrated, so a published delay carries an honest
  ±. The 2 ms is the synthetic test's tolerance on seed 1, not a promise per flight. The per-case
  pitch and yaw tests can turn red on a change of the generator's random stream without any
  estimator change.

### Constants

- None moved. `MIN_INSTRUMENT` 0.2, `STICK_MIN_INPUT` 0.02, `MAX_GAIN_ERROR` 0.25,
  `STICK_HOLD_S` 0.5 s, `STAGE1_S` 0.5 s and `STAGE1_RIDGE` 1e-6 stay at their starting points.
  The strengths on the public logs' axes with enough windows are 0.61 to 0.90; synthetic gains
  are 0.98 to 1.05, real ones 0.83 and 1.21 (below). The gate is `MAX_GAIN_ERROR` alone
  (Ruling Q). On the clean quad, `STAGE1_S` 0.25 s and
  1.0 s give roll rise 90 and 95 ms, delay 12.1 and 11.8 ms, gain 1.22 and 1.29; pitch rise
  116 and 92 ms, delay 18.8 and 20.6 ms, gain 0.89 and 0.75, all within their spreads of the
  0.5 s values.

### Real logs (Task 7)

Per rate axis, from `estimate` and `fit_step` on the analyzer's spans. "Stage one" is the
stick windows seen by stage one and how many of them have a moving stick (std at least 0.02 of
full stick); "kept" are the windows whose x-hat moves at least 0.05 rad/s. Inverse is the
curve's lowest value before it reaches 10 % of its final value, over that final value (gate
−0.2).

| Log, axis | Stage one (moving) | Strength | Kept | VAF | Skill | Inverse | Gain | Outcome |
|---|---|---|---|---|---|---|---|---|
| `bf15f2d3` roll | 101 (35) | 0.81 | 39 | 0.83 | 0.72 | +0.03 | 1.21 ± 0.12 | rise 85 ± 11 ms, overshoot 1 ± 3 %, delay 12 ± 4 ms |
| `bf15f2d3` pitch | 101 (67) | 0.70 | 83 | 0.66 | 0.71 | −0.13 | 0.83 ± 0.13 | rise 121 ± 19 ms, overshoot 0 ± 1 %, delay 17 ± 12 ms |
| `bf15f2d3` yaw | 101 (4) | 0.38 | 0 | | | | | "only 0 windows of 1.5 s in ALTCTL have enough stick input" |
| `fe53b4ce` roll | 40 (10) | 0.87 | 11 | 0.81 | 0.79 | +0.08 | | "does not fit a second-order loop (residual 11 % ...)" |
| `fe53b4ce` pitch | 40 (32) | 0.86 | 33 | 0.75 | 0.75 | −0.63 | | "first moves the wrong way (to −0.63 ...): even separated through the stick ..." |
| `fe53b4ce` yaw | 40 (2) | 0.55 | 2 | | | | | "only 2 windows ... have enough stick input" |
| `0e913883` roll | 37 (11) | 0.61 | 18 | 0.00 | | | | "the model explains 0 %, under 50 %" |
| `0e913883` pitch | 37 (14) | 0.90 | 15 | 0.18 | | | | "the model explains 18 %, under 50 %" |
| `0e913883` yaw | 37 (6) | 0.31 | 2 | | | | | "only 2 windows ... have enough stick input" |

- The new path gives the first rate step numbers from Altitude flight on the public logs:
  `bf15f2d3` roll and pitch. Before this plan both were refused as moving the wrong way first
  (−1.09 and −1.82). The tests `test_fifo_clean_log_rate_steps_through_the_stick`,
  `test_fifo_vibrating_log_rate_steps_through_the_stick` and
  `test_fifo_unstable_log_rate_steps_through_the_stick` replace
  `test_fifo_clean_log_rate_steps_move_the_wrong_way_first` and
  `test_vibrating_and_unstable_quad_rate_steps_are_refused`. They pin rise (10 %), overshoot
  (3 points), delay (3 ms), gain (0.05) and strength (0.05) on the published axes, and the
  reason and its number on the refused ones.
- `bf15f2d3` yaw is refused, as the design expects, but **not** with "the stick does not move
  in ALTCTL" (brief, Step 3): the yaw stick moves (std 0.008 over the flight) at least 0.02 in 4
  of the 101 windows, so the reason is the window count: x-hat never reaches 0.05 rad/s.
- `fe53b4ce` roll is not published, as the design expected: its separated curve has no wrong-way
  move and settles at 1.09, but a second-order loop fits it only to 11 % of its range, over the
  10 % limit, from 11 windows. Pitch (the 18 Hz vibration) still dips first, and yaw has 2
  windows, as expected.
- `0e913883` (the unstable quad, oscillating near 40 Hz) is refused on every axis: roll and pitch
  by the VAF gate, yaw by the window count. Before, roll did not fit, pitch moved the wrong way
  (−2.89) and yaw was VAF-refused at 33 %.
- Every other public-log pin is unchanged: the 286 Hz octo and the 48 Hz quad stay on today's
  path with today's reasons (the 48 Hz quad's yaw is still withheld by the spread rule, so the
  steady-gain gate, which runs first, passed it on its 0.4 spread), and both octo FIFO logs
  keep their dropout reason. The steady-gain gate moved no pin (but see Ruling Q).
- Judgement of `bf15f2d3`'s numbers (P 0.15, D 0.003, `IMU_GYRO_CUTOFF` 20 Hz,
  `IMU_DGYRO_CUTOFF` 15 Hz). Roll's 12 ± 4 ms delay is consistent with the group delay of
  PX4's second-order 20 Hz gyro low-pass on the measured rate (about 11 ms), plus a sample;
  it holds at 11.8 to 12.1 ms over stage-one horizons of 0.25 to 1.0 s. A rise of 85 ms (ζ
  0.82, ωn 30 rad/s) is plausible for default-sized gains behind 20 and 15 Hz filters. Pitch's
  121 ± 19 ms and 17 ± 12 ms come from a noisier curve (spread 0.05 to 0.18 per lag sample) with
  a plateau near 0.1 between 30 and 50 ms; the wide delay spread says so honestly. The concern
  is the **steady gain**: a rate loop settles at its setpoint, and the curves settle at 1.21
  (roll) and 0.83 (pitch), against 0.98 to 1.05 on every synthetic case. Roll is 1.8 sigma from
  1 (1.214 ± 0.117) and pitch 1.4 sigma (0.828 ± 0.126): chi-squared is about 5.2 on 2 degrees of
  freedom, p about 0.07, so neither is distinguishable from 1 at 2 sigma. A gain-1 model does
  not fit roll (residual 13 %), so the fitted shape is self-consistent. The checks on the same
  data do not separate bias from variance: the offset holds over stage-one horizons of 0.25 to
  1.0 s and x-hat thresholds of 0.1 and 0.15 rad/s (roll 1.26 and 1.34), and the final review's
  cross-fitted stage one (5 time folds) gives roll 1.24 and pitch 0.83 (strength 0.81 to 0.79 and
  0.70 to 0.69). A rate loop may settle below 1 within 0.5 s when the I term is slow against
  rotor damping (PX4's I/P ratio gives a time constant of about 0.75 s), which could read as
  pitch's 0.83; roll above 1 has no such reading. It stays an open item (Deferred). A pure scale
  error leaves rise, overshoot and delay unchanged; a slow component would not, so these two
  readings may carry a bias their spreads do not show.
- Runtime on `bf15f2d3` (668 Hz, 59 s in the air, 101 stick candidate windows): `estimate` takes
  0.96 s on roll and 1.04 s on pitch, of which stage one is 0.21 s; `fit_step` 0.1 s. Today's
  `deconvolve` on the same spans takes 0.76 to 0.80 s. Stage one is about a quarter of stage
  two, not three times it as estimated in Task 4's review; the multicopter plan's high-rate
  scaling item (the n_resp² bootstrap blocks) is still the cost that grows.

### Final review

- Ruling Q: the steady-gain gate is `abs(gain - 1) > MAX_GAIN_ERROR` (0.25), without the
  bootstrap spread. A spread that is wide only because the data are few widened the gate, so the
  noisier the fit the more bias it let through. bf15 roll (0.214 off, sigma 0.117) and pitch
  (0.172 off, sigma 0.126) pass as before, and the synthetic gains (0.98 to 1.05, sigma at most
  0.03) pass. No outcome changes on the pinned axes: published stays published, refused stays
  refused. The one reason that moved: the 48 Hz quad's yaw (gain 0.60) was refused by the spread
  rule because the gain gate passed it on its spread; it is now refused by the gain gate, the
  gate that runs first (0.40 off 1), so it is refused as before with the new reason. The refusal
  now reads "the response settles at 0.60 of its setpoint within 0.5 s, where a rate loop
  settles at 1: the estimate is biased or the loop has not settled".
- Ruling R: the rate-loop reading (loops in `UNIT_GAIN_LOOPS`, on both paths) shows the steady
  gain with its spread after the delay: "..., delay 12 ± 4 ms, settles at 1.21 ± 0.12 of its
  setpoint (39 windows, separated through the stick in ALTCTL, model explains ...)", with two
  decimals, and without the ± when the spread is unknown. Other loops' readings are unchanged.
  The bf15 roll and pitch pins carry the gain and its spread (1.21 ± 0.12, 0.83 ± 0.13).
- Ruling A (Task 1): the synthetic flight's `mode_flicker` AUTO_LOITER blip is applied on top of
  whatever nav state `closed_loop` or `acro` set, the knob's documented meaning. Cost if wrong:
  one Task 4 test reshaped.
- Ruling N (Task 6): Task 6 also adds the two pin tests Task 4 parked: the stage-one history
  edge (Ruling E) and the `_stage1_rows` lag layout on a known stick.
- `_Pool`'s docstring now says that the gates judge the structural model without the per-window
  intercept the IV solve allows for. That is conservative: VAF and skill can only fall.
- **The spread on short flights is too tight** (final review, issue 1). Shipped code, roll. Each
  cell is the RMS of error over spread (about 1 for a calibrated spread) with the number of
  seeds whose truth fell within two spreads:

  | Flight | Delay | Rise | Overshoot |
  |---|---|---|---|
  | 70 s, 250 Hz, seeds 1 to 8 | 1.54 (6/8) | 1.83 (5/8) | 1.82 (6/8) |
  | 70 s, 250 Hz, seeds 9 to 16 | 1.02 (8/8) | 0.93 (8/8) | 1.73 (7/8) |
  | 70 s, 250 Hz, 16 seeds pooled | 1.31 (14/16) | 1.45 (13/16) | 1.78 (13/16) |
  | 70 s, 500 Hz, seeds 1 to 8 | 1.74 (6/8) | 1.17 (8/8) | 1.14 (7/8) |
  | 300 s, 500 Hz, seeds 1 to 8 | 1.48 (7/8) | 1.03 (7/8) | 1.40 (7/8) |

  A 70 s flight keeps about 42 windows, about 10 blocks. Pooled coverage is 81 to 88 %, against
  about 95 % for a calibrated spread. Refitting stage one in each bootstrap resample (probe 6,
  seeds 1 to 8, 70 s, 250 Hz) brings overshoot to 0.95 (8/8) and rise to 1.47, and leaves delay
  at 1.53. A `_MIN_BLOCK` of 8 made it worse (too few blocks). `bf15f2d3` roll is published from
  39 windows (about 10 blocks) at 668 Hz. The 300 s sweep of Ruling K and Task 6 is calibrated
  at 250 Hz; the short and the fast cases were not in it. Deferred item 1.

## Deferred

Found in review or on the real logs and left for later, roughly by value:

- **bf15's published spreads may be 1.3 to 1.8 times too tight** (short flight, about 10
  blocks; Amendments, "Final review"). Daniel decides (Ruling S) which remedy to take: refit
  stage one per resample (cost at 668 Hz: x-hat and the IV equations per kept window per
  resample; or decimate the stick path, which changes the fs-based gates); add a 70 s case and a
  500 Hz case to the seed sweep; and a minimum block count for the stick path, below which the
  spread is not published.
- The steady gain off 1 on `bf15f2d3` (roll 1.21 ± 0.12, pitch 0.83 ± 0.13, above) is not
  settled as bias or variance (1.8 and 1.4 sigma; p about 0.07 together). Find the path the
  instrument does not exclude (pilot corrections, the tilt to velocity to rotor-drag moment path,
  roll-pitch coupling) and whether a rate loop with a slow I term settles below 1 within 0.5 s
  (pitch, not roll). A flight with deliberate sharp doublets on these vehicles would tell the
  pilot-correction case apart. The gate is 0.25 without the spread and the reading now shows
  the gain.
- Overshoot is clipped at 0, so its bootstrap std understates the upper tail: `bf15f2d3` pitch
  has 15 of 30 resamples at exactly 0, with a maximum of 4.7 % (a multi-start refit gives the
  same). Read it one-sided or by percentile. The overdamped fit reads "overshoot 0 ± 1 %" with
  ζ 0.89 ± 0.30, from a curve that swings by up to 0.25 after its rise: the ± looks tighter than
  the curve.
- Instrument strength is in-sample, with 335 parameters at 668 Hz. Cross-fitted on `fe53b4ce`
  roll (10 windows with stick motion) it is −2.0 at 5 folds, −2.1 at 3 folds and 0.83 at 10
  folds; on `bf15f2d3` it is unchanged (0.81 to 0.79, 0.70 to 0.69). Cross-fit it, or space the
  stage-one lags at the stick's rate.
- The weak-stick reason lacks the axis.
- The synthetic sweep runs only at 250 Hz with a regular 50 Hz stick.
- The `fe53b4ce` roll pin ("residual 11 %") sits 1 point above the 10 % limit, so it is fragile
  to numerical drift.
- Pilot feedback 1.0 with a 0.2 Hz disturbance corner gives gain 0.965 to 0.98, inside the
  tolerances.
- Position mode and missions (POSCTL, AUTO) still run today's least squares on the setpoint,
  which is biased there; the attitude loop in POSCTL has the same problem (its setpoint comes
  from the velocity controller). The design keeps the instrument a property of the loop, so
  these can follow. The 286 Hz octo's spike curves through the stick in POSCTL were implausible
  (gains 1.3 to 1.5), so the stick alone is not the instrument there.
- The gates judge the structural model without the per-window intercept that the IV solve
  uses: conservative (the residual can only be larger), and now said in `_Pool`'s docstring. The
  pool-mixing test's 1e-3 curve check cannot see the intercept, and no unit test pins it.
- Acro windows and today's path keep the per-window constant in the structural error that the
  intercept removed from the stick path (no mean removal at all on those rows). Its size on a
  held Acro rate command is not measured.
- Untested branches: stick-mode names other than ALTCTL in `{modes}` ("STAB and ALTCTL"); the
  stick path's "fill one block" and missing-setpoint wording; that the gain gate skips non-rate
  loops through `_axis` and runs before `_too_spread`; Acro and stick windows in one flight
  through `estimate` (the VAF denominator then mixes demeaned and undemeaned rows); `stick_gaps`
  edge cases.
- Synthetic generator: the `pilot_feedback` path has no rate = G(rate setpoint) consistency test
  (checked by hand in review: residual std 0.19 to 0.20 with d = 0.2); `pilot_feedback` 1.0 is
  marginally stable (0.26 rad phase margin); the pilot lag rounds to 62 samples (0.248 s); the
  stick is not clipped under pilot feedback.
- Yaw's instrument strength is capped near 0.67 by the 0.5 s stage-one horizon against the yaw
  attitude loop's 0.9 s time constant; on the public logs yaw has too few stick windows anyway.
- `_Pool.missing` is a mutable attribute set from outside; split detection relies on the
  identity of the regressor array; the sha1 pin of Task 3 differed across platforms and even BLAS thread
  counts (2e-14), so it now compares stored values to a tolerance;
  `mode_spans` fuses touching input spans (harmless, `split_spans` never yields them); the
  seed-1 roll fit is computed twice in the tests; the quiet-hover test uses `MIN_INSTRUMENT`
  rather than a literal 0.2.
