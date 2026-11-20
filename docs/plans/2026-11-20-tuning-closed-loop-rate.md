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

(none yet)

## Deferred

(none yet)
