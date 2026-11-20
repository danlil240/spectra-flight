# Closed-loop rate step response: design

2026-11-20. Follows the multicopter tuning milestone
([design](2026-11-20-tuning-multicopter.md), [plan and Amendments](../plans/2026-11-20-tuning-multicopter.md)),
which is merged (commit 20dc31e). Its Deferred list opens with this item.

## Intent

Give the rate loop's step response, with delay, rise time and overshoot, from ordinary
Stabilized and Altitude flights, not only from Acro. Today the estimator regresses the measured
body rate on the rate setpoint. Outside Acro the attitude controller computes that setpoint from
the measured attitude, so a disturbance on the rate reaches the setpoint through the attitude.
The regression then also learns that reverse path, and the curve first moves the wrong way. The
inverse-response gate refuses those curves with the closed-loop reason. On the seven public
logs no rate axis gets numbers: the only one that fitted, the 48 Hz quad's yaw, is withheld by
the spread rule.

The user is Daniel, a GNC engineer, on his own vehicles. Like the rest of the tuning work, this
gives measurements and no gain suggestions.

## Goals, non-goals, anti-goals

Goals

- Rate step responses on roll, pitch and yaw from flights in Stabilized (`MANUAL`, `STAB`) and
  Altitude (`ALTCTL`) whenever the pilot moved the stick on that axis.
- The same finding, plot, measures and spread as today. The detail says the curve was separated
  through the stick input.
- A synthetic flight whose rate setpoint comes from a closed attitude loop with a disturbance.
  On it, today's estimator is shown to be biased, and the new one recovers the generator's
  delay, rise time and overshoot.
- Regression values on `bf15f2d3` (clean quad, ALTCTL) and `fe53b4ce` (vibrating quad, ALTCTL).

Non-goals

- The attitude, velocity and position loops. The design keeps the instrument a property of the
  loop, so they can follow later; the attitude loop in POSCTL has the same problem.
- Rate steps from Position mode, missions and offboard flight (see "Which windows").
- Gain suggestions, and comparison with Flight Review.

Anti-goals

- A number that looks precise and is not. Every existing gate stays (input, VAF, skill, inverse
  response, fit residual, too slow, spread). Two are added: instrument strength, and steady gain
  for the rate loop. A curve the stick cannot separate is refused with its reason, never
  published with a caveat.
- Falling back silently to the biased estimator in a mode where it is known to be biased.

## Constraints

- PX4 1.14 and later. The stick is `manual_control_setpoint.roll`, `.pitch` and `.yaw`, in
  -1 to 1, on every public log.
- PX4 publishes the stick when it changes, plus a heartbeat about every 200 ms while it is still.
  The clean quad: median period 22 ms, half the samples unchanged, gaps up to 0.4 s; the
  vibrating quad: median 62 ms. The stick is a held signal, and the loops' silence rule (gaps
  over five median periods are "missing") must not apply to it.
- Rates on the two target logs: rate setpoint 222 Hz, body rate 668 Hz, attitude setpoint
  111 Hz, stick 16 to 45 Hz. Both are flown entirely in ALTCTL (`nav_state` 1), with
  `MC_ROLL_P` = `MC_PITCH_P` = 6.5.
- The 286 Hz octo (`34d336ff`) is flown in POSCTL with stick input. The 48 Hz quad's stick
  never moves (standard deviation 0). The two octo FIFO logs have no window between dropouts.
- The test suite takes about 5 minutes. A bootstrap that refits stage one per resample would
  redo the per-window normal equations 30 times: too slow at 668 Hz (see "The spread").

## Approaches

Spike evidence (throwaway scripts and full numbers in the session notes,
`closed-loop-rate-step-findings.md`):

- **Toy closed loop.** Rate loop wn 40 rad/s, zeta 0.6, delay 20 ms (true overshoot 9 %), inside
  an attitude P loop (6.5) with a pilot attitude setpoint and a 0.8 Hz AR(1) rate disturbance:

  | Disturbance std | Today's least squares | Same, top 25 % stick windows only | Two-stage, stick as instrument |
  |---|---|---|---|
  | 0.1 rad/s | gain 0.96, dip -0.04, overshoot 11 % | 0.98, -0.01 | 1.00, 0.00, 10 % |
  | 0.3 rad/s | 0.72, -0.39, 17 % | 0.89, -0.11 | 0.99, +0.01, 10 % |
  | 0.6 rad/s | 0.47, -1.76, 20 % | 0.70, -0.49 | 0.99, +0.01, 10 % |

  A pilot who also reacts to the attitude (gain 1, 0.25 s delay) did not bias the two-stage
  estimate (gain 1.00, overshoot 8 %).
- **Clean quad, ALTCTL.** Roll: today dips to -0.93, two-stage has no dip and reaches 90 % at
  about 125 ms. Pitch: -1.76 against -0.04, about 170 ms. Yaw: the yaw stick never moves, so
  there is nothing to separate, which is correct.
- **Vibrating quad.** Roll: two-stage clean, 90 % at about 100 ms. Pitch (the 18 Hz vibration)
  and yaw: noisy, for the gates to refuse.
- **286 Hz octo, POSCTL.** Two-stage gives gains 1.3 to 1.5 and 90 % at 380 to 400 ms, slower
  than that octo's own attitude loop (rise 260 to 285 ms). Implausible.

Considered:

- **A. Two-stage least squares (instrumental variables), stick as the instrument.** Chosen by
  Daniel. Stage one finds the part of the rate setpoint the stick explains; stage two is today's
  deconvolution with that part as the input. It needs no model of PX4's attitude controller,
  works on every axis, and is unbiased as long as the stick is not driven by the disturbance.
  Its cost is more variance, so more results withheld on quiet flights.
- A with the attitude setpoint as the instrument: same results on roll and pitch in ALTCTL. It
  is useless on yaw, where PX4 regenerates the heading setpoint from the measured heading, and
  in POSCTL, where the position controller produces it. Dropped.
- **B. Indirect identification through the attitude loop with `MC_ROLL_P`.** Needs PX4's
  nonlinear attitude law (quaternion error, yaw weight, rate limits), and backing the rate loop
  out of the attitude loop amplifies error at low frequency, where the attitude loop tracks
  almost perfectly. The curve would come from a model, not be measured. Dropped.
- **C. Least squares on stick-dominated windows only.** Shrinks the bias but leaves it (table)
  and discards most data. Its idea survives as the instrument-strength gate.
- **D. Direct identification with a high-order noise model (ARX).** Consistent in closed loop in
  theory, but it hinges on the noise model's order, and the step curve becomes a rational
  model's with another order to choose. Dropped.

## The design

### Which windows, and which estimator

Each candidate window, laid as today, is classed by the flight mode it lies in. A window that
spans a mode change belongs to no class and is not used.

- **Open loop:** `ACRO`. The rate setpoint is the pilot's command, so it is its own instrument:
  the window enters stage two with the setpoint itself (today's estimate).
- **Stick-separated:** `MANUAL`, `STAB`, `ALTCTL`. The window enters stage two with the stick's
  part of the setpoint (below). These windows need the stick topic.
- **Other:** every other mode (POSCTL, POSITION_SLOW, ORBIT, AUTO_*, OFFBOARD, unknown). In
  POSCTL the stick commands velocity through two more loops, and the pilot closes a position
  loop by eye; the spike's curves there were implausible.

Per loop axis:

1. When the open-loop and stick-separated windows give at least `MIN_WINDOWS` windows with
   enough input (below), the step response uses those windows only: the **new path**.
2. Otherwise today's path runs unchanged, with today's gates and reasons, but only on the
   windows in the other modes. Stabilized and Altitude windows never enter today's estimate,
   which is biased there. This keeps today's behaviour for POSCTL and AUTO flights, including
   one with a short Altitude takeoff (my call, from the builder check), and for the existing
   synthetic flight (POSCTL and AUTO_MISSION, rate setpoint exogenous, no stick topic). The
   bias of today's path in those modes stays a deferred item.
3. When neither path has enough windows, the step is refused. If the flight has Stabilized or
   Altitude time, the new path's reason leads: no stick topic, the stick explains too little,
   or too few windows with stick input. Existing reasons that come first stay first: no window
   between dropouts, setpoint missing.

Mixed flights follow the same rule: if the Acro, Stabilized and Altitude windows are enough,
the other windows are dropped, not pooled.

### Stage one: the stick's part of the rate setpoint

- The stick for the loop's axis is put on the same uniform grid as the setpoint and the
  measurement, held between its samples. A gap longer than `STICK_HOLD_S` (proposed 0.5 s,
  above the 200 ms heartbeat) is missing, and windows over it are cut as for the setpoint.
- The regressors are the stick's **sample-to-sample changes** at lags 0 to `M` - 1, over a
  stage-one horizon `STAGE1_S` (proposed 0.5 s), **plus one level term**: the stick at lag
  `M` - 1, demeaned per window. Together these span a filter on the stick's level, but without
  near-collinear columns. The spike's plain level regression broke down numerically (trim
  offset, collinear columns, no demeaning), while the changes alone worked on roll and pitch.
  The level term is needed wherever a held stick gives a steady rate setpoint: yaw in
  Stabilized and Altitude (the stick commands a yaw rate) and any stick held longer than the
  horizon. Without it, the unexplained stick-driven part would bias stage two (my call, from
  the builder check). Yaw must pass the same synthetic tests as roll and pitch.
- Rows come from every stick-separated window that is otherwise usable, whether or not the
  stick moves in it. A row with no stick motion adds nothing. Each window's rate-setpoint mean
  is removed from the target, so a trim offset does not count against the stick. One coefficient
  vector per axis comes from the pooled normal equations, with a small ridge.
- Within each stick-separated window, the stick's part of the setpoint is the regression's
  prediction, x-hat.
- **Instrument strength** = 1 - SSE(stage one) / (sum of the setpoint's per-window-demeaned
  squares), over the rows of the windows where the stick itself moves (standard deviation at
  least `STICK_MIN_INPUT`, proposed 0.02 of full stick). Quiet hover rows would dilute the score
  with flight length while adding nothing to what the stick separates (my call, from the
  builder check). Below `MIN_INSTRUMENT` (proposed 0.2; the clean quad measured
  0.36 to 0.5) the stick-separated windows are refused: "the stick explains N % of the roll
  rate setpoint, under 20 %: the response cannot be separated from the attitude controller's
  reaction; fly with sharper stick inputs". Measure `rate.<axis>.step_instrument`.

### Stage two

- **Input gate.** A stick-separated window is kept when x-hat moves at least `loop.min_input`
  (standard deviation), not the raw setpoint: the excitation that counts is what the stick put
  in. An open-loop window is judged on its setpoint, as today.
- The impulse response comes from today's covariance-method normal equations, block sums, ridge
  and cumulative sum. The regressor rows hold x-hat (stick-separated) or the setpoint (open
  loop), and the target is the measured rate.
- **VAF and skill** keep today's definitions and thresholds, but are computed from the
  structural residual, measured minus the actual setpoint convolved with h, not x-hat. So
  each window also accumulates the setpoint's own normal-equation totals (one N x N total, not
  per block). Instrumental variables do not minimise that residual, so VAF can only be at
  or below least squares'. The gates stay as strict, and the plan records any axis this alone
  refuses.
- **Inverse response** stays as is. A stick-separated curve that still dips gets a neutral
  reason: "even separated through the stick, the step response first moves the wrong way
  (...): an oscillation or a pilot reacting to the motion masks the response".
- **Fit, residual, too slow and spread** stay as is.
- **Steady gain (new, rate loop only, both paths).** The rate loop's plant integrates torque to
  rate, so its step response settles at 1. A fitted gain off 1 by more than `MAX_GAIN_ERROR`
  (proposed 0.25) plus its bootstrap spread is refused: "the response settles at 1.48 of its
  setpoint, where a rate loop settles at 1: the estimate is biased". The gain and its spread
  become measures (`rate.<axis>.step_gain`, `_std`). On today's path this changes no published
  public-log result (none is published).

### The spread

The block bootstrap stays: blocks of consecutive kept windows, 30 resamples, refits of the
model to each resample. Stage one is held at its all-windows estimate and not refitted per
resample. Refitting it would redo every window's normal equations per resample, too slow at
668 Hz. Stage one has few parameters against thousands of rows, so its error is small next to
stage two's. That claim is checked, not assumed: across seeds of the synthetic closed-loop
flight, the truth must fall within two bootstrap spreads in at least 80 % of seeds for delay,
rise and overshoot. If it does not, the plan widens the spread (refitting stage one per
resample at a reduced grid rate, say) before anything is published.

### Findings, measures and plot

- Same finding id, plot and measures as today. The reading adds the path after the window
  count: "(46 windows, separated through the stick in ALTCTL, model explains ...)", or "in
  Acro". Today's path keeps today's wording.
- New measures: `rate.<axis>.step_instrument` (stick-separated only), `step_gain`,
  `step_gain_std`.
- New refusal reasons, each a finding with value None, as in Ruling 3: no stick topic while
  flown in Stabilized or Altitude; stick too weak; too few windows with stick input (naming the
  modes); inverse response through the stick; gain off 1.

### Engine layout

- `topic_map`: canonicals `stick.roll`, `stick.pitch`, `stick.yaw` from
  `manual_control_setpoint`.
- `Loop` gets `instrument` (the stick canonicals per axis, or None) and the mode classes. Only
  the rate loop sets it.
- `step_response.py`: stage one and the two-path window assembly. `deconvolve` keeps its
  signature for today's path. A new entry point takes the instrument and the mode segments.
  The functions stay pure.
- `step.py`: chooses the path per axis, words the reading and the reasons, and adds the gain
  gate.

### Synthetic flights (`tests/synth.py`)

New knobs, all off by default so every existing test is unchanged:

- `closed_loop` (bool): the flight is in ALTCTL from takeoff (no mission switch). A stick topic,
  `manual_control_setpoint`, is published at about 50 Hz, with stick holds and doublets on one
  axis at a time. The attitude setpoint is the stick times a tilt scale (yaw: the stick
  integrated as a yaw rate). The rate setpoint is `MC_<AXIS>_P` times (attitude setpoint -
  measured attitude), with those parameters in the log. The measured rate is the rate setpoint
  through today's second-order-plus-delay response, plus the disturbance, plus noise. It stays
  vectorised: the loop is linear, so the closed-loop maps from stick and disturbance to the
  rate setpoint and rate are formed as discrete transfer functions and applied with `lfilter`.
- `rate_disturbance` (rad/s std): a low-passed random rate disturbance (corner about 1 Hz).
- `pilot_feedback` (gain): the stick also corrects the attitude seen 0.25 s ago, the
  pilot-in-the-loop case.
- `acro` (bool): the flight is in ACRO with the stick topic, and the rate setpoint is the stick
  times a rate scale (open loop): the open-loop path's test.

### Tests

Synthetic, known answers (from the generator's wn, zeta and delay):

- `closed_loop`, `rate_disturbance` 0.3: today's estimator (called directly) is refused by the
  inverse-response gate or misses the truth by more than its spread. The new path publishes
  delay within 2 ms, rise within 10 %, overshoot within 5 points, each also within two spreads.
  Run for at least two damping ratios and two delays.
- The seed sweep of "The spread".
- `pilot_feedback` 1: still within those tolerances.
- No stick topic, flat stick, and a stick too weak against the disturbance give their reasons.
- `acro`: open-loop path, numbers as today's on the same response.
- A mixed flight (half ALTCTL, half POSCTL) uses only the ALTCTL windows. A short ALTCTL
  takeoff then POSCTL runs today's path on the POSCTL windows only.
- Yaw in `closed_loop` (held yaw-rate stick) meets the same tolerances as roll and pitch.
- A long flight with the same stick input plus quiet hover keeps its instrument strength.
- A gain-off-1 curve is refused by the gain gate (unit test on `fit_step`'s caller).

Real logs (`reallog`):

- `bf15f2d3`: roll and pitch go through the stick-separated path. The plan records the outcome
  (fitted numbers, or the gate that refuses, with values). Yaw is refused for too little stick
  input.
- `fe53b4ce`: roll as above; pitch (18 Hz vibration) and yaw are expected refused, and their
  reasons are recorded.
- The pins on every other public log move only where the steady-gain gate or the stick topic
  changes them, each recorded in the plan's Amendments. The 286 Hz octo (POSCTL) and the 48 Hz
  quad stay on today's path. The unstable quad (`0e913883`, ALTCTL, stick moving) takes the new
  path and its outcome is recorded too. The octo FIFO logs keep their dropout reason.

## Left to the builder

- The stage-one horizon, lag spacing and ridge; `STICK_HOLD_S`; the disturbance spectrum in the
  generator, within the principles above.
- Starting points to confirm on the synthetic flights and the two target logs, with the evidence
  recorded in the plan: `MIN_INSTRUMENT` 0.2, `STICK_MIN_INPUT` 0.02, `MAX_GAIN_ERROR` 0.25,
  the synthetic tolerances.
- The exact wording of the new reasons, in the style of the existing ones.
