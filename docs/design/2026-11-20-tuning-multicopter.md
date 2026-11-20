# Tuning milestone, multicopter: design

2026-11-20. Builds on [design.md](design.md) ("The five jobs", PID tuning) and on the engine
core and app shell ([plan](../plans/2026-11-19-engine-core-app-shell.md)), which are done.

## Intent

After a flight, show how well each multicopter control loop does its job, with the evidence:
how closely each loop follows its setpoint and how fast, what its step response looks like,
whether anything oscillates, whether the motors or integrators ran out of room, and how
noisy the gyro is before and after filtering. Each finding is a measurement with a plain
reading, such as "Roll rate: rise 32 ms, overshoot 28%, delay 14 ms", and points at the plot
and time span it came from. The engineer decides what to change; the app suggests no gains.

The first user is Daniel, on his own vehicles, which he can log at a high rate. Other
people's logs on the default profile must still open and give what their sample rate supports.

## Goals, non-goals, anti-goals

Goals

- Four loops, each per axis: rate (roll, pitch, yaw), attitude (roll, pitch, yaw), velocity
  (north, east, down) and position (north, east, down). For each: tracking error, delay, and
  an estimated step response with rise time and overshoot.
- Oscillation: dominant frequencies in the measured body rates and in the motor commands, and
  when in the flight they are strongest.
- Limits: time with motors at their limits, time with unallocated torque, and time with each
  rate integrator near its limit.
- Noise: gyro spectrum before and after filtering, with the filter settings from the
  parameters, when the log has raw gyro data.
- Plots that are not over flight time: step response curves and spectra.
- A measure the log cannot support (too slow, too little stick input, missing topic) gives no
  number and says why and, where it helps, which logging setting would fix it.

Non-goals for this milestone

- Gain suggestions (design.md non-goal).
- Fixed-wing and VTOL tuning, and splitting results by flight mode.
- Check files and pass/fail rules (the "Command checks" milestone). Levels here are fixed
  defaults in code.
- Comparing two logs, and comparing against PX4's autotune.

Anti-goals

- A number from noise. Every measure has a quality gate, and a result that fails it is
  withheld, not shown with a warning.
- A step response or delay that looks precise and is not: the step response carries its
  spread across the flight, and the fitted numbers are shown only when the fit is good.

## Constraints

- Design for high-rate logs. The public octorotor log uses `SDLOG_PROFILE` 17 (default plus
  the high-rate set): body rates, motor commands, thrust and torque setpoints near 286 Hz,
  attitude 203 Hz, attitude setpoint 101 Hz, local position and its setpoint 10 Hz,
  `rate_ctrl_status` 50 Hz, `control_allocator_status` 5 Hz.
- The default profile (the public quadrotor log) has body rates at 50 Hz, motor commands at
  10 Hz and `rate_ctrl_status` at 5 Hz. That is too coarse for a rate-loop step response and
  shows no oscillation above 25 Hz; those measures must say so instead of guessing.
- Neither of those two public logs has raw gyro data: `sensor_gyro` is logged at about 1 Hz
  and neither `sensor_gyro_fifo` nor `sensor_gyro_fft` is present. Five further public logs
  do (see Test logs), so noise before filtering is tested on real flights, not simulation.
- High-rate logs lose samples: the two coaxial-octo test logs lost 12.5 s of 38 s to logging
  dropouts. No analysis window may span a dropout or the gap between two in-air spans.
- Setpoints are logged slower than the measurements they are compared with (rate setpoint
  110 to 220 Hz, body rate 660 to 820 Hz on the test logs). Comparisons resample onto a
  uniform grid at the measured signal's rate, holding the setpoint between its samples.
- The octorotor log comes from a modified PX4 (extra fields in
  `vehicle_local_position_setpoint`). The topic map must keep resolving the standard fields
  and ignore the rest.
- PX4 1.14 and later, the public topics only, as in design.md.
- Part-time work, about 3 to 4 weeks. The work is ordered so each stage is useful on its own
  (see Order of work).

## Approaches

How to get a step response from an ordinary flight, which has few clean steps:

- **A. Deconvolution.** The method of PID-Analyzer, which PX4 Flight Review uses. Cut the
  in-air time into overlapping windows of about 1.5 s, recover each window's impulse response
  from setpoint to measurement by regularised (Wiener) deconvolution in the frequency domain,
  integrate it into a step response, and average the windows that had enough stick input.
  Proven on ordinary flights. The numbers depend on the window length and regularisation.
- **B. A model fitted to the raw signals.** Fit a second-order system with a pure delay to
  setpoint and response directly. Gives delay, natural frequency and damping as parameters,
  and leads into the later vehicle model, but a loop that is not second order gives numbers
  that look confident and are wrong.
- **C. Real steps.** Detect stick snaps in the log and measure them directly. The most
  direct, but most flights have too few clean steps.

**Chosen by Daniel: A, with B's second-order-plus-delay model fitted to A's averaged step
curve, not to the raw signals.** A gives the curve the engineer looks at. The fit turns the
curve into delay, rise time and overshoot, and replaces the cross-correlation delay of the
first cut (a deferred item: the correlation lag includes the response's own phase lag). When
the fit is poor, the numbers are withheld and only the curve is shown. C was dropped for lack
of data on normal flights.

**Note, 2026-11-20 (during execution):** the estimator became time-domain regularised
least-squares deconvolution over the same windows, not Wiener deconvolution in the frequency
domain. On 1.5 s windows the frequency-domain method's taper and window edges biased the
synthetic answers (delay 8 to 38 ms early, overshoot 12 to 22 points high); the time-domain
method regresses each sample only on input history inside its window and recovers them
within a fraction of a millisecond and a point. The output and the fit are as above. Numbers
therefore differ from Flight Review's by design. See the plan's Amendments
(`docs/plans/2026-11-20-tuning-multicopter.md`), which also add the VAF and skill gates.

## The design

### Plots that are not over time

- `PlotPanel` gets an `x` field: `"time"` (default, today's behaviour), `"lag"` (seconds after
  the step) or `"frequency"` (Hz). It is an optional addition, so `SCHEMA_VERSION` stays 1.
  A derived signal used in a lag or frequency panel stores its x values in `t`.
- `PlotView` stacks panels as today. Time panels stay linked to each other and to the
  timeline, and the finding's window is shaded on them only. Lag and frequency panels have
  their own x range and label ("time after step (s)", "frequency (Hz)"), are not linked to
  anything, and do not move when the timeline does. A plot may mix both kinds, for example a
  spectrum above the gyro trace over the span where the oscillation is strongest.
- Whole flight (Ctrl+Home) and the timeline act on the time panels only.

### Measures per loop

Loops and their canonical signals (new topic-map entries; resolution as today):

| Loop | Setpoint | Measured |
|---|---|---|
| Rate | `vehicle_rates_setpoint` roll, pitch, yaw | `vehicle_angular_velocity` xyz |
| Attitude | `vehicle_attitude_setpoint` q_d | `vehicle_attitude` q |
| Velocity | `vehicle_local_position_setpoint` vx, vy, vz | `vehicle_local_position` vx, vy, vz |
| Position | `vehicle_local_position_setpoint` x, y, z | `vehicle_local_position` x, y, z |

Attitude is compared as the rotation between setpoint and measured quaternion, expressed as
roll, pitch and yaw error, so yaw never wraps at plus or minus 180 degrees. The attitude
setpoint and response for the step response are the quaternions converted to angles with
yaw unwrapped. Velocity and position use only in-air spans where the setpoint is finite (PX4
sets it to NaN in modes that do not control that quantity).

For each loop and axis, over in-air time:

- Tracking: RMS error and the worst window, as the rate-loop first cut does now. The rate
  analyzer becomes the generic loop tracker.
- Step response (approach above): the averaged step curve with its spread across windows,
  saved as derived lag signals (mean, and mean plus and minus one standard deviation).
- From the fit of `K · wn² / (s² + 2·ζ·wn·s + wn²) · e^(-s·τ)` to the averaged curve:
  delay τ, rise time (10 to 90 %), overshoot, ζ and wn, each with an uncertainty from the
  spread across windows (bootstrap over windows, or the builder's equivalent).
- Gates, each giving its own reason when it fails:
  - too few windows with enough setpoint input;
  - the log is too slow: the measured signal's sample period is more than a fifth of the
    fitted rise time (fewer than five samples on the rise), or the windows hold too few
    samples. The reason names the measured rate and the logging profile that would fix it;
  - the fit is poor (normalised residual above a limit): curve shown, numbers withheld.

### Oscillation

- Welch spectra of the measured body rates and of each motor command, in-air time only.
- A peak is reported when it stands out from the spectrum's floor by a set margin and lies
  below 0.8 of the Nyquist frequency. Frequency and amplitude are reported.
- The finding's window is the span where that band is strongest (a short-time spectrum
  over the flight), so clicking it lands on the oscillation. Its plot is the spectrum above
  the body rate over that span.

### Limits

- Motors: fraction of in-air time each motor command of `actuator_motors` sits at its lower
  or upper limit, and the worst motor. Needs the commands at a useful rate; at 10 Hz the
  number is shown with that rate stated.
- Unallocated torque: fraction of in-air time with `control_allocator_status`
  `unallocated_torque` above a small threshold, per axis.
- Integrators: fraction of in-air time each `rate_ctrl_status` integrator is above 90 % of
  its limit (`MC_RR_INT_LIM`, `MC_PR_INT_LIM`, `MC_YR_INT_LIM`).

### Noise

- Applies only when the log has raw gyro samples at a useful rate (`sensor_gyro_fifo`, or
  `sensor_gyro` near its native rate). Otherwise not applicable, naming the logging setting:
  `SDLOG_PROFILE` bit 8, "Raw FIFO high-rate IMU (Gyro)", value 256. The test logs confirm
  the bit: they use 273 (bits 0, 4, 8) and 275 (bits 0, 1, 4, 8).
- `sensor_gyro_fifo` holds batches: `x[0..31]`, `y[0..31]`, `z[0..31]` in raw counts, of
  which the first `samples` are valid, `scale` to convert to rad/s, `dt` in microseconds
  between samples, and `timestamp_sample`. The reader unrolls it into one time series per
  axis (about 2 kHz on the quad test logs, 3.1 to 3.3 kHz on the octo logs). Which sample
  `timestamp_sample` belongs to is checked against the PX4 message definition, not assumed.
  The data is in the board frame; it is rotated by `SENS_BOARD_ROT` before it is compared
  with the body-frame filtered rate (0, no rotation, on every test log).
- Spectra of the raw and the filtered gyro (`vehicle_angular_velocity`) per axis on one
  frequency panel, with the filter settings from the parameters (`IMU_GYRO_CUTOFF`, the
  static notches `IMU_GYRO_NF0_*` and `IMU_GYRO_NF1_*`, the dynamic notch `IMU_GYRO_DNF_*`,
  `IMU_DGYRO_CUTOFF`) in the finding's detail.
- Measures: noise RMS before and after filtering per axis, and the dominant raw peaks.

### Findings, levels and the findings tree

- Finding ids follow `tuning.<loop>.<axis>.<measure>`, for example
  `tuning.rate.roll.step`, `tuning.velocity.north.tracking`, `tuning.oscillation.roll`,
  `tuning.limits.motors`, `tuning.noise.roll`. The existing `tuning.rate.<axis>.tracking`
  ids stay.
- Levels are fixed defaults in code until check files exist. Proposed starting points, to
  be tuned on the test logs: rate-loop overshoot above 30 % is a warning; a reported
  oscillation peak is a warning; a motor at a limit for more than 5 % of air time, or an
  integrator above 90 % of its limit for more than 5 % of air time, is a warning; everything
  else is info.
- With about thirty tuning findings, the tree gets a second level under Tuning: Rate,
  Attitude, Velocity, Position, Oscillation, Limits, Noise. The group comes from the
  finding id's second part, so the results file does not change.

### Engine layout

- The tuning analyzers move into `engine/analyzers/tuning/`: a generic loop tracker, a
  step-response module of pure functions (deconvolution, fit, gates), oscillation, limits and
  noise. Each is registered as its own analyzer, so one failing does not cost the others.
- `summary.py` and `main_window.py` are split first (a deferred item tied to this
  milestone), before tuning code is added.

## Order of work

Each stage ends with something usable on the high-rate test logs.

1. Split `summary.py` and `main_window.py`; add `PlotPanel.x` and lag and frequency panels in
   `PlotView`.
2. Step response for the rate loop, with the fit, gates and plot; the fitted delay replaces
   the correlation delay.
3. Oscillation and limits.
4. Attitude, velocity and position loops: tracking and step response.
5. Noise, tested on the public logs with raw gyro FIFO.
6. The second level in the findings tree, and regression values on the public logs.

## Validation

- The synthetic log generator (`tests/synth.py`) already drives the rate response through a
  second-order system with a pure delay. The step-response tests compare the measured rise
  time, overshoot and delay with the values computed from the generator's own parameters,
  for several damping ratios and delays.
- Injected oscillation (known frequency), motor saturation, integrator windup and raw gyro
  noise with a known filter, each with a test that finds it, and a test that a clean flight
  does not.
- Coarse logs: the generator at 50 Hz must give the "too slow" reasons, not numbers.
- Public logs (below): regression values, and the step responses compared by eye with
  Flight Review's for the same logs, which use the same method; differences are noted in
  the plan.
- Daniel has no high-rate logs of his own yet. The level starting points are tuned on the
  public high-rate logs below; his logs join later through `SPECTRA_FLIGHT_TEST_LOGS`, and
  tests on private logs check only that the analysis runs and the gates behave.

## Test logs

Public PX4 Flight Review logs (CC-BY), downloaded to `spike/logs/` (git-ignored) and found
by the `reallog` tests by file name, as the two existing logs are. Every one logs the
default, high-rate and raw-gyro-FIFO sets.

| Log | Vehicle, PX4 | In air | Rates (Hz): rate sp / body rate / motors / FIFO | Use |
|---|---|---|---|---|
| `bf15f2d3-34b1-43b2-883f-41e83f98993c` | Quad X, Pixhawk 6C, 1.16.1 | 59 s | 220 / 659 / 659 / 1976 | The clean reference: flies well after its owner's filter changes (gyro cutoff 20 Hz, D-term 15 Hz) |
| `fe53b4ce-501f-4772-9b26-0740dc411402` | Same quad | 25 s | 220 / 659 / 659 / 1976 | Still vibrating (cutoffs 25 and 20 Hz): the oscillation finder must catch it |
| `0e913883-de30-43f4-8539-aa82b6da9375` | Same quad, first flight | 26 s | 219 / 656 / 656 / 1966 | Unstable, motors swinging 0 to 100 % (cutoffs 40 and 30 Hz): worst case for oscillation and limits |
| `e8a25ffb-249b-42d0-9ce6-2e71cb0885d6` | Coaxial octo, CUAV X7 Pro, 1.16.0 | 36 s | 115 / 823 / 806 / 3303 | A second airframe; 12.5 s of dropouts; no position setpoint logged |
| `5bb11f24-a27a-4ac2-a00a-ac00abca78be` | Same octo | 22 s | 107 / 759 / 742 / 3086 | Little stick input (setpoint std 0.05 to 0.08 rad/s): tests the excitation gate |

The quad logs come from the PX4 forum thread "Drone vibrating with weird motor commands", and
the octo logs from "FFT vibration analysis of Quad X Frame". The two earlier public logs stay:
the 286 Hz octorotor (no FIFO) and the 50 Hz quadrotor, which must give "too slow" reasons.

## Left to the builder

- Window length and overlap, the deconvolution regularisation, the input-excitation threshold
  for a usable window, and the step-response length per loop (longer for the slower loops).
- The fit-quality limit, the uncertainty method, and the peak-detection margin.
- The exact level thresholds beyond the starting points above.
- Plot titles, labels and colours, following the existing plots.
