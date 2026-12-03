# Flight log analysis app: design

2026-11-19 · Daniel Lilintal

## Intent

A desktop app that opens a PX4 flight log and answers five questions an engineer asks after a flight: how did it fly, is the tuning right, why did it crash, were the commands followed, and what are the vehicle's drag and aerodynamic numbers. Behind those answers it builds a physical model of the vehicle and identifies its coefficients, so the same vehicle can be simulated in other tools.

It is a local engine plus a Qt 6 app with Spectra plots embedded. The engine does the analysis and can run on its own from the command line. The app shows the findings and lets you zoom into the evidence.

The first user is Daniel, on his own flights and simulation runs. The second is any small drone team that tunes and debugs PX4 vehicles without a dedicated test engineer.

Why build it: tuning and crash diagnosis today mean dragging the same twenty signals into a plotting tool after every flight and judging by eye. This app keeps the judgment in saved checks that rerun on every log, so a regression shows up without anyone looking for it. It also gives Spectra a concrete job instead of competing as a general viewer.

## Goals, non-goals, anti-goals

Goals

- Open a ULog file and show a verdict per job within seconds, with the plots that justify it.
- Cover five jobs: flight summary, PID tuning, crash investigation, command checks, drag and aerodynamics. Adapt each job to the vehicle type found in the log. Hold a physical model of each vehicle, identify its coefficients from flights and ground measurements, prove the fit on flights it has not seen, and export it to simulators.
- Keep checks as files that live next to the airframe configuration and rerun on every log.
- Run the same analysis without the app, from a command line or a simulation pipeline, with a pass or fail exit code.
- Work fully offline. No log leaves the machine.

Non-goals for the first version

- MCAP, ROS 2 bags and CSV. PX4 ULog only until the jobs work well.
- ArduPilot and Betaflight logs.
- Live telemetry. Spectra's existing spectra-px4 tool already does live MAVLink.
- Automatic gain suggestions. The first version measures and shows; it does not prescribe gains.
- An HTML report. It is a later option, built from the same results file.
- Fleet dashboards, accounts, cloud storage.

Anti-goals

- A general plotting tool. That is PlotJuggler's and spectra-px4's job, and this app should hand off to them instead of copying them.
- A black-box verdict. Every finding must point at the signals and the time window it came from.
- An AI summary that replaces the measured result. A language model may later explain findings, never decide them.

## Constraints

- One developer, evenings and weekends, alongside a full-time job and M.Sc. studies. Each milestone must be useful on its own.
- Logs are private. Everything runs locally and nothing phones home.
- Employer and export limits. Use only public PX4 topics, public logs and simulation data. No employer procedures, thresholds, airframes or data. Checks and aerodynamic analysis stay generic to standard vehicle types; nothing about interception, target tracking or guidance laws. The employer has cleared a public flight-analysis and identification tool in writing; these limits still hold.
- Linux first (Ubuntu 22.04 and 24.04), where Spectra is fully supported. Windows follows Spectra's own Windows support.
- Spectra is at version 0.4.0 and its Qt embedding and PX4 support are marked preview. The design must survive gaps there.
- License: MIT, matching Spectra.

## Approaches

Chosen: a local Python engine with a Qt 6 desktop app that embeds Spectra for plotting. Daniel picked the local engine first, then replaced the HTML report with a Qt 6 app, keeping HTML as an optional extra.

| Approach | What you get | What it costs |
|---|---|---|
| Local engine with HTML report | Offline, runs in pipelines, easy to send | Static plots unless a browser plotting library replaces Spectra |
| Browser app with no server | Nothing to install | Most front-end work, memory limits on large logs, no pipeline use |
| Analysis panels inside the Spectra app | Deepest integration | Tied to Spectra's unfinished window migration, head-on against PlotJuggler 4 |
| Local engine with Qt 6 app embedding Spectra (chosen) | Native zooming on large logs, engine still runs alone | Users must install a desktop app; depends on preview embedding |

Within the chosen approach, the app could be written in C++ or Python. The call here is Python with PySide6, for three reasons:

- The analysis is in Python, so one language covers engine and app.
- Spectra already ships Qt widgets for Python (a plot canvas, a navigation toolbar and a ready widget) that work with PySide6.
- A C++ app would mean a second ULog path and slower iteration on the analysis, which is where the value is.

This is Claude's call, not something Daniel decided. The fallback, if the Python widgets prove too slow, is a C++ shell using Spectra's in-process Qt runtime with the same engine called as a subprocess.

## Architecture

Three parts with one rule between them: the engine never imports the app, and the app shows only what the engine produced.

Engine (Python library and command line)

- Reads a ULog with pyulog into time-aligned arrays, one per topic field.
- Segments the flight: arming, takeoff, each flight mode, landing, disarm, and the last seconds before any abnormal end.
- Runs analyzers. Each analyzer is a small module that takes the segmented log and returns findings.
- Evaluates the check files against the analyzer outputs.
- Writes one results file.

Results file

- JSON, versioned. It lists findings, and each finding has a job, a level (pass, warning, fail, info), a title, the measured value with units, the limit it was compared to, a time window, and the names of the signals that show it.
- It also lists the plots worth showing for each job, as signal names and time windows, so any front end can draw them.
- Derived signals (tracking error, estimated step response, spectra) are saved beside it in a binary file.
- This file is the contract. The app, a later HTML report and a later PlotJuggler extension all read it.

App (PySide6 with embedded Spectra)

- Left: the list of findings, grouped by job, failures first.
- Center: Spectra plots for the selected finding, already zoomed to its time window, with a shared time cursor across plots.
- Right or bottom: flight timeline with modes, events and logged messages; clicking it moves every plot.
- A plain signal browser for adding any other field to a plot.
- A button that opens the same log in spectra-px4 for free-form digging.

The app runs the engine in a worker process, so a slow analysis never freezes the window and a crash in analysis never loses the view.

## The five jobs

Each job is one group of analyzers and one page in the app.

Flight summary

- Vehicle, firmware version, airframe, duration, distance, maximum speed, altitude and tilt.
- Mode timeline, battery use and minimum voltage under load.
- Health at a glance: vibration level, accelerometer clipping, estimator resets, GPS quality, RC and data-link losses, dropped log samples.
- Parameters changed from default, and parameters changed since the previous log of the same vehicle.

PID tuning

- Rate loop per axis: setpoint against measured rate, tracking error, delay from setpoint to response, estimated step response with rise time and overshoot.
- Attitude, velocity and position loops with the same measures.
- Oscillation: dominant frequencies in the gyro signal and in the motor commands.
- Limits reached: time spent with motors saturated and with integrators at their limit.
- Noise: gyro spectrum before and after filtering, to judge filter and D-term settings.
- For VTOL: the same measures split by hover, transition and fixed-wing flight.
- Output is measurement and a plain reading of it, such as "roll rate overshoots 28% with a 14 Hz oscillation". Gain suggestions are out of scope for now.

Crash investigation

- Find the moment things went wrong: attitude failure flag, failsafe, sudden acceleration, loss of control authority, or a log that ends in the air.
- Build the timeline of the seconds before it: mode changes, commands received, failsafe flags, warnings and errors logged by the autopilot.
- Test the usual suspects and show evidence for each: motor or ESC failure (one output pinned while attitude diverges), battery sag, estimator divergence or reset, GPS or magnetometer trouble, vibration, RC loss, pilot input, setpoint jump from an offboard computer.
- Output is a ranked list of candidate causes with the plots that support or rule out each. The engineer decides; the app does not declare a single cause.

Command checks

- Commands sent against acknowledgements: accepted, rejected, unanswered, and how long each took.
- Requested mode against actual mode.
- Setpoints against response, per mode: position, velocity, altitude, attitude and yaw stay within stated error bounds.
- Offboard control: setpoint stream rate, gaps and jumps.
- Limits respected: speed, tilt, climb rate and acceleration stay within the configured parameters.

Drag and aerodynamics

This job estimates how much the air resists the vehicle, from flight data plus the physical data in the vehicle file. The method depends on vehicle type.

Multicopter

- Thrust acts along the body vertical axis, so the forward and sideways acceleration the accelerometer feels in flight is drag. The engine fits that acceleration against airspeed in each body axis.
- The fit has two terms, the same two PX4's estimator uses: body drag that grows with speed squared, and rotor momentum drag that grows with speed.
- Outputs per axis: ballistic coefficient in kg/m² and momentum drag coefficient. With mass, the drag area CdA in m². With frontal and side areas from the vehicle file, the drag coefficient Cd.
- It also proposes values for the PX4 parameters EKF2_BCOEF_X, EKF2_BCOEF_Y and EKF2_MCOEF, which PX4 uses to estimate wind without an airspeed sensor. PX4 ships a script for this, mc_wind_estimator_tuning.py ([forum thread](https://discuss.px4.io/t/help-interpreting-ekf2-barometer-wind-estimation-logs-for-multicopter/47628)); this job covers the same ground with plots and a quality grade.
- Cross-check from steady level flight: drag equals weight times the tangent of the tilt angle.
- Vertical drag in climb and descent, using thrust from the propulsion data. Lower confidence, because it rests on the thrust model.
- Power against airspeed from battery data, with the speeds for best endurance and best range.

Fixed-wing

- Needs an airspeed sensor. Air density comes from the log.
- Glide ratio and sink rate against airspeed come from throttle-off segments and need no physical data.
- With mass and wing area: lift coefficient, drag coefficient, the drag polar (zero-lift drag and induced drag factor), best glide speed and minimum sink speed.
- Powered segments are used only when the vehicle file has a thrust model, and are marked lower confidence.

VTOL

- Hover is analyzed as a multicopter and cruise as a fixed-wing, each with its own result. A tailsitter's body axes are rotated between the two.
- Transition is reported (speed, tilt, altitude change, thrust) but not fitted in the first version.

Wind is the main source of error, because drag depends on airspeed and the log holds ground speed. The engine uses the autopilot's wind estimate when it exists, and otherwise solves for a steady wind together with the drag terms from legs flown on different headings. Every result carries a grade based on fit error, the speed range covered and how the wind was handled. A flight with too little speed range or heading variety gets no number, only a note on what to fly: straight legs at several speeds, out and back, on a calm day.

PX4 topics used are the public ones, among them vehicle_rates_setpoint, vehicle_angular_velocity, vehicle_attitude, vehicle_attitude_setpoint, vehicle_local_position, vehicle_local_position_setpoint, trajectory_setpoint, actuator_motors, control_allocator_status, rate_ctrl_status, vehicle_status, failsafe_flags, vehicle_command, vehicle_command_ack, battery_status, estimator_status, vehicle_imu_status and the logged text messages. The drag job adds vehicle_acceleration, airspeed_validated, wind, vehicle_air_data, hover_thrust_estimate and esc_status. Topic names differ between PX4 versions, so the reader maps them through one table.

## Vehicle model

The app holds one physical model per vehicle and finds its coefficients from flight logs plus a few ground measurements. The model is the center of the app: the drag job is its aerodynamic part, and the other jobs compare each flight against it.

The full equations are in . That model is written to match reality and is not shaped by any simulator. Exporters come afterwards, and each one approximates it.

What the model contains

- Rigid body: mass, center of gravity, moments of inertia.
- Propulsion, per rotor: thrust and torque against command or rotor speed, motor and ESC response time (spin-up and spin-down), the effect of battery voltage, rotor positions and spin directions.
- Aerodynamics, multicopter: body drag per axis, rotor momentum drag, damping of rotation.
- Aerodynamics, fixed-wing: lift, drag and side force, pitch, roll and yaw moments, with their dependence on angle of attack, sideslip, rotation rates and control surface deflection, and the stall region.
- Actuators: servo speed limits, control surface effectiveness, delay from command to response.
- Per flight, not per vehicle: wind and air density.

The model stays physical, with named coefficients and units. Learned black-box models and sensor or camera simulation are out of scope.

What can be found depends on what data exists. A flight log alone fixes only ratios; each extra measurement separates more of them.

| Data available | What it pins down |
|---|---|
| Ordinary flight log | Ratios: thrust per unit mass, control torque per unit inertia, drag per unit mass, motor response time, delays |
| Plus mass from a scale | Thrust curve in newtons, drag in newtons; with rotor positions from the log, roll and pitch inertia |
| Plus rotor speed from ESC telemetry | Thrust and torque coefficients per rotor, with motor dynamics separated from airframe dynamics |
| Plus a yaw inertia measurement or a thrust-stand torque figure | Yaw inertia and rotor torque coefficient separately, not just their ratio |
| Plus identification maneuvers: sweeps, doublets, speed runs | Tighter values for everything, and the aerodynamic terms that calm flying never excites |
| Plus airspeed, and flow-angle sensors where fitted | Fixed-wing aerodynamic coefficients |

How the app handles this

- Every coefficient is stored with its uncertainty and its source: identified, measured, entered by hand, or default.
- A coefficient the data cannot determine is marked as such. The app says which measurement or maneuver would determine it, and never fills the gap with a confident number.
- The app lists the maneuvers to fly for a given vehicle type, and grades each log for how much it excites each part of the model.
- Fits use many flights together, so a model improves as logs accumulate.

Existing work to build on, not ignore:

- ETH's [data-driven-dynamics](https://github.com/ethz-asl/data-driven-dynamics) pipeline fits a parametric multirotor model from ULog files and feeds PX4's Gazebo simulation.
- [Eschmann, Albani and Loianno (2024)](https://arxiv.org/abs/2404.07837) identify inertia, thrust curves, torque coefficients and motor delay from onboard data only.
- A [2025 paper](https://www.mdpi.com/2673-4591/115/1/12) describes parametric identification and validation for a multirotor in PX4 and Gazebo.

These are research scripts for one vehicle class. What this app adds is the workflow around them: quality grades, validation plots, several vehicle types and several export targets.

## Validation and export

A model is only as good as its prediction of a flight it was not fitted on, so the app measures that before it exports anything.

Validation

- Hold-out replay: fit on some flights, then feed the recorded motor and servo commands of other flights into the model and compare predicted against measured acceleration and angular acceleration.
- Prediction is scored over short windows of about a second, because an open-loop simulation of an unstable vehicle drifts no matter how good the model is.
- Error is reported per axis and per flight regime: hover, fast forward flight, aggressive maneuvers, climb and descent.
- Closed-loop check: fly the same mission in simulation with the exported model, then run this app's own tuning and command jobs on the simulated log and compare with the real one.
- What the model does not capture stays visible as residual: frame flex, ground effect, gusts, airflow between rotors and wings, battery behavior beyond a simple sag model. "As close as possible to reality" means a small, measured residual, not zero.

The model file

- One versioned file per vehicle holds every coefficient, its uncertainty, its source and the flights used. This file is the single source of truth, and exports are generated from it.

Export

- Each target simulator has its own model structure, so an exporter is a mapping, and the mapping loses whatever the target cannot represent. Each exporter states what it dropped.
- First targets, chosen by Daniel:
  - Sphera, the Unreal Engine 5 simulator from the work stack. Its exporter is a separate private package that reads the public model file, unless the employer clears it for the public repository.
  - PX4's built-in SIH simulator, which is configured by SIH parameters for mass, inertia and thrust. PX4's [SIH documentation](https://docs.px4.io/main/en/sim_sih/) lists only the quadrotor as stable, with other types experimental.
  - Gazebo with PX4: inertial properties, motor model constants and lift and drag settings in the vehicle's model file.
  - MATLAB and Simulink: a parameter file plus a reference block for the dynamics.
- Built ([design](2026-11-25-validation-export-multicopter.md), [record](2026-11-25-validation-export-multicopter-record.md), [fixed-wing Phase 2](2026-11-28-fixed-wing-model-export.md), [VTOL Phase 2](2026-11-29-vtol-model-export.md), [MATLAB/Simulink](2026-11-30-matlab-simulink-export.md)): the exporter interface and its plug-in registry, PX4 SIH, Gazebo with PX4 (PX4 v1.15.4), and MATLAB/Simulink (`--to matlab`, R2020b+) across multicopter, fixed-wing, and VTOL models, each export with a manifest of every value's source and grade and of what was assumed and dropped, and the closed-loop check by replaying a log's setpoints (multicopter). Sphera stays a private plug-in package pending format and clearance.
- Later candidates: a Python and CasADi function of the dynamics for model-predictive control and trajectory optimization, JSBSim for fixed-wing, and others on request.

What the model gives the other jobs

- Crash investigation: the gap between predicted and measured motion shows when and on which axis the vehicle stopped behaving like itself. A failed motor appears as thrust missing from one rotor.
- Tuning: step responses can be simulated for the current gains and compared with the flight. This is what would make gain suggestions defensible later.
- Command checks: the expected response to a command becomes a prediction, not a fixed tolerance.

## Checks as files

A check is a few lines of YAML that name a measurement, a condition and a limit. Check files live in the vehicle's own repository and are versioned with its parameters.

```yaml
vehicle: quad_x500
checks:
  - name: Roll rate overshoot
    job: tuning
    measure: rate.roll.overshoot
    max: 0.20

  - name: Hover position hold
    job: commands
    when: mode == POSITION and speed_setpoint < 0.2
    measure: position.horizontal_error_rms_m
    max: 0.3
    min_duration_s: 20

  - name: No motor saturation in cruise
    job: tuning
    when: mode in [MISSION, OFFBOARD]
    measure: actuators.saturated_fraction
    max: 0.02

  - name: Every command acknowledged
    job: commands
    measure: commands.unacknowledged_count
    max: 0
```

- The mechanism is built ([design](2026-11-21-check-files.md)): the file format, the measure
  catalogue, the default set and the exit code. So is the commands job
  ([record](2026-11-21-commands-job.md)), under other measure names than the example above
  uses. Not yet: the `when` clause and `min_duration_s`. The `job` key was dropped; a check's job is
  the job of the analyzer that publishes its measure.
- Measures come from a fixed catalogue that the analyzers publish. The first version has no free-form expressions over raw signals; a new measure means a new analyzer function.
- The `when` clause selects flight segments by mode and a few simple conditions.
- A built-in default set runs when no check file is given, so the app is useful on the first log.
- The command line returns a non-zero exit code when any check fails, which lets a simulation run gate a firmware or parameter change.
- Comparing two logs is a later step: the same checks on both, with the difference per measure.

## Vehicle types

Every job adapts to the vehicle type, which the engine reads from the log: the vehicle type and VTOL flag in the status topic, the airframe ID, and the control allocation parameters that hold rotor count and rotor positions. The classes follow [PX4's airframe list](https://docs.px4.io/main/en/dev_airframes/).

| Class | Summary, commands, crash | Tuning | Drag and aerodynamics | Stage |
|---|---|---|---|---|
| Multicopter: quad, hex, octo, tri, coaxial | Full | Rate, attitude, velocity, position | Ballistic and momentum drag, Cd, power curve | First release |
| Fixed-wing: plane, flying wing, V-tail | Full, with airspeed and stall margin | Roll, pitch, yaw rate; airspeed and altitude hold | Glide ratio, drag polar | Second |
| VTOL: quadplane, tiltrotor, tailsitter | Full, split by hover, transition, cruise | Both sets, per phase; transition quality | Both methods, per phase | Third |
| Helicopter | Full | Rate and attitude, plus rotor speed hold | Fuselage drag only, lower confidence | Later |
| Rover: Ackermann, differential, mecanum | Full | Speed and steering loops | Rolling and air resistance from coast-down | Later |
| Boat and underwater vehicle | Full | Speed, heading, depth loops | Hull resistance from coast-down; water current is unknown | Later |
| Airship, balloon, others | Summary and commands only | None | None | Not planned |

How the adaptation works:

- Analyzers declare which vehicle types they support. The engine runs the ones that match and reports the rest as not applicable, never as a pass.
- Default checks come in one set per class.
- For VTOL, the flight is cut into hover, transition and cruise before any analyzer runs, so each one sees a single flight regime.
- The log gives rotor layout and arm lengths, which is enough for control checks. It does not give body or wing area, which is why drag needs the vehicle data file.

Staging air vehicles first and ground and water vehicles later is Claude's call. The request was all PX4 frames; this order puts the types with the most users and the clearest physics first.

## Vehicle data file

Physical data the log does not hold lives in one YAML file per vehicle, kept next to the check file.

```yaml
vehicle: quad_x500
type: multicopter
mass_kg: 2.10              # take-off mass with battery
reference_area_m2:
  front: 0.045
  side: 0.050
  top: 0.110
propulsion:
  rotor_count: 4
  prop_diameter_m: 0.254
  thrust_curve:             # optional: bench test or maker's table
    - {throttle: 0.2, thrust_n: 2.1}
    - {throttle: 0.5, thrust_n: 7.4}
    - {throttle: 1.0, thrust_n: 16.8}
wing:                       # fixed-wing and VTOL only
  area_m2: 0.42
  span_m: 1.80
```

- Every field is optional. The engine reports what it can with what it has and names the missing field next to any result it could not compute.
- Without the file: ballistic coefficient for a multicopter, and glide ratio and sink rate for a fixed-wing. Neither needs mass or area.
- With mass: drag area CdA and drag force in newtons.
- With areas: the drag coefficient Cd per axis. With wing area: lift and drag coefficients and the polar.
- With a thrust curve, or a thrust coefficient plus ESC speed telemetry: vertical drag, powered fixed-wing segments and propulsive efficiency.
- Mass can be overridden per log, for flights with a different payload or battery.
- Read from the log, not the file: rotor layout, hover throttle, air density, battery voltage and current.
- The app has a form for this file, so nobody has to write YAML by hand.

## How Spectra is used

Spectra draws every plot in the app; the app adds no second plotting library.

What the Spectra repository already provides (read at version 0.4.0):

- Qt widgets for Python in `spectra.backends.backend_qtagg`: `FigureCanvasSpectra`, `NavigationToolbarSpectra` and `SpectraWidget`. The compatibility layer detects PySide6 and PyQt6.
- A Python embed surface that renders a figure off screen and paints it into a widget, with pan and zoom. The shipped example is PyQt5.
- A C++ `QtRuntime` that renders with Vulkan directly into a Qt 6 window, in-process.
- Windowless image export through `spectra.embed`, which a later HTML report can use.
- `spectra-px4`, a separate tool that browses ULog topics, plots by drag and drop, handles multi-gigabyte logs with chunked series and shows live MAVLink. It opens a file with `--ulog FILE`.

What the app needs from Spectra, to be confirmed in the spike:

- Several canvases in one window with linked time axes.
- Setting the visible time range from code, to jump to a finding.
- Shaded time spans and vertical event markers on a plot.
- A shared cursor that reads values across plots.
- Smooth zooming with about one million points per series, which is a 20 minute flight logged at 1 kHz.

Anything missing is added to Spectra itself, not worked around in the app. That keeps the app thin and gives Spectra features that its other users also need.

Logs are parsed with pyulog in the engine. Spectra's own ULog reader stays inside spectra-px4 for now; sharing one reader is a later cleanup.

## Order of work

About eight months of evenings to a public multicopter release with a validated model and two export targets. Crash investigation, fixed-wing and VTOL follow and add roughly six more months. Something usable on your own logs exists after roughly two months. Durations are estimates for part-time work, not commitments.

| Step | Works at the end | Rough duration |
|---|---|---|
| Spike (throwaway) | A PySide6 window with two Spectra plots of roll-rate setpoint and response from a public log, linked zoom, one shaded window. Frame time measured. | 1 to 2 weekends |
| Engine core | Reader, topic map, vehicle type detection, flight segmentation, results file, command line, flight summary. Tested on five public logs and simulation runs. | 3 to 4 weeks |
| App shell | Open a log, see findings, click one and get its plots at the right time window. Timeline and signal browser. | 3 to 4 weeks |
| Tuning, multicopter | Rate, attitude, velocity and position loop measures, oscillation and saturation. | 3 to 4 weeks |
| Command checks | Check files, default check set, exit codes, a simulation pipeline example. | 2 to 3 weeks |
| Drag, multicopter | Vehicle data file and its form, drag fit per axis, wind handling, quality grade, proposed EKF2 drag parameters, power curve. | 3 to 4 weeks |
| Vehicle model, multicopter | Thrust and torque curves, inertia, motor response and delays, each with uncertainty and source. Model file. Tested first on simulated logs where the true values are known. | 5 to 6 weeks |
| Validation and export | Hold-out replay with error per axis and regime. Export to PX4 SIH and Gazebo, and a closed-loop comparison of real and simulated flights. | 4 to 5 weeks |
| First release, multicopter | Install by pip, documentation, a two minute demo video, a post on the PX4 forum. | 2 weeks |
| Crash investigation | Event detection, timeline, candidate causes with evidence, using the gap between model and flight. | 4 weeks |
| Fixed-wing | All jobs for planes; glide ratio, drag polar and the aerodynamic coefficients the data supports; export. | 8 to 10 weeks |
| VTOL | Phase split, per-phase tuning and model, transition report, for quadplane, tiltrotor and tailsitter. | 8 weeks |

The spike decides one thing: whether the Python widgets are fast enough, or the app shell moves to C++.

**Spike result, 2026-11-19: the Python widgets are fast enough; the app stays Python with PySide6.** Two Spectra canvases with 1.2 million points per series (3.6 million in all) render a full frame in 3.7 ms median and 14.7 ms at the 95th percentile, over a scripted zoom from the whole 20-minute flight down to 1 second. Measured on Windows 11 with Spectra built from source, on synthetic 1 kHz data.

Two public PX4 logs from Flight Review confirm it. A 30-minute octorotor flight on the high-rate logging profile (roll rate at 286 Hz, 513,000 points; setpoint at 203 Hz) parses in 1.9 s, opens in 0.3 s and renders a frame in 3.2 ms median and 7.8 ms at the 95th percentile. A 21-minute quadrotor flight on the default profile (50 Hz, 64,000 points) renders in 2.5 ms median. Linked zoom worked on both. Most public logs use the default profile, so the synthetic 1 kHz case is the worst case, not the usual one.

| Need from Spectra | Result |
|---|---|
| Several canvases in one window with linked time axes | Works, through the view-changed callback |
| Setting the visible time range from code | Works |
| Smooth zooming at about one million points per series | Works after a Spectra fix: zoomed views of large lines past the first few seconds drew nothing |
| Shaded time spans | Missing. A translucent bar stands in, but it replaces the x-axis ticks with its own position |
| Vertical event markers | Not tested |
| Shared cursor across plots | Not tested |

Follow-ups in Spectra: merge the decimated-line fix ([PR 197](https://github.com/danlil240/Spectra/pull/197), open with a regression test), add shaded spans and vertical markers, check the y autoscale (with a bar on the axes it clipped a real log's negative peaks, so the spike sets y limits itself), and publish a Windows build of the embed library. The Qt backend also needs the flatbuffers package even when only embedding.

After the app shell, show it to a few PX4 users and ask for logs. If nobody wants to try it by the first release, keep it as a personal tool and stop adding scope.

**First release (`0.1.0`) prepared, 2026-11-27** ([design](2026-11-27-first-release-multicopter.md)): pre-release model-optimizer and block-bootstrap fixes landed, `pip` packaging (`spectra-plot>=0.4.2` bundled in `[app]` on Linux), CI and PyPI Trusted Publishing workflows, user guides under `docs/guide/`, `CHANGELOG.md`, and the 2-minute demo script and PX4 forum draft (`docs/release/0.1.0-demo-and-launch.md`) are ready for tagging `v0.1.0`.

**Crash investigation implemented, 2026-11-28** ([design](2026-11-28-crash-investigation.md)): two-stage onset detection with backtracking (`t_onset` vs `t_event`), pre-incident timeline, 9 evidence-backed suspects with temporal causality (`after_onset` downgraded to `secondary`), unfiltered physical model residual and per-rotor failure counterfactuals (`--model`), `spectra-flight crash` CLI command, ranked `FindingsPanel` ordering, SITL `--pattern crash` failure-injection harness, and user guide (`docs/guide/crash-investigation.md`).

**Fixed-wing Phase 1 (flight analysis & aerodynamics) implemented, 2026-11-28** ([design](2026-11-28-fixed-wing-analysis.md)): PX4 fixed-wing canonicals (`airspeed_validated`, `tecs_status`, `actuator_servos`), summary airspeed & stall margin, shared rate/attitude/oscillation/noise/limits tuning plus dedicated `tecs_tuning`, `FW_*` configured limits & TECS setpoint response, built-in fixed-wing default checks, energy-rate glide ratio & parabolic drag polar (`C_D0`, `k`, Oswald `e`, `(L/D)_max`, `V_bg`, `V_ms`), fixed-wing `stall_airspeed` crash suspect, and user guide (`docs/guide/fixed-wing.md`). Phase 2 (fixed-wing aerodynamic derivative model, hold-out validation, and simulator export) implemented in [2026-11-28-fixed-wing-model-export.md](2026-11-28-fixed-wing-model-export.md).

**VTOL Phase 1 & 2 implemented, 2026-11-29 / 2026-11-30** ([Phase 1](2026-11-29-vtol-analysis.md), [Phase 2](2026-11-29-vtol-model-export.md)): PX4 VTOL canonicals (`vtol_vehicle_status`, `tiltrotor_extra_controls`), subtype detection (`standard`, `tiltrotor`, `tailsitter`), phase segmentation (`hover`, `transition_to_fw`, `cruise`, `transition_to_mc`), runner-level phase dispatch (`hover.*` multicopter pass + `cruise.*` fixed-wing pass), tailsitter $+90^\circ$ body-frame adapter and standard VTOL hover pusher masking, dedicated `vtol_transition` analyzer, `when: phase == ...` check selection, built-in `checks_vtol.yaml`, VTOL summary/crash adaptations, phase-colored `TimelineWidget`, unified hover+cruise `type: vtol` physical model with cross-phase inertia transfer, hold-out validation, Gazebo/SIH export, and user guide (`docs/guide/vtol.md`).

**Multicopter power curve & vertical drag implemented, 2026-11-30** ([design](2026-11-30-drag-power-and-vertical.md)): multi-pack steady-level electric power curve (`power_curve`) with momentum-theory fit, hover power, non-extrapolated best-endurance and best-range speeds, 95 % block-bootstrap intervals, and `x="airspeed"` plots; axial climb/descent vertical drag (`vertical_drag`) using a three-tier thrust cascade (`--model` -> `vehicle.yaml` `thrust_curve` -> joint self-fit fallback), honest resolution, `CdA_z`/`Cd_z` via `reference_area_m2.top`, and VTOL hover phase support.

**Offline HTML report export implemented, 2026-11-30** ([design](2026-11-30-html-report-export.md)): standalone single-file HTML5 report (`spectra-flight report RESULTS.results.json` and `spectra-flight analyze --html`) built from `.results.json` + `.derived.npz` (+ optional `.ulg` raw topics), featuring zero external dependencies, SVG flight timeline, level-filterable findings, checks/proposals/crash/model/validation sections, and peak-preserving decimated vector SVG plots across all `PANEL_X` axes.

**Two-log comparison (`diff`) implemented, 2026-11-30** ([design](2026-11-30-two-log-diff.md)): `spectra-flight diff BASELINE CANDIDATE` compares any two `.ulg` or `.results.json` flights across PX4 parameter changes, check regressions/improvements, finding level shifts, and every catalogue measure (`delta` and `%`), with terminal tables, versioned JSON (`--out`), standalone offline HTML (`--html`), and CI gating (`--fail-on-regression`).

**Propulsion Core Component Catalog implemented, 2026-12-03** ([design](2026-12-03-propulsion-catalog.md)): offline, citation-backed YAML library of widely used COTS motors, ESCs, propellers, batteries, and official static bench tables (`engine/catalog`), with a two-tier propulsion physics solver (bench combo match + coupled steady-state motor/ESC/prop/battery quadratic solver), compatibility diagnostics, declarative `propulsion.components` / `propulsion.pusher` / `propulsion.derived_sources` in `vehicle.yaml` (explicit overrides always win), honest `catalog_bench` / `catalog_derived` provenance and grade caps into `model.yaml`, `vertical_drag`, fixed-wing/VTOL cruise guards, export manifests, and HTML reports, APC `.dat` and RCbenchmark/Tyto CSV offline importers, `spectra-flight catalog` CLI + `--catalog` overlay flag, interactive Propulsion Builder in `VehicleFileForm`, and user guide (`docs/guide/propulsion-catalog.md`).

**Future development notes (component catalog & model assembly):**
- Expand the hardware catalog beyond propulsion core to **servos** (speed/delay/torque limits for fixed-wing & VTOL control surfaces) and **standard airframe kits** (e.g., Holybro X500/S500 reference rotor geometries, areas, and mass/inertia priors).
- **Pre-flight model assembly:** synthesize a complete exportable `.model.yaml` (PX4 SIH, Gazebo, MATLAB/Simulink) directly from catalog components + airframe layout prior to first flight, then refine and validate it once flight logs arrive.

Later, in no fixed order: MCAP and ROS 2 data, helicopters, rovers, boats and underwater vehicles, transition fitting for VTOL, a PlotJuggler extension that reads the results file, Windows.

## Risks, open questions and calls made

Risks

- Spectra's Python Qt path may be too slow or missing linked axes. The spike tests this first; the fallback is a C++ shell on `QtRuntime`.
- A flight log cannot determine every coefficient. Without mass, rotor speed telemetry and deliberate maneuvers, parts of the model are known only as ratios. The app must say so plainly, or it will export models that look complete and are not.
- "Accurate in every other app" has a ceiling. Simulators differ in what they can represent, so the same model behaves a little differently in each. Each exporter states its losses, and the closed-loop comparison measures the result.
- Model and drag numbers can look precise and be wrong. Wind, sensor bias and poor excitation all shift them. Every value carries an uncertainty, and each method is validated in simulation, where the true values are known, before it is trusted on real logs.
- Fixed-wing and VTOL aerodynamics are much harder to identify than a multicopter. They need airspeed, dedicated maneuvers and careful flying, and tailsitter and tiltrotor airflow effects may stay as residual.
- Crash analysis is the hardest job to get right. It moves after the first release, shows evidence instead of a verdict, and is tested against failures injected in simulation where the true cause is known.
- Tuning and crash diagnosis are crowded, and research code for model identification exists. The difference here is the full workflow in one app: saved checks, an identified model with honest uncertainty, validation and export.
- PX4 renames topics between versions. One mapping table and a test log per supported version contain the damage.
- Scope. This is now a system identification tool as well as an analysis app, across several vehicle types, built by one person part-time. The order of work finishes multicopters first, and each stop point stands alone.
- Test data for fixed-wing, VTOL and less common frames is harder to find than for quadcopters. Simulation covers the gap only partly.
- Employer overlap. Identifying vehicle dynamics is close to the day job. Only public and personal vehicles go through the public project, and the employer's written clearance covers the public tool. Anything specific to work simulators, such as a Sphera exporter, stays out of the public repository unless that is cleared too.

Answered by Daniel

- **Export targets:** Sphera (the Unreal Engine 5 simulator from the work stack), PX4 SIH, Gazebo with PX4, and MATLAB/Simulink. The CasADi function moves to later candidates.
- **Equipment:** a scale for mass and center of gravity, and ESC rotor-speed telemetry on some flights but not all. No thrust stand or inertia rig, so yaw inertia and the rotor torque coefficient stay a ratio until a swing test or a thrust-stand torque figure exists. Fits must accept flights with and without rotor speed; where it is missing, rotor speed comes from the motor model.
- **Identification maneuvers:** sometimes. Most logs are ordinary flights, so the model must fit from them, and dedicated flights sharpen it. The maneuver list and the per-log excitation grade stay central.
- **Name:** spectra-flight, for the project, the repository and the pip package.
- **Employer:** a public flight-analysis and identification tool is cleared in writing. The limits under Constraints still apply.
- **PX4 versions:** 1.14 and later.

Still open:

- Sphera's vehicle model format, and whether its exporter may live in the public repository or must stay a private package that reads the public model file.

Closed

- Which export targets come first (closed 2026-11-27). The PX4 SIH and Gazebo exporters are built, and models exported to both were flown in closed loop with real PX4 ([record](2026-11-25-validation-export-multicopter-record.md)); Sphera and MATLAB/Simulink follow.

Calls made by Claude, to confirm or change

- Python with PySide6 for the app, not C++.
- pyulog for parsing, not Spectra's reader.
- A separate repository, spectra-flight, that depends on the published `spectra-plot` package, not a folder inside Spectra.
- ULog only in the first version.
- JSON for the results file.
- No gain suggestions in the first version. Proposed EKF2 drag parameters are the one exception, because they are measured values.
- Crash output is ranked candidates, not one cause.
- "All PX4 frames" is read as every job adapting to the vehicle type, staged: multicopter, then fixed-wing, then VTOL, with helicopters, rovers, boats and underwater vehicles later.
- Physical data comes from a vehicle file the user fills in. The app does not guess mass or areas.
- Drag is fitted with the same two-term model PX4's estimator uses for multicopters, and a standard drag polar for fixed-wing.
- The vehicle model is the center of the app, and crash investigation moves after the first release to make room for it.
- The model is physical with named coefficients, not a neural network.
- A coefficient the data cannot determine is reported as undetermined, never filled with a default presented as a result.
- The physics model matches reality as closely as practical and ignores simulator limits, as Daniel asked. Export goes first to PX4 SIH and Gazebo, then to Sphera and MATLAB/Simulink; that order is Claude's call. The Sphera exporter stays a private package until the employer clears it for the public repository.

## Left to the builder

Settled here so the builder does not need to ask:

- Time base: seconds from the start of the log, converted once in the reader from ULog microsecond timestamps. Signals keep their native sample times; analyzers resample only where they compare two signals.
- Data into plots: the app passes NumPy arrays to Spectra in-process. No files or sockets between the app and the plots.
- Test data: public logs from the PX4 Flight Review site and runs from PX4 simulation, including its failure injection for crash cases. No private logs in the repository.
- Python 3.10 or later, with pyulog, NumPy, SciPy, PyYAML, PySide6 and spectra-plot.
- Every analyzer has unit tests on synthetic signals with a known answer, plus one regression test per public log.

The builder's own choices:

- The fitting method for drag and for the wind solved alongside it, and the rules that grade a result. The method for estimating step response from flight data. Deconvolution of setpoint and response, as PX4 Flight Review does, is the suggested starting point.
- The exact fields of the results file beyond those listed under Architecture, and the binary format for derived signals.
- The grammar of the `when` clause, kept as small as the default checks need.
- How flight segments and the abnormal-end moment are detected, and the thresholds in the default check set.
- App layout details, keyboard shortcuts and theme, following Spectra's plain engineering look with few colors.
- Packaging beyond pip.
