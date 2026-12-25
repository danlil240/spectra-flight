# Dynamics and identification roadmap

**Status: updated 2026-12-21.** All software-deliverable milestones (M1–M5, M6.1–6.3, M7.1–7.2, M8.1–8.2/8.4) are implemented and verified on `i9` (including GNU Octave `< 1e-9` equivalence and committed 3-tier M2.5 baseline). On 2026-12-19, root-cause fixes across multicopter and fixed-wing (`SIM_GZ_EC_MIN` normalization, gated `speed_x_vx`/`speed_y_vy`, `gz-x500.yaml` benchmark geometry, mean-preserving asymmetric motor probe + bootstrap CI shift, `damp=0` consistency refit when unconstrained damping is negative, hover-retaining `z` weights, yaw-only exclusion in per-log delay, OE zero-weight trim preservation, PX4 v1.12 `actuator_controls_0` fallback, `CA_SV_CS*_TYPE=15` single-channel aileron mapping, causal `IMU_DGYRO_CUTOFF` matched FW filtering, and `NaN` stopped-motor unpowered glide detection) cut `sitl:gazebo_x500` strict error from `152.9%/132.4%` to `21.9%/34.7%` Level-1 (`21.1%/28.7%` cond) and **`20.3%/17.1%` strict** (`19.7%/16.6%` cond) with `--refine-oe` and thrust bias from `-10.15%` to `+0.01%`, restored `real:eschmann_all4` `tau_m = 19.49 ms`, lowered `real:eschmann_holdout_65` thrust bias from `+10.36%` to `+1.43%`, and enabled high-rate 240 Hz PX4 v1.18 SIH fixed-wing & standard VTOL cross-flight benchmarking. On 2026-12-20, closed-loop 2SLS rate-setpoint IV was added to `fixed_wing.py` (with Cragg-Donald gating, block-sum bootstrap, and `min(R²_iv, R²_rate)` grading), improving `sitl:fw_sih` roll from `19.62% / 15.75%` (C/C) to **`16.23% / 11.17%` (A/A)**, improving `sitl:vtol_sih` roll conditional from `16.38%` (B/B) to **`15.30%` (A/A)**, and newly identifying both `sitl:fw_sih` pitch (`1.65 (C) / 5.60 (C)`) and `sitl:vtol_sih` pitch (`0.42 (A) / 3.54 (A)`) with zero regressions across all 3 standard benchmark tiers. A 21-log real/SITL audit (11 existing real logs + `standardplane_model.ulg` confirmed `PX4_SITL` v1.12 + 9 newly fetched PX4 Flight Review v1.14–v1.17 hardware logs) passed with **zero analyzer crashes**, validating `vtol_transition` across all 3 VTOL subtypes and uncovering 3 real `esc_status >= 50 Hz` logs (`447004e3` 198.2 Hz, `7298cf23` 194.7 Hz, `a41fb90e` 60.9 Hz). M6.3 (`esc_status` rotor-RPM/V/I/T ingestion with `actuator_function` slot mapping and per-ESC fresh timestamp extraction, direct RPM identification of `tau_d` / `tau_m_up` / `tau_m_down` / `u -> omega` curve in `esc_motor.py`, `omega^2` thrust/torque regressors in `fit.py` at `>= 50 Hz` per-motor RPM, and `summary.esc_dropouts` / `summary.esc_rpm_tracking` health checks) is implemented and verified on all 3 real logs (`447004e3` hover `R²=0.9903`, `tau_d=1.7 ms`, `tau_m=31.5 ms`; `7298cf23` `R²=0.9970`, `tau_d=1.4 ms`, `tau_m_up=38.7 ms` / `tau_m_down=56.5 ms`, `1.6%` tracking RMS; `a41fb90e` DroneCAN 8 hover motors `R²=0.9336`, `tau_m_up=112.8 ms` / `tau_m_down=452.2 ms`, `5.4%` tracking RMS). On 2026-12-21, external online verification against UZH RPG NeuroBEM (247 Vicon segments, 13 unseen flights: thrust `+0.70%` / `R²=0.9705`, drag `R²=0.9489` unseen, wind `< 0.32 m/s`), NTNU Babyshark 260 VTOL (published thesis ground truth: all 14 aero derivatives right-signed, `servo_lag` auto-identified `20 ms` vs. `28 ms` truth), and 18 newly fetched real PX4 v1.14–v1.17 logs (`mc_sysid`, `fw_hi_autotune`, `fw_minitalon`, Dragonfly tailsitter) uncovered and resolved five bugs: fixed-wing airframe classification guard (`vehicle.py`), rigid-body coupling `COUPLING_MIN_DR2`/`COUPLING_MAX_UNCONSTRAINED` gates (`coupling.py`), gated first-order `servo_lag` identification (`fixed_wing.py`), `MIN_ESC_RPM_LAG_S = 0.003` guard rejecting un-lagged Gazebo command-echo `esc_status` (`fit.py`), and `R²`-guarded Level-2 output-error refinement enabled by default in `build_model` (cutting `sitl:gazebo_x500` pitch `34.68% -> 17.12%`, `real:eschmann_holdout_65` `128.3/94.3/101.2% -> 70.8/53.5/93.6%`, and `real:mc_sysid` `65.8/85.5% -> 33.9/46.6%` with zero regressions across all 3 tiers). Later on 2026-12-21, OE shooting-segment decimation (`max_rate_hz=100.0`) plus motor-torque/damping caching sped up `refine_output_error` by `3.7–17.4x` (cutting CI wall-clock from `47m29s` to `28m04s`), and M4.5 was resolved via **gated angular-momentum rotor spin-up yaw inertia (`yaw_inertia = J_r * omega_max / I_zz`, rad/s)** integrated without differentiation ($h = r - k_{\text{spin}} M_{\text{spin}}$) across `output_error.py`, `fit.py`, `build.py`, `validation.py`, `dynamics.py`, and MATLAB exports (Octave `< 1e-11` exact): cutting `sitl:gazebo_x500` strict yaw **`8.45% -> 3.24%`** (`2.80%` cond), keeping `sitl:sih_stock` at `5.20%` (zero false positive), improving `real:eschmann_holdout_65` (`93.61% -> 92.93%` strict, `91.40% -> 90.48%` cond) and `real:mc_sysid` (`83.1% -> 82.6%` strict, `82.6% -> 81.2%` cond), and raising excited real yaw acceleration `R²` from `0.37 -> 0.87` (`log_66`). Remaining open gaps (measured mass+inertia replay, rotor polar inertia `J_r` + motor `Kv/R/I0`, VTOL transition with known geometry, sustained high-speed MC drag sweeps, and unpowered FW glides) are itemized under "Real-flight validation audit (2026-12-20)".

**Update 2026-12-25:** `tau_d` and `servo_lag` are now simulated and exported, `not_modelled` follows the fit, the `tau_m = 0` collapse on the Eschmann logs has a cause and a fix, and the output-error refinement has a per-axis over-damping guard. The baseline is regenerated. See "Wiring and estimation fixes (2026-12-25)".

This plan answers an outside review of the v0.2.2 dynamics ("what can we do better?"). Every claim in it that matters here was checked against the code of v0.2.2 plus that fix. The order below follows the code, not the review: some suggestions moved up, some shrank, and some wait for data. Each milestone gets its own design and step-by-step plan before work starts. The target physics is already written in [physics-model.md](../design/physics-model.md) and is not repeated here.

## The short version

1. **M1: make the exports provably equal to the model.** The damping bug survived because no test runs an export.
2. **M2: make validation say what it re-fitted.** Otherwise later improvements cannot be measured honestly.
3. **M3 and M5 together: linearization, and fixed-wing wind, sideslip and lateral derivatives.** Both matter equally to Daniel (2026-12-13). They share a release, because M5 makes the lateral modes of M3 meaningful.
4. **M4: observability, then better multicopter dynamics.** The observability half (M4a) comes before M5, to show what the data can support before adding parameters.
5. **M6 to M8: propulsion, output-error fitting, component-based VTOL.** Larger, and each one has an entry condition.

The biggest gap is not code. None of the seven public test logs fits at grade B or better on all axes (`README.md:155`), and no real flight has been replayed on a model of its own vehicle. One well-excited flight of a vehicle with known mass and inertia (high-rate logging, doublets on each axis, climbs) would tell us more than any single item below. It can be flown in parallel with M1. Public logs that come close are listed under "Public flight data".

## What the check found

| Review claim | Result | Evidence |
|---|---|---|
| MATLAB damping sign is wrong | True, fixed | `0014b04`; confirmed by running the export in MATLAB |
| Multicopter fit has no `qr`, `pr`, `pq` terms | True, and the fixed-wing fit too | `analyzers/model/fit.py:8`; the MATLAB export does include them |
| One motor lag for speeding up and slowing down | True | `analyzers/model/fit.py:199`; `export/gazebo.py:193` writes the same value twice |
| Fixed-wing angle of attack ignores wind | Partly | `analyzers/model/fixed_wing.py:393`; airspeed and dynamic pressure already use logged airspeed |
| Validation re-estimates trims | True when the model file has none | `validation.py:1498`; also wind and bias for drag |
| Validation takes `V_ref` from the flight | Only when the model file has none | `validation.py:1490` |
| Vertical force uses ground velocity | True, a known choice (record R-3) | `validation.py:1430` |
| No correlation or sensitivity analysis | True | The bootstrap keeps only percentiles |
| Thrust ignores airspeed | True | The APC importer keeps only static rows |

Found during the check, not in the review:

- **The test generators omit the cross terms too** (`tests/synth.py`, `tests/synth_fw.py`), so synthetic tests cannot notice that they are missing from the fit.
- **The Gazebo fixed-wing export probably has no pitch or yaw stiffness.** Both tails get a lift slope of zero and the wing acts at x = 0 (`export/gazebo.py:713`), yet the manifest says `M_alpha` is represented "approximately via wing/tail geometry". This is from reading the code; it has not been simulated.
- **The rotation equations exist in about eight places**: two fits, two integrators, three MATLAB texts and the test generators.

## M1. One reference model, and exports tested against it

**Goal:** a wrong sign or a missing term in an export fails a test.

| # | Work | Where |
|---|---|---|
| 1.1 | `f(x, u, wind, rho, p) -> xdot` in plain NumPy for multicopter, fixed-wing and VTOL, taking the existing `Physical`, `FWPhysical` and `VTOLPhysical` | new `engine/dynamics.py` |
| 1.2 | Run each exported `_dynamics.m` at about 200 random states and compare with 1.1 | new test; GNU Octave in CI, MATLAB when present |
| 1.3 | Compare 1.1 with the fit's own `predict` for the terms they share | `tests/engine` |
| 1.4 | Add `omega x I omega` to the synthetic generators, behind a switch | `tests/synth.py`, `synth_fw.py`, `synth_vtol.py` |
| 1.5 | Measure pitch and yaw stiffness and damping of the Gazebo fixed-wing export. Fix the tail geometry, or correct the manifest note | `export/gazebo.py` |

**Done when:** relative error in 1.2 is below 1e-9 for all three types and all VTOL subtypes, and putting the old damping sign back makes 1.2 fail.

**Scope limit:** this is a reference, not the "unified dynamics engine" the review proposes. Fits and validators keep their own vectorized code. Moving them onto it is decided after M3, once 1.3 shows whether the duplication really causes errors.

## M2. Validation that states its own assumptions

**Goal:** a score cannot look better than it is without saying why.

| # | Work |
|---|---|
| 2.1 | Structured fields in `.validation.json` for every quantity taken from the scored flight: trims, `V_ref`, wind, accelerometer bias, each with value and source. Today this is mostly a text note, the bias is not mentioned, and the VTOL note omits trims |
| 2.2 | A strict mode that re-fits nothing. Report both scores side by side |
| 2.3 | Error against horizon at 1, 2, 5 and 10 s, reported but not graded |
| 2.4 | Use the estimated wind for the vertical channel when the fit used it |
| 2.5 | A benchmark command that writes one table over the public and SITL logs: grade, strict score and horizon curve per axis. Commit the baseline |

**Done when:** the 2.5 baseline is committed. Every later milestone reports its change against it.

**Difference from the review:** grades stay on 1 s windows. `design.md:210` chose that because an open-loop multicopter drifts however good the model is. The longer horizons are for comparing models, not for pass or fail.

**Already exists:** closed-loop replay for multicopters in SIH and Gazebo. Fixed-wing and VTOL replay stay out of this milestone.

## M3. Trim, linearization and stability

The review put this last (v0.8.0). It only needs 1.1, so it moves up and runs alongside M5. Longitudinal and hover results come first; the lateral modes are switched on when M5 delivers the sideslip derivatives.

| # | Work |
|---|---|
| 3.1 | Trim solver: hover, level cruise at a given airspeed, steady climb and turn (`scipy.optimize`) |
| 3.2 | A and B by central differences on a 3-parameter attitude error, not on the quaternion, so there is no false mode |
| 3.3 | Eigenvalues, damping, natural frequency and mode labels where the model contains the mode |
| 3.4 | Output: a CLI command, a JSON file, and A and B in the MATLAB export |

**Done when:** the eigenvalues match MATLAB's numerical linearization of the same export, and an analytic hover case matches by hand.

**Limit to state in the output:** without sideslip derivatives (M5), Dutch roll and spiral modes are meaningless and must be refused, not printed. LQR, MPC and gain scheduling are left to MATLAB or python-control, which can use the exported A and B.

## M4. Observability, then multicopter dynamics

### 4a. Observability first

| # | Work |
|---|---|
| 4.1 | Keep the joint bootstrap draws and report the parameter correlation matrix. Cheap: the draws are already computed together |
| 4.2 | Scaled sensitivity matrix and its SVD: condition number and the weakest parameter combinations by name |
| 4.3 | Turn 4.2 into advice: which maneuver would separate the parameters |

**Done when:** on a synthetic gentle flight it names the `tau_d`/`tau_m` pair as poorly separated, and on an excited one it does not.

### 4b. Then the terms, each behind a measurement

| # | Term | Approach | Build it only if |
|---|---|---|---|
| 4.4 | Cross-coupling | See below | `qr`, `pr`, `pq` explain a visible part of the residual on real logs |
| 4.5 | Rotor spin-up reaction on yaw | One extra yaw regressor from the rate of change of estimated rotor speed. Net rotor momentum is near zero in hover, so the gyroscopic part comes later | It lowers the strict yaw error in 2.5 |
| 4.6 | Separate rise and fall times | One more nonlinear parameter in the outer search. Verify on a simulated vehicle with different up and down constants | 4.2 says the two can be separated at the log's rate |

**Cross-coupling needs fewer unknowns than the review suggests.** It proposes three free coefficients. They are not independent: for any inertia, `Cx + Cy + Cz + Cx*Cy*Cz = 0`. The fit also already gives `Ixx/Iyy = eff_y/eff_x`. Only one unknown is left, `Izz/Ixx`, and none when the vehicle file gives the inertia. So: use a known offset when inertia is given, one shared parameter otherwise. Three free coefficients would mostly fit noise.

The effect is also likely small in gentle flight. With a coefficient near 0.8 and two rates of 1 rad/s it is about 0.8 rad/s². Measure first.

The code change for 4.4 is in `fit.py`: the two-columns-per-axis assumption in `_solve`, `_iv_sums`, `_two_stage` and `first_stage`, plus `predict` and the per-axis integrators in `validation.py`. The measured-rate products also need instruments.

## M5. Fixed-wing aerodynamics with wind

| # | Work |
|---|---|
| 5.1 | Shared air-relative velocity: logged EKF wind first, ground velocity as a marked fallback. Joint wind estimation only if the logged wind proves too poor |
| 5.2 | Compute sideslip, with its uncertainty from the wind estimate |
| 5.3 | Side force `C_Y_beta`; then `C_l_beta` and `C_n_beta` |
| 5.4 | Cross-axis terms: aileron to yaw, rudder to roll, roll rate to yaw, yaw rate to roll |
| 5.5 | Lift from elevator and pitch rate |
| 5.6 | Instruments for closed-loop flights, as the multicopter fit has. The fixed-wing fit is plain least squares today |
| 5.7 | Carry the new terms into `dynamics.py` and all exporters |

Each term switches on only when the M4 observability check supports it, and is otherwise "not determined", as today.

**Where wind matters most:** sideslip. In straight, level flight a steady horizontal wind barely changes the angle of attack computed from ground velocity. It does in climbs and banked turns. So 5.1 is mainly needed for 5.2 onward, and should not be expected to change `C_L_alpha` much on level flights.

**Done when:** synthetic flights with wind recover the derivatives within their 90 % intervals, and Dutch roll frequency from M3 matches the synthetic truth.

**Later:** stall. It needs flights that stall on purpose.

## M6. Propulsion

| # | Work | Needs |
|---|---|---|
| 6.1 | Keep all airspeed rows of the APC data: `C_T(J)` and `C_Q(J)` in the catalog | Nothing; the importer drops them today |
| 6.2 | Airspeed-dependent pusher thrust for fixed-wing and VTOL cruise | 6.1 |
| 6.3 | Read `esc_status` rotor speed and use it as an input | Logs at 50 Hz or more, the existing project rule |
| 6.4 | Rotor speed as a state with motor `Kv`, `R`, `I0` from the catalog | 6.3, and rotor inertia, which the catalog has for no motor or propeller |

6.1 and 6.2 are worth doing for cruise. 6.3 and 6.4 wait for suitable logs. Motor inductance is left out: it acts in well under a millisecond.

## M7. Output-error refinement

| # | Work |
|---|---|
| 7.1 | Simulate over short windows and match measured rates and velocity, starting from today's fit (`scipy.optimize.least_squares`) |
| 7.2 | Priors from the catalog and vehicle file as extra residuals. This is the useful part of "Bayesian estimation" |
| 7.3 | Multiple shooting with CasADi and IPOPT as an optional extra, never a core dependency |

**Entry condition:** M2's strict score shows error that M4 and M5 did not remove. The multicopter design kept output-error fitting for exactly that case.

**Done when:** it beats the current fit on strict hold-out score on at least half of the benchmark logs. If not, it is not merged. Go to 7.3 only if 7.1 fails to converge.

**Dropped:** full posterior sampling (MCMC). The block bootstrap plus 7.2 gives the same practical answer for far less compute.

## M8. Component-based VTOL

Replace the commanded `blend` input of the MATLAB export with rotors, wing strips and body evaluated in their local airflow, as in `physics-model.md`, "Lifting surfaces" and "VTOL: tilt, slipstream and transition".

| # | Work |
|---|---|
| 8.1 | Strip wing over the full angle range, flat plate after stall, in `dynamics.py` |
| 8.2 | Slipstream on immersed strips. Tailsitter first: in hover its elevons work only through it |
| 8.3 | Compare with hover and cruise fits at both ends, then score real transitions |
| 8.4 | Export to MATLAB, keeping the blended model as an option |

**Entry condition:** a real transition log of a vehicle with known geometry. Without one, the result is a plausible simulation and not an identified model.

**Done when:** with no `blend` input it reproduces both end models within their validation error, and it beats the blended model on transition segments.

## Order and releases

| Release | Contents | Depends on | Size (estimate) |
|---|---|---|---|
| v0.2.3 | MATLAB damping fix | none | done |
| v0.3.0 | M1, M2 | none | medium |
| v0.4.0 | M4a, then M3 and M5 in parallel | M1, M2 | large |
| v0.5.0 | M4b | M2, M4a | medium |
| v0.6.0 | M6.1, M6.2, M7.1, M7.2 | M2 to M5 | large |
| later | M6.3, M6.4, M7.3, M8 | suitable logs | large |

Heavy runs (full suite, fits, benchmark, SITL) go to the i9-12900K through its job queue. It has no checkout of this repository or Python environment yet, so setting that up comes before M1.

## Public flight data

Searched on 2026-12-13. Only the Eschmann logs were downloaded and fitted; for the rest, pages, READMEs and listings were read.

| Data | What it offers | What is missing | Use |
|---|---|---|---|
| [Eschmann et al. 2024](https://github.com/arplaboratory/data-driven-system-identification), `logs_large/`, 4 PX4 `.ulg`, 58 MB, MIT | 3.35 kg quadrotor, rotor positions given in the notebook, flights made to excite thrust, roll and pitch, and yaw | Measured inertia. The authors estimate it, and set `Izz` to 1.832 times the mean of `Ixx` and `Iyy` | **First choice.** M2 benchmark, M4, and the open real-vehicle replay check |
| [ETH data-driven-dynamics](https://github.com/ethz-asl/data-driven-dynamics), `resources/standardplane_model.ulg`, 6 MB, BSD-style licence | A fixed-wing PX4 v1.12 log used for identification | Confirmed `hw=PX4_SITL` (simulated, not real flight); no mass or inertia | Quick trial of legacy PX4 v1.12 fixed-wing fit |
| [FunCub, Zenodo 23079517](https://zenodo.org/records/23079517), 0.2 MB, CC BY 4.0 | Fixed-wing elevator, aileron and rudder responses with angle of attack and sideslip | Not a ULog; the README says the signals were adjusted with the aircraft's aerodynamic model, and gives no mass or inertia | Method check for the M5 lateral derivatives |
| [PX4 public logs](https://docs.px4.io/main/en/dev_log/flight_log_analysis_statistical) | Bulk download with filters for airframe type and flight mode | Mass, inertia, geometry, planned maneuvers | Search for VTOL and tailsitter transitions |

Not suitable: [IDF-DS](https://zenodo.org/records/16992975) (fixed-wing, CSV, no airframe data stated), the [lift+cruise VTOL set](https://ieee-dataport.org/documents/vtol-dataset-flight-logs-liftcruise-vtol-uav-data-driven-system-identification) (ArduPilot, no identification maneuvers, subscription) and the [PolyU tailsitter set](https://ieee-dataport.org/node/9587) (hover only, subscription).

No public log was found with measured inertia, and none with a tailsitter transition and known geometry. An own flight is still needed for both.

### First result: the Eschmann logs (v0.2.3, 2026-12-13)

The logs are in `spike/logs/eschmann2024` (git-ignored), with the vehicle file and the scripts used.

- **v0.2.3 refuses them as they are:** "no in-air time above 3 m". They carry no arming or land-detector topic, although the vehicle flew 4 to 6 m high. A scratch wrapper added the flight state from height, in memory. The propeller diameter in the vehicle file is an upper bound, set only to lower the height limit to 1 m.
- **Thrust is good:** bias of +0.8 % on log 65 and -4.0 % on log 64, each held out of its fit.
- **Roll, pitch and yaw fail:** held-out error 0.70 to 1.15, against 0.3 for grade C. Roll and pitch damping came out negative and were refused.
- **The data is not the reason for roll and pitch.** A simple band-passed regression fitted on log 64 explains 86 to 89 % of the roll and pitch acceleration of log 65, and 88 to 93 % the other way round.
- **The delay and lag split is wrong.** The joint fit chose 38 ms of pure delay and no motor lag.

### Why roll and pitch fail (2026-12-14)

**The model lacks the moment of the air flowing across the rotors** (speed stability: roll acceleration against sideways speed, pitch acceleration against forward speed).

- On logs 64 and 65 the unexplained slow torque follows the vehicle's own speed, with fitted slopes of about -2.2 to -2.7 rad/s^2 per m/s in roll and +2.1 to +2.3 in pitch.
- On a synthetic flight with a moment of that size and true damping of +0.8 1/s, the fit returns -0.6 to -0.9 1/s, **with rate setpoints as instruments too**. With the term added to a least-squares fit, +0.79 to +0.87. So any multicopter fit with such a moment gets its damping wrong, not only these logs.

**The term is now in the fit, and these logs improve only where they move enough.** Each log fitted alone, log 64 (the one flown hardest) goes from -1.7 and -1.0 1/s of damping to +0.3 and +0.5, and from 29 ms delay and 12 ms lag to 17 ms and 34 ms. In the joint fit without the propeller diameter the damping goes from -1.45 and -1.15 to -0.64 and -0.66, with 96 % of pitch's moment kept though it is too uncertain to grade. With the diameter both moments grade C (-1.23 and 0.88), and the damping is still not determined.

**On Gazebo's x500, whose moment is known (0.60 rad/s^2 per m/s), the fit gives -0.64 and 0.57**, and most of the negative damping the validation record left open there is gone (-0.65 and -0.90 to 0.02 and -0.33 1/s, where the truth is 0).

**It is not enough for a grade.** With the propeller diameter, the 1 s window error is 0.72 in roll and 1.43 in pitch on held-out log 64, and 0.66 and 0.63 on held-out log 65. Grade C needs 0.3. (An earlier version of this text quoted 0.54 to 0.50 and 0.58 for log 65: that is the angular acceleration error, which is not the one graded.) An earlier test that forced the term in on every fit reached 0.53 to 1.02.

**Not explained: the missing lag in the fit of all four logs.** With the term it is still 38 ms delay and no lag (anything from 37.5 to 40.5 ms fits as well) in the 8 Hz band. Logs 63 and 66 hold little roll and pitch motion and pull the shared fit. With roll and pitch fitted only on logs 64 and 65, the lag comes back (24 ms delay and 20 ms lag), but the held-out error does not fall consistently: pitch improves on both logs, roll improves on log 64 (0.64 to 0.53) and worsens on log 65 (0.62 to 0.75).

**Update 2026-12-25: one cause is the search, not the data.** `_outer_fit` warm-starts Nelder-Mead from a nearby optimum (the fit without speed stability, which sits at `tau_m = 0`) and could stay there. It now also searches from the coarse-grid optimum when the two starts are far apart, and keeps the lower cost. Reported from i9: `[63, 64, 66]` goes from 40.2 ms delay and 0 ms lag to 26.5 ms and 17.3 ms, and all four logs give 23.1 ms and 20.2 ms. Logs 64 and 65 fitted alone agree with that (about 24 ms and 20 ms). Log 66 alone, which is yaw only, still gives 69.2 ms and 0 ms.

Ruled out: yaw pulling the shared time constants (without yaw the result is 42 ms and 1 ms), a search that stops early (a fine grid finds the same optimum), a constant wind (it does not change log 66), and a high-pass filter (the answer moves with the cutoff, and on synthetic flights it does not recover the truth).

**What this adds to the plan, before 4.4 to 4.6:**

| # | Work | State |
|---|---|---|
| 4.0a | Find the flight from motor commands and height when the state topics are missing, and say so | Done on `fix/motor-lag-and-flight-detection` |
| 4.0b | Add the velocity moment to roll and pitch: fit, model file, prediction, validation and the exporters | Done on the same branch (Daniel, 2026-12-14). SIH and Gazebo cannot hold it and say so |
| 4.0c | Fit each axis only on the flights that excite it | Tested, not adopted: the lag returns, the held-out error does not improve consistently |
| 4.0d | Do not grade the thrust as if the curve were known when it is only held | Done (`feat/roadmap-next`: capped at grade C with explicit reason) |
| 4.5 | Rotor spin-up reaction on yaw | **Done** via gated angular-momentum OE (`yaw_inertia = J_r * omega_max / I_zz`, `h = r - k_spin * M_spin`, no differentiation in integration). Earlier unfiltered Level-1 OLS attempt failed the M2.5 gate, whereas the angular-momentum OE formulation cuts `sitl:gazebo_x500` strict yaw `8.45% -> 3.24%`, stays silent on zero-inertia `sitl:sih_stock`, and improves `real:eschmann_holdout_65` (`93.61% -> 92.93%`) and `real:mc_sysid` (`83.1% -> 82.6%`) |

On 4.0d: with the branch's flight detection and the 1 m height limit, the four logs' commands span 0.398 of their range, just under the 0.40 the thrust curve needs. The curve is held linear, the thrust per kg comes out at 5.66 m/s^2 and still grades B. With a curve of 0.8 the same samples give 9.78 and fit better (R2 0.84 against 0.68).

## Real-flight validation audit (2026-12-20)

Audited all **21 logs** on `i9` (zero analyzer crashes across all 21):
- **11 existing real logs:** 7 public PX4 v1.16 logs (`~/data/spectra-flight/spike/logs/`) + 4 Eschmann 2024 v1.14 logs (`~/scratch/spectra-flight-eschmann-20261213/logs/`).
- **1 legacy FW reference log:** `standardplane_model.ulg` (confirmed **`hw=PX4_SITL`**, PX4 v1.12.0, airframe `1030`, max speed `21.6 m/s`).
- **9 newly downloaded public PX4 Flight Review v1.14–v1.17 real-hardware logs** (`~/data/spectra-flight/public-real-20261220/`, 246 MB, sourced from `https://cdn.logs.px4.io/dbinfo.json`):

| Log ID (prefix) | Airframe / FW / HW | Duration / Speed | Key findings (`drag`, `battery`, `esc_status`, `vtol_transition`, `fw` IV) |
|---|---|---|---|
| `a41fb90e` | Standard VTOL (`13000`, 10 rotors), v1.16.0, `PX4_FMU_V6X` | `199.5 s`, `23.3 m/s` TAS | **`esc_status` 60.9 Hz** (8 active motors). Transitions: front `11.63 s` / `0.01 m` loss / `20.65 m/s` (`0.990×`), back `10.01 s` / `4.23 m` exc, 0 aborts. Cruise FW IV: roll `-0.0258 (B)` / damp `0.302 (B)` (`R²_rate=0.86`), pitch `0.0064 (B)` / damp `0.194 (B)` (`R²_rate=0.67`). Hover refused honestly (rotor cant `10° > 5°`). |
| `d9e06d23` | Standard VTOL (`13000`, 5 rotors), v1.15.4, `PX4_FMU_V5` | `159.4 s`, `27.0 m/s` TAS | Battery `18.94 V` med (`23.0%` span, `I max 95.1 A`). Transitions: front `10.80 s` / `6.77 m` loss / `19.25 m/s` (`0.967×`), back `4.60 s` / `1.02 m` exc, 0 aborts. Hover `thrust_bias = -1.37%`. Cruise FW IV: roll `-0.0768 (C)` / damp `0.472 (C)`, pitch `0.0726 (C)`. |
| `4014c187` | Tiltrotor VTOL (`13100`), v1.17.0, `CUAV_NORA` | `349.6 s`, `68.8 m/s` ground | Transitions: front `13.26 s` / `4.55 m` loss, back `33.53 s` / `17.04 m` exc, 0 aborts. `airspeed_validated` present at 5 Hz with all-`NaN` fields (edge-case message fixed in `fixed_wing.py`). |
| `447004e3` | Tailsitter VTOL (`13200`, 4 rotors), v1.16.2, `PX4_FMU_V6X` | `217.0 s`, `27.7 m/s` TAS | **`esc_status` 198.2 Hz** (4 active motors, ~42.3k nonzero samples). Transitions: front `2.77 s` / `2.16 m` loss / `16.67 m/s` (`0.984×`), back `1.71 s` / `1.51 m` exc, gimbal-lock-free `max_roll=34.7°`, 0 aborts. Hover `lag_total=49.7 ms`, `thrust_bias = +1.89%`. |
| `3f5f3c89` | Standard Plane (`2100`), v1.16.1, `PX4_FMU_V6X` | `278.9 s`, `25.4 m/s` TAS | Servos @ 10 Hz, 0 s unpowered glide (`drag.fw.grade=0`). FW IV: roll `0.118 (B)` / damp `0.960 (B)` (`F=88.6`, `R²_rate=0.77`); yaw fell back to OLS on `rho²=0.037 < 0.04` (misleading `F=26.0 < 20` note fixed in `fixed_wing.py`). |
| `bab612e5` | Flying Wing (`3000`), v1.15.0, `PX4_FMU_V5` | `254.4 s`, `24.4 m/s` TAS | Servos @ 10 Hz, glide polar RMS `0.73 m/s > 0.60 m/s` (`drag.fw.grade=0`). FW IV: roll `-0.410 (B)` / damp `1.036 (B)` (`F=141.7`, `R²_rate=0.80`). |
| `e55b0c9f` | Quad (`4001`), v1.16.1, `PX4_FMU_V6X` | `103.3 s`, `11.7 m/s` ground | High-speed mission: `thrust_per_kg=6.59 (C)`, `lag_total=43.7 ms (C)`, `roll_eff=51.8`, `yaw_eff=9.1`. Battery span `1.3% < 2%` (holds `c=0`); `drag.grade=0` (no sustained steady sweep). |
| `7298cf23` | Quad (`4001`), v1.16.1, `PX4_FMU_V6C` | `113.3 s`, `1.95 m/s` ground | **`esc_status` 194.7 Hz** (4 active motors, ~14.5k nonzero samples); flight stayed below 3 m height threshold. |
| `d54563d6` | Quad (`4001`), v1.14.0, `HKUST_NXT_DUAL` | `139.3 s`, `9.50 m/s` ground | SysID test: `thrust_per_kg=7.10`, `hover_cmd=0.345`; 0.1 s steady level flight (`power_curve` N/A), `drag.grade=0`. |

**Coverage summary vs existing 11 real logs:**
- **Battery sag (`c`):** Existing `47d788e6` (`19.8%` V span, `I med=26.4 A, max=48.1 A`) resolves `c = 1.242 (C)`; `34d336ff` (`17.6%`) and `0e913883` (`27.5%`) pin `c = 0 (C)`; `e55b0c9f` (`1.3% < 2%`) holds `c = 0`.
- **M6.3 (`esc_status >= 50 Hz`):** Implemented and verified on all 3 real `esc_status` logs on `i9` (`447004e3` 198.2 Hz / 266 Hz hover, `7298cf23` 194.7 Hz / 202 Hz, `a41fb90e` 60.9 Hz topic / 20 Hz per-ESC DroneCAN). M6.4 still awaits matched rotor inertia `J_r` + motor `(Kv, R, I_0)`.
- **High-speed multicopter drag:** Existing max speed was `4.26 m/s` (`log_64`); `e55b0c9f` hits `11.7 m/s` and `d54563d6` hits `9.5 m/s`, yet none sustain multi-speed steady legs long enough for a graded `drag.grade` A/B/C fit.
- **M8.3 (Real VTOL transitions):** Previously 0 real logs; now **4 real transitions across all 3 VTOL subtypes** run with zero errors (Standard `a41fb90e` & `d9e06d23`, Tiltrotor `4014c187`, Tailsitter `447004e3`).
- **Real fixed-wing:** `3f5f3c89` & `bab612e5` confirm FW IV recovers Grade B roll damping on real hardware even at 10 Hz servo rate (holdout error remains 54–68% due to 10 Hz servo logging).

### Gaps that still require Daniel's own hardware flights

1. **Measured inertia real-airframe replay:** No public log supplies measured mass + CAD/pendulum `(I_xx, I_yy, I_zz)`.
2. **M6.4 electromechanical rotor-speed state:** Requires matched rotor+propeller polar inertia `J_r` and motor `(Kv, R, I_0)` alongside `>= 50 Hz` `esc_status` RPM logging.
3. **M8.3 component-vs-blended transition scoring:** Requires a real transition log with known wing area/span, rotor positions, mass, inertia, and elevon/nacelle telemetry (the 4 public logs lack vehicle geometry).
4. **Sustained steady-speed drag & glide polars:** Multicopter steady legs across `4–15 m/s` (for `drag.grade` A/B and `power_curve`) and calm-day unpowered straight fixed-wing glides across 3+ airspeeds (for `C_D0`, `k`, `(L/D)_max`).
5. **High-rate fixed-wing doublets (`>= 100 Hz` `actuator_servos`):** Public PX4 FW autotunes log `actuator_servos` at only 10 Hz; roll/pitch/yaw doublets at `>= 100 Hz` are needed for Grade A/B cross-flight validation on real fixed-wing airframes.

## Wiring and estimation fixes (2026-12-25)

**State:** the code is changed and tested, and `benchmarks/baseline.json` is regenerated from it (2026-12-25).

A review of what `dynamics.py` simulates against what the fit identifies found terms that were fitted and scored but not simulated or exported. Those were wired first. A residual regression on the Eschmann logs then showed where the remaining real-flight error comes from, and two estimation fixes followed.

**Where the figures come from:** the errors and lags in "Results against the baseline" are those of the regenerated baseline. The damping values, the residual analysis and the ablations were reported by separate i9 runs of the same day and were not repeated. Their scripts are not in the repository.

### What changed

| # | Change | Where |
|---|---|---|
| 1 | `not_modelled` follows the fit: "rotor inertia" is left out when `yaw_inertia` is identified, "asymmetric motor response" when `tau_m_up` and `tau_m_down` are. "gyroscopic terms" stays | `analyzers/model/build.py` |
| 2 | `tau_d` is carried through. `Physical` holds `tau_d_s` and `tau_m_s`. The ODE state is the pure motor lag, and `simulate()` delays the motor commands by `tau_d` with linear interpolation, holding `u(0)` until `t = tau_d`. MATLAB writes `p.tau_d` and a Simulink Transport Delay block. Gazebo adds `tau_d` to both time constants when the model has separate up and down lags | `export/physical.py`, `dynamics.py`, `export/matlab.py`, `export/gazebo.py` |
| 3 | `servo_lag` is simulated: three first-order surface states when `servo_lag > 0` (13 to 16 states for fixed-wing, `13 + N` to `13 + N + 3` for VTOL), through trim, linearization, mode labels and the MATLAB export | `export/fw_physical.py`, `export/vtol_physical.py`, `dynamics.py`, `stability.py`, `export/matlab.py` |
| 4 | The VTOL export views forward the optional coefficients they used to drop (`tau_m_up`, `tau_m_down`, `yaw_inertia`, `speed_x_vx`, `speed_y_vy`, `servo_lag`) | `export/vtol_physical.py` |
| 5 | The delay and lag search no longer stays at `tau_m = 0` after a warm start (see the update under "Why roll and pitch fail") | `analyzers/model/fit.py`, `_outer_fit` |
| 6 | An unresolved split is kept, ungraded. With `lag_total` graded and the split not resolved, the model file keeps the fitted `tau_d` and `tau_m` with `grade: none` and `source: held`, only when `tau_m > 2 ms`, so a pure-delay result is never kept | `analyzers/model/__init__.py`, `coefficient_block` |
| 7 | Validation records the fallback: with `lag_total` and no split, `nuisance.tau_d.source` reads `split unresolved: lag_total taken as first-order motor lag` | `validation.py`, `_flight_delay` |
| 8 | Per-axis over-damping guard on the output-error refinement, `MAX_OE_R2_DROP = 0.05`. When an axis's damping rose and its training acceleration R² fell more than 0.05 below Level-1 (while above the 0.15 floor), that axis's damping, effectiveness, speed stability and trims are bisected back toward Level-1. The 0.15 rejection runs first, as before | `analyzers/model/output_error.py`, `apply_refinement` |
| 9 | Asymmetric lag without a split in the model file: `physical()` takes `tau_d = lag_total - (tau_m_up + tau_m_down) / 2` when that is above 0.1 ms | `export/physical.py` |

Item 6 exists because of one comparison on held-out log 64 (fit on logs 63, 65 and 66), made with a reduced-bootstrap script. With the same refined coefficients, scoring the 54.2 ms total as one first-order lag gave 68.2 % and 105.7 % strict in roll and pitch, with acceleration R² of +0.009 and -0.281. Scoring it as the fitted 21.5 ms delay and 32.7 ms lag gave 58.2 % and 97.7 %, with R² of +0.694 and +0.479. The other coefficients were fitted with the split, so a model scored without it is not the model that was fitted.

### What the Eschmann residuals showed

Candidate terms were fitted on log 64 and scored on held-out log 65, on the residual of the model built from logs 63, 64 and 66.

- **Roll and pitch do not lack a large aerodynamic term.** Level-1 reaches R² of 0.80 and 0.83 out of sample. No candidate adds more than 0.044: body velocity, `v|v|`, vertical speed times moment, Euler cross terms, rotor gyroscopics, ground effect, quadratic damping, individual motors, higher powers of the command, steady wind, specific force.
- **The 1 s error is mostly trim.** The mean acceleration error on log 65 is +1.78 rad/s² in roll and in pitch, and the fitted trims move between flights (log 64 to log 66: -0.56 to +2.06 in roll, +1.57 to +0.63 in pitch). Removing the mean per 1 s window halves the integrated error (130 % to 63.5 % in roll, 117 % to 65.1 % in pitch).
- **The refinement bought strict score with damping.** It raised `damp_x` and `damp_y` to 3.30 and 3.58 1/s, which shortens how long a trim error integrates, and lowered the acceleration R² from 0.80 and 0.83 to 0.54 and 0.63. A hybrid objective with an acceleration term was tried and not adopted: it worsened `sitl:gazebo_x500` pitch by 4 to 7 points.
- **Yaw shows two real signals.** `p*q` coupling adds 0.320 of R² out of sample, with the sign of `I_xx < I_yy`. A per-motor or nonlinear torque curve adds 0.13 to 0.18. Yaw excitation on log 65 is small (0.67 rad/s² RMS).

### Results against the baseline

| Benchmark | Baseline | After | Notes |
|---|---|---|---|
| `sitl:sih_stock`, strict | 14.6 / 8.3 / 5.2 % | 14.4 / 8.2 / 5.2 % | The 1.6 ms and 48.5 ms split is kept ungraded. Damping untouched |
| `sitl:gazebo_x500`, strict | 20.5 / 18.5 / 3.2 % | 20.5 / 18.5 / 3.2 % | Conditional also unchanged (19.8 / 17.4 / 2.8 %) |
| `real:eschmann_all4` | `lag_total` 42.7 ms, `tau_m` 19.6 ms | 23.1 ms delay, 20.2 ms lag (43.3 ms) | Damping 2.86 / 3.02 / 0.73 to 1.52 / 1.81 / 0.73 1/s |
| `real:eschmann_holdout_65`, strict | 70.5 / 53.4 / 92.9 % | 83.1 / 61.1 / 92.8 % | **Worse.** Damping 3.39 / 3.67 to 1.96 / 1.82 1/s |
| `real:eschmann_holdout_65`, conditional | 55.8 / 45.0 / 90.5 % | 57.0 / 42.2 / 90.4 % | Roll 1.2 points worse, pitch 2.8 better |
| `real:public_0e913883` | pitch 162.4 % | pitch 162.4 % | The 0.15 floor still rejects the refinement |
| `real:public_fe53b4ce` | pitch 42.3 %, 63.1 ms | pitch 42.3 %, 63.1 ms | Now carries the unresolved-split note |

The "Baseline" column is the file of 2026-12-21 (commit `7a7eae9`), and the "After" column is the regenerated one. Damping is not stored in either. The new file also holds two earlier changes: the `omega^2` thrust curve from RPM (`sitl:vtol_sih` thrust bias -29.6 % to -8.1 %) and the frozen median trim in strict fixed-wing validation (strict roll and pitch from 16.2 / 93.9 % to 11.2 / 60.3 % on `sitl:fw_sih`, from 64.7 / 166.5 % to 15.5 / 50.7 % on `sitl:vtol_sih`).

Interval coverage on `synthetic:short_60s` reads 80.4 % in the new file and 85.7 % in the old one. The code is not the cause: commit `9a10aca` also gives 80.4 % in the same container, and over 48 seeds both versions give identical intervals. Tests reported: `ruff` clean, 611 passed and 8 skipped over the affected modules, including the GNU Octave comparison.

### Motor lag without rate setpoints

**Cause.** Without setpoints there are no instruments, and least squares reads the lag of the rotational axes short, because the rate loop feeds gyro noise back into the commands. All channels share one lag, so the total came out short. The vertical acceleration is in no rate loop.

**Change** (`fit.py`, `_anchor_lag`). The total is held at the thrust channel's own value when an axis is fitted without instruments and all of these hold: the thrust channel has R² of at least 0.8, a motor lag above 2 ms and a 90 % interval of at most 10 ms, and the joint lag is below that interval and at least 1 ms shorter. The other direction is left alone: a motor slower down than up makes a single thrust lag read short (46 ms for a mean of 55 ms). A held fit has one motor lag, not separate up and down lags. The interval of `lag_total` holds both values.

| Case, no setpoints | Before | After | Reference |
|---|---|---|---|
| Synthetic, doubled gyro noise, 3 seeds | 48.5 to 50.3 ms | 51.7 to 52.2 ms | 52 ms, true |
| Synthetic, longer lag, doubled noise | 71.8 ms | 74.8 ms | 77 ms, true |
| Crazyflie logs, thrust curve held at the bench value | 49.6 ms | 75.2 ms | 64.7 ms, bench, another unit |
| Crazyflie logs, as shipped (`a` held at 0) | 47.0 ms | 72.6 ms | 64.7 ms |

No benchmark case changes.

**Limits.**

- On the Crazyflie logs the lag goes from 15 ms short to 8 to 10 ms long, with an interval about 30 ms wide. That is closer, not solved.
- Two errors used to cancel there. As shipped, the roll / pitch inertia goes from 12 / 4 % low to 36 / 28 % low. With the bench thrust curve it goes from 18 / 28 % high to 11 % low / 1 % high. The inertia now says when its curve is assumed.
- Only the lag is corrected. Effectiveness and damping keep their closed-loop bias, and damping on the Crazyflie logs is still negative.
- The Eschmann logs are left as they were. Their thrust channel alone gives 44 to 48 ms against the joint 43 ms, but its optimum has no motor lag. The bootstrap's quadratic hardly moves from there (an interval of 0.4 ms), while refitting each resample gives 9 to 12 ms. That is the reason for the 2 ms condition.
- SIH with changed physics and no setpoints stays at 61 ms for a true 78 ms (thrust R² 0.53).

### Open

1. **90 % intervals cover less than 90 %.** Over 48 synthetic 60 s flights (60 bootstrap draws) the true value is inside the interval 83.0 % of the time, and only 33 of 48 times for `eff_z`. The code before this change gives the same.
2. **Item 6 does not reach the fold that motivated it.** On logs 63, 65 and 66 with the full bootstrap (200 draws), more than 5 % of the draws hit the search edge of `tau_m`, the interval of `lag_total` widens, and `lag_total` grades "none". Nothing is kept there. That fold (not in the baseline) scores 62.3 / 110.8 / 120.3 % strict and 60.6 / 89.0 / 119.6 % conditional.
3. **The linear model has no delay.** With a split, `A` and `B` hold the motor lag alone, and `stability.py` has no term for `tau_d`. Before, the whole `lag_total` sat in the lag. Loop analysis on the exported matrices needs `tau_d` added as an input delay, or it overstates the phase margin.
4. **Scored and exported models can still differ in one case:** asymmetric lag with no split in the model file. `fit._prediction` then uses zero delay with `tau_m_up` and `tau_m_down`, while the exports use the delay of item 9. Item 9 is also a choice (the mean of the two lags), not an identified value.
5. **Ablation arms without recorded results:** per-segment bias, drift removal and shorter shooting windows were run, and only the hybrid-objective table was reported. They address the trim drift directly.
6. **Yaw `p*q` coupling** waits for a flight with measured mass and inertia, as before.

## Decided

- **Order** (Daniel, 2026-12-13): linearization and fixed-wing aerodynamics matter equally, so M3 and M5 share v0.4.0.
- **v0.2.3** (Daniel, 2026-12-13): release the damping fix alone.
- **Strict score on log 65** (Daniel, 2026-12-25): the rise of 12.6 points in roll and 7.7 in pitch is accepted, and the baseline is regenerated with it. The old damping absorbed a trim shift between flights that no model can know. Conditional score and acceleration R² support the lower damping.

## Open decisions

1. **Octave in CI** for 1.2: **Done** (added `octave` Ubuntu 24.04 job in `.github/workflows/ci.yml` + `spectra-flight-dev:py312-octave` image on `i9`).
2. **i9 checkout location**: **Done** (`~/projects/spectra-flight`, recorded in `AGENTS.md`).
3. **Own flight data:** still open — a vehicle with measured mass and inertia, high-rate `esc_status` RPM logs (for M6.3–6.4), and a tailsitter/VTOL transition log with known geometry (for M8.3).
