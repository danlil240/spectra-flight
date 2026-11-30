# Multicopter Power Curve & Vertical Drag: Design

**Date:** 2026-11-30
**Status:** Implementing
**Covers:** Multicopters and VTOL hover phase (`job="drag"`)

## 1. Intent & Goals

Complete the remaining two multicopter drag capabilities from [design.md](design.md) and [2026-11-21-drag-multicopter.md](2026-11-21-drag-multicopter.md):

1. **Power curve (`power_curve`):** Electric power against airspeed in steady, level flight, fitted with a smooth momentum-theory model to report hover power, best-endurance speed, best-range speed, and minimum energy per km, each with a 95 % block-bootstrap interval and an honest quality grade.
2. **Vertical drag (`vertical_drag`):** Body-$z$ drag in axial climb and descent, reporting quadratic ballistic coefficient (`BCOEF_Z`), linear inflow/momentum drag (`mu_z`), `CdA_z` (with `mass_kg`), and `Cd_z` (with `reference_area_m2.top`). Uses a three-tier thrust-source cascade (`--model` -> `vehicle.yaml` `propulsion.thrust_curve` -> joint self-fit fallback), explicitly marked lower confidence because it rests on the thrust model.

Both analyzers live in `drag.ANALYZERS` (`vehicle_classes=("multicopter",)`), are registered in `HOVER_ANALYZERS` so VTOL hover phases get them automatically under `hover.*`, and raise `NotApplicable` when the flight lacks the required signals or excitation (keeping non-applicable logs—such as SIH without battery current or flat flights without climbs—free of noise findings).

## 2. Power Curve (`power_curve`)

### Signals & Multi-Pack Power
- Reads all connected `battery_status` instances via `topic_map.resolve_all` (`battery.voltage` and `battery.current`).
- A pack is valid if it has finite voltage $> 2.0\text{ V}$ and finite positive current $> 0\text{ A}$ (rejecting unconnected packs and simulators such as PX4 SIH that log `-1 A`).
- Total electric power $P(t) = \sum_k V_k(t)\, I_k(t)$ is bin-averaged onto the 10 Hz `DragSamples` grid, keeping only bins where all valid packs report finite positive power.

### Sample Selection & Wind
- Reuses `prepare_samples(ctx)` (10 Hz, trimmed in-air spans, above ground-effect height, $|\omega| \le 1.0\text{ rad/s}$).
- Filters to steady, level samples: kinematic acceleration $|\mathrm{d}\mathbf{v}/\mathrm{d}t| < 0.4\text{ m/s}^2$ and vertical speed $|v_z| < 0.3\text{ m/s}$ so climb/descent potential energy does not bias level power.
- Wind source priority:
  1. Autopilot wind when airspeed fusion is active (`wind_fusion == "airspeed"`).
  2. Quick `fit_drag(s, bootstrap=0)` when wind is solved cleanly (`wind_mode == "solved"`, $R^2 \ge 0.3$, `min(airspeed_p95) >= 3.0 m/s`).
  3. Ground speed fallback (`w_ne = 0`), explicitly flagged in the finding detail and capping the grade at C.
- Horizontal speed $V = \sqrt{(v_N - w_N)^2 + (v_E - w_E)^2}$, binned at `0.5 m/s` (`>= 15` samples per bin). Requires `>= 150` steady samples, `>= 5` filled bins, and speed span `>= 3.0 m/s` (else `NotApplicable`).

### Momentum-Theory Fit & Key Speeds
Smooth actuator-disk / Glauert level-flight power shape:
$$P(V) = P_0 + P_i \cdot \phi\!\left(\frac{V}{v_h}\right) + c_3 V^3, \qquad \phi(x) = \sqrt{\sqrt{1 + \frac{x^4}{4}} - \frac{x^2}{2}}$$
with $P_0 \ge 0,\ P_i \ge 0,\ c_3 \ge 0$ solved via bounded NNLS.
- Hover induced velocity $v_h$: computed directly from disk loading $\sqrt{mg / (2 \rho N \pi (D/2)^2)}$ when `mass_kg`, `prop_diameter_m`, and rotor count are known; otherwise found via 1D bounded variable projection over $v_h \in [2, 20]\text{ m/s}$.
- Derived quantities (with 95 % moving-block bootstrap intervals, 10 s blocks, 200 resamples):
  - **Hover power:** $P_{\text{hover}} = P(0) = P_0 + P_i$ (notes extrapolation if `v_min_bin > 2.5 m/s`).
  - **Best-endurance speed $V_{\text{be}}$:** $\arg\min_{V \ge 0} P(V)$. Reported only when the unconstrained minimum lies within $[0, V_{\max}]$ (never extrapolated above the speeds flown).
  - **Best-range speed $V_{\text{br}}$:** $\arg\min_{V > 0} P(V)/V$ (minimum Wh/km, tangent from the origin). Reported only when $c_3 > 0$ and the minimum lies within $(0, V_{\max}]$.

### Grading & Outputs
- Grade A / B / C (worst of speed span, speed/wind basis, $R^2$, and 95 % relative interval width on hover power). $R^2 < 0.30$ raises `NotApplicable`.
- Finding: `drag.power_curve` (`job="drag"`, `level="info"`, value = hover power in W).
- Plot: `drag.power_curve` with two `x="airspeed"` panels: electrical power [W] and specific energy [Wh/km] (for $V \ge 1.0\text{ m/s}$).
- Measures (`selection="flight"`): `drag.power_hover_w`, `drag.speed_best_endurance_ms`, `drag.power_best_endurance_w`, `drag.speed_best_range_ms`, `drag.energy_best_range_wh_km`.

## 3. Vertical Drag (`vertical_drag`)

### Physics Model
In body FRD ($+z$ down, thrust acts along $-z$, $w_z < 0$ in climb, $w_z > 0$ in descent):
$$f_z = b_z - a_{\text{thrust}}(c, V_{\text{batt}}, \rho) - \frac{1}{2}\rho k_z\, w_z |w_z| - \mu_z \sqrt{\frac{\rho}{\rho_0}}\, w_z$$
where $k_z = 1/\text{BCOEF}_z \ge 0$ and $\mu_z \ge 0$.

### Three-Tier Thrust Source Cascade
1. **`model_file` (`ctx.model` via `--model`):** Uses `thrust_per_kg`, `a` (or log `THR_MDL_FAC`), voltage exponent `c` (when logged), and motor lag `lag_total` (when present) to predict $a_{\text{thrust}}$, then fits $(k_z, \mu_z, b_z)$ on $r_z = f_z + a_{\text{thrust}}$. Max grade **B**.
2. **`thrust_curve` (`vehicle.yaml` `propulsion.thrust_curve` + `mass_kg`):** Interpolates per-rotor bench thrust $T(c_i)$ from ESC commands (inverting `THR_MDL_FAC`), sums over lift rotors, scales by $\rho / \rho_0$, divides by `mass_kg`, and fits $(k_z, \mu_z, b_z)$. Max grade **B**.
3. **`self_fit` (fallback):** Fits $f_z = -\tau \sum_i u_i - \frac{1}{2}\rho k_z w_z |w_z| - \mu_z \sqrt{\rho/\rho_0} w_z$ ($\tau > 0, k_z \ge 0, \mu_z \ge 0$, no constant $b_z$ because thrust is zero at zero command) jointly from `actuator_motors`. Max grade **C** with an explicit thrust–drag coupling caveat.

### Sample Selection & Guards
- Reuses `prepare_samples(ctx)` (10 Hz, trimmed in-air spans, above ground-effect height, $|\omega| \le 1.0\text{ rad/s}$).
- Restricts to axial / low-horizontal-speed samples ($|u_{xy}| \le 3.5\text{ m/s}$) so forward-flight translational lift does not masquerade as vertical drag.
- Drops bins with motor saturation (`<= 0` or `>= 1`).
- Requires `>= 100` samples (10 s), `p95(|w_z|) >= 1.5 m/s`, and `max(|w_z|) >= 2.0 m/s` (else `NotApplicable`).
- Notes rotor-wake / vortex-ring risk when axial descent exceeds `3.5 m/s`.

### Grading & Outputs
- 95 % moving-block bootstrap intervals (10 s blocks, 200 resamples).
- `BCOEF_Z = 1/k_z` is resolved iff `interval["k_z"][0] > 0`; otherwise reported honestly as unresolved (`above N kg/m²`). If neither `k_z` nor `mu_z` is resolved or $R^2 < 0.20$, raises `NotApplicable`.
- Grade capped at **B** (external thrust source) or **C** (joint self-fit) — never A.
- Finding: `drag.vertical` (`job="drag"`, `level="info"`, value = `bcoef_z` in `kg/m²` when resolved else `None`).
- Plot: `drag.vertical` (`x="airspeed"` panel: binned measured vs fitted vertical drag `[m/s^2]` over signed vertical airspeed $w_z$).
- Measures (`selection="flight"`): `drag.bcoef_z`, `drag.mu_z`, `drag.cda_z_m2`, `drag.cd_z`, `drag.vertical_grade`.
