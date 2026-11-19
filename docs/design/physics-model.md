# Physics model

The reference model is a six-degree-of-freedom rigid body carrying separately modeled components: battery, motors, rotors, body, lifting surfaces, actuators and landing gear. Each component computes its force and moment from the local airflow it sees. No simulator's structure limits it; simulators receive approximations of this model.

## Conventions

SI units throughout, angles in radians.

- Ground frame N: north, east, down, fixed at the takeoff point. The Earth is treated as flat and non-rotating, which holds for flights of a few kilometers at small-drone speeds.
- Body frame B: forward, right, down, with its origin at the center of gravity. The center of gravity's position relative to a fixed geometric reference point on the airframe is itself a parameter.
- Attitude is a unit quaternion q that rotates body vectors into the ground frame, with rotation matrix R(q).
- Vectors without a subscript are expressed in the body frame. A subscript n marks the ground frame.
- Every component k sits at position r_k from the center of gravity and has its own axes.

The state holds everything that has memory:

```latex
\mathbf{x} = \left(\mathbf{p}_n,\ \mathbf{v},\ \mathbf{q},\ \boldsymbol{\omega},\ \Omega_{1..N},\ i_{1..N},\ \delta_{1..M},\ \chi_{1..K},\ s,\ v_{rc},\ \nu_{1..N}\right)
```

| Symbol | Meaning | Unit |
|---|---|---|
| p_n | Position of the center of gravity in the ground frame | m |
| v | Velocity of the center of gravity, in body axes | m/s |
| q | Attitude quaternion, body to ground | none |
| ω | Angular velocity, in body axes | rad/s |
| Ω_i | Speed of rotor i | rad/s |
| i_i | Current of motor i | A |
| δ_j | Deflection of control surface j | rad |
| χ_k | Tilt angle of tilting unit k | rad |
| s | Battery state of charge, 0 to 1 | none |
| v_rc | Battery polarization voltage | V |
| ν_i | Induced velocity through rotor i | m/s |

Inputs are the logged actuator commands: one command per motor, per control surface and per tilt servo.

## Rigid body

The airframe is one rigid body with a full inertia tensor, and the spinning rotors add their own angular momentum to it.

Position and attitude follow from velocity and angular velocity:

```latex
\dot{\mathbf{p}}_n = \mathbf{R}(\mathbf{q})\,\mathbf{v}
```

```latex
\dot{\mathbf{q}} = \tfrac{1}{2}\,\mathbf{q} \otimes \begin{pmatrix} 0 \\ \boldsymbol{\omega} \end{pmatrix}
```

Translation, with F the sum of all external forces except gravity:

```latex
m\left(\dot{\mathbf{v}} + \boldsymbol{\omega}\times\mathbf{v}\right) = \mathbf{F} + m\,\mathbf{R}(\mathbf{q})^{\top}\mathbf{g}_n
```

Rotation, with M the sum of all external moments about the center of gravity:

```latex
\mathbf{I}\,\dot{\boldsymbol{\omega}} + \boldsymbol{\omega}\times\left(\mathbf{I}\,\boldsymbol{\omega} + \mathbf{h}_r\right) + \dot{\mathbf{h}}_r = \mathbf{M}
```

Rotor angular momentum, where e_i is the unit vector of rotor i's spin axis, s_i is +1 or -1 for its spin direction and J_i is the inertia of rotor plus motor bell:

```latex
\mathbf{h}_r = \sum_{i=1}^{N} J_i\, s_i\, \Omega_i\, \mathbf{e}_i
```

```latex
\dot{\mathbf{h}}_r = \sum_{i=1}^{N} J_i\, s_i \left(\dot{\Omega}_i\, \mathbf{e}_i + \Omega_i\, \dot{\mathbf{e}}_i\right)
```

Forces and moments are summed over components:

```latex
\mathbf{F} = \sum_k \mathbf{F}_k, \qquad \mathbf{M} = \sum_k \left(\mathbf{r}_k \times \mathbf{F}_k + \mathbf{M}_k\right)
```

- The term with h_r gives the gyroscopic moment of the rotors when the vehicle rotates. The term with its derivative gives the reaction when a rotor speeds up or slows down, and when a tilting rotor swings.
- Motor torque is internal to the vehicle and does not appear in M. Its effect enters through the rotor's aerodynamic torque and through the change of h_r.
- The inertia tensor I includes the off-diagonal products and counts the rotors as non-spinning masses.
- Gravity in the ground frame is (0, 0, g), with g taken for the local latitude and altitude.

Mass, center of gravity and inertia are built from a list of parts (frame, battery, payload, each motor), so that moving the battery or changing payload updates all three:

```latex
\mathbf{I} = \sum_c \left[\mathbf{I}_c + m_c\left(\left(\mathbf{d}_c^{\top}\mathbf{d}_c\right)\mathbf{1} - \mathbf{d}_c\,\mathbf{d}_c^{\top}\right)\right]
```

Here d_c is the position of part c relative to the overall center of gravity.

## Atmosphere and wind

Every aerodynamic force depends on air density and on the air's velocity relative to the component, so both are modeled explicitly.

Density from static pressure p and temperature T, with specific humidity q_h when it is known:

```latex
\rho = \frac{p}{R_d\, T\left(1 + 0.608\, q_h\right)}, \qquad R_d = 287.05\ \mathrm{J/(kg\,K)}
```

Wind in the ground frame is a mean that varies with height, plus turbulence, plus discrete gusts:

```latex
\mathbf{w}_n(\mathbf{p}_n, t) = \bar{\mathbf{w}}(h) + \mathbf{w}_{turb}(t) + \mathbf{w}_{gust}(t)
```

```latex
\bar{\mathbf{w}}(h) = \bar{\mathbf{w}}_{ref}\, \frac{\ln\left(h / z_0\right)}{\ln\left(h_{ref} / z_0\right)}
```

- h is height above ground and z_0 is the terrain roughness length.
- Turbulence follows the Dryden model: white noise passed through filters whose intensity and length scale depend on height and mean wind.
- When fitting a real flight, only the slowly varying mean wind is estimated. Turbulence cannot be reconstructed from a log and stays in the residual.

The velocity of the air relative to component k, in body axes:

```latex
\mathbf{v}_{a,k} = \mathbf{v} + \boldsymbol{\omega}\times\mathbf{r}_k - \mathbf{R}^{\top}\,\mathbf{w}_n\!\left(\mathbf{p}_n + \mathbf{R}\,\mathbf{r}_k,\ t\right) + \Delta\mathbf{v}_k
```

- The cross-product term is what produces aerodynamic damping of rotation without any separate damping coefficient.
- Wind is evaluated at each component's own position, so a gust that hits one wingtip first produces a rolling moment.
- The last term is airflow induced by other components: rotor slipstream over a wing, or wing downwash at the tail. It is defined in the sections below.

## Battery, ESC and motor

Thrust is modeled from the battery outward, because voltage sag and motor electrics are what limit rotor acceleration in reality.

Battery: open-circuit voltage as a function of state of charge, a series resistance, and one resistor-capacitor pair for the slow recovery after a load step. i_b is battery current and Q_b is capacity in ampere-seconds.

```latex
V_b = V_{oc}(s) - R_0\, i_b - v_{rc}
```

```latex
\dot{v}_{rc} = -\frac{v_{rc}}{R_1 C_1} + \frac{i_b}{C_1}, \qquad \dot{s} = -\frac{i_b}{Q_b}
```

ESC: the command c_i becomes a duty cycle u_i through the ESC's own curve f_e, after a delay, and scales the battery voltage:

```latex
V_{m,i} = u_i\, V_b, \qquad u_i(t) = f_e\!\left(c_i(t - \tau_e)\right)
```

Motor electrical equation, torque, and rotor speed. Q_i is the rotor's aerodynamic torque from the next section.

```latex
L_m\, \frac{d i_i}{dt} = V_{m,i} - R_m\, i_i - K_e\, \Omega_i
```

```latex
\tau_{m,i} = K_t\left(i_i - i_0\right)
```

```latex
J_i\, \dot{\Omega}_i = \tau_{m,i} - Q_i - b_m\, \Omega_i
```

Battery current is the sum of what the ESCs draw plus avionics:

```latex
i_b = \sum_{i=1}^{N} \frac{u_i\, i_i}{\eta_e} + i_{av}
```

- In SI units K_t equals K_e, and K_e follows from the motor's Kv rating: K_e = 60 / (2π Kv) with Kv in rpm per volt.
- The electrical time constant L_m / R_m is far below a millisecond for small motors, so the current can be taken as instantaneous unless the data shows otherwise.
- Winding resistance rises with temperature. A thermal state for the motor is optional and matters on long, hard flights.
- An ESC that regulates rotor speed itself replaces the voltage equation with its speed controller.
- The usual shortcut, a first-order lag with different time constants for speeding up and slowing down, is an approximation of these equations. The asymmetry is real: the motor is driven up but only weakly braked down.

## Rotor aerodynamics

A rotor's thrust and torque depend on its speed and on the airflow through and across its disk, not on its speed alone. That dependence is what separates this model from the common thrust-equals-constant-times-speed-squared shortcut.

The spin axis e_i points in the direction the rotor pushes the vehicle. The local air-relative velocity splits into a part along the axis and a part in the disk plane:

```latex
V_{\parallel,i} = \mathbf{v}_{a,i}\cdot\mathbf{e}_i, \qquad \mathbf{v}_{\perp,i} = \mathbf{v}_{a,i} - V_{\parallel,i}\,\mathbf{e}_i
```

With diameter D, radius R, disk area A and revolutions per second n_i = Ω_i / 2π, the two flow ratios are:

```latex
J_i = \frac{V_{\parallel,i}}{n_i D}, \qquad \mu_i = \frac{\left|\mathbf{v}_{\perp,i}\right|}{\Omega_i R}
```

Thrust and torque:

```latex
T_i = C_T(J_i, \mu_i)\ \rho\, n_i^2 D^4, \qquad Q_i = C_Q(J_i, \mu_i)\ \rho\, n_i^2 D^5
```

```latex
C_T = C_{T0} + C_{T1} J + C_{T2} J^2 + C_{T\mu}\, \mu^2, \qquad C_Q = C_{Q0} + C_{Q1} J + C_{Q2} J^2 + C_{Q\mu}\, \mu^2
```

In-plane force, which is the rotor drag felt in forward flight and grows with both rotor speed and sideways airflow:

```latex
\mathbf{H}_i = -C_H\ \rho\, n_i D^3\ \mathbf{v}_{\perp,i}
```

Hub moment from blade flapping. The first term tilts the disk back from the oncoming air; the second is the rolling moment from the advancing and retreating blades and flips with spin direction:

```latex
\mathbf{M}_{f,i} = \rho\, n_i D^4 \left[\, C_{Ma} \left(\mathbf{e}_i \times \mathbf{v}_{\perp,i}\right) + s_i\, C_{Mb}\ \mathbf{v}_{\perp,i} \right]
```

The rotor's total contribution, with the ground-effect factor defined below:

```latex
\mathbf{F}_i = \kappa_{g,i}\, T_i\, \mathbf{e}_i + \mathbf{H}_i, \qquad \mathbf{M}_i = -s_i\, Q_i\, \mathbf{e}_i + \mathbf{M}_{f,i}
```

Induced velocity through the disk, from momentum theory, needed for slipstream over wings and for descent behavior:

```latex
T_i = 2\,\rho A\ \nu_{ss,i} \sqrt{\left|\mathbf{v}_{\perp,i}\right|^2 + \left(V_{\parallel,i} + \nu_{ss,i}\right)^2}
```

```latex
\tau_{\nu}\, \dot{\nu}_i = \nu_{ss,i} - \nu_i
```

- In hover this reduces to ν = sqrt(T / 2ρA).
- Momentum theory fails in descent at speeds between zero and about twice the hover induced velocity, where the rotor re-ingests its own wake. In that range the steady value comes from a curve fitted to data, and thrust fluctuation there is left in the residual.

Ground effect raises thrust when rotor height z_i above the ground is small. With k_g = 1 this is the classical helicopter result; k_g is fitted because multirotors deviate from it:

```latex
\kappa_{g,i} = \frac{1}{1 - k_g \left(\dfrac{R}{4 z_i}\right)^2}
```

- Rotor in another rotor's wake (coaxial pairs, rear rotors in fast forward flight): the downstream rotor's axial flow is increased by a fraction of the upstream rotor's slipstream, one factor per rotor pair.
- A stopped or windmilling rotor, as on a quadplane in cruise, is modeled as a drag area that depends on blade position.
- The signs and sizes of the flapping coefficients are fitted, since they depend on blade stiffness.

## Body aerodynamics

The frame, arms, battery, payload and landing gear are a bluff body whose drag grows with the square of airspeed and differs by direction.

```latex
\mathbf{F}_b = -\tfrac{1}{2}\,\rho\, \left|\mathbf{v}_{a,b}\right|\ \mathbf{C}_A\ \mathbf{v}_{a,b}
```

```latex
\mathbf{C}_A = \begin{pmatrix} C_{dx} A_x & 0 & 0 \\ 0 & C_{dy} A_y & 0 \\ 0 & 0 & C_{dz} A_z \end{pmatrix}
```

- Each diagonal entry is a drag area in m²: drag coefficient times the area seen from that direction. An asymmetric body can use a full symmetric matrix.
- The force acts at the center of pressure r_cp, not at the center of gravity. The offset produces the pitching moment that makes a multicopter nose up or down in fast flight.
- Rotation of the body itself is resisted by a small damping moment, separate from the rotor effects:

```latex
\mathbf{M}_d = -\mathbf{D}_1\, \boldsymbol{\omega} - \mathbf{D}_2 \left|\boldsymbol{\omega}\right| \boldsymbol{\omega}
```

- Arms and guards that sit in the rotor downwash lose some thrust as download. In flight data this is absorbed into the rotor thrust coefficient; it matters when thrust-stand data for a bare rotor is used.
- Drag coefficients are taken as constant over the speed range flown. A strong change with speed would show in the fit and is flagged.

These terms map onto PX4's two drag parameters. The ballistic coefficient along x is mass divided by the x drag area, and the momentum drag coefficient is the summed rotor in-plane force per unit mass and unit airspeed at typical rotor speed:

```latex
BC_x = \frac{m}{C_{dx} A_x}, \qquad M_{coef} \approx \frac{1}{m} \sum_{i=1}^{N} C_H\, \rho\, n_i D^3
```

## Lifting surfaces

Wings, tails and fins are cut into strips along the span, and each strip computes its own lift, drag and moment from the airflow at its own position, over the full range of angles including stalled and reversed flow.

This strip approach is chosen over a single set of whole-aircraft coefficients because it stays valid in hover, transition, stall and spin, and because roll and pitch damping, slipstream effects and gust response come out of the geometry without extra coefficients.

Strip k has area S_k, chord c_k, position r_k and three unit axes: x along the chord pointing forward, y along the span, z normal to the surface. Twist and incidence are part of these axes. The local flow, ignoring spanwise flow:

```latex
u_k = \mathbf{v}_{a,k}\cdot\hat{\mathbf{x}}_k, \qquad w_k = \mathbf{v}_{a,k}\cdot\hat{\mathbf{z}}_k, \qquad V_k = \sqrt{u_k^2 + w_k^2}
```

```latex
\alpha_k = \operatorname{atan2}(w_k,\ u_k) + \tau_k\, \delta_j, \qquad \bar{q}_k = \tfrac{1}{2}\,\rho\, V_k^2
```

The control surface on the strip, deflected by δ_j, shifts the effective angle through its effectiveness τ_k. Lift, drag and pitching moment:

```latex
L_k = \bar{q}_k S_k\, C_L(\alpha_k), \qquad D_k = \bar{q}_k S_k\, C_D(\alpha_k), \qquad m_k = \bar{q}_k S_k c_k\, C_m(\alpha_k)
```

Drag acts against the local flow and lift at right angles to it:

```latex
\mathbf{F}_k = \frac{L_k}{V_k}\left(w_k\,\hat{\mathbf{x}}_k - u_k\,\hat{\mathbf{z}}_k\right) - \frac{D_k}{V_k}\left(u_k\,\hat{\mathbf{x}}_k + w_k\,\hat{\mathbf{z}}_k\right), \qquad \mathbf{M}_k = m_k\,\hat{\mathbf{y}}_k
```

The coefficients blend attached flow with flat-plate behavior beyond stall. The blend weight is zero below the stall angle α_s and one above it, with sharpness a:

```latex
\sigma(\alpha) = \frac{1 + e^{-a(\alpha - \alpha_s)} + e^{a(\alpha + \alpha_s)}}{\left(1 + e^{-a(\alpha - \alpha_s)}\right)\left(1 + e^{a(\alpha + \alpha_s)}\right)}
```

```latex
C_L(\alpha) = (1 - \sigma)\left(C_{L0} + C_{L\alpha}\,\alpha\right) + \sigma\, C_N^{fp}\, \operatorname{sign}(\alpha)\, \sin^2\!\alpha\, \cos\alpha
```

```latex
C_D(\alpha) = C_{D0} + (1 - \sigma)\, k_i \left(C_{L0} + C_{L\alpha}\,\alpha\right)^2 + \sigma\, C_N^{fp} \left|\sin\alpha\right|^3
```

```latex
C_m(\alpha) = (1 - \sigma)\, C_{m0} - \sigma\, \Delta x_{cp}\, C_N^{fp}\, \operatorname{sign}(\alpha)\, \sin^2\!\alpha
```

- The flat-plate normal force coefficient is close to 2 in theory and is fitted.
- The lift slope and the induced drag factor k_i carry the finite-wing correction for the surface's aspect ratio. A lifting-line solution across the strips is an optional refinement.
- Moments are taken about each strip's quarter-chord point, and the last equation moves the center of pressure aft by a fraction of the chord after stall.
- Stall onset and recovery happen at different angles in reality. An optional first-order lag on the blend weight reproduces that hysteresis.
- Control effectiveness falls off at large deflections, so τ_k is a curve, not a constant, when the data shows it.

Downwash from the wing lowers the angle seen by the tail, after the time the air takes to travel the distance l_t between them:

```latex
\varepsilon(t) = \varepsilon_0 + \varepsilon_{\alpha}\ \alpha_w\!\left(t - \frac{l_t}{V}\right)
```

The fuselage of a plane is the bluff body of the previous section plus two low-aspect-ratio lifting strips, one horizontal and one vertical, which give its side force and its destabilizing moments.

For a conventional plane flying at normal angles, the strip model reduces to the familiar whole-aircraft coefficients, which are also what the data can support when there are no dedicated maneuvers. With wing span b, mean chord c, and roll, pitch and yaw rates p, q, r:

```latex
C_L = C_{L0} + C_{L\alpha}\,\alpha + C_{Lq}\,\frac{q c}{2V} + C_{L\delta_e}\,\delta_e, \qquad C_D = C_{D0} + k \left(C_L - C_{L,md}\right)^2
```

```latex
C_Y = C_{Y\beta}\,\beta + C_{Yp}\,\frac{p b}{2V} + C_{Yr}\,\frac{r b}{2V} + C_{Y\delta_r}\,\delta_r
```

```latex
C_l = C_{l\beta}\,\beta + C_{lp}\,\frac{p b}{2V} + C_{lr}\,\frac{r b}{2V} + C_{l\delta_a}\,\delta_a + C_{l\delta_r}\,\delta_r
```

```latex
C_m = C_{m0} + C_{m\alpha}\,\alpha + C_{mq}\,\frac{q c}{2V} + C_{m\delta_e}\,\delta_e
```

```latex
C_n = C_{n\beta}\,\beta + C_{np}\,\frac{p b}{2V} + C_{nr}\,\frac{r b}{2V} + C_{n\delta_a}\,\delta_a + C_{n\delta_r}\,\delta_r
```

## VTOL: tilt, slipstream and transition

A VTOL needs no separate transition model. The same rotors, strips and body are evaluated at every instant, and hover, transition and cruise are simply different airflow conditions for them. Two additions make that work.

Tilting rotors. A tilt unit with hinge axis h, hinge position r_h and angle χ rotates its rotor's axis and position, with R_h the rotation about the hinge axis:

```latex
\mathbf{e}_i(\chi) = \mathbf{R}_h(\chi)\,\mathbf{e}_i^{0}, \qquad \mathbf{r}_i(\chi) = \mathbf{r}_h + \mathbf{R}_h(\chi)\left(\mathbf{r}_i^{0} - \mathbf{r}_h\right)
```

```latex
\dot{\mathbf{e}}_i = \dot{\chi}\ \hat{\mathbf{h}} \times \mathbf{e}_i
```

The second line feeds the rotor angular momentum equation, so swinging a spinning rotor produces its gyroscopic moment on the airframe.

Slipstream. Air behind a rotor moves faster than the free stream, and a wing strip or control surface inside that stream sees it. At distance d behind the disk the added velocity grows from the induced velocity at the disk to twice that far downstream:

```latex
\Delta\mathbf{v}_{k} = \nu_i \left(1 + \frac{d}{\sqrt{d^2 + R^2}}\right) \mathbf{e}_i
```

A strip is usually only partly inside the stream. Its force is a weighted sum of the force computed with the slipstream and without it, where η_k is the immersed fraction:

```latex
\mathbf{F}_k = \eta_k\ \mathbf{F}_k\!\left(\mathbf{v}_{a,k} + \Delta\mathbf{v}_k\right) + \left(1 - \eta_k\right) \mathbf{F}_k\!\left(\mathbf{v}_{a,k}\right)
```

What this covers, by vehicle type:

- Tailsitter: in hover the wing sits in the propeller stream at a small angle and the elevons work only because of that stream. Control power in hover and through transition comes out of the slipstream term.
- Tiltrotor: in hover the rotor stream hits the wing from above at close to 90 degrees. The flat-plate part of the strip model gives the resulting download.
- Quadplane: in cruise the lift rotors sit edge-on to the flow, stopped or windmilling, and add drag. During transition they run in strong sideways flow, where the in-plane force and flapping moments of the rotor model matter most.

Not modeled: the wing's effect on the air entering the rotors, and the unsteady wake during fast transitions. Both stay in the residual.

## Actuators and ground contact

Control surfaces and tilt units are moved by servos that have delay, finite speed and travel limits, and those limits shape the vehicle's response as much as the aerodynamics do.

A servo follows its commanded angle as a second-order system with a transport delay, a speed limit and end stops:

```latex
\ddot{\delta}_j = \omega_s^2 \left(\delta_{c,j}(t - \tau_s) - \delta_j\right) - 2\,\zeta_s\,\omega_s\,\dot{\delta}_j
```

```latex
\left|\dot{\delta}_j\right| \le \dot{\delta}_{max}, \qquad \delta_{min} \le \delta_j \le \delta_{max}
```

- The commanded angle comes from the logged command through the linkage geometry, which is generally not a straight line.
- Backlash in the linkage is a dead zone on every change of direction.
- A servo slows down under aerodynamic load. This is optional and needs the hinge moment from the strip model.

Landing gear and any other point that can touch the ground is a spring and damper along the ground normal with friction along the surface. For contact point c with penetration depth d_c and sliding velocity v_t:

```latex
N_c = \max\left(0,\ k_c\, d_c + c_c\, \dot{d}_c\right)
```

```latex
\mathbf{F}_{t,c} = -\mu_c\, N_c\, \tanh\!\left(\frac{\left|\mathbf{v}_t\right|}{v_0}\right) \frac{\mathbf{v}_t}{\left|\mathbf{v}_t\right|}
```

Contact matters for takeoff, landing and tip-over, and has the lowest priority for identification.

## Sensor model

The model is fitted against what the sensors recorded, not against ideal states, so it must predict each sensor's reading including where the sensor is mounted and how late it reports.

Accelerometer at position r_a. It measures force per unit mass without gravity, plus the effect of rotation about a point away from the center of gravity:

```latex
\mathbf{f}_a = \frac{\mathbf{F}}{m} + \dot{\boldsymbol{\omega}}\times\mathbf{r}_a + \boldsymbol{\omega}\times\left(\boldsymbol{\omega}\times\mathbf{r}_a\right) + \mathbf{b}_a + \mathbf{n}_a
```

Gyroscope:

```latex
\boldsymbol{\omega}_m = \boldsymbol{\omega} + \mathbf{b}_g + \mathbf{n}_g
```

Airspeed probe at position r_p pointing along x_p, with scale factor k_p. It reads the local flow, including any rotor slipstream it sits in:

```latex
V_m = k_p\ \mathbf{v}_{a,p}\cdot\hat{\mathbf{x}}_p
```

GPS antenna at position r_g, reporting with delay τ_g:

```latex
\mathbf{p}_g = \mathbf{p}_n + \mathbf{R}\,\mathbf{r}_g, \qquad \mathbf{v}_g = \mathbf{R}\left(\mathbf{v} + \boldsymbol{\omega}\times\mathbf{r}_g\right)
```

- The barometer reads static pressure with an error that depends on airspeed and direction.
- Each sensor and each actuator command has its own delay. Aligning them is part of the fit, because a few milliseconds of misalignment looks like wrong inertia or wrong motor response.
- Logged inertial data is filtered and downsampled by the autopilot. The model's prediction passes through the same filtering before the two are compared.
- Sensor positions and several delays are already stored in PX4 parameters and are read from the log.

## Parameters

A quadcopter needs about 60 numbers in this model; a fixed-wing or VTOL needs well over 100, most of them per lifting surface. The best source differs by group.

| Group | Parameters | Best source |
|---|---|---|
| Mass properties | Mass, center of gravity (3), inertia tensor (6), parts list | Scale and balance point; swing test or CAD for inertia; flight data once thrust is known |
| Battery | Open-circuit voltage curve, R_0, R_1, C_1, capacity | Logged voltage and current; datasheet |
| ESC and motor | Command curve f_e, delay, R_m, K_e, i_0, L_m, rotor inertia J, friction b_m | Datasheet; ESC telemetry; step commands on the bench |
| Rotor | Diameter, C_T and C_Q terms (4 each), C_H, C_Ma, C_Mb, inflow time constant, k_g, wake factors | Thrust stand or maker's table for the static terms; flight at speed for the rest |
| Body | Drag areas (3 to 6), center of pressure (3), damping D_1, D_2 | Flight at several speeds and headings |
| Lifting surface, each | Geometry of the strips; C_L0, C_Lα, α_s, sharpness a, C_N^fp, C_D0, k_i, C_m0, Δx_cp, control effectiveness τ | Measured geometry; glides, speed sweeps, pitch and roll doublets, stalls |
| Interactions | Slipstream immersion η per strip, downwash ε_0 and ε_α, rotor wake factors | Flight, comparing power-on and power-off segments |
| Actuators | Servo frequency, damping, delay, speed limit, travel limits, backlash, linkage curve | Bench step test; datasheet |
| Ground contact | Stiffness, damping, friction per contact point | Landing data; low priority |
| Sensors | Positions, delays, biases, airspeed scale | PX4 parameters in the log; fitted delays |
| Per flight | Mean wind, air density, take-off mass and battery position | The log; the vehicle file |

## Limits of the model

The model's structure is richer than any single flight log can pin down, so every component also has a reduced form, and the fit uses the richest form the data supports.

| Component | Full form | Reduced form when data is thin |
|---|---|---|
| Motor and rotor speed | Battery, ESC and motor equations | First-order lag from command to rotor speed, with separate rise and fall times |
| Rotor forces | C_T and C_Q as functions of both flow ratios, in-plane force, flapping moments | Thrust and torque proportional to speed squared, plus linear rotor drag |
| Body | Drag area matrix at a center of pressure | One drag area per axis at the center of gravity |
| Lifting surfaces | Strips over the full angle range with slipstream | Whole-aircraft coefficients at normal angles |
| Inflow and ground effect | Dynamic inflow, fitted ground effect | Omitted |

What the model leaves out, in rough order of how often it will show in the residual:

- Turbulence. Its statistics are modeled; the actual gusts of a given flight are unknown.
- Structural flexibility: arms, wings and propeller blades bending, and the vibration that comes with it.
- Detailed interference between rotors, wings and body, beyond the scalar factors above.
- Unsteady aerodynamics beyond first-order lags, including the detail of dynamic stall and the rotor's descent through its own wake.
- Change of coefficients with Reynolds number.
- Compressibility. The model holds while blade tips stay well below the speed of sound and flight speed is below about Mach 0.3.
- Earth rotation and curvature.
- Rain, icing, and wear of propellers and bearings over time.
- Moving or slung payloads and fuel slosh. A slung load can be added later as another component.

Vehicle types not yet covered. Helicopters need blade flapping and swashplate dynamics in place of the simple rotor. Rovers need tire forces. Boats and underwater vehicles need hull hydrodynamics with added mass. All of them reuse the rigid body, battery, motor, actuator and sensor sections as written.
