# Geometric MRAC

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

Geometric model reference adaptive control (MRAC) turns a desired spatial force and heading into an attitude command, then computes a body moment. To reproduce a logged moment, distinguish three angular rates. The desired rate comes from the attitude construction, the reference rate belongs to a dynamic model, and the measured rate comes from the aircraft.

## Follow the control law on your aircraft

The [controller selector](Choosing-a-Controller) provides a geometric MRAC implementation for each aircraft. Follow the reference model, baseline and adaptive force, desired attitude, angular rates and moment through to the [actuator allocation](Actuator-Command-and-PX4-Interface-Reference). Read each platform’s gains and logger alongside its implementation.

| Aircraft | What to check in the implementation | Ordinary geometric MRAC record |
|---|---|---|
| [QRBP](Controller-Implementation-Reference#5-qrbp-geometric-mrac) | Body frame, wing loads and their contributions to force and moment | 247 fields, normalized commands 98–101 |
| [QUADM](Controller-Implementation-Reference#7-quadm-mrac_geometric) | Force-to-attitude construction, rate errors and four-motor mixing | 217 fields, normalized commands 98–101 |
| [X8](Controller-Implementation-Reference#10-x8-geometric-mrac-and-motor-allocation) | Inertia, mixer and channel order for the four rotor pairs | 225 fields, normalized commands 102–109 |

The [field numbers](Logging-and-Data-Reference) start at 1 after the logger prefix. The same channel numbers can appear in different layouts.

**QUADM example.** The derivation and hover calculation below follow [`MRAC_GEOMETRIC`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) and [its gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json). Use [the controller reference](Controller-Implementation-Reference#7-quadm-mrac_geometric) to locate the methods and [classical and robust MRAC](Classical-and-Robust-MRAC) for the adaptation signs.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.3–3.4, 3.8 and 3.11.4. Compare the baseline and adaptive force with the fully actuated rigid-body example. QUADM must realize the force direction by changing its attitude.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

For a direct comparison with PID, start with [the tracking target and the two baseline definitions](Outer-Loop-Position-Control#from-a-target-to-a-force). For the log, use [the outer-loop field map](Outer-Loop-Position-Control#inspect-one-controller-update) and [the inner-loop checks](Inner-Loop-Attitude-Control#check-a-controller-record).

## 1. From vehicle state to the reference model

Let $`R_{I\leftarrow B}`$ map components from the forward–right–down body frame $B$ into the [working inertial frame](Coordinate-Frames-Units-and-Timing#1-state-coordinates-and-rotations) $I$, $`e_3=[0,0,1]^\top`$, and $`x=[p^\top,v^\top]^\top`$. The [update method](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L283-L314) normalizes the supplied quaternion, constructs $`R_{I\leftarrow B}`$, reads body rates $`\omega`$ and samples position, velocity, acceleration, heading and heading rate from the trajectory. The [internal state](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L319-L342) carries the reference model forward. It is distinct from PX4 odometry.

Define $`\dot z_u=p_r-p_u`$ and $`\dot z_e=p-p_r`$. The trajectory $`(p_u,v_u,a_u)`$ drives

```math
r=m(-K_{ir}z_u+K_{pr}p_u+K_{dr}v_u+a_u),\quad
\dot p_r=v_r,\quad \dot v_r=-K_{pr}p_r-K_{dr}v_r+r/m.
```

When the reference model lags a turn, $`p-p_u=(p-p_r)+(p_r-p_u)`$. The first term drives feedback against the model. The second enters the command through $`z_u`$. To determine which term dominates, plot both in the same frame.

## 2. Baseline and adaptive forces

The [baseline](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L379-L410) and [adaptive part](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L477-L482) give

```math
\begin{aligned}
\mu_0&=m[-K_p(p-p_r)-K_d(v-v_r)-K_i z_e+\dot v_r-g e_3],\\
\Phi_t&=\begin{bmatrix}
\mu_0\\
-\tfrac12 v\lVert v\rVert
\end{bmatrix},\\
\mu_a&=\widehat K_x^\top x+\widehat K_r^\top r-\widehat\Theta^\top\Phi_t,\qquad \mu=\mu_0+\mu_a .
\end{aligned}
```

The last three features use **inertial velocity**. The blocks have dimensions $`6\times3`$, $`3\times3`$, $`6\times3`$. For $`e=x-x_r`$, the [outer update](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L413-L474) uses $`e^\top P_t B_t`$, the translational dead zone, leakage and three weighted matrix projections. The command uses the current estimates. The derivative changes the estimates carried into the next step.

## 3. From a force and a heading to an attitude

Define $`T=\lVert\mu\rVert`$ and $`c_1=(\cos\psi_u,\sin\psi_u,0)^\top`$. Let $`B_d`$ denote the desired body frame. Expressed in $I$, its [desired basis](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L503-L527) is

```math
b_3=-\mu/T,\quad n=b_3\times c_1,\quad
b_2=n/\lVert n\rVert,\quad b_1=b_2\times b_3,\quad
R_{I\leftarrow B_d}=[b_1\ b_2\ b_3].
```

The minus sign accounts for thrust along the negative body third axis. At level hover $`\mu=-mg e_3`$, so $`b_3=e_3`$. If $`\mu=0`$ the thrust direction is undefined. If $`b_3`$ is parallel to $`c_1`$ the second normalization fails. Record both $T$ and $`\lVert n\rVert`$ when diagnosing a sharp rate peak. Large derivatives can appear near either singularity even when the input looks smooth.

The [three force filters](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L487-L498) estimate $`\dot\mu`$. For a unit vector $`b=u/\lVert u\rVert`$, $`\dot b=(I-bb^\top)\dot u/\lVert u\rVert`$. Apply this identity to $`-\mu`$ and $n$, using $`\dot n=\dot b_3\times c_1+b_3\times\dot c_1`$ with the commanded yaw rate. Differentiate $`b_1`$ by the product rule.

```math
\begin{aligned}
\omega_d^{B_d}&=(R_{I\leftarrow B_d}^{\top}\dot R_{I\leftarrow B_d})^\vee,\\
R_{B\leftarrow B_d}&=R_{I\leftarrow B}^{\top}R_{I\leftarrow B_d},\\
\omega_d&=R_{B\leftarrow B_d}\,\omega_d^{B_d}.
\end{aligned}
```

Here $`\vee`$ extracts the vector associated with a skew matrix. The first line gives the desired angular velocity in $`B_d`$, stored as `omega_d_in_K` in the [QUADM calculation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L559-L564). The last line expresses that same vector in $B$. The [implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L530-L578) filters the three components **after** transport into measured body coordinates to obtain $`\alpha_d`$. Applying another transport derivative would change the command. Compare the ordering in [geometric backstepping](Geometric-Adaptive-Backstepping).

## 4. The weighted attitude error

> **Theory.** [Chapter 2, §§2.6 and 2.8.3](https://link.springer.com/book/9783032503237). Identify the equilibrium and the domain of a stability claim. The [geometric tracking paper](Publications#m1-geometric-tracking) supplies the geometric construction used for comparison here.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

For the inverse map $`Q=R_{B_d\leftarrow B}=R_{I\leftarrow B_d}^{\top}R_{I\leftarrow B}`$, the [rotational controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L584-L600) builds

```math
\Xi=\sum_{i=1}^{3} a_i e_i\times(Qe_i).
```

The weights in [`Ka_rotational`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json#L168-L175) are $`(2,2.4,3.5)`$. The [validator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L220-L227) requires positive, distinct values. For pure relative yaw $`\psi`$, $`\Xi_z=4.4\sin\psi`$. At $`30^\circ`$ this is $`2.2`$. At $`150^\circ`$ the same component is $`2.2`$. At $`180^\circ`$ it vanishes. The full orientation matrix distinguishes those attitudes even when this feedback component does not. Examine relative attitude and rate error together. Changing the yaw origin or unwrapping a logged angle cannot remove this critical point.

## 5. Desired, reference and measured rates

Let $`\dot z_\omega=\omega_r-\omega_d`$. In [the rate model](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L600-L609),

```math
r_\omega=K_{p\omega}\omega_d-K_{i\omega}z_\omega+\alpha_d,\quad
\dot\omega_r=-K_{p\omega}\omega_r+r_\omega,\quad
e_\omega=\omega-\omega_r .
```

For controller inertia $`J_c`$, [the torque helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/control_law_helpers.hpp#L141-L146) and [its caller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L612-L625) produce

```math
\tau_0=J_c(-K_R\Xi-K_\omega e_\omega)+\omega\times(J_c\omega)+J_c\dot\omega_r .
```

The gyroscopic term already has moment units. Only the acceleration terms receive the left multiplication by $`J_c`$. With $`J=J_c`$, exact moment realization and zero disturbance and adaptive correction, substituting into $`J\dot\omega+\omega\times J\omega=\tau_0`$ gives $`\dot e_\omega=-K_R\Xi-K_\omega e_\omega`$. This cancellation is a useful way to verify the placement of inertia.

```math
\Phi_\omega=[\tau_0^\top,\ \omega_y\omega_z,\ \omega_x\omega_z,\ \omega_x\omega_y]^\top,
\qquad
\tau=\tau_0+\widehat K_\omega^\top\omega+\widehat K_c^\top r_\omega-\widehat\Theta_\omega^\top\Phi_\omega .
```

The [rotational update and sum](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L628-L702) use $`e_\omega^\top P_\omega B_\omega`$. The adaptive blocks contain $`9+9+18=36`$ scalars. They use rotational thresholds, which differ from the translational ones.

## 6. A hover calculation and a log check

For the QUADM calculation, assume the reference, measured and desired positions coincide, the reference is stationary, all integrals and estimates are zero, the desired heading is constant and the vehicle is level and aligned with zero angular velocity. With [the supplied mass and gravity](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L60-L77), $`T=1.28941154\times9.81\simeq12.65`$ N and $`\tau=0`$. The [mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L199-L211) requests about $`3.16`$ N per motor. These are calculated forces before the polynomial map. A normalized command of $`3.16`$ would indicate a unit error.

For an actual record, compare the following quantities in order.

1. Rebuild $`\mu_0+\mu_a`$ and its norm. Use the attitude and rate errors to reconstruct $`\tau_0+\tau_a`$.
2. Match the four components against [the logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp#L148-L191). `Control input 1` carries N. The next three components [receive torque](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L697-L702) and carry N·m despite the `[N]` labels.
3. Apply [allocation, per-motor limits and the polynomial](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L707-L719). Compare with [the actuator path](Actuator-Command-and-PX4-Interface-Reference) before interpreting a discrepancy as model error.

## 7. Where the related controllers diverge

> **Theory.** [Chapters 4–7](https://link.springer.com/book/9783032503237). Compare projection (§4.6), backstepping (§5.3), tracking constraints (§§6.2–6.5) and transient shaping (§7.4) by asking which signal each method changes.
>
> **Lecture slides (PDF)** · [Ch. 4](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [Ch. 5](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [Ch. 6](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [Ch. 7](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf)  
> **MATLAB examples** · [Ch. 4](https://adaptiveexamples.com/#ch04) · [Ch. 5](https://adaptiveexamples.com/#ch05) · [Ch. 6](https://adaptiveexamples.com/#ch06) · [Ch. 7](https://adaptiveexamples.com/#ch07)

The [two-layer law](Two-Layer-MRAC) modifies the error used for translational adaptation. The [error-bounding variant](Adaptive-Control-with-Error-Bounding-Control-Inputs) changes the applied command. [Backstepping](Geometric-Adaptive-Backstepping) changes the attitude error, rate construction and adaptive moment. [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp) uses additional aerodynamic terms. [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) uses a separate plant definition and eight outputs.

For a matched experiment, start with [the SIL tutorial](Running-in-SIL-for-the-First-Time), then compare the [simulation control architecture](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/UAV-Control-System-Architecture) and [lockstep interface](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference). Record where the controller ran, the step interval, initialization and motor order.

---

[← Previous · Classical and robust MRAC](Classical-and-Robust-MRAC) · [Next · Two-layer MRAC →](Two-Layer-MRAC)
