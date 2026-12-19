# Geometric adaptive backstepping

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

To rotate a vehicle toward a desired attitude, first ask **which angular velocity would reduce the attitude error?** Then ask **which torque would make the actual rate follow that angular velocity?** The first answer is a virtual command. The second is the input to the rigid-body model. This separation is the central idea of backstepping.

QUADM `__BACKSTEPPING_GEOMETRIC__` uses [adaptive translation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L409-L521) and [rotational backstepping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L600-L699). Its lockstep key is `backstepping_geometric`. Read this page alongside [the adaptive backstepping foundation](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Adaptive-Backstepping) and [QUADM architecture](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/QUADM-Adaptive-Backstepping-Architecture). The expressions below follow the flight-stack implementation.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 5, §§5.2–5.4. Identify the virtual control, its tracking error and the actual input. Use the [geometric tracking paper](Publications#m1-geometric-tracking) for the attitude geometry.
>
> [Chapter 5 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch05) including [DC motor control](https://adaptiveexamples.com/#ch05/dc_motor)

## The attitude loop

![In geometric backstepping the transported desired rate and the rotation error define a virtual rate. Its difference from the measured rate enters the torque calculation.](images/architecture/backstep.png)

The [outer loop](Outer-Loop-Position-Control) supplies the force used to construct a desired orientation. A conventional [geometric rate loop](Inner-Loop-Attitude-Control#geometric-feedback-and-the-rate-model) compares angular velocity with a rate-model state. This controller first asks how fast the aircraft should rotate to reduce its orientation error. The resulting virtual rate $`\alpha`$ can be nonzero even when the desired orientation has stopped moving.

For [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp), compare measured rates (fields 62–64) with the virtual rates (65–67). Their difference should recover the sliding variable $s$ (72–74) in the [logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_logger.cpp). Read the [payload field convention](Logging-and-Data-Reference#2-decode-a-row) first. The next sections explain the construction and the optional bound. [Companion attitude loop](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/QUADM-Adaptive-Backstepping-Architecture)

## 1. From force to a virtual angular velocity

The [outer loop](Geometric-MRAC) supplies an inertial force $`\mu`$. For nonzero force, the collective is $`T=\lVert\mu\rVert`$ and the desired third body axis is $`-\mu/T`$. Together with the commanded heading this defines the desired body axes $`B_d`$ when the directions are independent. Both $`R_{I\leftarrow B}`$ and $`R_{I\leftarrow B_d}`$ express body components in the [working frame](Coordinate-Frames-Units-and-Timing#1-state-coordinates-and-rotations) $I$. The first uses the measured axes $B$ and the second uses the desired axes $`B_d`$.

The [attitude generator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L537-L597) obtains $`\omega_d^{B_d}=(R_{I\leftarrow B_d}^{\top}\dot R_{I\leftarrow B_d})^\vee`$ in **desired axes** and estimates its derivative with three filters. Define

```math
\begin{aligned}
Q&=R_{B_d\leftarrow B}=R_{I\leftarrow B_d}^{\top}R_{I\leftarrow B},
&\phi&=\log(Q)^\vee,\\
w&=R_{B\leftarrow B_d}\omega_d^{B_d}=Q^\top\omega_d^{B_d},
&\alpha&=w-\kappa\phi,\qquad s=\omega-\alpha .
\end{aligned}
```

$Q$ maps actual body components to desired components. The transpose in $w$ brings the desired rate back to the measured basis. Here $w$ is the transported desired rate called $`\omega_d`$ in the [inner-loop guide](Inner-Loop-Attitude-Control#geometric-feedback-and-the-rate-model). The superscript on $`\omega_d^{B_d}`$ indicates that its components are still in the desired axes. $`\alpha`$ is the virtual body rate. The constrained variable $s$ contains both the rate mismatch and the attitude term. Even when $`\omega=w`$, a nonzero attitude error gives $`s=\kappa\phi`$.

[The logarithm helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L75-L106) selects a quaternion with nonnegative scalar component and uses a small-angle branch limit. Near a half-turn, the choice of a principal rotation vector matters. Plot the components of $`\phi`$ alongside the angle and quaternion when investigating a discontinuity.

## 2. Differentiating a rate in moving axes

Let $`[\phi]_\times`$ denote the cross-product matrix and $`\theta=\lVert\phi\rVert`$. The inverse right Jacobian used by the controller is

```math
J_r^{-1}(\phi)=I+\tfrac12[\phi]_\times+
\left(\frac{1}{\theta^2}-\frac{1+\cos\theta}{2\theta\sin\theta}\right)[\phi]^2_\times.
```

The quadratic coefficient tends to $`1/12`$ as $`\theta\to0`$. [The inner loop](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L604-L620) forms

```math
\dot\alpha=R_{B\leftarrow B_d}\dot\omega_d^{B_d}+w\times\omega
-\kappa J_r^{-1}(\phi)(\omega-w),\qquad
c=J_r^{-T}(\phi)K_p\phi .
```

The cross product differentiates the changing basis. A finite difference of the desired-frame rate alone omits that term. Unlike the [ordinary geometric controller](Geometric-MRAC), this branch tracks $`\alpha`$ directly and has no rotational MRAC reference-model state.

## 3. The constrained and unconstrained branches

> **Theory.** [Chapter 6, §6.5](https://link.springer.com/book/9783032503237). Compare the constrained error and the admissible initial condition with the backstepping design. Sections 6.5.2–6.5.4 cover fixed constraints and §6.5.5 introduces time-varying constraints.
>
> [Chapter 6 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch06) including [fixed current-error bounds](https://adaptiveexamples.com/#ch06/dc_motor_backstepping) and [time-varying current-error bounds](https://adaptiveexamples.com/#ch06/dc_motor_funnel_backstepping)

Write $`b=s_{\max}^2-s^\top M s`$ for the code’s `barrier_h`. Use $b$ here to distinguish the margin from the controller step size. For the enabled constraint and $`b>0`$ define

```math
V_s=\frac{s^\top s}{2b},\qquad D=I+2V_s M,\qquad
\beta=\frac{1}{b},\qquad
c_b=\frac{b}{s_{\max}^2}\mathrm{diag}(D)^{-1}c .
```

Here $`\mathrm{diag}(D)`$ denotes the diagonal matrix formed from the diagonal entries. [The code](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L622-L652) divides componentwise. The [gain checks](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L225-L260) require a positive scalar multiple $`M=m_s I`$ when enabled. In that case $`D=(s_{\max}^2/b)I`$ and $`c_b=(b/s_{\max}^2)^2 c`$. Although the general quadratic condition describes an ellipsoid, this checked implementation restricts it to a sphere in the $s$ coordinates.

| Condition | Attitude coupling and update | Reading the record |
|---|---|---|
| `use_constraint=false` | $`c_b=c`$, $`\beta=1`$, $`D=I`$ and $`V_s=\lVert s\rVert^2/2`$ | `barrier_h` is assigned zero by convention. A zero here does not indicate a constraint crossing. |
| Enabled, $`b>0`$ | Use the expressions above. | As $b$ decreases the adaptive scaling grows. Inspect the actual sample interval. |
| Enabled, $`b\le0`$ | Set the rotational parameter derivative to zero and return before replacing the torque. | The controller issues a warning. With a prior valid command the torque slots retain their previous values. The outer loop has already computed a new collective. |

The [caller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L717-L749) continues to allocation and state integration after the early return. A held torque need not give the same four motor commands. The branch assumes previous torque data exist. A first-call violation has no previous valid torque to rely on. The early return also precedes the update of $`V_s`$ and some diagnostic values. Use the measured margin and branch condition to interpret that row.

### What does the supplied limit mean?

The [gain file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json#L158-L191) sets $`\kappa=5`$, $`s_{\max}=0.5`$ and $`M=0.00015625I`$ after scaling. The open condition is

```math
\lVert s\rVert < \frac{0.5}{\sqrt{0.00015625}}=40\ \mathrm{rad/s}.
```

At $`\lVert s\rVert=20`$ rad/s, the quadratic value is 0.0625, $`b=0.1875`$ and the coupling multiplier is $`0.75^2=0.5625`$. The scalar 0.5 alone is **not a body-rate limit**. These examples describe configured arithmetic. They give no operating recommendation or guarantee of invariance.

## 4. Torque and parameter adaptation

> **Theory.** [Chapter 5, §§5.4.1–5.4.2](https://link.springer.com/book/9783032503237). Follow the dead-zone and weighted projection modifications through the parameter update before interpreting their effect on the applied moment.
>
> [Chapter 5 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch05) including [rigid-body attitude control with weighted projection](https://adaptiveexamples.com/#ch05/rigid_body_projection)

Let $`J_c`$ be the nominal inertia, $`g_\omega=(\omega_y\omega_z,\omega_x\omega_z,\omega_x\omega_y)^\top`$ and write

```math
h_c=c_b+K_d s-\dot\alpha,\qquad
\varphi=[g_\omega^\top,\omega^\top,h_c^\top]^\top .
```

The [two torque contributions](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L654-L697) and unprojected update are

```math
\begin{aligned}
\tau_0&=\omega\times(J_c\omega)-J_c h_c,\\
\tau_a&=-K s-\widehat\Theta^\top\varphi,\qquad
\tau=\tau_0+\tau_a,\\
Y&=\beta\,\Gamma_{\mathrm{adap}}\,\varphi s^\top D .
\end{aligned}
```

The adaptive matrix is $`9\times3`$. The update is positive before projection because the control contribution is subtractive. The [column operator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp#L350-L390) applies a separate ball constraint to each nine-vector only if $`\lVert\phi\rVert`$ exceeds `robust_mu`. Its gate uses attitude error. The barrier uses $s$. These two tests can give different answers on the same sample. Each activated correction follows a rate-weighted normal, as described in [robust MRAC](Classical-and-Robust-MRAC).

## 5. Read a run in order

1. From [the recorder](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_logger.cpp#L127-L196) compare `log_Q_vee`, measured angular velocity, `Backstepping alpha` and `Backstepping s`. Verify $`s=\omega-\alpha`$ before drawing conclusions from $`V_s`$.
2. Match `Constraint alpha` to $`s^\top M s`$ in constrained mode. Despite the label it is a scalar quadratic value. The virtual rate $`\alpha`$ has three separate columns.
3. Compare `Barrier h` with the limit minus that value. Read the three logged $`3\times3`$ parameter blocks as rows of one $`9\times3`$ estimate. A projection flag is separate from the barrier test.
4. Trace collective and torque through the [QUADM mixer](Actuator-Command-and-PX4-Interface-Reference) before comparing the normalized motors. Compare [native, SIL and HIL records](Choosing-a-Controller#match-the-comparison-to-the-research-question) at matching steps, gains, initial conditions and reference frames.

The [96-state main vector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L361-L405) contains twelve command-filter coordinates, the translational integrals and reference model, the outer estimates and the 27 rotational coefficients. The virtual rate and the barrier are recomputed from the current sample.

---

[← Previous · Inner-loop attitude control](Inner-Loop-Attitude-Control) · [Next · Predictive control →](Nonlinear-Model-Predictive-Control)
