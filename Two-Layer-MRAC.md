# Two-layer model reference adaptive control

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main)

A vehicle starts a manoeuvre with a position offset. Even a well-behaved closed loop takes time to remove it. Should the adaptive law immediately treat the entire offset as evidence of uncertainty? The two-layer QUADM controller gives a second, explicitly prescribed trajectory to the **initial model-following error**. It learns from the difference between the observed error and that trajectory.

This page follows [`MRAC_GEOMETRIC_2L`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp), selected by `__QUADM__` and `__MRAC_GEOMETRIC_2L__`. The lower-case key is `mrac_geometric_2l`. Both layers discussed here are in **translation**. The aircraft still has a physical attitude loop, implemented by [the geometric rate controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L659-L783).

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 7, §§7.2–7.4. Follow the auxiliary trajectory from its initial condition. Which part of the initial tracking error remains in the signal used by the adaptive law?
>
> [Chapter 7 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch07) including [fast transients in two dimensions](https://adaptiveexamples.com/#ch07/2D_problem)

## 1. Three motions to keep separate

Let $`x=[p^\top,v^\top]^\top`$ be the supplied six-state vector and $`x_r=[p_r^\top,v_r^\top]^\top`$ the reference-model state. Let $`p_u`$ be the desired position. All three positions use the same [working inertial coordinates](Coordinate-Frames-Units-and-Timing). With the measured-minus-reference convention, define

```math
e=x-x_r,\qquad e_a(t_0)=e(t_0),\qquad
\dot e_a=A_a e_a,\qquad \varepsilon=e-e_a .
```

The user tracking error decomposes exactly as

```math
p-p_u=(p_r-p_u)+(e_a)_{1:3}+\varepsilon_{1:3}.
```

The first term describes how the commanded model follows the trajectory. The second is the prescribed transient. The third measures departure from that transient. Plotting only the third term hides an initial displacement.

```mermaid
flowchart TD
    U["User trajectory"] --> R["Reference model"]
    R --> E["Measured state minus model state"]
    X["Measured state"] --> E
    E -->|First sample only| A["Auxiliary error model"]
    E --> D["Residual error"]
    A -->|Subtract| D
    D --> W["Update adaptive matrices"]
    E --> F["Additional force"]
    W --> F
```

## 2. The two linear models

For diagonal $`K_p,K_d`$, set

```math
A(K_p,K_d)=
\begin{bmatrix}
0&I_3\\
-K_p&-K_d
\end{bmatrix},\quad
B=\begin{bmatrix}
0\\
I_3
\end{bmatrix}.
```

The [initialization code](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L170-L222) forms $`A_r=A(K_{p,r},K_{d,r})`$ and $`A_a=A(K_{p,a},K_{d,a})`$. The forced model satisfies $`\dot x_r=A_r x_r+B r/m_c`$ with the same mass-scaled command $r$ as [ordinary geometric MRAC](Geometric-MRAC). The auxiliary state evolves without a command. [The first translational evaluation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L448-L467) writes the initial error into the working state **and** the correct six positions in the integrator array. Later evaluations propagate that state without reseeding it.

The code tests the real parts of the eigenvalues of these two six-dimensional matrices. The desired separation is

```math
\max_i \Re\lambda_i(A_a)<\min_i \Re\lambda_i(A_r).
```

| Axis | Reference $`K_p,K_d`$ | Auxiliary $`K_p,K_d`$ | Reference real part | Auxiliary real part |
|---|---|---|---:|---:|
| x | 8, 1 | 8, 3 | −0.50 | −1.50 |
| y | 9, 2 | 9, 3 | −1.00 | −1.50 |
| z | 9, 2.5 | 9, 3 | −1.25 | −1.50 |

These values follow from the roots of $`s^2+K_d s+K_p`$ using the [supplied gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json). Hence $`-1.50<-1.25`$ in inverse seconds. Failure of this separation test produces a warning. [The startup checks](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L230-L287) separately test the auxiliary model for Hurwitz stability. The comparison concerns the matrices in the code. It excludes the integral feedback in the command, adaptation, saturation and the rest of the vehicle.

## 3. Which error updates which term?

> **Theory.** [Chapter 7, §§7.5–7.6](https://link.springer.com/book/9783032503237). Section 7.5.4 treats weighted projection. Section 7.6 adds tracking constraints. Check which features the selected law actually implements before comparing guarantees.
>
> [Chapter 7 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch07) including [two-layer MRAC with projection](https://adaptiveexamples.com/#ch07/Robust_2D_problem) and [two-layer funnel MRAC](https://adaptiveexamples.com/#ch07/pendulum_funnel)

The Lyapunov matrix in the outer law satisfies $`A_a^\top P+P A_a=-Q`$. The residual gives $`s=\varepsilon^\top P B`$ and the [dead-zone multiplier](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/operators/deadzone_opertator.hpp#L64-L70) uses $`\lVert\varepsilon\rVert`$. The extra force, by contrast, uses the full $e$. With $`\Phi=[\mu_0^\top,(-v\lVert v\rVert/2)^\top]^\top`$, the law is

```math
\mu=\mu_0+\widehat K_x^\top x+\widehat K_r^\top r
      -\widehat\Theta^\top\Phi+\widehat K_g^\top e .
```

| Matrix | Size | Signed regressor passed to the update | Contribution |
|---|---|---|---|
| $`\widehat K_x`$ | 6 × 3 | $x$ | State feedback |
| $`\widehat K_r`$ | 3 × 3 | $r$ | Command feedback |
| $`\widehat\Theta`$ | 6 × 3 | $`-\Phi`$ | Subtractive compensation |
| $`\widehat K_g`$ | 6 × 3 | $e$ | Extra feedback on model-following error |

For example, [the fourth update](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L497-L504) before projection is

```math
D_g=-\Gamma_g d(\varepsilon)
  \left(e s+\sigma_g\lVert s\rVert\widehat K_g\right).
```

The [implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L467-L559) projects the four matrix derivatives independently with their respective rates, then forms the force using the current estimates. See [robust MRAC](Classical-and-Robust-MRAC) for the signed update and weighted normal. The extra 18 coefficients and six auxiliary coordinates increase the [packed controller state](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L348-L410) from 111 to 135. The added states do not introduce an extra motor command.

## 4. Reconstruct a sample

Suppose $`e(t_0)`$ has 0.20 m along x and all other components zero. Then the first residual is zero. The translational adaptive derivatives vanish at that sample even though the baseline still sees the 0.20 m error. The auxiliary x acceleration is $`-8(0.20)=-1.6`$ m/s². At $`h=0.010`$ s the [cached derivative update](Controller-Implementation-Reference#2-what-a-controller-step-actually-advances) gives the next auxiliary position error 0.20 m and velocity error −0.016 m/s. These values illustrate one numerical step. They are independent of how the vehicle actually moves over the interval.

With the supplied dead-zone parameters, the multiplier is zero through a residual norm of 0.005 and reaches one at 0.010 in the numerical coordinates of the six-vector. Position and velocity have different units. These thresholds cannot be read as a position tolerance in metres.

## 5. Compare the two laws

1. Use [the QUADM examples](Choosing-a-Controller#quadm) and [the native two-layer design](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Two-Layer-MRAC). Record the initial state, the ordinary and auxiliary gains, the actual step and the controller revision. The two controllers have separate JSON files.
2. In [the logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_logger.cpp#L181-L209) identify `e_aux`, `eps`, `mu_two_layer`, `K_hat_g_translational` and the projection flag. Compare the three terms in the position identity and check $`\widehat K_g^\top e`$ with the recorded additional force.
3. Repeat with the same user trajectory, plant, sample times and starting offset. Compare path error, control effort and saturation as well as residual error. A small residual can coexist with a large prescribed transient.

The [SIL and HIL instructions](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) for the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) refer to an earlier flight-stack revision when discussing availability. [The present selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) includes this pair. Confirm the handshake and compare the numerical inputs before interpreting a difference between native simulation and the external controller.

See also [error-bounding inputs](Adaptive-Control-with-Error-Bounding-Control-Inputs) for a different way to modify geometric MRAC and [hybrid resets](Hybrid-Reference-Model-Resets) for a discrete change of reference state.

---

[← Previous · Geometric MRAC](Geometric-MRAC) · [Next · Error-bounding inputs →](Adaptive-Control-with-Error-Bounding-Control-Inputs)
