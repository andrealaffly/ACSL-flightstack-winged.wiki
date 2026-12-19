# Adaptive control with error-bounding control inputs

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

The [QUADM implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp) adds two corrections to geometric MRAC. One changes the inertial force sent to the attitude generator. The other changes the body torque sent to the mixer. Their parameters are fixed before the run. The ordinary adaptive matrices continue to evolve. This explains the **NA** in `MRAC_GEOMETRIC_NA_EBCI`. It qualifies the error-bounding control input (EBCI).

Use `__QUADM__` and `__MRAC_GEOMETRIC_NA_EBCI__`. The lockstep key is `mrac_geometric_na_ebci`. See [the gain file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_NA_EBCI/gains_MRAC_GEOMETRIC_NA_EBCI.json) and [the constrained MRAC discussion](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Constrained-MRAC) for the two sides of a comparison.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 6, §§6.2–6.4. Compare the error the design constrains with the error recorded here. A fixed bound, a time-varying funnel and a limit on motor thrust impose different conditions.
>
> [Chapter 6 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch06) including [fixed pendulum error bounds](https://adaptiveexamples.com/#ch06/pendulum) and [funnel control of a pendulum](https://adaptiveexamples.com/#ch06/pendulum2)

## 1. Identify the error before evaluating the correction

The two loops have different states, different Lyapunov matrices and different units. Write $`R_{I\leftarrow B}`$ for the rotation from body frame $B$ into working inertial frame $I$, $`\omega`$ for body rates and $`x=[p^\top,v^\top]^\top`$. The subscript $r$ denotes an internal reference model, not the original user trajectory.

| Quantity | Translation | Rotation |
|---|---|---|
| Error $e$ | $`x-x_r\in\mathbb R^6`$ | $`\omega-\omega_r\in\mathbb R^3`$ |
| Input direction $B$ | $`[0_{3\times3},I_3]^\top`$ | $`I_3`$ |
| Matrix defining $P$ | Translational reference matrix | $`-K_{p,\omega r}`$ |
| Correction $`u_b`$ | `mu_ebci_tran` in N | `tau_ebci_rot` in N·m |
| Where it enters | [Before force differentiation and tilt](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp#L503-L547) | [After baseline and adaptive torque](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp#L731-L750) |

[Initialization](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp#L155-L208) solves $`A_r^\top P+P A_r=-Q`$ separately for each loop. The code uses the unscaled input direction in this computation of $`B^\top Pe`$. The command matrix in the translational reference model contains an additional mass factor. Substituting that matrix changes the switching condition.

## 2. A direction, a magnitude and a threshold

Define $`z=B^\top Pe`$, $`a=\lVert Pe\rVert_1`$ and $`b=\lVert z\rVert_2`$. For each loop the implementation evaluates

```math
u_b(e)=
\begin{cases}
0, & \text{disabled or }b<\delta,\\
-\dfrac{\bar\xi_d}{\bar\lambda}\dfrac{z}{b}\,a,
 & \text{enabled and }b\ge\delta .
\end{cases}
```

The direction uses the Euclidean norm of a **three-vector**. The magnitude uses the sum of the absolute values of **all** components of $Pe$. Thus a change in the position portion of $Pe$ may change the force correction even when its direction stays fixed. The equality case activates the correction. Below the threshold there is no division by $b$.

For the unconstrained command on the active branch,

```math
z^\top u_b=-\frac{\bar\xi_d}{\bar\lambda}\lVert z\rVert_2\lVert Pe\rVert_1\le0.
```

This identity explains the direction of the input. For example, in a nominal quadratic error calculation with input channel $`B\Lambda`$, a symmetric $`\Lambda\succeq\bar\lambda I`$ gives $`2z^\top\Lambda u_b\le-2\bar\xi_d b\,a`$. Using this estimate in a tracking proof requires an appropriate uncertainty bound, compatible coordinates and the assumed effective input channel. The calculation only concerns the active branch. Sampling, conversion to desired attitude, tracking by the inner loop and motor limits affect what the vehicle realizes.

### A numerical check

Suppose $`Pe=(0.01,-0.02,0,0.03,0.04,0)^\top`$ in the translational computation. Then $`z=(0.03,0.04,0)^\top`$, $`b=0.05`$ and $`a=0.10`$. With the supplied outer gains, $`u_b`$ is approximately $`(-1.5484,-2.0645,0)^\top`$ N. The norm is 2.5806 N. Using only the last three components in the one-norm would give 1.8065 N. These are algebraic test inputs, independent of any recorded flight.

## 3. Follow the correction to the motors

[The translational calculation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp#L395-L516) constructs $`\mu_0`$ and $`\mu_a`$ as in [geometric MRAC](Geometric-MRAC). The adaptive law uses the usual state, command and signed augmented force regressor. Then

```math
\mu=\mu_0+\mu_a+u_{b,t},\qquad T=\lVert\mu\rVert,\qquad b_{3d}=-\mu/T
```

for nonzero force. The force correction changes both collective magnitude and the commanded direction. The force filters also see the corrected input. [The rotational calculation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp#L616-L750) constructs the attitude error, rate reference, baseline and adaptive torque, then forms $`\tau=\tau_0+\tau_a+u_{b,\omega}`$. The mixer receives $`[T,\tau^\top]^\top`$. The [111 integrated coordinates](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp#L339-L391) remain those of the geometric law. Neither algebraic correction adds an adaptive state.

The EBCI cutoff and the [adaptive dead zone](Classical-and-Robust-MRAC) act on different quantities. The former gates an additional **input** using $`\lVert B^\top Pe\rVert`$. The latter modulates an **update** using $`\lVert e\rVert`$. Either may be inactive while the other remains active.

## 4. What the configuration checks

> **Theory.** [Chapter 4, §4.6](https://link.springer.com/book/9783032503237). Projection limits the evolution of parameter estimates. A tracking-error bound requires a separate argument.
>
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac)

The [`EBCI` group](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_NA_EBCI/gains_MRAC_GEOMETRIC_NA_EBCI.json#L245-L252) sets `use_error_bounding_control_input` to `true` for both loops.

| Loop | $`\bar\xi_d`$ | $`\bar\lambda`$ | $`\delta`$ | Prefix of the output variable |
|---|---:|---:|---:|---|
| Translational | 20 | 0.775 | $`10^{-5}`$ | `mu` |
| Rotational | 10 | 1 | $`10^{-5}`$ | `tau` |

When enabled, [startup](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp#L266-L279) requires $`\bar\xi_d\ge0`$, $`\bar\lambda>0`$ and $`\delta>0`$. It checks $`\bar\lambda_t\le1/m_c`$ and $`\bar\lambda_\omega\le1/\lambda_{\max}(J_c)`$ using the nominal [QUADM mass](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L66-L77) and [inertia](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L231-L234). Here $`1/m_c\approx0.77555`$. Passing the checks establishes consistency with the compiled nominal quantities. Actual input effectiveness and the size of external uncertainty require independent evidence.

## 5. Reconstruct the added inputs from a log

The [logger headers](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_logger.cpp#L115-L166) and [values](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_logger.cpp#L344-L393) support a direct check even though there are no dedicated EBCI columns.

- Subtract `mu_baseline` and `mu_adaptive` from `mu_I` component by component.
- From `Control input 2`, `3` and `4` subtract the matching baseline and adaptive `Tau` columns. These slots hold body torques in N·m. Their header suffix `[N]` is misleading. Slot 1 is the collective thrust.
- Check the residuals against the branch formula for the **same sample**. Allow for file precision. Motor forces after clipping cannot generally reconstruct the original torque.

For a controlled comparison, preserve one gain file and change only its EBCI flag between runs of this class. Use [the same mission and time step](Choosing-a-Controller#match-the-comparison-to-the-research-question), then compare the residuals, path error, body-rate error and time spent at the force limits. Distinguish this experiment from [backstepping’s rate-error constraint](Geometric-Adaptive-Backstepping) and [two-layer adaptation](Two-Layer-MRAC).

---

[← Previous · Two-layer MRAC](Two-Layer-MRAC) · [Next · Hybrid resets →](Hybrid-Reference-Model-Resets)
