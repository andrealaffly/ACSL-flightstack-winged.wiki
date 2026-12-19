# Hybrid reference-model resets

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

A hybrid reference model evolves continuously between events. At an event, a reset rule changes its internal state. To interpret a reset, identify the condition that permits it, the state that jumps, the states that carry through and the quantity used to judge tracking.

**QUADM example.** The [registered implementation](Aircraft-and-Controller-Coverage) with this reset is `nmpc_hybrid` on QUADM. It resets its translational reference model toward the supplied vehicle state while retaining the adaptive gains. The user trajectory, the NMPC prediction and the reference-model state have separate roles. This page derives the implemented reset and explains what an experiment can establish about it. The surrounding controller is described in [NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC). [Invoked controller reset][reset]

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 9, §§9.2–9.4. Track the state that flows, the condition that allows a jump and the state immediately after the jump.
>
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

## The state that follows the model

Let $`p(t),v(t)\in\mathbb R^3`$ be the supplied position and velocity in north–east–down coordinates, and let $`x(t)=[p(t)^\top,v(t)^\top]^\top\in\mathbb R^6`$. Write $`x_r(t)=[p_r(t)^\top,v_r(t)^\top]^\top\in\mathbb R^6`$ for the translational reference-model state and $`p_u(t)\in\mathbb R^3`$ for the user position command. Between resets the controller computes

```math
\dot x_r=A_r x_r+B_r r_o,\qquad
A_r=\begin{bmatrix}
0&I_3\\
-K_p&-K_v
\end{bmatrix},\qquad
B_r=\begin{bmatrix}
0\\
K_p
\end{bmatrix},
```

where $`K_p,K_v\in\mathbb R^{3\times3}`$ are configured model gains and $`r_o(t)\in\mathbb R^3`$ is constructed from the held outer optimizer force and its nominal position/velocity continuation. It is not simply $`p_u(t)`$. The reference-model state is also distinct from the sequence of predicted states used inside the optimizer. [Model construction][model] · [Outer command][command] · [Reference-model derivative][model-rhs]

Define the model-following error $`e=x-x_r\in\mathbb R^6`$ and the user-position error $`e_u=p-p_u\in\mathbb R^3`$. Their position components obey

```math
e_u=(p-p_r)+(p_r-p_u).
```

Reducing the first term by moving the reference model can increase the second term. Keeping both errors visible is essential when interpreting a reset. The model-following error drives adaptation. The user-position error measures the aircraft's performance on its commanded path. [Classical and robust MRAC](Classical-and-Robust-MRAC) · [Logged model and user states][logger]

## Guard, jump map and dwell time

Let $`t_j`$ denote a controller call time, $`t_{\mathrm{last}}`$ the stored last-reset time, $`\delta>0`$ a position-error threshold, $`T_d>0`$ a minimum reset interval, and $`0<\rho<1`$ a retained-error fraction. At the start of `run()`, the code clears the current reset flag. With `use_hybrid=true`, it compares **pre-reset** position error and elapsed controller time with two thresholds.

```math
\|p(t_j)-p_r(t_j^-)\|_2\geq\delta,
\qquad t_j-t_{\mathrm{last}}\geq T_d.
```

When both inequalities hold, it applies

```math
\begin{aligned}
x_r(t_j^+)&=x(t_j)-\rho\bigl(x(t_j)-x_r(t_j^-)\bigr),\\
t_{\mathrm{last}}^+&=t_j,\qquad n_{\mathrm{reset}}^+=n_{\mathrm{reset}}+1.
\end{aligned}
```

Otherwise the reset operation leaves the reference state and reset count unchanged. The ordinary controller computation and integration still proceed. The trigger uses position alone. The map changes all six reference coordinates, including velocity. The controller writes the reset state into both the named reference member and its integration-array block. [Guard and map][helper] · [Controller writeback][reset]

| Quantity | Checked-in value | Interpretation |
| --- | --- | --- |
| `HYBRID.use_hybrid` | `true` | Enable the reset when the build selects `__NMPC_HYBRID__`. The default build instead selects standalone `__NMPC__`. |
| `error_norm_threshold` | $`0.30\,\mathrm m`$ | Threshold on $`\lVert p-p_r\rVert_2`$. |
| `rho` | $`0.5`$ | Retain half of each component of $`x-x_r`$ at a reset. |
| `dwell_time` | $`1.0\,\mathrm s`$ | Minimum elapsed controller time between resets. |

These values come from the hybrid gain file. Its reader does not enforce the theoretical ranges stated above. For example, $`\rho=1`$ produces no contraction and $`|\rho|>1`$ expands the error. Zero dwell time permits consecutive-tick resets. With a positive dwell and monotonically advancing controller time, events remain at least $`T_d`$ apart. The guard is tested only on controller calls, so an event can occur later than the first continuous-time threshold crossing. [Gain file][gains] · [Parameter reader][reader] · [Build selection][selection]

On the first update, the reference models are initialized from the supplied translational state and body rate. The adaptive matrices start at zero. The [initial plan](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L268-L316) uses hover force. Each [force filter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/command_filter.hpp#L111-L131) starts at the equilibrium of its first actual input. The last-reset time starts at $`-T_d`$, which permits an initial event in principle, but the ordinarily initialized model-following error is zero. The negative timestamp alone is not evidence that a reset occurred. [Measured-state initialization][initialization] · [Zero initial gains][initial-gains] · [Initial reset time][initial-time]

## What the reset proves

> **Theory.** [Chapter 9, §§9.3 and 9.4.3](https://link.springer.com/book/9783032503237). Check what decreases at a jump and what must also hold during the intervening flow. Distinguish the model-following error from the mission error.
>
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

The supplied state is unchanged by the map. Direct substitution therefore gives

```math
e(t_j^+)=x(t_j)-x_r(t_j^+)=\rho e(t_j^-).
```

For any fixed symmetric $`P\succ0`$, define $`V_e=e^\top Pe`$. Then

```math
V_e(t_j^+)=\rho^2V_e(t_j^-),\qquad
V_e(t_j^+)-V_e(t_j^-)=-(1-\rho^2)V_e(t_j^-).
```

Thus $`\rho=0.5`$ retains one quarter of this quadratic model-following error at the event. This identity does not require an optimal NMPC solution. It follows from the reset map alone. If an applicable MRAC Lyapunov function also contains parameter-error terms whose estimates and ideal parameters are unchanged across the event, those terms retain their values. The reset therefore does not generally scale the **whole** Lyapunov function by $`\rho^2`$.

A full stability result would additionally need a valid flow inequality for the selected plant, matching assumptions, bounded reference signals, treatment of actuator limits and disturbances, and a compatible sampled implementation. A local optimizer's cost decrease is not that flow inequality. Likewise, the reset cannot instantaneously change physical position or guarantee a reduction of $`\|p-p_u\|`$. These are distinctions between the algebraic identity above and a stability or performance claim for the complete interconnection. [Adaptive foundations](Classical-and-Robust-MRAC) · [Predictive and adaptive interconnection](NMPC-with-Hybrid-MRAC)

**Numerical example.** Suppose only the north components differ, with $`p_N=0.40\,\mathrm m`$, $`p_{r,N}=0`$, $`v_N=0.20\,\mathrm{m/s}`$ and $`v_{r,N}=0`$, and the dwell has elapsed. With the supplied $`\delta`$ and $`\rho`$, the guard fires. The reference changes according to the jump map.

| North-axis quantity | Before the reset | After the reset |
| --- | --- | --- |
| Supplied position $`p_N`$ | $`0.40\,\mathrm m`$ | $`0.40\,\mathrm m`$ |
| Reference position $`p_{r,N}`$ | $0$ | $`0.20\,\mathrm m`$ |
| Model position error $`p_N-p_{r,N}`$ | $`0.40\,\mathrm m`$ | $`0.20\,\mathrm m`$ |
| Reference velocity $`v_{r,N}`$ | $0$ | $`0.10\,\mathrm{m/s}`$ |
| Model velocity error $`v_N-v_{r,N}`$ | $`0.20\,\mathrm{m/s}`$ | $`0.10\,\mathrm{m/s}`$ |
| User position error, if $`p_{u,N}=0`$ | $`0.40\,\mathrm m`$ | $`0.40\,\mathrm m`$ |

This is a calculation of the map, not an observed flight or SIL result. If the pre-reset position error were $`0.80\,\mathrm m`$, the post-reset value would still be $`0.40\,\mathrm m`$, above the $`0.30\,\mathrm m`$ threshold. The dwell prevents an immediate second reset in that case. The threshold is consequently not an invariant bound on position error.

## Retained learning and execution order

The reset leaves the adaptive matrices, angular-rate reference, force-filter states, disturbance integral and optimizer warm starts untouched. The user trajectory and supplied vehicle state are also retained. The subsequent outer adaptation uses the new model-following error. Holding its other factors fixed, each unmodified gradient term proportional to $`e^\top PB`$ is multiplied by $`\rho`$ at the event. The already learned gains are retained rather than restarted. [Reset implementation][reset] · [Outer adaptation][adaptation]

At each call the order is reset, optional disturbance estimate, outer solve or held force, outer adaptive correction, force filtering and attitude construction, inner solve or held torque, inner adaptive correction, motor allocation, integration, and logging. The runtime `model(y,dy,t)` copies derivatives computed earlier in that call. Although the stepper is named RK4, the supplied derivative is constant across its stages, giving an effective update $`y_{j+1}=y_j+h_j\dot y_{\mathrm{cached}}`$. The exact same-instant reset identity therefore does not imply high-order integration of the continuous flow. [Run order][run] · [Runtime model][runtime] · [Implementation reference](Controller-Implementation-Reference#2-what-a-controller-step-actually-advances)

The file `hybrid_functions.hpp` also contains an earlier energy/series-based helper in another namespace. The QUADM controller calls the error-norm helper linked here. Its behavior should not be inferred from the existence of that other utility or from controller names in another repository. QRBP's q/b coordinate change belongs to a different implementation. [Aircraft and controller coverage](Aircraft-and-Controller-Coverage)

## Read the event log alongside the mission error

Use [Testing hybrid reference-model resets](Testing-Hybrid-Reference-Model-Resets) for a controlled off/on experiment. Keep the same `nmpc_hybrid` build, gains, trajectory and initial conditions, changing only `HYBRID.use_hybrid`. Switching to standalone `nmpc` also changes the prediction, control and adaptation architecture and cannot isolate the reset's effect.

The reset flag, count and last-reset time identify events. The ordinary event row contains the **post-reset** named reference state used for that call's command calculation, while the integration array has already advanced before the logger executes. Adjacent rows belong to different call times. With $`\rho\ne0`$, $`e^+/\rho`$ reconstructs a pre-reset error *assuming the implemented map*. It is not an independent verification of that map. Independent same-instant verification requires recording $x$, $`x_r^-`$ and $`x_r^+`$ around the reset. The normal logger also omits the adaptive matrices, so a direct measurement of gain retention requires additional instrumentation. [Logger fields][logger] · [Recorded values][log-values] · [State import and runtime model][runtime]

Evaluate $`p-p_u`$ separately from $`p-p_r`$, and inspect motor clipping and computation time alongside reset counts. A smaller reference-model error at the event is expected from the construction. An improvement in aircraft tracking, actuator demand or execution time must come from the matched-run evidence.

### Check both sides of the event

The [controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L451-L486) supplies the full error $e$ and its first three components to the [reset helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/hybrid_functions.hpp#L297-L351). The comparisons include equality. The following independent examples assume resets are enabled.

| Pre-event position norm | Time since last reset | Decision | What changes at the jump? |
|---|---|---|---|
| 0.29 m | 2.00 s | Hold | Even a large velocity error cannot trigger a jump alone |
| 0.30 m | 0.99 s | Hold | Dwell blocks the event |
| 0.30 m | 1.00 s | Reset | Position error becomes 0.15 m and every velocity error component halves |
| 0.80 m | 1.01 s | Reset | Position error remains 0.40 m. Dwell starts again |

To check an event independently, capture the reference immediately before and after the helper, with identical measured state and time. Compare the six differences with $`\rho e^-`$, record the count increment, and verify that the rate reference and all six adaptive matrices are unchanged **at the jump**. The [following calculations](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1515-L1555) can then advance those states normally. A jump can occur on a tick with a held outer baseline.

Compare the guard with [the first](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Hybrid-MRAC-Formulation-1) and [second hybrid formulations](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Hybrid-MRAC-Formulation-2). For a matched [SIL or HIL experiment](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) preserve the actual event sequence and the user trajectory alongside the controller record.

## Further reading and applicability

For hybrid-system and adaptive-reference theory, see [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 9, §§9.2–9.6. Computational cost and tuning appear in 9.10–9.11. [Book section map](Reading-Material#b1-robust-adaptive-systems). The related [UAV hybrid paper](Publications#p3-hybrid-mrac-for-multirotor-uavs) and [hybrid convergence-rate paper](Publications#p4-hybrid-systems-and-convergence-rate-design) provide additional formulations. Compare their plant jumps, guards, and adaptive states with the reset above. The one-jump error contraction derived here is not, by itself, their full tracking or stability result.

> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

[reset]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L451-L486
[model]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L209-L235
[command]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L519-L561
[helper]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/hybrid_functions.hpp#L297-L351
[gains]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json#L213-L220
[reader]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L159-L162
[selection]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp#L68-L73
[initialization]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp
[adaptation]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp
[run]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1515-L1556
[runtime]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp
[logger]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_logger.cpp#L94-L189

[model-rhs]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L796-L807
[initial-gains]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L192-L195
[initial-time]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L314-L316
[log-values]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_logger.cpp#L294-L415

---

[← Previous · Error-bounding inputs](Adaptive-Control-with-Error-Bounding-Control-Inputs) · [Next · Internal estimates →](State-Estimation-and-Internal-Estimates)
