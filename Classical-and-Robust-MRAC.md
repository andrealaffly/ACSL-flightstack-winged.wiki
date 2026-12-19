# Classical and robust MRAC

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

A vehicle that follows its reference model can still lag the commanded trajectory. Conversely, a good position trace can conceal rapid parameter drift. Model reference adaptive control (MRAC) gives us two separate questions to investigate. How does the designer want the system to respond? How well does the controlled vehicle reproduce that response?

Start with [feedback and observation in native simulation](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Fundamentals-of-Feedback-Control-and-Observation) and [the two control loops](Translational-and-Rotational-Control). The [QUADM geometric example](Geometric-MRAC) applies the following ideas to both force and moment. For the companion treatment, see [classical and robust MRAC in native simulation](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Classical-and-Robust-MRAC).

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.2–3.4 and 3.8. Start with the matching equations. Distinguish the reference signal, the state of the reference model and the plant state before tracing the adaptive term.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [pendulum regulation](https://adaptiveexamples.com/#ch03/pendulum)

To see the distinction in a record, [separate model-following error from user tracking error](Fundamentals-of-Feedback-Control-and-Observation#which-signal-is-the-target) and [trace the resulting force](Outer-Loop-Position-Control).

## 1. The model matching argument

Consider a local matched model with a known input direction $B$, unknown positive diagonal effectiveness $`\Lambda`$ and known feature vector $`\Phi`$. Absorb the fixed feedback into $A$ for this argument. Write the adaptive input as $`\widehat W^\top z`$, where $z$ stacks state, command and **signed** features. Assume ideal constant weights $`W_{\ast}`$ exist such that

```math
\dot x=A_r x+B_r r+B\Lambda\widetilde W^\top z+d,
\qquad
\widetilde W=\widehat W-W_{\ast}.
```

If $`\dot x_r=A_r x_r+B_r r`$ and $`e=x-x_r`$, subtracting gives

```math
\dot e=A_r e+B\Lambda\widetilde W^\top z+d.
```

Take $`A_r`$ Hurwitz, $`Q=Q^\top\succ0`$ and $`A_r^\top P+P A_r=-Q`$. For $`\Gamma=\Gamma^\top\succ0`$ consider

```math
V=e^\top P e+\mathrm{tr}(\widetilde W^\top\Gamma^{-1}\widetilde W\Lambda).
```

The error term contributes $`2e^\top P B\Lambda\widetilde W^\top z`$. Setting $`\dot{\widehat W}=-\Gamma z e^\top P B`$ cancels that cross term, leaving $`-e^\top Qe+2e^\top Pd`$. With $`d=0`$ the derivative controls the error. Identifying the ideal parameters requires additional information, including excitation. A hovering experiment can reveal tracking quality while leaving many feature directions unexcited.

This derivation assumes exact matching and a continuous plant. An aircraft adds attitude tracking error, actuator limits, sampling, filtering and uncertainty. Each changes the argument. The [Lyapunov solver](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/lyapunov_solver/continuous_lyapunov_equation.cpp) and [reference matrices](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L166-L199) show which continuous model the implementation uses.

## 2. Trace the sign through the caller

For the ordinary direct law, write the adaptive correction in one loop as

```math
u_a=\widehat K_x^\top x+\widehat K_r^\top r-\widehat\Theta^\top\Phi,
\qquad s=e^\top P B.
```

Use the **actual** error and $B$ from that loop. For [QUADM translation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L385-L443) the state has six components and $`B=[0,I_3]^\top`$ in block notation. The reference input matrix instead has lower block $`I_3/m`$. For [rotation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L600-L655), $`e=\omega-\omega_r`$ and $`B=I_3`$. The attitude error also drives baseline torque.

| Stored block $W$ | Feature $`\pi`$ passed to the update | Term in the command |
|---|---|---|
| $`\widehat K_x`$ | $x$ | $`+\widehat K_x^\top x`$ |
| $`\widehat K_r`$ | $r$ | $`+\widehat K_r^\top r`$ |
| $`\widehat\Theta`$ | $`-\Phi`$ | $`-\widehat\Theta^\top\Phi`$ |

The [shared helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/adaptive_laws.hpp#L70-L85) evaluates $`Gd_z(\pi s+\sigma\lVert s\rVert W)`$. These [call sites](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L413-L441) pass $`G=-\Gamma`$. Thus the raw derivative is

```math
D=-d_z\Gamma\pi s-d_z\sigma\lVert s\rVert\Gamma W.
```

For the third row, the gradient changes sign and the leakage still points toward zero in the gain metric. The leakage is proportional to $`\lVert s\rVert`$ (an **e-modification**). A constant $`\sigma`$-modification would retain leakage even at $`s=0`$. Check both the helper and its caller before inferring a sign from a plus sign inside the parentheses.

**Scalar check.** Set $`\Gamma=2`$, $`d_z=1`$, $`s=0.4`$, $`\sigma=0.5`$, $`W=3`$ and $`\Phi=1`$. The feature $`-1`$ contributes $`+0.8`$ and the leakage contributes $`-1.2`$. Together they give $`D=-0.4`$ before projection.

## 3. Dead zone and leakage

> **Theory.** [Chapter 4, §§4.3–4.5 and 4.7](https://link.springer.com/book/9783032503237). Compare a dead zone with constant and error-dependent leakage. Identify which signal sets the threshold or scales the term and how measurement errors enter.
>
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [dead-zone MRAC](https://adaptiveexamples.com/#ch04/deadzone)

The [dead-zone operator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/operators/deadzone_opertator.hpp#L64-L70) uses the norm of the selected error, while leakage uses the projected error row $s$. For $`e_0>0`$ and $`0\leq\delta<1`$,

```math
d_z=\mathrm{clip}_{[0,1]}\left(
\frac{\lVert e\rVert-\delta e_0}{(1-\delta)e_0}
\right).
```

With the [ordinary QUADM gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) the translational thresholds are $`0.075`$ and $`0.15`$. The rotational thresholds are $`0.001`$ and $`0.002`$. At translational norm $`0.1125`$ both the gradient and the leakage have half weight. At or below the lower threshold the stored blocks can still contribute to $`u_a`$ even though this update vanishes. A six-vector containing position and velocity has a numerical scaling convention. Interpreting the threshold solely in metres requires zero velocity error.

## 4. Weighted matrix projection

> **Theory.** [Chapter 4, §4.6](https://link.springer.com/book/9783032503237). Compare the metric, boundary condition and sign of the proposed update with the continuous convex projection operator. Check the integrated estimate separately.
>
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [projection of a linear system](https://adaptiveexamples.com/#ch04/projection_dynamics) and [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac)

In the [matrix ball operator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp#L190-L216) let $a$ denote `x_max` and $`\epsilon>0`$ denote `epsilon`. Use the Frobenius product $`\langle X,Y\rangle=\mathrm{tr}(X^\top Y)`$. Define

```math
H=\frac{\lVert W\rVert_F^2-a}{\epsilon}.
```

If $`H>0`$ **and** $`\langle W,D\rangle>0`$, the returned derivative is

```math
D_p=D-H\Gamma W\frac{\langle W,D\rangle}{\langle W,\Gamma W\rangle}.
```

Otherwise $`D_p=D`$. The outward component becomes $`(1-H)\langle W,D\rangle`$. At $`H=1`$ the continuous derivative is tangent. At $`H>1`$ an outward derivative is redirected inward. The factor $`\Gamma W`$ matters for anisotropic adaptation. The projection works on a matrix as a whole, so two columns can share the available radius.

For $`a=0.0225`$ and $`\epsilon=0.04`$ the inner and outer radii are $`0.15`$ and $`0.25`$. The numbers in the file specify **squared** radii and their difference. A tangent step of finite size still adds $`h^2\lVert D_p\rVert_F^2`$ to the squared norm. For a recorded run, check the next stored norm as well as the flag.

## 5. Which law does the selected controller use?

| Controller | Distinction to check in the source |
|---|---|
| QRBP [MRAC_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp#L376-L406) and [MRAC_OBSERVER](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) | Aerodynamic force directions and rate products augment the baselines. The two control loops consult [`USE_PROJECTION_OPERATOR`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp#L87-L95). The [parallel estimators](Model-Reference-Adaptive-Observers-and-Differentiators) have their own equations. |
| QRBP [MRAC_GEOMETRIC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp#L404-L419) | A separate direction cosine matrix (DCM) rotates a learned aerodynamic force. See below. |
| [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) and [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) geometric MRAC | Each loop projects the three ordinary adaptive blocks directly. Gain files and allocation are platform specific. |
| [Two-layer MRAC](Two-Layer-MRAC) | A residual drives learning and an extra gain multiplies the tracking error. |
| [Error-bounding controller](Adaptive-Control-with-Error-Bounding-Control-Inputs) | A separate switching term acts on the command. Parameter projection and force correction have different triggers. |
| [Geometric backstepping](Geometric-Adaptive-Backstepping) | The rotational estimate uses [column projection](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp#L337-L390) with its own activation condition. |
| [NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC) | The adaptive corrections operate independently of the dead-zone and leakage option. [Turning off the latter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L817-L852) sets $`d_z=1`$ and $`\sigma=0`$. The projection calls remain in the adaptive path. |

In QRBP geometric MRAC the [two-feature regressor](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp#L409-L418) scales summed drag and lift coefficients by speed squared. The [wind-to-inertial rotation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp#L286-L300) is $`R_{I\leftarrow W}=R_{I\leftarrow J}R_{J\leftarrow W}`$, where $W$ denotes wind axes and $J$ denotes body axes. The code calls this product `cim.R_I_W`. The force contribution is $`-R_{I\leftarrow W}\widehat\Theta_1^\top\phi_W`$. The [DCM helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/adaptive_laws.hpp#L91-L102) receives a positive gain and computes $`+\Gamma_1 d_z\phi_W s R_{I\leftarrow W}`$. This block has no leakage argument. The [caller projects it separately](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp#L487-L508). A single compile-time flag therefore cannot describe every projected derivative in the stack.

## 6. Reading a run

> **Theory.** [Chapters 3 and 4, §§3.6, 3.9 and 4.10](https://link.springer.com/book/9783032503237). Use the tuning discussion to choose one parameter to vary. Record the actual integration step and retain the initial estimates.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [genetic algorithm tuning](https://adaptiveexamples.com/#ch03/GAtuning)  
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04)

1. Save the platform, controller, scales, gains, time step and enabled options. Keep the trajectory and reference-model traces separate.
2. Reconstruct the command from the stored blocks in the order used by the selected source. Verify the sign and units of each term before comparing with an actuator signal.
3. Recompute $e$, $s$, $`d_z`$, the raw derivative and the projected derivative. Compare consecutive state samples with the [controller step](Controller-Implementation-Reference#2-what-a-controller-step-actually-advances). Separate initialization and reset rows.
4. For simulation comparisons, match the definitions in the [simulation outer loop](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/MRAC-Outer-Loop) and [inner loop](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/MRAC-Inner-Loop). Record which process evaluated the controller and where the signal was measured.

See also [geometric MRAC](Geometric-MRAC), [choosing a controller](Choosing-a-Controller) or [reading material](Reading-Material).

---

[← Previous · PID and PD feedback](PID-and-PD-Feedback) · [Next · Geometric MRAC →](Geometric-MRAC)
