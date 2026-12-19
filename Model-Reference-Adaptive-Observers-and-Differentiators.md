# Model reference adaptive observers and differentiators

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

Suppose a QRBP log contains five yaw-rate curves. One comes from measured body rates transformed to Euler rates. The other four come from different adaptive differentiators operating on the same Euler angles. To judge the curves, first identify what each estimates, which signal drives it and whether the controller actually used the estimate.

Select `__QRBP__` with `__MRAC_OBSERVER__`. This single [controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) runs **four model reference adaptive observers (MRAOs)** and **four model reference adaptive differentiators (MRADs)**. It computes motor commands using the supplied vehicle state. The estimates run alongside this feedback path and enter [the record](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp). They are not eight alternative controller selections.

```mermaid
flowchart TD
    S["Vehicle sample"] --> C["Measured-state MRAC"]
    C --> A["Motor allocation"]
    C -->|Inertial force| O["Four translational observers"]
    S -->|Position and velocity| O
    S -->|Euler angles| U["Unwrap yaw and integrate angles"]
    U --> D["Four differentiators"]
    S -->|Body rates and attitude| J["Euler rate calculation"]
    J --> L["Controller log"]
    O --> L
    D --> L
    A --> L
```

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 8, §§8.2–8.4 and Appendix K, §K.2. Identify the available output, the state to estimate and the information the output contains about that state.
>
> [Chapter 8 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch08) including [adaptive observation of a pendulum](https://adaptiveexamples.com/#ch08/pendulum)

## 1. What is measured?

Write $z$ for the six-vector available to one family, $`y=Cz`$ for its three measured outputs, and $`\hat z`$ for one estimator state. Each instance forms its **own** output innovation $`e_y=y-C\hat z`$. This sign convention differs from the measured-minus-reference error of the control law because the second signal here is an estimate.

| Input | [Translational observer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L979-L1010) | [Angular differentiator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1144-L1176) |
|---|---|---|
| $z$ | $`[p^\top,v^\top]^\top`$ | $`[q_I^\top,\vartheta^\top]^\top`$, with $`\dot q_I=\vartheta`$ |
| Supplied $C$ | $`[0,I_3]`$ | $`[I_3,I_3]`$ |
| Measured output | $v$ | Numerical sum $`q_I+\vartheta`$ under the configured scaling |
| Known input $`u_0`$ | Inertial controller force $`\mu`$ | Euler angles $`\vartheta`$ with yaw unwrapped |
| Regressor $`\Phi`$ | $`[\mu^\top,-g]^\top`$ | $`\vartheta`$ |
| Quantity of interest | Position and velocity estimates | Last three components of $`\dot{\hat z}`$, giving estimated Euler rates |

Here $`q_I`$ denotes the integral of the Euler angles, unrelated to the attitude quaternion. The differentiator operates on a constructed signal. Interpret its output matrix with the numerical scaling in the [differentiator configuration](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json#L328-L436). The [observer configuration](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json#L215-L325) selects velocity for the innovation. Position still enters through initialization. A small velocity innovation alone cannot establish absolute position accuracy.

### An instructive initial condition

[Initialization](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L434-L479) sets all four observer states to the supplied $`[p,v]`$, all four differentiator states to $`[0,\vartheta]`$, and both sets of auxiliary transient states to zero. The estimated matrices start from their configured initial values. The initial innovations are therefore zero for consistent first inputs.

If yaw samples go from $`179^\circ`$ to $`-179^\circ`$, the continuous increment is $`2^\circ`$ on the usual branch. Differencing the wrapped values would instead give $`-358^\circ`$. The [input preparation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L389-L405) unwraps yaw for these estimators. Use radians in calculations. This operation leaves the Euler-coordinate singularity at a vertical pitch unchanged.

## 2. The four variants in each family

> **Theory.** [Chapter 8, §§8.3, 8.5 and 8.6](https://link.springer.com/book/9783032503237). Compare the basic and two-layer observers with their variable-structure variants. For the two-layer variable-structure observer, see §8.6.2.
>
> [Chapter 8 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch08) including [two-layer observation](https://adaptiveexamples.com/#ch08/two_layer_pendulum) and [a variable-structure observer in feedback](https://adaptiveexamples.com/#ch08/output_feedback_pendulum)

Index the parameter matrices by the estimator in use. The following compact notation suppresses this index. Let $`\eta`$ denote a transient state, $`\nu=z-\hat z-\eta`$ and $`\ell`$ the innovation used for injection and adaptation.

| Variant | $`\ell`$ | Extra feedback | Variable-structure term |
|---|---|---|---|
| Basic | $`e_y`$ | None | None |
| VS | $`e_y`$ | None | $`\beta`$ |
| Two-layer | $`C\nu`$ | $`-\hat K_g^\top e_y`$ | None |
| VS two-layer | $`C\nu`$ | $`-\hat K_g^\top e_y`$ | $`\beta`$ |

The state equations encoded in [the observer family](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L979-L1139) and [the differentiator family](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1144-L1309) take the form

```math
\begin{aligned}
u_o &= u_0-\hat K_y^\top y+\hat\Theta^\top\Phi
       -\hat K_g^\top e_y+\beta,\\
\dot{\hat z} &= A_y\hat z+B_o u_o+L\ell,\\
\dot\eta &= A_{\mathrm{tr}}\eta .
\end{aligned}
```

Omit the last equation and the $`K_g`$ term in the single-layer instances. $`A_y,B_o,L,C`$ and $`A_{\mathrm{tr}}`$ are family-specific. In the supplied initialization the homogeneous transient starts at zero, so its exact solution remains zero. The two-layer variants still have the extra gain and update. This is a different construction from [two-layer control on QUADM](Two-Layer-MRAC), which seeds an auxiliary state with the initial tracking error.

The matrix derivatives before projection are

```math
\dot{\hat K}_y=-\Gamma_y y\ell^\top,\qquad
\dot{\hat\Theta}=\Gamma_\Theta\Phi\ell^\top,\qquad
\dot{\hat K}_g=-\Gamma_g e_y\ell^\top .
```

$`\hat K_y`$ and $`\hat K_g`$ are $`3\times3`$. $`\hat\Theta`$ is $`4\times3`$ for MRAO and $`3\times3`$ for MRAD. [The estimator projection helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L71-L83) applies the rate-weighted ball operator to the candidate derivatives. The global flag controlling selected **controller** projection blocks does not gate these calls.

### Variable-structure injection

Write $`\rho=\bar\lambda\bar\theta\lVert\Phi\rVert_2`$. The [observer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1014-L1036) uses $`c=0.01`$ and the [differentiator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1180-L1203) uses $`c=0.002`$. In both families

```math
\beta=\begin{cases}
0,&\lVert d\rVert_2\le10^{-6},\\
c\rho\,d/\lVert d\rVert_2,&\lVert d\rVert_2>10^{-6}.
\end{cases}
```

For VS, $`d=e_y`$. In the combined variant [the MRAO](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1094-L1127) normalizes $`e_y`$, while [the MRAD](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1260-L1297) normalizes $`C\nu`$. These choices coincide when $`\eta=0`$. The distinction matters when reproducing the equations with a different initialization.

## 3. How eight estimates fit into one callback

The controller has a 148-coordinate main array. [The estimator array](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.hpp#L78-L86) has another 267 coordinates. The count can be recovered from the [packing order](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L483-L614).

| Stored terms | MRAOs | MRADs |
|---|---:|---:|
| Four six-vectors | 24 | 24 |
| Two transient six-vectors | 12 | 12 |
| Four $`3\times3`$ output gains | 36 | 36 |
| Four regressor gains | 48 | 36 |
| Two $`3\times3`$ extra gains | 18 | 18 |
| Integrated Euler angles shared by this family | 0 | 3 |
| **Total** | **138** | **129** |

The [run function](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1318-L1362) computes the control law and motor outputs, steps the main array, evaluates the estimator diagnostics at the current unpacked state and advances the separate array. The logger reads the current working estimates and derivatives. The next [`update`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L395-L405) unpacks the advanced array. Avoid shifting the estimate columns forward solely because the logger call comes after integration.

For a positive step $h$ the [estimator integrator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L618-L627) chooses $`n=\lceil h/0.0025\rceil`$ using the [maximum step in seconds](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.hpp#L155-L166). It applies $n$ RK4 steps of $`h/n`$. At 10 ms that gives four 2.5 ms substeps. At 1 ms it gives one 1 ms substep. During each stage [the callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L564-L610) unpacks intermediate states and recomputes the equations with the current measured inputs. The sensor stream does not refresh at the substep frequency. Compare this with the [main cached update](Controller-Implementation-Reference#2-what-a-controller-step-actually-advances).

## 4. Design an estimation comparison

- Match the x, y and z state histories to an independent reference at the same physical point and in the same frame. Separate initialization and steady motion. Report position and velocity errors independently.
- The [rate headers](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp#L290-L304) and [corresponding values](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp#L665-L679) give four Euler-rate estimates plus the kinematic comparison. Convert body rates using the [Euler Jacobian](Coordinate-Frames-Units-and-Timing#body-rates-and-euler-rates) before comparing. The kinematic signal and MRAD can share upstream noise.
- Examine branch crossings, near-zero innovations, sampling gaps and projection activity. Assess lag as well as amplitude. Do not infer estimator accuracy from the tracking error of a controller that uses the supplied state.

See [state estimation](State-Estimation-and-Internal-Estimates) for the upstream measurement path, [command filters](Command-Filters-and-Reference-Derivatives) for desired-signal derivatives and [the treatment of fixed and adaptive differentiators](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Fixed-and-Adaptive-Differentiators) for the corresponding simulation concepts.

---

[← Previous · Internal estimates](State-Estimation-and-Internal-Estimates) · [Next · Reading material →](Reading-Material)
