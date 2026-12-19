# Command filters and reference derivatives

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

A force command becomes a desired attitude. The rate of that attitude depends on how fast the force direction changes. Differentiating a sequence of noisy samples directly would amplify high-frequency changes. The stack uses small dynamic systems whose states travel with the selected controller. Their outputs approximate derivatives over a finite bandwidth.

To distinguish these internal signals from velocity estimates or a differentiated sensor measurement, see [state estimation](State-Estimation-and-Internal-Estimates), [adaptive differentiators](Model-Reference-Adaptive-Observers-and-Differentiators) and [the discussion of differentiators](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Differentiators-in-the-Control-Architecture).

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 2, §§2.2 and 2.8.3. Treat the filter as a dynamical system and examine the stability of its unforced states. The [command-filtering paper](Publications#m3-command-filtering) addresses command filtering in backstepping.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

## Between the two control loops

![Comparison of QUADM Euler, QRBP body-rate and geometric command paths. Differentiation acts on a different signal in each path.](images/architecture/filters.png)

Start at the [outer-loop force](Outer-Loop-Position-Control#from-force-to-attitude). If the requested thrust direction is fixed but heading changes, the vehicle can still need a nonzero angular rate. Follow the heading input as well as the force. At the [inner loop](Inner-Loop-Attitude-Control#which-rates-are-compared), identify whether the feedback variable is an Euler rate, a body rate or a reference-model state. The table in [Section 4](#4-geometric-mrac-and-hybrid-nmpc-use-different-force-signals) covers the special treatment of force in hybrid NMPC.

## 1. One shared filter, two states

For scalar input $u$, the [shared command filter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/command_filter.hpp#L65-L154) represents

```math
\dot z=Az+Bu,\qquad y=Cz,\qquad
A=\begin{bmatrix}
-a&-b\\
1&0
\end{bmatrix},\quad B=\begin{bmatrix}
1\\
0
\end{bmatrix},\quad C=[c,\ 0].
```

Its zero-state transfer function is $`H(s)=cs/(s^2+as+b)`$. At low frequencies $`H(s)\simeq(c/b)s`$. Thus $`c/b`$ gives the approximate derivative scaling. At high frequency the magnitude falls as $`c/\lvert s\rvert`$. In the hybrid controller the same states also give an output $`[0,b]z`$ with transfer function $`b/(s^2+as+b)`$.

| Input, with supplied parameters | $a$ | $b$ | $c$ | Low-frequency derivative scale |
|---|---:|---:|---:|---:|
| Tilt angles, ordinary geometric forces, hybrid force | 72 | 1600 | 1600 | 1 |
| Euler or body rates in the PID and ordinary MRAC paths | 50 | 2500 | 375 | 0.15 |
| Backstepping force | 72 | 1600 | 800 | 0.5 |
| Backstepping desired-frame rate | 50 | 2500 | 250 | 0.1 |

The [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L174-L263) and [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L81-L170) headers supply the angle and rate matrices for the fixed cascades. For the geometric laws read the `FILTERS` object, including `scaling_coef`, in [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json), [ordinary QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json), [two-layer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json), [error-bounding](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_NA_EBCI/gains_MRAC_GEOMETRIC_NA_EBCI.json), [backstepping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json) or [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json). [Hybrid NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json) has a separate low-pass output row.

## 2. The first sample and subsequent samples

[`setMatrices`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/command_filter.hpp#L82-L89) computes $`-A^{-1}B`$ and clears the start flag. [`linkStates`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/command_filter.hpp#L97-L102) reserves two consecutive entries in the main state array. At the first [`update`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/command_filter.hpp#L111-L131) the filter sets

```math
z_0=-A^{-1}Bu_0=[0,\ u_0/b]^\top .
```

Consequently $`\dot z_0=0`$, the derivative output is zero and the hybrid low-pass output equals the input. Starting with a nonzero hover force does not by itself create a derivative pulse. Calling `linkStates` again relinks the storage. It does not restart the filter.

**A hand calculation.** Start with a constant input of $4$ and the ordinary force matrices. The state is $`(0,0.0025)`$. At a step to $5$, the cached derivative becomes $`(1,0)`$ and the output at that instant is still zero. With a $`0.010`$ s state step, the next state is $`(0.010,0.0025)`$ and the derivative output is $16$ in input units per second. A difference quotient would have yielded $100$ at the jump.

## 3. PID and body-rate cascades

| Implementation | First pair | Following stage | Source of yaw motion |
|---|---|---|---|
| [QUADM PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L254-L284) | Desired roll and pitch to Euler rates | Two more filters act on these rates to estimate Euler accelerations | Trajectory supplies yaw rate and acceleration |
| QRBP [PID_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp), [MRAC_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp#L534-L563) and [MRAC_OBSERVER](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L815-L845) | Desired roll and pitch to Euler rates | Map the full desired Euler-rate vector using measured orientation. Filter the three resulting body-rate components | Trajectory yaw rate enters that map |

QUADM therefore uses eight scalar filter states. These QRBP controllers use ten. The presence of yaw coefficients in a header alone does not establish a yaw-filter call. The [fixed feedback example](PID-and-PD-Feedback) shows where the two angular accelerations enter different torque equations.

## 4. Geometric MRAC and hybrid NMPC use different force signals

> **Theory.** [Chapters 3 and 5, §§3.8 and 5.3](https://link.springer.com/book/9783032503237). When differentiating a virtual command, identify which feedback and adaptive terms enter it before taking its derivative.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03)  
> [Chapter 5 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch05) including [DC motor control](https://adaptiveexamples.com/#ch05/dc_motor)

In the [frame convention](Coordinate-Frames-Units-and-Timing#1-state-coordinates-and-rotations), $`B_d`$ denotes the desired body frame, $B$ the measured body frame and $I$ the working inertial frame. The order of rotation and filtering determines which rate components enter a filter.

| Law | What determines collective and attitude? | What is differentiated? |
|---|---|---|
| [Ordinary MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L482-L578), [two-layer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp), [error-bounding](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp), [QRBP geometric](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp) and [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) | Current total force sets the norm and direction | Filter each force component, form $`R_{I\leftarrow B_d}^{\top}\dot R_{I\leftarrow B_d}`$, extract the rate vector, apply $`R_{B\leftarrow B_d}`$ and filter the resulting components |
| [Backstepping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L585-L618) | The force norm and direction feed the geometric construction | Filter rates in desired axes. Differentiate the transport in the virtual-rate derivative |
| [Hybrid NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L906-L920) | [Raw norm sets collective. Low-pass force sets direction](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L966-L1019) | Derivative and low-pass rows read the same three pairs of states. The inner optimizer receives a preview |
| [Coupled NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp) | Motor thrusts are decision variables. Desired orientation belongs to a prediction reference | No shared two-state command-filter bank in the three-state controller model |

In the hybrid preview, [the code copies the three pairs](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1073-L1104) and [evaluates intermediate states](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L925-L939) with a held input over a prediction interval. Those copies evolve separately. This distinction matters when comparing predicted and current tilt during a turn.

## 5. Which step advances the filter?

[`writeStateDerivatives`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/command_filter.hpp#L139-L151) copies a derivative evaluated in `update`. During the [main controller integration](Controller-Implementation-Reference#2-what-a-controller-step-actually-advances), intermediate stages receive the same derivative. The resulting component step is

```math
z_{k+1}=(I+hA)z_k+hBu_k.
```

For these underdamped matrices, the two homogeneous discrete eigenvalues have equal modulus $`\sqrt{1-ah+bh^2}`$. Decay requires $`0<h<a/b`$. For the force pair this gives $45$ ms. For the rate pair it gives $20$ ms. At $10$ ms the respective moduli are approximately $`0.663`$ and $`0.866`$. At $20$ ms the rate pair reaches unit modulus. This calculation concerns the isolated fixed-step filter. A closed-loop stability assessment also needs the plant, time variation, feedback and actuator path. The [hybrid prediction interval](NMPC-with-Hybrid-MRAC) and [observer substeps](Model-Reference-Adaptive-Observers-and-Differentiators) solve different problems.

## 6. Inspecting or changing a filter

1. Identify the input signal and its coordinates. Compare the effective $`A,B,C`$ after scaling. Check that $A$ is invertible and the intended homogeneous dynamics decay at the actual integration interval.
2. Follow the index through state linking and derivative packing in the same order. In [ordinary QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L319-L342) the first six pairs cover three force and three transported-rate components.
3. Test a constant input, a step and a slow ramp. Record the output before the step and the stored state after it. Distinguish a newly constructed controller from a reference jump inside a running one.
4. When comparing [SIL and HIL](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations), match the peer interval, controller period and input sequence. A 5 ms prediction grid does not imply 200 Hz measurements. Use the [timing reference](Coordinate-Frames-Units-and-Timing) to identify the relevant clock.

---

[← Previous · Outer-loop position control](Outer-Loop-Position-Control) · [Next · Inner-loop attitude control →](Inner-Loop-Attitude-Control)
