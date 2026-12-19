# Fundamentals of feedback control and observation

> [Home](Home) · [UAV control system architecture](Flight-Stack-Architecture) · [Reading material](Reading-Material) · [Controller index](Technical-Reference-Index#controller-and-log-index)

A UAV follows its internal reference almost perfectly, yet cuts the corner of the commanded path. Can both statements be true? Yes. The command describes the maneuver, while a reference model describes how the aircraft should respond to that command. Separating these signals is the first step in deciding whether to change the trajectory, the model or the feedback law.

This guide connects three questions. **What does the control law try to achieve?** Start with the methods below. **Which signals does it use?** Follow the [outer loop](Outer-Loop-Position-Control), [command filters](Command-Filters-and-Reference-Derivatives) and [inner loop](Inner-Loop-Attitude-Control). **Which code ran?** Check the [aircraft and controller](Aircraft-and-Controller-Coverage), [configuration](Configuration-Reference) and [execution path](Flight-Stack-Architecture-and-Execution-Flow). The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) has a [parallel introduction](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Fundamentals-of-Feedback-Control-and-Observation) for the native implementations.

## Choose a reading path

| What are you trying to understand? | Read in this order | Try it in the flight stack |
|---|---|---|
| Why does a position error change attitude? | [PID and PD](PID-and-PD-Feedback) → [Force and attitude](Translational-and-Rotational-Control) → [Inner feedback](Inner-Loop-Attitude-Control) | Reproduce the [position offset calculation](Outer-Loop-Position-Control#one-position-error-two-controllers) and follow the pitch command. |
| What does an adaptive controller learn from? | [Classical and robust MRAC](Classical-and-Robust-MRAC) → [Geometric MRAC](Geometric-MRAC) → [Two-layer MRAC](Two-Layer-MRAC) | Separate the two errors below, then inspect what changes in the [one-gain experiment](Your-First-Control-Experiment). |
| Which quantity is constrained? | [Error-bounding control inputs](Adaptive-Control-with-Error-Bounding-Control-Inputs) → [Geometric adaptive backstepping](Geometric-Adaptive-Backstepping) | Compare a bound on a tracking signal with a [limit on a rotor force](Actuator-Command-and-PX4-Interface-Reference). |
| What is optimized and what can jump? | [Predictive architectures](Nonlinear-Model-Predictive-Control#two-predictive-architectures) → [NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC) → [Hybrid resets](Hybrid-Reference-Model-Resets) | Check the reference immediately before and after a [reset event](Testing-Hybrid-Reference-Model-Resets). |
| Where did a plotted derivative come from? | [Vehicle and internal estimates](State-Estimation-and-Internal-Estimates) → [Observers and differentiators](Model-Reference-Adaptive-Observers-and-Differentiators) → [Command filters](Command-Filters-and-Reference-Derivatives) | Trace one QRBP estimate to the [sensor input](Sensor-and-State-Estimation-Reference) and check whether the motor calculation reads it. |

## Which signal is the target?

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.3–3.4 and 3.8. In model reference adaptive control (MRAC), identify the commanded input, the reference model and the tracking error before inspecting the update law.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

![Along one position axis, a 0.02 m lag behind the reference model and a 0.15 m model lag add to a 0.17 m lag behind the user command.](images/architecture/targets.png)

Let $`p_u`$, $`p_r`$ and $p$ be the user position, reference-model position and supplied vehicle position at one instant, in the same frame and in meters. Insert and subtract $`p_r`$ to obtain

```math
\underbrace{p-p_u}_{\text{task error}}
=\underbrace{p-p_r}_{\text{model-following error}}
+\underbrace{p_r-p_u}_{\text{model response relative to the command}}.
```

**A single coordinate.** Suppose the path calls for $`1.00`$ m, the model calls for $`0.85`$ m and the supplied position is $`0.83`$ m. The model-following error is $`-0.02`$ m. The model itself trails the command by $`0.15`$ m. The aircraft therefore trails the user target by $`0.17`$ m. This decomposition tells you to inspect the reference response before changing an adaptation gain.

With ordinary [QUADM geometric MRAC](Geometric-MRAC), use the [logged error and model offset](Outer-Loop-Position-Control#inspect-one-controller-update) to check this sum. Use [task error](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) to compare controllers when only one has an internal reference model. For the [two-layer design](Two-Layer-MRAC), a further transient model changes the signal used for adaptation.

### Keep the models separate

| Object | What it produces | How to recognize it |
|---|---|---|
| User trajectory | Position, its derivatives and heading as functions of time | The [trajectory provider](Trajectory-and-Reference-Generation) evaluates the command or reads the supplied reference. |
| Plant | State resulting from the applied inputs and disturbances | In SIL and HIL the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) advances the aircraft. On the vehicle the [state interface](Sensor-and-State-Estimation-Reference) provides estimates of its motion. |
| MRAC reference model | A target response with its own memory | The controller propagates a model state. The [hybrid implementation](Hybrid-Reference-Model-Resets) can change part of that state at an event. |
| NMPC prediction model | Future states for a candidate input sequence | [Nonlinear model predictive control](Nonlinear-Model-Predictive-Control) predicts a horizon and applies the first command. Later entries are predictions that can change at the next solve. |

## Shared notation

| Symbol | Meaning in these guides | Check when reading a log |
|---|---|---|
| $`I,B,B_d`$ | Working inertial, current body and desired body frames | Identify the origin and heading convention. The vertical axis in $I$ points down. |
| $`v_A=R_{A\leftarrow B}v_B`$ | One vector expressed in two bases | Read the arrow from the input frame to the output frame. The inverse is the transpose. |
| $`\mu,T,\tau`$ | Inertial propulsive force in N, collective thrust in N and body moment in N·m | The first quantity is a vector. The second is a scalar. The last acts about the body axes. |
| $`\omega_d,\omega_r,\omega`$ | Desired, reference-model and measured angular velocities, in rad/s | Express all three in the same axes before subtracting them. Euler angle rates have a separate meaning. |
| $`f_i`$ | Requested force of rotor $i$ in N | Distinguish raw force, limited force and normalized command. The C++ vector `u` at a mixer contains collective thrust and three moments. |
| $`k,j`$ | Controller update and prediction index | In $`R_{I\leftarrow B}(j\mid k)`$ the arrow changes coordinates. The argument identifies the prediction made at update $k$. |

[Frame transformations and timestamps](Coordinate-Frames-Units-and-Timing) · [Actuator interface](Actuator-Command-and-PX4-Interface-Reference) · [Lockstep exchange](SIL-and-HIL-Lockstep-Reference)

### Read the same quantity in equations and code

In the [QUADM geometric implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp), C++ identifiers retain the frame names used by the source. Read a matrix by the vector it acts on. The [arrow convention](Coordinate-Frames-Units-and-Timing) makes that operation explicit.

| Quantity | QUADM identifier | Interpretation |
|---|---|---|
| $`R_{I\leftarrow B}`$ | `Rji` | Current body axes expressed in the working inertial frame. |
| $`R_{I\leftarrow B_d}`$ | `R_d` | Desired body axes expressed in the same frame. |
| $`\omega_d^{B_d}`$ | `omega_d_in_K` | Desired angular rate in desired body coordinates. |
| $`\omega_d`$ | `omega_d` | The same desired rate expressed in current body coordinates. [Backstepping](Geometric-Adaptive-Backstepping) denotes this transported vector by $w$. |
| $`\omega_r`$ | `omega_ref` | State of the angular-rate reference model. |

For the calculation, see the [desired basis](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L503-L527), [rate transport](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L559-L578) and [attitude error](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L590-L609).

## What can a result establish?

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 2 and 4, §§2.6–2.8 and 4.3–4.6. Compare convergence with boundedness. When applying a robust modification, identify the quantity it acts on and the assumptions used to obtain the bound.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)  
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac)

| Observation | What it supports | What to check next |
|---|---|---|
| The error is small on a finite maneuver. | A tracking statement for that interval, configuration and input. | [Peak and RMS errors](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight), timing, disturbances and actuator limits. A stability proof also needs a model and assumptions. |
| Projection acts on an adaptive matrix. | A constraint mechanism modified the update. | [Projection and leakage](Classical-and-Robust-MRAC). A parameter bound alone gives no rotor-force or position-error limit. |
| A reset reduces model-following error. | The reference may have moved toward the vehicle. | Check [which state jumped](Hybrid-Reference-Model-Resets) and plot the independent user error. |
| A prediction cost decreases. | The optimizer improved its candidate according to its objective. | Check the [applied command](Nonlinear-Model-Predictive-Control), the next measured state and tracking of the user path. |
| An estimate agrees with a recorded signal. | The two traces agree under the chosen alignment. | Trace the [feedback input](Model-Reference-Adaptive-Observers-and-Differentiators). A controller may compute estimates solely for comparison. |

## Match a method to an aircraft

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 5 and 6, §§5.2–5.4 and 6.2–6.5. Follow the virtual control in backstepping and specify the error and initial domain in a constrained design.
>
> [Chapter 5 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch05) including [rigid-body attitude control with weighted projection](https://adaptiveexamples.com/#ch05/rigid_body_projection)  
> [Chapter 6 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch06) including [fixed current-error bounds](https://adaptiveexamples.com/#ch06/dc_motor_backstepping)

For example, the [QUADM backstepping controller](Geometric-Adaptive-Backstepping) builds a virtual angular rate. Its constrained branch uses the difference between the measured rate and that virtual rate. The [error-bounding variant](Adaptive-Control-with-Error-Bounding-Control-Inputs) instead adds corrections to the force and moment. In either case the [mixer](Actuator-Command-and-PX4-Interface-Reference) can still encounter an actuator limit.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 7 and 8, §§7.4 and 8.3. Compare a model for transient tracking error with an observer for an unknown state. Both introduce internal dynamics, but they answer different questions.
>
> [Chapter 7 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch07) including [fast transients in two dimensions](https://adaptiveexamples.com/#ch07/2D_problem)  
> [Chapter 8 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch08) including [adaptive observation of a pendulum](https://adaptiveexamples.com/#ch08/pendulum)

The two layers of [QUADM two-layer MRAC](Two-Layer-MRAC) both concern translation. The [QRBP observer implementation](Model-Reference-Adaptive-Observers-and-Differentiators) carries estimates alongside the supplied feedback state. The [X8 selection](Aircraft-and-Controller-Coverage#x8) has geometric MRAC with eight motor channels. Use the [selector on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) to distinguish a theoretical option from a registered controller.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 9, §§9.2–9.4. Identify the flow, event condition and jump map before interpreting a discontinuity in a sampled record.
>
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

For [hybrid NMPC](NMPC-with-Hybrid-MRAC), start with the two predictive baselines, then locate the adaptive corrections and [translational reference reset](Hybrid-Reference-Model-Resets). The [geometric tracking](Publications#m1-geometric-tracking), [predictive control](Publications#m2-constrained-model-predictive-control) and [command-filtering](Publications#m3-command-filtering) papers cover the method-specific constructions. The [chapter guide](Reading-Material) links the book to lecture slides and worked examples.

**To check a proposed explanation**, choose one row of the [implementation index](Technical-Reference-Index#controller-and-log-index). Find a signal in the equations, its assignment in C++, its entry in the logger and one [repeatable experiment](Preserving-a-Flight-Stack-Experiment) that would expose a change in that signal.

---

[← Previous · NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC) · [Next · PID and PD feedback →](PID-and-PD-Feedback)
