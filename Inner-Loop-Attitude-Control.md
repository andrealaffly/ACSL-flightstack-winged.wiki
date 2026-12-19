# Inner-loop attitude control

> [Control architecture](Flight-Stack-Architecture) · [Outer loop](Outer-Loop-Position-Control) · [Command filters](Command-Filters-and-Reference-Derivatives) · [Actuator interface](Actuator-Command-and-PX4-Interface-Reference)

The position controller has asked for a nose-up tilt. What turns the aircraft? The **inner loop** compares attitude and angular motion with the desired motion and requests a body moment $`\tau=(\tau_x,\tau_y,\tau_z)^\top`$. The mixer combines this moment with the collective thrust $T$ from the outer loop. A pure pitch command redistributes force between motor positions even when their total stays the same.

![Desired and measured orientation enter an attitude error. A separate rate comparison and feedforward terms determine the body moment. Collective thrust joins the moment at the mixer.](images/architecture/inner.png)

## Which rates are compared?

An Euler angle derivative, a body angular velocity and the state of a rate reference model can all be logged in rad/s. They answer different questions. Start with the [aircraft and controller key](Aircraft-and-Controller-Coverage).

| Controller family | Attitude signal | Rate signal entering feedback |
|---|---|---|
| [QUADM `pid`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L280-L302) | Euler angles with a wrapped yaw error | Difference between supplied and desired **Euler rates**. |
| [QRBP `pid_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp) | Euler angles with a wrapped yaw error | Difference between **body rates** and the desired rates mapped using the measured attitude. |
| [QRBP `mrac_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp) and [`mrac_observer`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) | Attitude feedback in a rate-based cascade | Body rates relative to a dynamic rate reference. Check the [observer signal path](Model-Reference-Adaptive-Observers-and-Differentiators) before interpreting an estimate as feedback. |
| [Geometric MRAC](Geometric-MRAC) on QRBP, QUADM and X8 | Relative orientation on $`SO(3)`$ | Measured rate against a rate reference model. A transported desired rate drives that model. |
| [QUADM backstepping](Geometric-Adaptive-Backstepping#the-attitude-loop) | Rotation logarithm | Measured rate against a **virtual rate** that already includes attitude feedback. |
| [QUADM hybrid NMPC](NMPC-with-Hybrid-MRAC) | Attitude and rate tracking with predictive and adaptive terms | A predictive moment baseline receives an adaptive correction. Inspect the reference-model rate separately from the predicted rates. |

[Standalone NMPC](Nonlinear-Model-Predictive-Control#two-predictive-architectures) predicts attitude and translation together. The first four rotor forces come from one optimization. A logged equivalent moment need not be an input to a separate attitude loop.

## Fixed gains in two coordinate systems

Let $`\eta=(\phi,\theta,\psi)^\top`$ be roll, pitch and yaw. With the [3–2–1 convention](Coordinate-Frames-Units-and-Timing), $`\omega=E(\eta)\dot\eta`$. At level attitude the two rate vectors coincide. Away from level they generally differ. Write $`e_\eta`$ for the attitude error with wrapped yaw and $`\dot z_\eta=e_\eta`$. The two fixed-gain implementations use

```math
\tau=J_c a_c+\omega\times(J_c\omega),
```

where $`J_c`$ is the configured inertia. The expressions passed to the inertia differ.

| Implementation | Command $`a_c`$ |
|---|---|
| QUADM PID | $`-K_p e_\eta-K_d(\dot\eta-\dot\eta_d)-K_i z_\eta+\ddot\eta_d`$ |
| QRBP PID with body rates | $`-K_p e_\eta-K_d(\omega-\omega_d)-K_i z_\eta+\alpha_d`$ |

The QUADM expression follows the [implemented Euler feedback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L283-L297). An exact derivative of $`E(\eta)\dot\eta`$ would also involve $`\dot E(\eta)\dot\eta`$. On QRBP the desired body rate is $`E(\eta)\dot\eta_d`$ and $`\alpha_d`$ is obtained by filtering its components. See [PID and PD feedback](PID-and-PD-Feedback#3-which-derivative-belongs-in-the-inner-loop) for the two computations and [command filters](Command-Filters-and-Reference-Derivatives) for their states.

**A frame check.** At roll $0$ and pitch $`30^\circ`$, a pure Euler yaw rate of $1$ rad/s corresponds to body rates $`(-0.5,0,\sqrt{3}/2)^\top`$ rad/s. A nonzero body roll rate in this example is consistent with zero Euler roll rate. Comparing the two columns directly would create a spurious tracking error.

## Geometric feedback and the rate model

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.8 and 3.11.4. Trace the feedforward moment, tracking feedback and adaptive term separately. The [geometric tracking paper](Publications#m1-geometric-tracking) provides the rotation-based construction.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

In [QUADM geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp), $B$ is the current body frame and $`B_d`$ is the desired one. The rate generator initially expresses the desired angular velocity in $`B_d`$. To compare it with rates in $B$, use

```math
\omega_d=R_{B\leftarrow B_d}\,\omega_d^{B_d},
\qquad R_{B\leftarrow B_d}=R_{I\leftarrow B}^{\top}R_{I\leftarrow B_d}.
```

The [rate generator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L559-L578) filters the transported components. For the attitude error the [controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L585-L609) uses the **inverse** relative rotation $`Q=R_{B_d\leftarrow B}`$. These products have different jobs. One transports a desired rate. The other compares the actual axes with the desired axes.

The three body-coordinate rates are the command $`\omega_d`$, model state $`\omega_r`$ and measured rate $`\omega`$. The model tracks $`\omega_d`$. Feedback uses $`e_\omega=\omega-\omega_r`$. In terms of the weighted attitude error $`\Xi`$ and adaptive moment $`\tau_a`$,

```math
\begin{aligned}
\tau_0 &= J_c(-K_R\Xi-K_\omega e_\omega+\dot\omega_r)+\omega\times(J_c\omega),\\
\tau &= \tau_0+\tau_a.
\end{aligned}
```

The [baseline](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L611-L617) already contains the gyroscopic term. The [adaptive sum](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L692-L702) then supplies three moment components to the mixer. Check the [weighted attitude error](Geometric-MRAC#4-the-weighted-attitude-error) alongside the rate error. A small value of $`\Xi`$ alone cannot identify the attitude near a half-turn.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 5 and 6, §§5.2–5.4 and 6.2–6.5. For backstepping, find the virtual rate before defining the constrained error.
>
> [Chapter 5 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch05) including [rigid-body attitude control with weighted projection](https://adaptiveexamples.com/#ch05/rigid_body_projection)  
> [Chapter 6 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch06) including [fixed current-error bounds](https://adaptiveexamples.com/#ch06/dc_motor_backstepping)

In [adaptive backstepping](Geometric-Adaptive-Backstepping), $`s=\omega-\alpha`$ uses a virtual rate $`\alpha`$ constructed from both the desired motion and attitude error. The symbol $`\alpha`$ here has units of rad/s. In the fixed-gain QRBP calculation above, $`\alpha_d`$ is an angular acceleration in rad/s². Compare definitions before carrying a symbol from one method to another.

## Follow a pitch moment to four motors

Use the [outer-loop example](Outer-Loop-Position-Control#one-position-error-two-controllers) with $`T=12.6813`$ N. To isolate the mixer, **suppose** the attitude controller requests $`\tau_y=+0.040`$ N·m with zero roll and yaw moments. This moment is a chosen input to the example. Predicting it from the earlier position error would also require the measured orientation, rates, gains and controller memory.

The [QUADM mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L192-L223) uses $`L_x=0.09667602`$ m. In one-based row order, the pitch column has signs $`(+,-,+,-)`$. With $`\Delta=\tau_y/(4L_x)`$,

```math
\begin{aligned}
\Delta&\simeq0.1034\ \mathrm{N},\\
f&=\tfrac{T}{4}(1,1,1,1)^\top+\Delta(1,-1,1,-1)^\top\\
 &\simeq(3.2738,3.0669,3.2738,3.0669)^\top\ \mathrm{N}.
\end{aligned}
```

![A positive pitch moment increases the requests in rows 1 and 3 and decreases those in rows 2 and 4, holding the total unchanged.](images/architecture/allocation.png)

Check $`\sum_i f_i=T`$ and $`L_x(f_1-f_2+f_3-f_4)=\tau_y`$ **before limiting**. The [output stage](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L708-L720) clips individual forces and applies a calibration polynomial. A clipped set of forces can realize a different moment. Normalized commands and measured rotor thrust are different quantities. For X8 use the [eight-row allocation](Adding-a-New-Aircraft#x8).

## Check a controller record

The following [QUADM geometric MRAC fields](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) use the [payload convention](Logging-and-Data-Reference#2-decode-a-row) starting at 1. Read the [record dictionary](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) for other controllers.

| Question | Fields | How to check |
|---|---|---|
| Did the rate model follow its input? | 54–56 desired, 66–68 reference, 72–74 reference error | The error is reference minus desired. Check the sample at which the model state was recorded. |
| Did the aircraft follow the model? | 60–62 measured, 75–77 attitude error, 78–80 rate error | The rate error is measured minus reference. Inspect the attitude and angular velocity together. |
| How much moment came from adaptation? | 84–86 baseline, 87–89 adaptive, 91–93 commanded | Add baseline and adaptive components. These three commanded moments carry N·m despite the logger's `[N]` labels. |
| Did allocation change the request? | 90 collective, 91–93 moments, 94–97 limited forces, 98–101 normalized commands | Reconstruct the four raw forces, then compare after limiting and after calibration separately. |

When a reconstructed rate error differs by roughly one update, check [when the integrator and logger run](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L723-L755) and which variables were cached. For a cross-project comparison with the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki), follow the [native attitude loop](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/MRAC-Inner-Loop) and compare moments in the same axes before comparing motor order.

---

[← Previous · Differentiators and command filters](Command-Filters-and-Reference-Derivatives) · [Next · Adaptive backstepping →](Geometric-Adaptive-Backstepping)
