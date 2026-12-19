# Translational and rotational control

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

Translational control determines the force required to follow a path. Rotational control points the rotors in the required direction and tracks the desired heading. In eleven of the [twelve selections](Aircraft-and-Controller-Coverage), collective thrust and torque meet at a mixer. [Standalone QUADM NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp) selects four rotor forces directly. The QUADM PID example below shows why even a position command can require a change in attitude.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §3.11.4. Compare the fully actuated rigid body with a quadcopter. The quadcopter couples translation to attitude because its propellers act along a body axis.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

For a worked example, start with the [force for a position offset](Outer-Loop-Position-Control#one-position-error-two-controllers), identify the [desired rate](Command-Filters-and-Reference-Derivatives) and follow [pitch feedback to four rotor forces](Inner-Loop-Attitude-Control#follow-a-pitch-moment-to-four-motors).

## Why position tracking calls for an attitude change

Let $`p(t),v(t)\in\mathbb R^3`$ be position and velocity in working inertial coordinates with $z$ down, $`R_{I\leftarrow B}(t)\in SO(3)`$ the rotation from the forward–right–down body frame $B$ to the working inertial frame $I$, and $`\omega(t)\in\mathbb R^3`$ the body angular velocity. Put $`e_3=(0,0,1)^\mathsf T`$. For positive collective thrust $`T(t)`$, the rotor force in inertial coordinates is $`-T(t)R_{I\leftarrow B}(t)e_3`$. Attitude therefore enters the translational dynamics even when a controller calculates force and torque in separate functions. [Frames and units](Coordinate-Frames-Units-and-Timing) · [QUADM prediction dynamics][dynamics]

Consider [the QUADM PID controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp). Let $`p_u,v_u,a_u\in\mathbb R^3`$ denote the user trajectory's position, velocity and acceleration at the current sample. With $`z_p`$ the integral of $`p-p_u`$, it computes the inertial propulsive force

```math
\mu=m\big[a_u-K_p(p-p_u)-K_d(v-v_u)-K_i z_p-g e_3\big].
```

Here $m$ is the configured mass, $g$ is gravitational acceleration, and $`K_p,K_d,K_i\in\mathbb R^{3\times3}`$ are the translational gain matrices. The three feedback terms correct tracking errors. Acceleration feedforward supplies the force needed even at zero error, and the gravity term supplies upward thrust. The [attitude helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/control_law_helpers.hpp#L85-L120) uses the inertial force and the requested yaw to compute $T$, desired roll and desired pitch. The controller also records the force in body coordinates. The inner loop combines attitude and Euler-rate errors, an attitude-error integral, desired angular acceleration and gyroscopic compensation to produce body torque $`\tau\in\mathbb R^3`$. [QUADM PID force, angle and torque calculations][qpid-law]

**Example.** At one instant, suppose the aircraft is level, points north, and has zero position error, velocity error and position-error integral. The reference calls for northward acceleration $`a_N>0`$ at constant altitude and zero yaw. The requested force is $`m(a_N,0,-g)^\mathsf T`$. The QUADM PID equations give $`T=m\sqrt{g^2+a_N^2}`$, zero desired roll and desired pitch $`-\arctan(a_N/g)`$. A horizontal acceleration demand therefore requires both a nose-down attitude and greater collective thrust. At $`a_N=0`$ the same calculation gives level attitude and $`T=mg`$. These are commands evaluated at that instant. [Force-to-attitude calculation][qpid-law]

The [PID and PD foundation](PID-and-PD-Feedback) derives the position-error equation behind this example. For a model-following baseline, see [classical and robust MRAC](Classical-and-Robust-MRAC). For a force-direction construction on $`SO(3)`$, see [geometric MRAC](Geometric-MRAC).

## Where the reference comes from

| Signal | Producer | How the controller uses it |
| --- | --- | --- |
| User position, velocity, acceleration and heading | In normal execution, the companion evaluates its configured piecewise-polynomial trajectory and flight phases. In lockstep, the current `Step` supplies the time-matched reference, and other query times use the nearest sample in the uploaded trajectory cache. | Fixed PID tracks the current command. Predictive controllers can sample future references. [Local trajectory][local] · [Lockstep lookup][cache] |
| Desired orientation and rates | A command generator in the selected controller combines force direction and heading. | QUADM PID and QRBP PID_OMEGA construct Euler references and filter desired roll and pitch to obtain derivatives. QUADM geometric MRAC constructs $`R_{I\leftarrow B_d}`$ from the desired body axes $`B_d`$. The map $`R_{B\leftarrow B_d}=R_{I\leftarrow B}^{\top}R_{I\leftarrow B_d}`$ expresses the desired angular velocity in the current body axes. [PID command][qpid-law] · [Geometric command][geo-command] |
| MRAC reference state | The ordinary geometric controller propagates an internal translational state $`x_r=(p_r,v_r)`$ and an angular-rate reference. | The error between the supplied state and the model state drives adaptation. In hybrid QUADM the nominal outer plan supplies the command driving the translational model. [Geometric MRAC outer loop][geo-outer] · [Hybrid reference command][houter] |
| Predicted state and input sequences | An NMPC solver propagates its nominal dynamics over a finite horizon from a supplied state. | Standalone NMPC retains a plan of motor thrusts. The hybrid's outer force plan also supplies the inner attitude preview through a force filter and heading evolution. [Standalone prediction][dynamics] · [Hybrid inner preview][hpreview] |

The vehicle state comes from PX4 odometry in normal execution or the state fields of a lockstep request. A logged desired attitude, MRAC model state, or predicted position can change even if the supplied vehicle state stays fixed. In the hybrid reset experiment, for example, a jump in $`p_r`$ changes the model-following error $`p-p_r`$ instantaneously. Path tracking is assessed with $`p-p_u`$, which uses the user trajectory. [State inputs](Sensor-and-State-Estimation-Reference) · [Trajectory and reference generation](Trajectory-and-Reference-Generation) · [Hybrid reset experiment](Testing-Hybrid-Reference-Model-Resets)

The [state-estimation foundation](State-Estimation-and-Internal-Estimates) separates the supplied feedback state from the internal model and prediction states. The [command-filter foundation](Command-Filters-and-Reference-Derivatives) explains how fixed filters connect force, desired attitude, rates and acceleration. Its controller table distinguishes raw-force geometric MRAC from filtered-force hybrid NMPC.

## What crosses the boundary between loops?

> **Theory.** [Chapters 3 and 5, §§3.8 and 5.3](https://link.springer.com/book/9783032503237). In a cascade, identify the command passed between loops. In backstepping, also identify the virtual control and the error defined relative to it.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)  
> [Chapter 5 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch05) including [DC motor control](https://adaptiveexamples.com/#ch05/dc_motor)

The outer loop delivers a vector in the working inertial frame. Two vehicles can request exactly the same force while generating different body moments. Their inner loops may compare different quantities, filter different signals or use a different attitude representation.

| Path | Force to attitude | Quantity used in rotational feedback |
|---|---|---|
| [QUADM PID](PID-and-PD-Feedback) | Desired heading and thrust direction give roll and pitch | Euler-angle and Euler-rate errors. The trajectory supplies the yaw derivatives |
| QRBP [fixed](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp) or [adaptive](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp) rate control | Desired tilt rates and commanded yaw rate pass through the Euler-to-body map | Body-rate error paired with Euler attitude error. [MRAC_OBSERVER](Model-Reference-Adaptive-Observers-and-Differentiators) also evaluates estimates in parallel |
| [Geometric MRAC](Geometric-MRAC) | Force and heading define a desired orthonormal basis | Weighted attitude error and measured body rate relative to a rate model |
| [Backstepping](Geometric-Adaptive-Backstepping) | Desired-frame differentiation precedes rate transport | A virtual rate couples the rotation logarithm to the body rate |
| [Hybrid NMPC](NMPC-with-Hybrid-MRAC) | Raw collective and filtered direction feed two separate optimizers and their corrections | The inner prediction and adaptive reference have different rate targets |
| [Coupled NMPC](Nonlinear-Model-Predictive-Control) | Thrust acts through predicted attitude inside a single model | Motor decisions change both accelerations in the same rollout |

### Follow the same offset through three adaptive designs

Suppose $`p-p_r`$ initially equals $`(0.2,0,0)^\top`$ m and the velocity error is zero. In ordinary QUADM MRAC the norm of the six-component error is $`0.2`$, above the [full dead-zone threshold](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json). In [two-layer MRAC](Two-Layer-MRAC) the auxiliary error initially matches the tracking error, so the learning residual starts at zero. In the [error-bounding law](Adaptive-Control-with-Error-Bounding-Control-Inputs) evaluate the projected direction and its threshold before deciding whether there is a correction. The measured offset alone determines neither motor thrust nor the direction of the resulting torque.

For a simulation comparison, use [the UAV control system architecture](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/UAV-Control-System-Architecture) to locate the signal crossing each interface. Preserve the force before allocation and the signal returned to the simulated plant.

## How the controller produces motor forces

| Control architecture | Operation at a controller update | Input to final force limiting and calibration |
| --- | --- | --- |
| **PID and cascaded MRAC** | The outer loop supplies an inertial force. Its magnitude and direction provide collective thrust and the attitude command. The inner loop supplies a torque. In MRAC the baseline and adaptive contributions are combined in their respective loops. | The airframe mixer maps $`[T,\tau_x,\tau_y,\tau_z]^\mathsf T`$ to four or eight requested rotor forces. [QUADM PID][qpid-law] · [QUADM geometric MRAC][geo-run] |
| **QUADM geometric backstepping** | The outer adaptive law supplies the force. The inner law constructs a virtual angular rate and can constrain the rate tracking error. | The collective and body torque use [the QUADM mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp). See [the control computation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp). |
| **Standalone QUADM NMPC** | A single horizon model uses attitude to direct thrust, and body torque to evolve angular velocity. Each solve selects a sequence of four-motor inputs and applies its first vector. | The first four optimized forces enter the limiter directly. The implementation uses the inverse mixer to recover their wrench for reporting. [Prediction and motor inputs][dynamics] · [Applied command][mapply] |
| **QUADM NMPC with hybrid MRAC** | The outer optimizer supplies a held force baseline and the inner optimizer a held torque baseline, each on its own solve schedule. Adaptive terms update on controller ticks. The raw corrected force sets $T$. The filtered force direction sets the desired attitude. | The QUADM mixer allocates collective thrust and corrected torque. An enabled hybrid jump acts on the outer MRAC reference state. [Force and attitude command][hforce] · [Hybrid update sequence][happly] |

[Standalone NMPC](Nonlinear-Model-Predictive-Control) uses a coupled motor-force prediction, whereas [NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC) adds adaptive terms after its two nominal optimizers. The [reset foundation](Hybrid-Reference-Model-Resets) explains why contracting the internal model error does not instantaneously improve tracking of the user trajectory.

For a cascaded controller, write $`f_{\mathrm{req}}=M\begin{bmatrix}T\\\tau\end{bmatrix}`$, where $`M\in\mathbb R^{n\times4}`$ is the selected aircraft's mixer. Here $`n=4`$ for QRBP and QUADM and $`n=8`$ for [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp). The controllers bound the requested forces in newtons, then evaluate a thrust-calibration polynomial to obtain dimensionless motor commands. If one rotor clips, the wrench associated with the limited forces can differ from the controller's requested wrench. The same final limiting and calibration stage processes standalone NMPC's optimized forces. [QRBP mixer][qmix] · [QUADM mixer][mmix] · [Force limits and output mapping](Actuator-Command-and-PX4-Interface-Reference)

QUADM and QRBP generate four active commands. X8 uses all eight. The flight-stack wrapper exposes eight command slots. In normal execution it publishes to the PX4 motor interface. In lockstep it returns the commands in the service response. A controller log records quantities before any configured wrapper-level motor-effectiveness scaling. To compare requested force, published command and measured aircraft motion, identify the stage, units and time associated with each signal. [Normal output][normal] · [Lockstep response][step] · [Logging and data](Logging-and-Data-Reference)

[selector]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp
[dynamics]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L315-L336
[qpid-law]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L230-L349
[local]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L149-L269
[cache]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep_trajectory/lockstep_trajectory.cpp#L48-L72
[geo-command]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp
[geo-outer]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp
[houter]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L519-L562
[hpreview]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp
[geo-run]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L707-L751
[mapply]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L510-L551
[hforce]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp
[happly]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1515-L1545
[qmix]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L282-L314
[mmix]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L192-L225
[normal]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp
[step]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp

---

[← Previous · Control architecture](Flight-Stack-Architecture) · [Next · Outer-loop position control →](Outer-Loop-Position-Control)
