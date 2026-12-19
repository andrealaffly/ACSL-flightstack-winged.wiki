# UAV control system architecture

> [Home](Home) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main)

Suppose a quadcopter must follow a horizontal curve while maintaining its altitude. It needs horizontal acceleration to turn and a vertical force to support its weight. How does the controller turn those two requirements into four motor commands?

The [ACSL](https://lafflitto.com/) Flight Stack implements several answers to this question. This page follows the **feedback signals**. [Architecture and execution flow](Flight-Stack-Architecture-and-Execution-Flow) follows the **software** that produces, schedules and delivers them. The [aircraft and controller table](Aircraft-and-Controller-Coverage) identifies the combinations you can build.

## Follow the feedback signals

| Start here | Signal to follow | A question to answer |
|---|---|---|
| [Loops by aircraft](#loops-by-aircraft) and [translation and rotation](Translational-and-Rotational-Control) | Trajectory to rotor commands | Which controller uses this path? |
| [Outer-loop position control](Outer-Loop-Position-Control) | Position and velocity to inertial force | Does the controller track the user directly or follow a reference model? |
| [Differentiators and command filters](Command-Filters-and-Reference-Derivatives) | Force or angle samples to desired rates | Which derivative is estimated and in which axes? |
| [Inner-loop attitude control](Inner-Loop-Attitude-Control) | Orientation and rate errors to body moment | Which rate is subtracted from the measured rate? |
| [Adaptive backstepping](Geometric-Adaptive-Backstepping#the-attitude-loop) | Attitude error to a virtual rate and a torque | What does the constrained branch bound? |
| [NMPC control architectures](Nonlinear-Model-Predictive-Control#two-predictive-architectures) | Predicted motion to a first control action | Does the solver output rotor forces or a baseline for adaptive feedback? |

To understand why a feedback law takes its particular form, use [Fundamentals and reading paths](Fundamentals-of-Feedback-Control-and-Observation). For the signals in the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki), see the [companion architecture overview](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/UAV-Control-System-Architecture).

## From a path to a motor command

Start with the [QUADM proportional–integral–derivative controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp). The user trajectory supplies desired position, velocity, acceleration and heading. The measured position and velocity tell the outer loop how far the aircraft has departed from the requested motion. The outer loop computes the force needed to compensate for that error, follow the prescribed acceleration and support the aircraft against gravity.

The rotors can change the magnitude of their combined thrust. To change its direction, the aircraft must rotate. For a prescribed yaw, the force command determines the desired roll and pitch. The inner loop compares the desired and measured orientations and rates, then computes a body torque. The mixer distributes the collective thrust and torque among the motors.

```mermaid
flowchart TD
    P["User trajectory"] -->|Position and derivatives| O["Translational control"]
    S["Vehicle state"] -->|Position and velocity| O
    O -->|Force| D["Desired attitude and thrust"]
    P -->|Heading| D
    D -->|Attitude and rates| I["Rotational control"]
    S -->|Attitude and body rates| I
    D -->|Collective thrust| M["Motor allocation"]
    I -->|Body torque| M
    M --> U["Force limits and calibration"]
    U --> V["Aircraft or simulated plant"]
    V --> S
```

For a level hover, the nominal collective thrust is $mg$ and the ideal moment is zero. With a symmetric four-motor mixer, each motor receives a force request of $`mg/4`$. The number that leaves the flight stack is a **normalized motor command**. The [actuator reference](Actuator-Command-and-PX4-Interface-Reference) follows the conversion and explains where simulated loss of effectiveness enters.

## Loops by aircraft

The [selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) registers twelve combinations. Eleven send collective thrust and three body moments to a mixer. The coupled QUADM predictive controller takes a separate route to the motors.

| Aircraft and key | Translational target or baseline | Attitude or rate calculation | Output |
|---|---|---|---|
| QRBP · [`pid_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp) | User trajectory, PID | Euler attitude and body-rate error | 4-row mixer |
| QRBP · [`mrac_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp), [`mrac_observer`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) | Reference model and adaptive force | Rate-model feedback. The observer selection also propagates comparison estimates. | 4-row mixer |
| QRBP · [`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp) | Adaptive translation with wing effects | Rotation and rate feedback | 4-row mixer |
| QUADM · [`pid`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp) | User trajectory, PID | Euler angles and Euler rates | 4-row mixer |
| QUADM · [`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp), [`mrac_geometric_2l`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp), [`mrac_geometric_na_ebci`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp) | Geometric MRAC, modified learning error or extra force correction | Geometric feedback. The error-bounding variant also corrects torque. | 4-row mixer |
| QUADM · [`backstepping_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp) | Adaptive translation | Virtual angular velocity and rate tracking | 4-row mixer |
| QUADM · [`nmpc`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp) | Coupled prediction of translation and rotation | Attitude enters the same optimization | 4 rotor forces |
| QUADM · [`nmpc_hybrid`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp) | Predictive force plus adaptive correction | Predictive moment plus adaptive correction | 4-row mixer |
| X8 · [`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) | Model-following translation | Geometric feedback for the eight-motor aircraft | 8-row mixer |

The [aircraft diagrams](Aircraft-and-Controller-Coverage#aircraft-geometry-and-motor-order) show how the rows correspond to motor positions. The [controller index](Technical-Reference-Index#controller-and-log-index) pairs each implementation with its gains and logger. A common key across aircraft does not imply equal mass, inertia, motor order or log layout.

## Where the control calculation lives

The [QUADM PID implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L230-L349) provides a compact example. Read `pid::run()` first, then follow its calls.

| Question | Function | Signal to follow |
|---|---|---|
| How does a position error influence thrust? | `compute_translational_control_in_I()` | Inertial force, including feedback, acceleration feedforward and gravity compensation. |
| How can the aircraft turn while retaining its heading? | `compute_u1_eta_d()` | Thrust magnitude, roll and pitch at the requested yaw, followed by the command filters. |
| How is the attitude tracked? | `compute_rotational_control()` | Rotational feedback and commanded body moments. |
| What does each motor receive? | `compute_normalized_thrusts()` | Allocated forces, force limits and calibrated commands. |

A change to a [PID matrix](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/PID/gains_PID.json) alters one part of this calculation. A change to the [QUADM airframe constants](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp) can affect several controllers simultaneously. See [where settings take effect](Configuration-Reference#1-where-a-change-takes-effect).

## How the architectures differ

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 3, 7 and 8, §§3.8, 7.4 and 8.3. Follow the baseline command, the additional model used for transient shaping and any estimate used in feedback as distinct signals.
>
> **Lecture slides (PDF)** · [Ch. 3](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [Ch. 7](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf) · [Ch. 8](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf)  
> **MATLAB examples** · [Ch. 3](https://adaptiveexamples.com/#ch03) · [Ch. 7](https://adaptiveexamples.com/#ch07) · [Ch. 8](https://adaptiveexamples.com/#ch08)

| Architecture | How it handles the turn | Where to look |
|---|---|---|
| PID or body-rate feedback | Position feedback requests a force. The inner loop uses attitude or rate feedback to realize the required orientation. | [QUADM PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp) and [QRBP PID_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp) |
| Model reference adaptive control (MRAC) | A reference model specifies the motion the controlled system should exhibit. Adaptive terms supplement the baseline using the discrepancy between measured and reference-model states. | [QUADM geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) and [QRBP body-rate MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp) |
| Geometric backstepping | The outer law supplies a desired rotation. The inner law constructs a virtual angular rate and a torque using its tracking error. | [QUADM backstepping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp) |
| Coupled nonlinear model predictive control (NMPC) | A single prediction includes position, velocity, orientation and angular velocity. The optimizer chooses four rotor forces directly. | [QUADM NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp) |
| NMPC with hybrid MRAC | Predictive force and torque planners supply baselines. The adaptive loops correct them. The translational reference model can reset when its tracking error meets the event condition. | [QUADM NMPC_HYBRID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp) |

When comparing signals in one experiment, identify what produced each one. The **user trajectory** describes the task. An **MRAC reference model** defines the response to a command. An **NMPC prediction model** evaluates candidate controls. In simulation the aircraft model in the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) generates the state returned to the controller. A tracking plot should identify exactly which two signals were subtracted.

### Which internal states change a command?

A [two-layer residual](Two-Layer-MRAC) changes the parameter update. An [error-bounding input](Adaptive-Control-with-Error-Bounding-Control-Inputs) changes force or torque at the current sample. A [backstepping virtual rate](Geometric-Adaptive-Backstepping) changes the inner tracking problem. The [QRBP estimators](Model-Reference-Adaptive-Observers-and-Differentiators) run alongside the measured-state command path. For a recorded sample, follow [the state and logging order](Controller-Implementation-Reference#2-what-a-controller-step-actually-advances) to determine when each quantity can appear at the output.

## From simulation to the aircraft

| Experiment | Where the control law executes | Who supplies state and receives commands? |
|---|---|---|
| Model-in-the-loop (MIL) | A native implementation inside the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) | The native process owns the closed loop. A matching algorithm name alone cannot establish that its implementation matches the flight stack. |
| Software-in-the-loop (SIL) | A separate flight-stack process on the workstation | The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) sends the simulated state and reference and receives normalized commands through ROS 2 services. |
| Hardware-in-the-loop (HIL) in these guides | The flight-stack process on the physical companion computer | The workstation still simulates the aircraft. The computer running the controller and the communication path change. |
| Flight | The companion computer on the aircraft | PX4 supplies odometry. The local trajectory supplies the reference. The companion sends motor commands to PX4. |

Use the [simulation control architecture](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/UAV-Control-System-Architecture) to understand the simulated plant and native controllers. For an external controller, pair [the SIL and HIL setup](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) with [the first SIL run](Running-in-SIL-for-the-First-Time) and then [the first HIL run](Running-in-HIL-for-the-First-Time). Repeat the same aircraft and controller combination on both hosts. The worked example uses QUADM geometric MRAC. Preserve the reference, initial state, gains, time step and motor order when comparing the two runs.

## Continue reading

- [Aircraft and controller coverage](Aircraft-and-Controller-Coverage) maps each law to its platform, source and gain file.
- [Frames, units and timing](Coordinate-Frames-Units-and-Timing) explains why a forward acceleration expressed in one frame can point along a different coordinate in another.
- [Execution flow](Flight-Stack-Architecture-and-Execution-Flow) traces the paths from a timer or a service request to the motor interface.
- [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) provides the mathematical background.

---

[← Previous · Troubleshooting](Troubleshooting) · [Next · Translation and rotation →](Translational-and-Rotational-Control)
