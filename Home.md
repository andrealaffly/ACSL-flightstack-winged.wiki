<a id="acsl-flight-stack"></a>

# Welcome to the [ACSL](https://lafflitto.com/) Flight Stack wiki

<p align="center"><img src="images/Logos/fswlogo_dark_compressed.png" alt="Flight stack logo" width="300"></p>

<a id="about-the-project"></a>

The [flight stack](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) is open-source C++ software for implementing and evaluating control systems on uncrewed aerial vehicles (UAVs). The [Advanced Control Systems Lab](https://lafflitto.com/) at Virginia Tech develops it so that users can take a control law from its equations to an aircraft, inspect the signals at each step and compare the results across experiments.

<a id="motivation"></a>

## What does the flight stack do?

Suppose you ask a quadcopter to turn while holding altitude. The flight stack evaluates the desired path, reads the aircraft’s position, velocity and attitude, and computes how much thrust each motor should produce. During flight, a Linux companion computer runs the controller. It receives odometry from the PX4 flight controller and sends motor commands back to PX4. The recorded signals let you trace the turn from the requested motion to the command sent to each motor.

Use this wiki to [understand the control loops](Flight-Stack-Architecture), [choose a controller](Choosing-a-Controller), [define a reference trajectory](Defining-a-Reference-Trajectory) or [implement a new control law](Adding-a-New-Controller). The [reader guide](How-To-Use-Wiki) suggests where to start for a particular question.

[Why a research flight stack?](Why-a-Research-Flight-Stack) follows one turn from the requested path to a motor command. [Project milestones](Milestones-of-the-Flight-Stack) explain how a project that began with a quad-biplane grew to support three aircraft.

## Aircraft and controllers

The repository retains the name `ACSL-flightstack-winged`. Its [current selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) covers three aircraft and twelve aircraft–controller combinations.

| Aircraft | Configuration | Registered controllers | Example question |
|---|---|---:|---|
| [QRBP](Adding-a-New-Aircraft#qrbp) | Quad-biplane tailsitter with four propellers | 4 | How do the [wing loads and body rates](Aircraft-and-Controller-Coverage#qrbp) enter feedback? |
| [QUADM](Adding-a-New-Aircraft#quadm) | Conventional quadcopter | 7 | How do [adaptive and predictive controllers](Comparing-Controllers-in-SIL-and-HIL) follow the same path? |
| [X8](Adding-a-New-Aircraft#x8) | Four arms with a counter-rotating pair of propellers on each arm | 1 | How does the [eight-motor allocation](Controller-Implementation-Reference#10-x8-geometric-mrac-and-motor-allocation) produce a yaw moment? |

Compare [the aircraft and motor layouts](Aircraft-and-Controller-Coverage#aircraft-geometry-and-motor-order). See [aircraft and controller coverage](Aircraft-and-Controller-Coverage) for the available combinations and the [implementation index](Technical-Reference-Index#controller-and-log-index) for the source, gains and logger behind each one.

<a id="choose-a-starting-point"></a>

## 🧭 Choose a starting point

| Your goal | Start here | Continue with |
|---|---|---|
| Understand the software | [Architecture and execution flow](Flight-Stack-Architecture-and-Execution-Flow) | [Repository folder map](Repository-Folder-Map) |
| Run a first experiment | [Choose the aircraft and law](Choosing-a-Controller) and [define the path](Defining-a-Reference-Trajectory) | [Run in SIL](Running-in-SIL-for-the-First-Time) and [repeat in HIL](Running-in-HIL-for-the-First-Time) |
| Investigate a gain | [Read the effective parameter](Controller-Parameters-and-Gain-Tuning) | [Change one gain](Your-First-Control-Experiment) and [compare the records](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#when-can-two-runs-be-compared) |
| Prepare the equipment | [Equipment and configurations](Recommended-Configuration-And-Parts) | [Companion setup](ODroid-Setup) and [PX4 setup](Pixhawk-Setup) |
| Interpret a result | [Log fields and units](Logging-and-Data-Reference) | [Measure tracking performance](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) |
| Extend the flight stack | [Contributing](Contributing) | [Add a controller](Adding-a-New-Controller) or [add an aircraft](Adding-a-New-Aircraft) |

<a id="follow-the-controller-from-simulation-to-the-aircraft"></a>
<a id="how-the-flight-stack-and-chrono-work-together"></a>

## 🔄 From simulation to flight

The flight stack and the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) are companion projects. The simulation software uses [Project Chrono](https://projectchrono.org/) to compute the motion of the aircraft in its environment. You can run the flight-stack controller against that model on a workstation, then repeat the same mission on the aircraft’s companion computer.

**[Flight stack on GitHub](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [Simulation software on GitHub](https://github.com/andrealaffly/acsl-chrono-simulator) · [SIL and HIL setup guide](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations)**

| Experiment | Where the control law runs | Source of the aircraft state |
|---|---|---|
| [Model-in-the-loop (MIL)](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Use-the-Simulator) | A native control law runs inside the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). | The aircraft model. The flight-stack executable is outside this loop. |
| [Software-in-the-loop (SIL)](Running-in-SIL-for-the-First-Time) | The flight stack runs as a separate process on the same workstation. | The aircraft model sends each simulated state locally. |
| [Hardware-in-the-loop (HIL)](Running-in-HIL-for-the-First-Time) | The flight stack runs on the physical companion computer. | The workstation simulates the aircraft and sends the state over the network. This exercise needs no separate PX4 flight controller. |
| [Flight](Flight-Stack-Architecture-and-Execution-Flow) | The companion computer runs the flight stack on its own timer. | [PX4 sends odometry](Sensor-and-State-Estimation-Reference) and receives [motor commands](Actuator-Command-and-PX4-Interface-Reference). |

**How the two programs work together.** In SIL and HIL, the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies the time, vehicle state and trajectory reference through [ROS 2 services](SIL-and-HIL-Lockstep-Reference). The flight stack returns normalized motor commands. The aircraft model waits for each reply before advancing to the next step. This exchange is called [lockstep](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference).

**Using these guides.** Choose an [aircraft and controller](Choosing-a-Controller), then [adapt the experiment](How-To-Use-Wiki#how-to-adapt-an-experiment) to the available control law, actuator layout and logs. The tutorials use QUADM as a running example.

**First experiment.** The [workstation tutorial](Running-in-SIL-for-the-First-Time) uses QUADM with geometric model reference adaptive control (MRAC) and a 1 ms simulation step. Check [platform and controller coverage](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Supported-Platforms-and-Controllers) and the external keys supported by both builds. The checked-in configuration selects QUADM nonlinear model predictive control (NMPC) with a nominal 10 ms companion timer. [Select the example controller and lockstep mode before rebuilding](Configuration-Reference#example-selection-for-the-first-sil-and-hil-runs).

A native MIL run and a lockstep run can have the same controller name and follow different paths. The [comparison guide](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#when-can-two-runs-be-compared) shows how to check the two example missions and decide which results can be compared.

To compare [SIL and companion HIL](Running-in-HIL-for-the-First-Time), keep the [mission](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Configuring-Missions-and-Running-Batches), controller gains, trajectory and simulation step fixed. Save the [simulation results](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) alongside the [flight-stack records](Preserving-a-Flight-Stack-Experiment) and identify both software revisions. For AI-assisted work, use the [Flight stack AI handover](AI-Reader-and-Handover) and the [ACSL Chrono Simulator AI handover](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/AI-Reader-and-Handover).

<a id="uav-control-system-architecture"></a>

## 🛩️ UAV Control System Architecture

Follow a commanded turn through [the control loops](Flight-Stack-Architecture). The [outer loop](Outer-Loop-Position-Control) requests a force. [Command filters](Command-Filters-and-Reference-Derivatives) help generate the desired angular motion. The [inner loop](Inner-Loop-Attitude-Control) requests a body moment, and the [actuator interface](Actuator-Command-and-PX4-Interface-Reference) converts the result into motor commands. [Coupled NMPC](Nonlinear-Model-Predictive-Control#two-predictive-architectures) reaches the same motor interface by optimizing all four thrusts together.

See [which path each aircraft uses](Flight-Stack-Architecture#loops-by-aircraft), [who calls the controller](Flight-Stack-Architecture-and-Execution-Flow), [which settings take effect](Configuration-Reference) and [how the initial heading affects the recorded trajectory](Coordinate-Frames-Units-and-Timing).

<a id="fundamentals-of-feedback-control-and-observation"></a>

## 📚 Fundamentals of feedback control and observation

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 2–4. Begin with stability and boundedness in §§2.6–2.8. Then follow direct MRAC in §§3.2–3.4 and its robust modifications in §§4.3–4.6. The [chapter guide](Reading-Material#b1-robust-adaptive-systems) connects each method below to its theory.
>
> **Lecture slides (PDF)** · [Ch. 2](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf) · [Ch. 3](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [Ch. 4](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf)  
> **MATLAB examples** · [Ch. 3](https://adaptiveexamples.com/#ch03) · [Ch. 4](https://adaptiveexamples.com/#ch04)

Start with [Fundamentals and reading paths](Fundamentals-of-Feedback-Control-and-Observation) to distinguish the commanded path, a reference model and a predicted trajectory. Then follow the signal that matters to your experiment.

- **Feedback and adaptation.** Start with [PID and PD](PID-and-PD-Feedback) and [classical and robust MRAC](Classical-and-Robust-MRAC). Then trace [geometric tracking](Geometric-MRAC), [two-layer MRAC](Two-Layer-MRAC), [error-bounding inputs](Adaptive-Control-with-Error-Bounding-Control-Inputs) or [adaptive backstepping](Geometric-Adaptive-Backstepping).
- **Prediction and resets.** Compare [standalone NMPC](Nonlinear-Model-Predictive-Control) with [NMPC and hybrid MRAC](NMPC-with-Hybrid-MRAC). Determine [what resets](Hybrid-Reference-Model-Resets) and what continues to evolve.
- **Measurements and estimates.** Distinguish [state estimates](State-Estimation-and-Internal-Estimates), [observers and differentiators](Model-Reference-Adaptive-Observers-and-Differentiators) and [derivatives of the command](Command-Filters-and-Reference-Derivatives).

Use the [reading guide](Reading-Material) for supporting book sections and papers. For current code, follow the [selector and implementation links](Configuration-Reference#2-platform-controller-and-mode-selection).

<a id="develop-and-compare-control-laws"></a>

## 🛠️ Develop and compare control laws

To study an existing implementation, [change a trajectory](Defining-a-Reference-Trajectory), [compare two controllers](Comparing-Controllers-in-SIL-and-HIL), [isolate the effects of a reset](Testing-Hybrid-Reference-Model-Resets) or [test a partial loss of motor effectiveness](Testing-Robustness-to-Partial-Loss-of-Motor-Effectiveness).

For a new design, [implement a fixed outer loop](Implementing-and-Testing-a-Fixed-Outer-Loop). The optional [QUADM lab](Registering-and-Testing-a-Controller-Copy) adds a separate lockstep controller. For the QUADM mass experiment, apply the [lab kit](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip) patches in order before [changing the mass estimate](Testing-with-an-Incorrect-Mass-Estimate). The kit includes a host replay to check the implementation. Use a closed-loop run to measure tracking.

<a id="technical-reference"></a>

## 📖 Technical reference

The [Technical Reference Index](Technical-Reference-Index) pairs each flight-stack subject with the corresponding section of the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) wiki. Start with the [folder map](Repository-Folder-Map) to locate a file or the [execution flow](Flight-Stack-Architecture-and-Execution-Flow) to trace a signal.

<a id="get-involved"></a>
<a id="contribute-and-cite"></a>

## 🤝 Contribute and cite

Read [Contributing](Contributing) and choose the change you plan to make.

- [Add a new controller](Adding-a-New-Controller).
- [Port a controller from native simulation](Porting-a-Controller-from-the-Chrono-Simulator).
- [Port a controller to another aircraft](Porting-a-Controller-to-Another-Aircraft).
- [Add a new aircraft](Adding-a-New-Aircraft).
- [Prepare validation and benchmarks](Validation-and-Benchmarking).
- [Review and submit the contribution](Contribution-Review-Checklist).

Use [Reading material](Reading-Material) and [Publications](Publications) to locate supporting methods and references. See [How to Cite This Work](How-to-cite-this-work) when using the software or its methods in a publication.

> **AI assistance.** This wiki was created with the assistance of ChatGPT. It may contain errors or describe an earlier revision. Verify implementation details against the [source code](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) and the configuration used in your experiment.

---

[← Previous · AI reader and handover](AI-Reader-and-Handover) · [Next · How to use this wiki →](How-To-Use-Wiki)
