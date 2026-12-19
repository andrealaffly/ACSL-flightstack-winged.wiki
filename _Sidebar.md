<a id="acsl-flight-stack"></a>

# 📚 Wiki Navigation

- [Home](Home)
- [How to use this wiki](How-To-Use-Wiki)
- [Flight stack AI handover](AI-Reader-and-Handover)
- [Contributing](Contributing)

<a id="acsl-chrono-simulator"></a>

## 🔄 Simulation and flight

The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) models the aircraft. In SIL and HIL the flight stack receives the simulated state and trajectory reference and returns motor commands.

- [Simulation software on GitHub](https://github.com/andrealaffly/acsl-chrono-simulator)
- [Set up SIL and HIL](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations)
- [Compare MIL, SIL, HIL and flight](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#when-can-two-runs-be-compared)

<a id="setup-and-diagnosis"></a>

## 📦 Setup

- [Equipment and configurations](Recommended-Configuration-And-Parts)
- [Companion computer setup](ODroid-Setup)
- [Pixhawk setup](Pixhawk-Setup)
- [Troubleshooting](Troubleshooting)

<a id="run-an-experiment"></a>

## 🧪 Run experiments

- [Select an aircraft and controller](Choosing-a-Controller)
- [Define a reference trajectory](Defining-a-Reference-Trajectory)
- [First SIL run · one workstation](Running-in-SIL-for-the-First-Time)
- [First HIL run · companion computer](Running-in-HIL-for-the-First-Time)
- [Controller parameters and gain tuning](Controller-Parameters-and-Gain-Tuning)
- [First control experiment · change one gain](Your-First-Control-Experiment)

<a id="develop-and-compare-controllers"></a>

## 🧪 Compare controllers and test robustness

- [Compare controllers in SIL and HIL](Comparing-Controllers-in-SIL-and-HIL)
- [Test hybrid reference-model resets](Testing-Hybrid-Reference-Model-Resets)
- [Test an incorrect mass estimate](Testing-with-an-Incorrect-Mass-Estimate)
- [Test a partial loss of motor effectiveness](Testing-Robustness-to-Partial-Loss-of-Motor-Effectiveness)

## 📊 Record and interpret results

- [Preserve an experiment](Preserving-a-Flight-Stack-Experiment)
- [Preserve native simulation results](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results)
- [Measure tracking performance](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight)

<a id="contributions-and-extension-workflow"></a>

## 🛠️ Extend the flight stack

- [Implement a fixed outer loop](Implementing-and-Testing-a-Fixed-Outer-Loop)
- [Register and test a controller copy](Registering-and-Testing-a-Controller-Copy)
- [Add a controller](Adding-a-New-Controller)
- [Port a controller from native simulation](Porting-a-Controller-from-the-Chrono-Simulator)
- [Port a controller to another aircraft](Porting-a-Controller-to-Another-Aircraft)
- [Add an aircraft](Adding-a-New-Aircraft)
- [Validation and benchmarking](Validation-and-Benchmarking)
- [Contribution review checklist](Contribution-Review-Checklist)

<a id="reference"></a>

## 📖 Reference

- [Supported aircraft and controllers](Aircraft-and-Controller-Coverage)
- [Coordinate frames, units and timing](Coordinate-Frames-Units-and-Timing)
- [Configuration](Configuration-Reference)
- [Lockstep client and services](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference)

<a id="uav-control-system-architecture"></a>

## 🛩️ UAV Control System Architecture

- [Architecture overview](Flight-Stack-Architecture)
  - [Control loops by aircraft](Flight-Stack-Architecture#loops-by-aircraft)
  - [Translation and rotation](Translational-and-Rotational-Control)
- [Outer-loop position control](Outer-Loop-Position-Control)
- [Differentiators and command filters](Command-Filters-and-Reference-Derivatives)
- [Inner-loop attitude control](Inner-Loop-Attitude-Control)
- [Adaptive backstepping](Geometric-Adaptive-Backstepping)
- [NMPC control architectures](Nonlinear-Model-Predictive-Control)
  - [NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC)

<a id="fundamentals-of-feedback-control-and-observation"></a>

## 🎓 Fundamentals of feedback control and observation

- [Overview and reading paths](Fundamentals-of-Feedback-Control-and-Observation)
- [PID and PD feedback](PID-and-PD-Feedback)
- [Classical and robust MRAC](Classical-and-Robust-MRAC)
  - [Geometric MRAC](Geometric-MRAC)
  - [Two-layer MRAC](Two-Layer-MRAC)
  - [Error-bounding control inputs](Adaptive-Control-with-Error-Bounding-Control-Inputs)
- [Adaptive backstepping and constraints](Geometric-Adaptive-Backstepping#3-the-constrained-and-unconstrained-branches)
- [Hybrid reference-model resets](Hybrid-Reference-Model-Resets)
- [Nonlinear model predictive control](Nonlinear-Model-Predictive-Control#from-the-rigid-body-plant-to-a-prediction)
- [State estimation and internal estimates](State-Estimation-and-Internal-Estimates)
  - [Adaptive observers and differentiators](Model-Reference-Adaptive-Observers-and-Differentiators)
  - [Command filter dynamics](Command-Filters-and-Reference-Derivatives#1-one-shared-filter-two-states)
- [Reading material and chapter guide](Reading-Material)

<a id="technical-reference"></a>

## 🔎 Technical Reference

- [Index of controllers, logs and source files](Technical-Reference-Index)
- [Repository folder map](Repository-Folder-Map)
- [Architecture and execution flow](Flight-Stack-Architecture-and-Execution-Flow)
- [Sensors and state estimation](Sensor-and-State-Estimation-Reference)
- [Trajectory and reference generation](Trajectory-and-Reference-Generation)
- [Controller implementation](Controller-Implementation-Reference)
- [Actuator commands and PX4 interface](Actuator-Command-and-PX4-Interface-Reference)
- [SIL and HIL data exchange](SIL-and-HIL-Lockstep-Reference)
- [Logging and data](Logging-and-Data-Reference)

<a id="publications"></a>

## 📑 Publications

- [Book and chapter resources](Reading-Material#b1-robust-adaptive-systems)
- [Publications and bibliography](Publications)
- [How to cite this work](How-to-cite-this-work)
- [Cite the simulation software](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Cite-this-Work)

## 📜 Rationale

- [Why a research flight stack?](Why-a-Research-Flight-Stack)
- [Why build a control-oriented simulation?](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Why-a-Control-Oriented-Simulator)

## ⏳ History

- [Milestones of the flight stack](Milestones-of-the-Flight-Stack)
- [Companion project milestones](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Milestones-of-this-Simulator)

<a id="project-resources"></a>

## 🔗 Project resources

- [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main)
- [ACSL Chrono Simulator AI handover](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/AI-Reader-and-Handover)
- [Robust Adaptive Systems · Springer](https://link.springer.com/book/9783032503237)
- [Robust Adaptive Systems · Companion website](https://adaptiveexamples.com/)
- [Issue tracker](https://github.com/andrealaffly/ACSL-flightstack-winged/issues)
