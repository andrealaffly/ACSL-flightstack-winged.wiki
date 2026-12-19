# Milestones of the flight stack

> [Home](Home) · [Why a research flight stack?](Why-a-Research-Flight-Stack) · [Publications](Publications) · [History on GitHub](https://github.com/andrealaffly/ACSL-flightstack-winged/commits/main/)

The first release of `ACSL-flightstack-winged` included control laws for a quad-biplane. Today the same repository also serves a conventional quadcopter and an eight-rotor aircraft. Three questions connect the early releases to the current design. Which aircraft is being controlled? Which law computes the commands? Which process supplies the state and clock?

These are selected changes in the [history of `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/commits/main/) through 18 December 2026. The dates identify commits or merges. For the research behind the software see [the framework paper](Publications#p1-framework-and-software-ecosystem). For a test result, look for a run with [the corresponding configuration and logs](Preserving-a-Flight-Stack-Experiment).

## The quad-biplane and its measurements

| Date | What changed | Where to see its effect today |
|---|---|---|
| 1 August 2024 | After the [initial commit](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/365f0de86884c46ff770f950232e3d5d3dba2060), the [first release](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/b75943e7a3e58a1c81c48a64318698e17c1e696b) contained QRBP PID and MRAC_PID implementations. [Eigen and the JSON library](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/8007008d9a0fb53691161c9b5df1dee8f43544a6) entered as submodules. | Compare those historical directory names with the [current QRBP selections](Aircraft-and-Controller-Coverage). Use the current keys to build. |
| 5 November 2024 | [Visual-inertial odometry and logging changes](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/fb517bf1cb09888fbcb5bf7615a26b8737c70c00) brought together sensor and controller records, including a logger for MRAC_OMEGA. | Follow a pose through [state estimation](Sensor-and-State-Estimation-Reference) and identify its clock in [the logs](Logging-and-Data-Reference). |
| 23 January 2025 | The project [merged Doxygen documentation](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/8ba462236ec2eb476725012247e8e209cc4710ba). | Use the [folder map](Repository-Folder-Map) to locate declarations and their implementations. |

## A second airframe and a common experiment

| Date | What changed | Where to see its effect today |
|---|---|---|
| 10–24 July 2026 | A [QUADM controller skeleton](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/993048980b6fbc72a765b0374713a61620d5384d) was followed by [geometric MRAC for QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/a9204231b3ee2f023f905b5a25de4de3e610fa3d) and [updated aircraft properties](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/954f6b8a23047c41b28c755ff72773720f33d7df). | Read the [control law](Geometric-MRAC) alongside its [QUADM parameters](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json). |
| 1 November 2026 | A [lockstep node for SIL and HIL](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/d8f8cbf2022900dcfe9764fdace032f6429916cb) connected the flight stack to the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). | Trace [one request and reply](SIL-and-HIL-Lockstep-Reference) and see how the same maneuver can be run [on a workstation](Running-in-SIL-for-the-First-Time) or [on a companion computer](Running-in-HIL-for-the-First-Time). |
| 15 November 2026 | [The lockstep protocol and predictive controllers](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/e2a3d2725e05e6508ae89389b454694bbc075e0a) changed together. A [motor failure module](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/e6613c16c789cdf87f6b1eb4624ffc35c133d11c) added another experimental variable. | Compare [two predictive architectures](Nonlinear-Model-Predictive-Control#two-predictive-architectures). For a [motor effectiveness test](Testing-Robustness-to-Partial-Loss-of-Motor-Effectiveness), identify exactly where the command changes. |

## More controller choices and startup checks

| Date | What changed | Where to see its effect today |
|---|---|---|
| 6 December 2026 | [Controller additions](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/e0cb838562072f9fe53be48089dc8f4e27c977ba) included geometric backstepping, two-layer geometric MRAC and an error-bounding variant for QUADM, and geometric MRAC for X8. | Compare the [aircraft and controller table](Aircraft-and-Controller-Coverage) with the software available on the other end of a lockstep connection. |
| 8 December 2026 | [Vehicle state reads](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/ce871e0b962323e46678126279d94870cc7f8b31) began taking a consistent sample. [PX4 status](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/f5bb30ef712a09716d2fbdd8d88a5f9657be02df) became part of the mission state machine. | Trace a sample in the [execution flow](Flight-Stack-Architecture-and-Execution-Flow) and a transition at the [PX4 interface](Actuator-Command-and-PX4-Interface-Reference). |
| 9 December 2026 | Changes covered [QRBP observers and differentiators](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/dcfe92fa2c779f685e7494a117cacae66c429a34) and [steady-state initialization of command filters](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/cb6e3ff31bb0629587d99c6fb25f8ef641499288). | Inspect [the internal estimates](Model-Reference-Adaptive-Observers-and-Differentiators) and the [initial filter state](Command-Filters-and-Reference-Derivatives) before interpreting a startup transient. |
| 14–17 December 2026 | Changes to [gain-weighted projection](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/82756f2e6602b829f7d7f22afd0da700ef36f95a) and [startup checks on gains and flight parameters](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/9c302cec88fa76692c5673be8ee352e8ce11a8bf) are included in [the 17 December merge](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/0ec7e6c9a64be0d2299957de6ab78cf9c675a9b4). | Trace a [scaled gain from the file to the controller](Controller-Parameters-and-Gain-Tuning), then retain the startup output with the run. |

## Reading an older experiment

The revision reviewed here, `0ec7e6c`, has **four QRBP, seven QUADM and one X8** selections in the [flight-stack selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp). An earlier run can predate one of these choices. Record both repositories’ revisions, check the two registries and retain the negotiated pair. A controller appearing in the build list establishes only the first of these checks.

See [the companion milestones](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Milestones-of-this-Simulator) for the evolution of the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) and [the comparison procedure](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#when-can-two-runs-be-compared) for deciding which records can be used together.

---

[← Previous · Why a research flight stack?](Why-a-Research-Flight-Stack) · [Next · Aircraft and controllers →](Aircraft-and-Controller-Coverage)
