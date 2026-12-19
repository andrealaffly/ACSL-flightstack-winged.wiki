# Porting a controller from native simulation to the flight stack

> [Contributing](Contributing) · [Adding a new controller](Adding-a-New-Controller) · [Validation and benchmarking](Validation-and-Benchmarking)

Use this workflow to transfer a controller from the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) to the [ACSL](https://lafflitto.com/) Flight Stack. The receiving implementation must preserve the intended mathematical behavior while adapting state, reference, timing, parameters, logging and actuator interfaces. The donor and target need their own source revisions and evidence.

The [native integration guide][chrono-add] explains how to prepare the donor code. This page covers the adapters in the receiving application. [Adding a new controller](Adding-a-New-Controller) owns flight-stack registration, and [Validation and benchmarking](Validation-and-Benchmarking#controller-transfer-evidence) owns the comparison procedure. Method-specific equations belong in the relevant control-system page.

**Worked example.** The `quadm` and `mrac_geometric` combination already exists in [the flight stack](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) and in the native example at `41dc8b09e2021092e33547b55f7c702fa54ffe35`. The file mapping illustrates a transfer. Numerical equivalence requires a matched test.

For a live pairing use [the SIL and HIL guide](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) and [the flight-stack service sequence](Flight-Stack-Architecture-and-Execution-Flow#3-lockstep-execution-and-the-chrono-simulator). Compare [the service definitions](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/acsl_lockstep_interfaces/srv) to [the client interface reference](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) and record both revisions.

## Define the transfer contract

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.2–3.4 and 3.8. When porting MRAC, compare the reference model, regressors and update signs before matching file layouts.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

Identify the donor platform, class and execution route, the receiving platform/class, and the behavior to preserve. Use the [extension proposal](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Extension-Proposal.md) to record the plant assumptions, required state/reference channels, mathematical outputs, controller memory and numerical method. For a controller with an optimizer or observer, include its additional state, failure handling and output consumer.

Distinguish an application transfer from an aircraft change. If the aircraft also changes, use [Porting a controller to another aircraft](Porting-a-Controller-to-Another-Aircraft) and document that change separately. Keep tuning, numerical-method changes and repairs identifiable so that differences in the result can be traced to their cause.

Native MIL executes the native controller class. Flight-stack SIL, companion-computer HIL and normal execution use the receiving class through the routes in [Architecture and execution flow](Flight-Stack-Architecture-and-Execution-Flow). Their different constructors, trajectory ownership and logging interfaces mean that a native controller file is not automatically a drop-in flight-stack file.

## Map the donor into the receiving structure

Prepare the pinned files and dependency manifest using [the donor handoff][chrono-handoff]. Retain licenses and source attribution. Compare required helper behavior with the target's existing utilities before importing a dependency. Preserve the effective equations, signed arguments, units and storage order, not merely similarly named functions.

If the method already exists in the target, start from that implementation and identify the actual missing behavior or discrepancy. If it is new to the target, choose a receiving controller with compatible input/output interfaces and create a separate implementation using [the registration procedure](Adding-a-New-Controller#register-the-implementation). A diff between two simulation variants describes donor changes; it is not a patch against the flight stack.

### Example: ordinary QUADM geometric MRAC

The following are existing locations at the two pinned revisions. Flight-stack paths are relative to `src/acsl_flight/`.

| Simulation artifact | Existing flight-stack counterpart | Adaptation illustrated |
|---|---|---|
| [`mrac-geometric-quadm.hpp`][donor-header] | `include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp` and `MRAC_GEOMETRIC_TD_members.hpp` | The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) combines the class and member structures; the target separates them. Retain the target constructor and ownership. |
| [`mrac-geometric-quadm.cpp`][donor-source] | `src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp` and `MRAC_GEOMETRIC_TD_logger.cpp`, with the target `MRAC_GEOMETRIC_TD_logger.hpp` declaration | Transfer computation into the controller and logging into the separate logger. Preserve the lifecycle and output getters. |
| [`gains_MRAC_GEOMETRIC.json`][donor-gains] | `params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json` | Compare all effective parameters. A shared filename does not establish equal tuning, nominal constants or helper behavior. |

Use the [existing target class][target-class] and [controller implementation reference](Controller-Implementation-Reference#7-quadm-mrac_geometric) for exact target definitions. In this example the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) owns a trajectory reference through `m_traj`, while the target uses its `piecewise_polynomial_trajectory ud`. Adapt the reference access without replacing the target's local/lockstep behavior. For other controllers, repeat this mapping for their actual dependencies; the example's state dimension and control equations are not general porting requirements.

## Reconcile the application interfaces

| Boundary | Receiving-side check |
|---|---|
| Construction and utilities | Retain the target `(flight_params*, logdir)` construction and controller interface. Adapt donor utility namespaces and ownership; compare helper formulas, matrix layout and error handling. |
| State semantics | Check quaternion ordering, rotation direction, angular-rate frame and physical reference points. The [simulation interface][chrono-points] reports chassis-reference position and center-of-mass velocity. Establish the points used by the [target state input](Sensor-and-State-Estimation-Reference) and document any required mapping. |
| Reference signals | Confirm every channel the law consumes, including derivatives, heading or preview where required. Compare actual values and timestamps through [Trajectory and reference generation](Trajectory-and-Reference-Generation), rather than relying on matching trajectory filenames. |
| Memory and stepping | Map each integral, filter, reference, adaptive or optimizer state to its initialization, serialization, derivative/update and reset. Align the first sample and time origin. Preserve the donor's numerical semantics during the initial comparison; see [the state lifecycle](Controller-Implementation-Reference#2-what-a-controller-step-actually-advances). |
| Commands and plant | Determine whether the law outputs force/moment, rotor thrust or another command. Reconcile the receiving allocation, motor order, limits and calibration with the intended physical output. Use matching actuation paths; direct rigid-body/debug actuation is not the flight-stack motor interface. [Actuator reference](Actuator-Command-and-PX4-Interface-Reference) |
| Logging | Record corresponding intermediate quantities at corresponding integration phases, archive the actual parameters and update field/header order together. Identify any extra instrumentation needed for replay. [Logging reference](Logging-and-Data-Reference) |

Record inherited behavior and applicable findings in the separate review record. A transfer does not repair an inherited issue by itself. Keep any deferred correction explicit, and assess a later repair as a separate change.

## Compare one complete sample across applications

Suppose a native controller uses an internally generated polynomial and evaluates its next command at the beginning of the physics step. The flight-stack service instead receives a current command from the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) and may query a separate preview cache. Compare the two consumers at a chosen instant before interpreting any tracking difference.

| Boundary | What to preserve | First discrepancy to investigate |
|---|---|---|
| Just before the call | Sequence, time, interval, pose origin, orientation convention, state age, velocity frame and body rates | A one-sample shift, different reference point or different estimator |
| Reference evaluation | Phase, derivatives, yaw branch, current command, preview times and selected indices | End of polynomial, hover or landing sampled on opposite sides |
| Controller state | Integrals, observers, filters, learned parameters, optimizer warm start | A reset or state update before the output on one side only |
| Output | Wrench or rotor requests, allocation, clipping, calibration, scaling and handoff to the plant | Different command meaning, unit, index or time of application |

For the 7.2 s bean, compare 7.199, 7.200 and 7.201 s on a 1 ms grid. Repeat across the start of descent. Trace one horizon query past a boundary, then inspect the **next current sample** for side effects. See [trajectory memory](Trajectory-and-Reference-Generation), the [Step implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp) and the [reference lookup](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep_trajectory/lockstep_trajectory.cpp). Supply identical input arrays to both laws first. Introduce the closed-loop plant only after explaining the first discrepancy.

Keep [the native execution order](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulator-Architecture-and-Execution-Flow), [peer interface](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) and [SIL and HIL procedure](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) with the comparison. Record whether the target needs a new mission key, a different reference or a new plant. A platform name in one repository gives no assurance that the other end can run it.

## Register only what changes

The ordinary geometric MRAC example already has `quadm` / `mrac_geometric` selections on both sides; another selector is unnecessary just to compare them. For a new target controller, follow [Adding a new controller](Adding-a-New-Controller) for a distinct class, project-prefixed selector, CMake entries, gains paths and logger. For an existing controller update, identify its changed behavior without implying that its old name guarantees backward compatibility.

Check both peers' platform/controller keys and service definitions at the revisions being paired. A native simulation selection does not create a target implementation. Record the concrete class and launched binary as well as the advertised key. Reconcile the constructor's parameter path with the logger's archived copy, and preserve the baseline used in the comparison.

Compare [effective parameter values](Controller-Parameters-and-Gain-Tuning#transfer-a-candidate-from-simulation) as part of this check. If the two programs reproduce one common input, verify the [complete reference, scheduler and scoring interval](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#construct-a-common-test) before drawing conclusions from a closed-loop run.

## Validate before retuning

Follow [Controller transfer evidence](Validation-and-Benchmarking#controller-transfer-evidence): source correspondence, identical-input execution, closed-loop integration, then each claimed hardware route. Compare intermediate quantities to locate the first discrepancy before changing tuning. When the intended equations or plant differ, state the changed behavior and evaluate it against its own criterion rather than claiming equivalence.

After the target is implemented, use the existing [first SIL](Running-in-SIL-for-the-First-Time) and [first HIL](Running-in-HIL-for-the-First-Time) procedures, adapting their example selection to the controller under review, together with [SIL and HIL Simulations][chrono-sil]. A successful handshake establishes accepted identity fields; it does not establish equal control laws or flight validation.

Use the manual [run manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json) and [validation report](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Validation-Report.md). State what was extracted, implemented, built and actually tested. Existing logs may not support full internal-state replay; report that limitation and the weaker comparison performed.

## Companion pages

- [How to Add a Controller][chrono-add] — native registration and donor preparation.
- [Coordinate Frames, Units, and Timing][chrono-frames] — simulation state, physical points and clocks.
- [Controller Parameters and Gain Tuning][chrono-gains-page] — effective parameters and tuning evidence.
- [Reading and Preserving Simulation Results][chrono-results] — reproducible donor records and error definitions.
- [SIL and HIL Simulations][chrono-sil] — client-side connection procedure.

[target-class]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp
[donor-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.hpp
[donor-source]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp
[donor-gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/chrono-assets/parameters/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json
[chrono-add]: https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Add-a-Controller
[chrono-handoff]: https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Add-a-Controller#prepare-a-controller-for-flight-stack-transfer
[chrono-frames]: https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Coordinate-Frames-Units-and-Timing
[chrono-points]: https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Coordinate-Frames-Units-and-Timing#position-and-velocity-refer-to-physical-points
[chrono-gains-page]: https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Controller-Parameters-and-Gain-Tuning
[chrono-results]: https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results
[chrono-sil]: https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations

---

[← Previous · Contributing](Contributing) · [Next · Add a controller →](Adding-a-New-Controller)
