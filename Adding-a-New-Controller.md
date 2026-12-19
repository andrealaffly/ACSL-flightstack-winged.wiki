# Adding a new controller

> [Contributing](Contributing) · [Port a controller](Porting-a-Controller-to-Another-Aircraft) · [Review checklist](Contribution-Review-Checklist)

A controller contribution needs an executable entry point, a documented mathematical contract, and evidence that the selected implementation produces the intended commands. This page generalizes the worked [controller registration tutorial](Registering-and-Testing-a-Controller-Copy). That tutorial's `LAB_QUADM` implementation exists only after its patch is applied; it is not a stock selector.

For an implementation originating in native simulation, use [Porting a native controller](Porting-a-Controller-from-the-Chrono-Simulator) alongside this registration procedure.

The [selector][selector] registers four QRBP, seven QUADM and one X8 combination. It binds `_picked_controller_` at compile time. See [the source table](Configuration-Reference#2-platform-controller-and-mode-selection) before assigning a new identifier. The lab patch targets the reviewed revision with ID 13. Recheck that value on a different revision. ID 10 belongs to `__MRAC_GEOMETRIC_2L__`.

## Define the mathematical and software contract

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.2–3.4 and 3.8. For an adaptive controller, state the matching assumptions, the reference dynamics and the role of the baseline before coding the update.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [pendulum regulation](https://adaptiveexamples.com/#ch03/pendulum)

Before copying a class, state the controlled plant, reference signals, nominal parameters, uncertain terms, measured/estimated inputs, and commanded outputs. Identify whether the contribution replaces the outer loop, inner loop, both loops, or a coupled optimizer. For a cascade, show the force-to-attitude and allocation interfaces. For a direct rotor-thrust optimizer, explain why no intervening force/torque controller is needed.

| Boundary | Contract to preserve or deliberately revise |
| --- | --- |
| Construction | The selected concrete class is constructed with `flight_params*` and a controller-log-directory string. Its constructor must arrange parameter loading, memory initialization, trajectory access, and logger setup. |
| `update(...)` | Receives time; position; velocity; scalar-first quaternion `q0,q1,q2,q3`; roll, pitch, yaw; and body rates. Trace the actual caller's ordering and coordinate conventions. |
| `run(h)` | Receives the controller integration step in **seconds**. Normal execution derives it from `controller_rate` in milliseconds; lockstep uses the accepted handshake step. An optimizer prediction interval is a separate setting. |
| State and reference | Use the [state](Sensor-and-State-Estimation-Reference) and [trajectory](Trajectory-and-Reference-Generation) interfaces, distinguishing measured vehicle state, user reference, generated command, and internal reference-model state. |
| Physical outputs | For the existing cascades, inertial propulsive force is in N and body moments in N·m. In NED/FRD, gravity is down and a positive collective thrust produces `-T R e3`. Check signs with a hover and single-axis case. |
| Transport outputs | `get_t1()` through `get_t8()` supply normalized motor commands after the controller's allocation/calibration. They do not supply newtons to PX4 or the lockstep response. Assign a defined value to unused channels. |

Sources: [base class][base] · [normal caller][normal] · [lockstep caller][lockstep] · [geometric class and constructor][class] · [actuator reference](Actuator-Command-and-PX4-Interface-Reference).

The base class has concrete, non-virtual no-op `update`, `run`, `read_params`, and `init` methods. It is not a pure-virtual interface that forces every method to be implemented. Verify the concrete class and signatures used by the callers; a build alone is insufficient evidence that the intended computation executes. Avoid introducing an include cycle: `control_config.hpp` includes controller headers and should not be included from the base, trajectory, or controller headers. [Base declaration][base] · [Selector include guidance][selector]

## Register the implementation

Paths in this table are relative to `src/acsl_flight/`. `<platform>` and `<name>` are explanatory placeholders; choose actual names before editing.

| Change | Location and review point |
| --- | --- |
| Controller type, members, and logger declarations | `include/control/platforms/<platform>/control_algorithms/<name>/`; give the class, namespace, header guards, and state layout their own identities. Do not retain a copied controller's paths accidentally. |
| Controller and logger definitions | `src/control/platforms/<platform>/control_algorithms/<name>/`; connect construction, gain reading, initialization, update/run, allocation, and logging. |
| Parameters | `params/control_algorithms/<platform>/<name>/`; match the path read by the constructor and copied by the logger. Document dimensions, units, ranges, defaults, and invalid-input behavior. |
| Selector and concrete alias | `include/config/control_config.hpp`; add a collision-free selector, the correct platform branch, header include, `_picked_controller_` alias, and `controller_of_choice` string. Retain the unsupported-combination error branch. |
| Build inclusion | `CMakeLists.txt`; add header search paths and all required controller/logger sources. The checked source list compiles all listed implementations, so an error in an unselected source can still break the executable. |
| Results and attribution | Give the controller an identifiable log directory and archive its actual parameters. Add applicable references and explain deviations from them. |

Use a project-prefixed identifier for a new selector, such as the tutorial's `ACSL_LAB_QUADM`; preserve existing identifiers for compatibility. No numeric selector value is reserved by this guide. Inspect the current file before choosing one. [Build source list][build] · [Worked registration](Registering-and-Testing-a-Controller-Copy)

Keep the reference implementation selectable during the initial comparison. If the first change is a renamed copy, run the same input/configuration experiment on each and establish equivalence before editing the law. Check inherited assumptions in the equations, state layout and actuator conversion before extending the copy.

### Follow one registration through a build

Take the [QUADM geometric controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp) as a worked example. The stock class is `_quadm_::_mrac_geometric_::mrac_geometric`. Trace the [constructor and update](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp), [gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) and [logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) as one unit. All three must describe the same state dimensions, units and run identity.

| Decision | Stock QUADM geometric path | Evidence for a new implementation |
|---|---|---|
| Class and source files | Selector binds a concrete type. The [common source list](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/CMakeLists.txt) compiles implementation and logger. | Inspect the selected type, add the include directory and both translation units, then rebuild a previously selectable controller too. |
| Clock | [Onboard callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp) uses the configured period. [Lockstep](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp) uses the negotiated step. | Record first-call initialization, integrator step, filter rate, solver period, and any held outputs for every claimed mode. |
| Outputs | Four active commands in eight returned slots | Check the idle count, all eight getters, finite values, ordering, inactive slots, limits and post-controller processing. |
| Peer | `quadm / mrac_geometric` | For a new public key show the corresponding peer registration and successful upload. If two experimental builds share a key, preserve both hashes and log names. |

The [worked lab](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip) keeps both gain files independently editable and rejects selecting the lab law for an onboard build. Apply the two patches in order. The second depends on the first. Earlier copies that assign 10 to the lab class cannot be combined with this selector.

## Make state evolution explicit

For every integral, filter, reference-model, observer, and adaptive state, record its dimension, initialization, serialization order, derivative, reset condition, and consumer. Check that packed-state and derivative lengths agree and every derivative slot is written. Include separate optimizer warm starts, caches, and yaw-unwrapping memory in the initialization/restart review.

Explain which quantities are evaluated before integration and which are logged afterward. Existing controller-memory callbacks often reuse cached derivatives at each numerical stage; a stepper named RK4 does not establish fourth-order integration of the feedback dynamics. An extension that reevaluates derivatives at candidate states changes the discrete algorithm and needs its own comparison. See [controller state lifecycle](Controller-Implementation-Reference#2-what-a-controller-step-actually-advances), [command filters](Command-Filters-and-Reference-Derivatives).

For adaptive methods, document the actual signed update, effective gains, projection/dead-zone/leakage choices, and initial estimates. For observers, trace the estimate from inputs and dynamics through initialization to the consumer that uses it. For predictive methods, specify the rollout, constraints, solver termination/status, warm start, and response to failure or a missed deadline. A theorem or class name cannot supply those implementation details. See [reading and applicability](Reading-Material).

## Check both execution routes you claim

The normal caller obtains PX4 state, evaluates the local reference, and publishes motor messages. The lockstep caller obtains state/reference from a service request and returns eight motor values. Their shared method names do not make their startup, clocks, input validation, or actuator handling identical. Build and test each route claimed by the contribution; mark any untested route explicitly.

The lockstep handshake compares protocol version, platform key, controller key, and positive finite step size. A new `controller_of_choice` key requires a peer that requests that key. Preserve that compatibility as an explicit dependency; changing the flight-stack selector alone does not add a peer configuration. The existing `LAB_QUADM` tutorial intentionally shares the `mrac_geometric` mission key and supplies separate implementation identification. If you use that technique for an experiment, record both the shared key and actual concrete class/binary identity. A successful handshake is not proof of the intended law or build revision. [Handshake][handshake]

## Prepare the contribution evidence

Use [Validation and benchmarking](Validation-and-Benchmarking) for build records, focused numerical checks, matched-run comparisons, and output-stage evidence. Use [Contribution review checklist](Contribution-Review-Checklist) to update coverage, configuration, implementation, logging, and theoretical pages together. The minimum result should let a reviewer select, build, initialize, and identify the implementation, reproduce its reported check, and see which operating modes remain untested.

[selector]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp
[base]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/control_algorithm_base/control_algorithm_base.hpp
[class]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp
[normal]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp
[lockstep]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp
[handshake]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp
[build]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/CMakeLists.txt

---

[← Previous · Port a native controller](Porting-a-Controller-from-the-Chrono-Simulator) · [Next · Port to another aircraft →](Porting-a-Controller-to-Another-Aircraft)
