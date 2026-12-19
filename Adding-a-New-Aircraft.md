# Adding a new aircraft

> [Contributing](Contributing) · [Port a controller](Porting-a-Controller-to-Another-Aircraft) · [Validation](Validation-and-Benchmarking) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

The [platform selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) connects each aircraft to its model, controller choices and number of active motors. Before adding a platform, compare the three existing designs. They show why propeller count alone cannot determine the control law or the motor mapping.

## Aircraft already in the flight stack

![Plan views of QRBP, QUADM and X8 in their multirotor frames, with one-based allocation rows and coaxial pairs.](images/architecture/aircraft.png)

The numbers identify rows of the [allocation matrices](Aircraft-and-Controller-Coverage#aircraft-geometry-and-motor-order). Treat the drawings as a guide to geometry. Inspect the model and actual actuator map separately.

### QRBP

The **QRBP is a quad-biplane tailsitter**. Four propellers provide thrust for vertical takeoff and landing (VTOL). The aircraft rests on its tail and pitches toward forward flight, where two parallel wings provide aerodynamic lift. The [QRBP model](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L32-L35) specifies NACA 0012 wings. Its [wing parameters](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L126-L133) give a span of 0.50 m and a chord of 0.12 m, or 0.060 m² of planform area per wing.

The software defines inertia in quadrotor and biplane frames, provides [frame transformations](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L436-L450) and computes [aerodynamic loads](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp). The [`ZEDF9P` switch](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L64-L109) selects a mass of 1.68817748 kg with the receiver and 1.66037326 kg without it. Verify the selected inertia, reference frame and payload together when adapting a controller.

### QUADM

The **QUADM is a conventional quadcopter** with one propeller at each of four motor positions. The rotors provide lift. To accelerate horizontally, the aircraft tilts the resultant thrust vector. Differences in individual rotor thrust produce roll and pitch moments, and the rotor reaction torques generate yaw.

The [QUADM model](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L68-L77) specifies a mass of 1.28941154 kg and different motor offsets along the two horizontal axes. Its [four-row mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L199-L223) converts collective thrust and three moments into four rotor forces. For example, the roll term depends on the lateral offset `LY`. Using `LX` instead changes the moment produced by the same command. The [standalone predictive controller](Nonlinear-Model-Predictive-Control) chooses the four motor forces directly.

### X8

![X8 roll and pitch coefficients give four motor positions. Each position has two rotors with opposite yaw coefficients.](images/architecture/coaxial.png)

The **X8 is a four-arm multirotor with two coaxial, counter-rotating propellers on each arm**. Eight independent motor commands act at four horizontal positions. The [X8 model](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp#L56-L65) specifies a nominal mass of 1.54952076 kg.

The [eight-row mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp#L182-L234) shows how the pairs work. With rows numbered from 1, the pairs are **1 and 6, 2 and 5, 3 and 8, and 4 and 7**. The two rows of each pair have equal collective, roll and pitch coefficients and opposite yaw coefficients. A pure yaw request therefore raises the force on one motor of each pair and lowers it on the other before limiting. These row numbers describe software order. Verify the physical wiring independently.

### Compare the compiled models

| Aircraft | Motor offsets `LX` and `LY` (m) | Active motor outputs | Configured force range per motor | Allocation |
|---|---|---:|---|---|
| [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L126-L147) | 0.097509 and 0.110688 | 4 | 0.3–18 N | [4 × 4 mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L289-L313) |
| [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L68-L77) | 0.09667602 and 0.11074982 | 4 | 0.3–18 N | [4 × 4 mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L199-L223) |
| [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp#L56-L65) | 0.0881269 and 0.1083450 | 8 | 0.6275–9.9 N | [8 × 4 mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp#L192-L234) |

The offsets are distances along the body axes. The force ranges are values used in the software model. A specific airframe still needs measured mass properties, thrust calibration and confirmation of [actuator order](Actuator-Command-and-PX4-Interface-Reference). All three platforms use an eight-slot transport interface. QRBP and QUADM use four slots and X8 uses all eight.

## Describe the aircraft before adding a selector

Provide the aircraft model and operating envelope with a drawing or table that identifies its body axes, center of mass, actuator positions, thrust directions, motor numbering, and spin directions. Record parameter provenance and uncertainty; distinguish measured values, CAD values, fitted values, and design assumptions.

| Data or contract | Information needed |
| --- | --- |
| Rigid-body plant | Mass in kg; inertia tensor in kg·m² about the stated origin and axes; geometry in m; center-of-mass offsets; payload/configuration conditions. Check symmetry and positive definiteness of the inertia used by the controller. |
| Aerodynamics and other forces | Equations, frames, units, parameter sources, speed/attitude envelope, and treatment of model uncertainty. A quadrotor hover model does not establish fixed-wing or transition coverage. |
| State inputs | Position/velocity frame and origin; quaternion order and direction; body-rate convention; sensor mounting transforms; timing and validity expectations. |
| References | Position, velocity, acceleration, heading, angular quantities, required derivatives, and preview needs. Identify which provider supplies each signal in each execution mode. |
| Actuators | Channel-to-device map; force/moment units; sign and reversibility; command limits; response dynamics; calibration data and applicable range. |
| Computing and interfaces | Companion hardware/OS/ROS, FCU and firmware/message versions when used, service protocol when used, control period, and computational budget. |

Read [frames and timing](Coordinate-Frames-Units-and-Timing), [state inputs](Sensor-and-State-Estimation-Reference), [reference generation](Trajectory-and-Reference-Generation), and [actuator output](Actuator-Command-and-PX4-Interface-Reference) together. The [X8 header](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp) and the QUADM and QRBP headers illustrate platform data and allocation; their constants and calibrations belong to those aircraft. [QUADM header][quadm] · [QRBP header][qrbp]

## Establish allocation and calibration independently

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §3.11.4.1. Use the fully actuated rigid body to identify forces and moments. For a rotorcraft, derive the attainable combinations from the geometry and the thrust limits below.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

For a fixed-geometry rotorcraft, define the map from individual rotor thrusts to the controlled wrench, including motor order, thrust directions, lever-arm moments, and reaction-torque signs. State the wrench's frame and ordering. Check the rank for the commanded degrees of freedom and determine feasibility under individual actuator limits. For an overactuated arrangement, specify the allocation objective and treatment of residual error; an inverse copied from a four-motor mixer is not sufficient.

Use independent cases: nominal hover where applicable, isolated roll/pitch/yaw demands, limit violations, and inactive-actuator handling. Check both the requested wrench and the wrench reconstructed from the allocated thrusts. Then verify the thrust-to-command calibration over its stated range, including endpoints, monotonicity where required, and the resulting normalized output bounds. Preserve calibration measurements and fitted coefficients with the contribution.

The current PX4 publisher fills eight `ActuatorMotors` controls and sets `reversible_flags=0`. During idle, [the flight node](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L235-L257) uses `motors_in_use` from the selector to determine which slots receive the minimum command. A new rotor count therefore requires tracing startup, active control, and shutdown, not just changing a mixer. Aircraft requiring servos, reversible actuators, tilting mechanisms, or additional channels need corresponding message, command, allocation, and state-machine design. Neither the normal publisher nor the lockstep motor array can be assumed to represent those new devices. [Normal publisher and mission sequence][publisher] · [Lockstep output][lockstep]

## Integrate the platform

Paths below are relative to `src/acsl_flight/` unless stated otherwise. New path names are a proposed organization, not files already present.

| Integration point | Action |
| --- | --- |
| `include/control/platforms/<platform>/` | Introduce named plant, geometry, allocation, and calibration definitions with a consistent namespace and units. Keep controller assumptions distinguishable from measured/simulated plant data. |
| Platform controller header/source/parameter directories | Add at least one explicitly supported control implementation using [the controller workflow](Adding-a-New-Controller). Preserve its state, trajectory, logging, and output contracts. |
| `include/config/control_config.hpp` | Add a unique platform selector, platform branch, `platform_of_choice`, supported controller aliases/keys, and rejection of unsupported pairs. |
| `CMakeLists.txt` | Add required include directories, controller/logger sources, and declared dependencies. Build the affected existing selections as well as the new one. |
| State and reference routes | Verify coordinate transformations, sensor offsets, startup corrections, timing, and reference availability. Document any changed interfaces and consumers. |
| Normal actuator path | Review arming/heartbeat behavior, motor count/order, all command stages, zero/minimum commands, failure emulation, and PX4 configuration for the actual aircraft. |
| `src/acsl_lockstep_interfaces/` at repository root | If needed, design/version changes to service fields and update flight-stack producers/consumers. Record the peer changes required to exchange those fields. |
| Log and configuration paths | Ensure platform/controller identities, parameter copies, frame/unit labels, timing stages, and new actuator channels can be reconstructed from the record. |

The lockstep peer must provide the new platform's state, reference, and physical interpretation of returned commands, using compatible keys and service definitions. A platform selector in this repository does not create that peer model. If no matching peer is available, report that dependency and limit the contribution's evidence to checks actually performed. The simulation plant remains an external dependency; this page does not modify or document its implementation.

## A worked check using X8

Use the existing [X8 definition](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp) as an example of a platform whose actuator count matters throughout the code. The [selected geometric controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) maps collective thrust and three moments through an $`8\times4`$ mixer. The [QUADM matrix](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp) has four rows. Both return eight software slots. An array length is therefore insufficient to identify the aircraft.

1. **Check the physical model.** Record the airframe revision, center of mass, inertia and motor positions. At zero requested moment a symmetric equal share for the X8 nominal mass would be $`1.54952076\,g/8`$, about 1.90 N per rotor for $`g=9.81`$ m/s². Check each mixer row before clipping and against the configured 0.6275–9.9 N range. This arithmetic is an allocation check only.
2. **Check the axes.** At a common collective, perturb each moment separately in a numerical test. Compare all eight signed changes with an independent rotor geometry and spin table. Then apply the platform calibration and verify software slot, simulated motor and FCU output mapping separately.
3. **Check integration.** Trace `x8 / mrac_geometric`, `motors_in_use`, idle behavior, the common source list, the [gain file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) and the [225-field logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_logger.cpp). Normalized motor requests occupy fields 102–109. Confirm that each response slot and the post-wrapper capture refer to the same rotor.
4. **State the tested scope.** A selector compiles a class. Establish availability of an X8 plant and compatible keys in the [list of supported platforms](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Supported-Platforms-and-Controllers) before claiming an X8 SIL or HIL result. Record each supported combination separately in the [coverage table](Aircraft-and-Controller-Coverage).

Apply the same checks to an aircraft with fewer motors. Verify the zeros for unused slots and how the downstream device interprets them. Additional actuators beyond the eight-slot contract require a coordinated interface change.

## Report supported combinations precisely

Start with one named aircraft/controller/mode combination and expand it as evidence becomes available. For each combination, record source registration, build result, numerical checks, SIL, companion-computer HIL, and physical-flight evidence separately. A claimed HIL result must describe the hardware actually in the loop; the current tutorials put the controller on the companion computer and do not, by that fact alone, test PX4 or physical actuators.

Complete [validation and benchmarking](Validation-and-Benchmarking), then update [coverage](Aircraft-and-Controller-Coverage), architecture, frames, configuration, actuator, logger, and equipment references as applicable. A new platform entry should tell readers what they can build and what has been demonstrated, with the corresponding revision and evidence.

[selector]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp
[base]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/control_algorithm_base/control_algorithm_base.hpp
[step]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv
[quadm]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp
[qrbp]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp
[publisher]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp
[lockstep]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp

---

[← Previous · Port to another aircraft](Porting-a-Controller-to-Another-Aircraft) · [Next · Validation and benchmarking →](Validation-and-Benchmarking)
