# Porting a controller to another aircraft

> [Contributing](Contributing) · [Aircraft and controller coverage](Aircraft-and-Controller-Coverage) · [Add an aircraft](Adding-a-New-Aircraft)

The [current selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) registers geometric MRAC on QRBP, QUADM and X8. Use the three implementations to identify the parts that depend on the aircraft. For a new combination, start with a gap in [the coverage matrix](Aircraft-and-Controller-Coverage) and document which assumptions carry over.

For a transfer from the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki), first define the [application interfaces](Porting-a-Controller-from-the-Chrono-Simulator).

Complete the [extension proposal](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Extension-Proposal.md) with a source/destination comparison.

| Aspect | What to compare | Existing reference |
| --- | --- | --- |
| Plant and uncertainty | Mass/inertia, force and moment model, actuator effectiveness, matched/unmatched uncertainties, and operating envelope. Separate the controller's nominal model from the simulated or measured plant. | [Translational and rotational control](Translational-and-Rotational-Control) |
| Coordinates and physical points | Inertial/body axes, quaternion ordering, direction of rotations, reference heading, mode-dependent body representation, and the reference points used for position, velocity and applied moment. | [Frames, units, and timing](Coordinate-Frames-Units-and-Timing) |
| Method inputs | Required states and reference derivatives, observed versus supplied quantities, and whether the destination actually supplies them. | [State estimation](State-Estimation-and-Internal-Estimates) · [Reference generation](Trajectory-and-Reference-Generation) |
| Commands and actuators | Collective force/body torque versus individual thrusts; motor order and spin signs; allocation, calibration, saturation, and unused channels. | [Actuator command reference](Actuator-Command-and-PX4-Interface-Reference) |
| Numerical execution | Sampling step, filter rates, prediction interval/horizon, initialization, reset behavior, and real-time cost on the destination processor. | [Controller implementation](Controller-Implementation-Reference) · [Command filters](Command-Filters-and-Reference-Derivatives) |
| Model-specific code | Regressor dimensions, aerodynamic terms, nominal inertia factors, mode transitions, gain loading, and logger schemas. | [Repository map](Repository-Folder-Map) · [Configuration](Configuration-Reference) |

For QRBP, establish which body frame carries each vector and attitude. The old `mrac_pid` example is retired. Compare [the QRBP conventions](Coordinate-Frames-Units-and-Timing#3-qrbp-body-conventions-and-simulated-state) with [the simulation settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Coordinate-Frames-Units-and-Timing) and verify the transform at the interface.

If the donor was first adapted from native simulation, establish that application transfer separately before changing the aircraft model. Use [controller transfer evidence](Validation-and-Benchmarking#controller-transfer-evidence) to compare the reused computation under identical inputs. Once the physical plant or intended equations change, compare against a destination-specific baseline; identical trajectories across different aircraft are not the acceptance criterion. The client’s own [How to Add a Controller](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Add-a-Controller#port-between-simulator-platforms) covers native simulation platform registration.

## Comparing QUADM and QRBP geometric MRAC

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.8 and 3.11.4. Separate the terms inherited from the control design from the mass, inertia and external loads specific to the target aircraft.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

Compare the existing [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) and [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp) implementations. Record the following differences before drawing conclusions about either vehicle.

| Question | Required design decision |
| --- | --- |
| What is retained? | Identify the translational reference-model/adaptation structure and geometric attitude/rate law being reused. Preserve source equations in the comparison record. |
| Which nominal plant is used? | Replace QUADM-specific mass, inertia, lever arms, and thrust calibration with independently documented QRBP values. Explain whether QRBP aerodynamic compensation is included, deliberately omitted, or modeled differently. |
| Which body representation is controlled? | State the meaning of the desired rotation and angular velocity throughout the claimed envelope. If switching q/b coordinates, specify state transformations and resets and verify continuity of the physical command. |
| What do the adaptive coefficients mean? | Retain or redesign regressors based on the destination uncertainty model. Do not call adaptive coefficients identified mass/inertia or drag constants without the corresponding parameterization and evidence. |
| How is it selected and recognized? | Both builds use `mrac_geometric`. Verify the platform key, aircraft-specific gains, aerodynamic terms, calibration and logger. |
| What demonstrates the port? | Compare source-platform behavior before/after shared-code edits; test the destination against a stated baseline and matched maneuvers. Report aerodynamic/transition conditions included and excluded. |

Use the [geometric MRAC foundation](Geometric-MRAC) for the original law, [classical and robust MRAC](Classical-and-Robust-MRAC) for the QRBP reference/regressor context, and the [controller registration workflow](Adding-a-New-Controller) for file-level steps. Known source findings remain part of the separate review record; a port should state whether each applicable finding is inherited, addressed, or irrelevant with a reason.

## Compare all three geometric implementations

The controller key `mrac_geometric` is shared. The table identifies the platform-specific data before changing gains. Bounds are the configured per-motor thrust limits in newtons. Field counts exclude the logger prefix and trailing empty field.

| Platform and source | Nominal mass (kg) | Mixer | Thrust (N) | Settings and numeric fields |
|---|---:|---|---|---|
| [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp) · [law](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) | 1.28941154 | 4 by 4 | 0.3–18 | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) · [217 fields](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) |
| [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp) · [law](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp) | 1.68817748 with ZED-F9P, 1.66037326 without | 4 by 4 | 0.3–18 | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) · [247 fields](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_logger.cpp) |
| [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp) · [law](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) | 1.54952076 | 8 by 4 | 0.6275–9.9 | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) · [225 fields](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_logger.cpp) |

Start with one known state, command and sampling interval in a common frame. Trace the baseline force and adaptive correction separately. For QRBP record the payload switch, active body representation and [aerodynamic model](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp). Compare the nominal inertia and body-rate terms before looking at torque differences. For X8 inspect all eight commands after allocation and calibration. Matching the first four would leave half of the aircraft unchecked.

Use a second comparison after retuning. Keep a table of changes to each gain matrix, projection metric, filter and sample interval. The first comparison explains the implementation differences. The second measures the tuned system on the destination aircraft.

## Implementation and validation sequence

1. Archive the source controller's revision, equations, gains, and available reproducible baseline. If a baseline cannot be run, state that limitation instead of reporting equivalence.
2. Create a separate destination implementation and register it as described in [Adding a new controller](Adding-a-New-Controller). Refactor shared code only with checks for its existing users.
3. Test frame transforms, allocation signs, parameter dimensions, state packing, initialization, and the output range using destination-specific cases. For hover-capable models, verify the nominal hover force and near-zero commanded moment before introducing uncertainty tests.
4. Run matched destination comparisons with explicit tuning rules and conditions. Include any claimed frame transition, perturbation, saturation, restart, or fallback case. A successful QUADM run is not destination-platform validation.
5. Update the coverage cell only to its demonstrated level: source registration, build, SIL, companion-computer HIL, and physical flight are separate evidence. Link the report, configurations, and revisions; retain untested modes explicitly.

See [Validation and benchmarking](Validation-and-Benchmarking) for the evidence format. If the destination aircraft does not yet exist in the flight stack, also complete [Adding a new aircraft](Adding-a-New-Aircraft). Any external peer adaptation remains a separately identified dependency.

---

[← Previous · Add a controller](Adding-a-New-Controller) · [Next · Add an aircraft →](Adding-a-New-Aircraft)
