# How to use this wiki

> [Home](Home) · [Technical reference](Technical-Reference-Index)

Start with the question you need to answer. To run a controller for the first time, use [the first SIL tutorial](Running-in-SIL-for-the-First-Time). To interpret a file, [identify the build](#which-controller-wrote-this-log) before choosing a tutorial. To study an equation, start with [the fundamentals](Fundamentals-of-Feedback-Control-and-Observation), find the [book section](Reading-Material) and find its [C++ implementation](Technical-Reference-Index#controller-and-log-index).

The [flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) covers QRBP, QUADM and X8. The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) wiki follows the same progression from experiments to architecture, control theory and technical reference. Each project has its own build, configuration and version history.

For the research motivation, follow [a turn that misses its target](Why-a-Research-Flight-Stack#follow-one-turn). For an earlier implementation, consult the [dated milestones](Milestones-of-the-Flight-Stack) before using the current selection table.

## Choose the level of detail

| Kind of page | Use it when | Starting page |
| --- | --- | --- |
| Overview | You want to understand the components and the role of the research controller. | [Flight Stack Architecture](Flight-Stack-Architecture) |
| Tutorial | You want to perform an experiment, change a control law, or interpret a result. | [First SIL run](Running-in-SIL-for-the-First-Time) |
| Setup guide | You need the workstation, companion, or aircraft interfaces for your chosen experiment. | [Equipment and configurations](Recommended-Configuration-And-Parts) |
| Technical reference | You need exact files, configuration fields, equations, interfaces, or record formats. | [Technical Reference Index](Technical-Reference-Index) |
| Contribution workflow | You want to add a controller or aircraft, prepare evidence, or submit a correction. | [Contributing](Contributing) |

Tutorials end with links to the relevant implementation references. Technical references link back to related tutorials. The [aircraft × controller table](Aircraft-and-Controller-Coverage) identifies the registered implementations. [Translational and rotational control](Translational-and-Rotational-Control) explains how each controller family turns a trajectory into motor commands. The [execution-flow reference](Flight-Stack-Architecture-and-Execution-Flow) follows the source through startup and an execution step.

### Follow a controller through a turn

For the shortest route, follow [a 20 cm position error](Outer-Loop-Position-Control#one-position-error-two-controllers) to [the desired angular motion](Command-Filters-and-Reference-Derivatives) and [a pitch moment at four motors](Inner-Loop-Attitude-Control#follow-a-pitch-moment-to-four-motors). The [architecture table](Flight-Stack-Architecture#loops-by-aircraft) identifies the branch to take for a different controller. Use [execution flow](Flight-Stack-Architecture-and-Execution-Flow) when the question concerns a timer, a service or a call to PX4.

### From a logged signal to an equation

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.3 and 3.8. For an adaptive law, first separate the nominal command, reference-model state and adaptive correction. Use the [chapter guide](Reading-Material#b1-robust-adaptive-systems) to locate the corresponding result for other methods.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [pendulum regulation](https://adaptiveexamples.com/#ch03/pendulum)

Identify the platform and [controller class](Controller-Implementation-Reference) in the run. For a translational transient, compare [ordinary MRAC](Geometric-MRAC) with [the two-layer residual](Two-Layer-MRAC). For an active constraint, distinguish [an error-bounding force or torque](Adaptive-Control-with-Error-Bounding-Control-Inputs) from [a backstepping rate constraint](Geometric-Adaptive-Backstepping). For QRBP rate traces, locate the [four differentiator outputs](Model-Reference-Adaptive-Observers-and-Differentiators) and the measured rate separately.

### Which controller wrote this log?

Suppose someone sends you a QUADM controller log with **217 numeric fields per row**. Both [ordinary geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) and [the error-bounding variant](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_logger.cpp) write the same header. A valid row leaves the controller identity unresolved.

1. Recover the [saved build and local changes](Preserving-a-Flight-Stack-Experiment). Match the executable to its selector and the gain file it loaded. Look for an optional lab patch, which can reuse the ordinary mission key.
2. Use the [field dictionary](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) and [log reference](Logging-and-Data-Reference#2-decode-a-row). Count payload fields from 1 after the logger prefix. In these two records, fields 98–101 are the four normalized commands. X8 geometric MRAC uses fields 102–109 of a 225-field row.
3. If the question is what the simulated aircraft received, compare the recorded command with the [Step response](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L280-L305) and [simulation record](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulation-Logs-Reference). A loss-of-effectiveness setting can change the reply after the controller has logged its output.

If the build cannot be recovered, report the measured quantities that both layouts share. Leave the method comparison open.

## How to adapt an experiment

The tutorials use QUADM as a running example so you can follow the same aircraft from a workstation run to a result. Start with the experiment you want to perform. Check its prerequisites against the [aircraft and controller table](Aircraft-and-Controller-Coverage) and, for a simulated run, the external controller options in the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). A general procedure can still have an example that requires a particular implementation.

| Experiment | What your setup needs | QUADM example |
|---|---|---|
| [First SIL run](Running-in-SIL-for-the-First-Time) and [first HIL run](Running-in-HIL-for-the-First-Time) | A matching aircraft and controller in both builds, compatible services, frames and motor order | Geometric MRAC on the workstation, then the same law on the companion |
| [Identify the parameter](Controller-Parameters-and-Gain-Tuning) and [change one gain](Your-First-Control-Experiment) | A parameter you can isolate and a maneuver that exercises it | Increase the x proportional gain by 10% |
| [Measure tracking](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) | Command and position in a common frame, with timestamps and a known interval | Compare two traversal times on the bean path |
| [Compare controllers](Comparing-Controllers-in-SIL-and-HIL) | Two laws for the same aircraft and a common output measure | Geometric MRAC and standalone NMPC |
| [Test resets](Testing-Hybrid-Reference-Model-Resets) | A switchable reset and enough evidence to locate each event | The `nmpc_hybrid` reset is currently registered only on QUADM. |
| [Reduce motor effectiveness](Testing-Robustness-to-Partial-Loss-of-Motor-Effectiveness) | One active channel and synchronized commands before and after scaling | Retain 85% of motor 1’s command after 7.2 s |
| [Vary assumed mass](Testing-with-an-Incorrect-Mass-Estimate) | A controller mass independent of the simulated plant | The optional QUADM patches also let you turn translational adaptation off and on. |

Use the [record tools](Logging-and-Data-Reference) with the matching platform and controller. The patches and scoring scripts in the [QUADM lab](Registering-and-Testing-a-Controller-Copy) target the worked examples. For another aircraft, verify the implementation, fields, active outputs and scoring windows before analyzing the results.

## A first experiment

**Check which clock drives the controller.** The board timer and the step in the example simulation have different settings.

| Setting | Checked-in build | QUADM example in the SIL and HIL tutorials |
|---|---|---|
| [Platform and control law](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp#L69-L73) | `__QUADM__` and `__NMPC__` | `__QUADM__` and `__MRAC_GEOMETRIC__` |
| [`SIMULATION_LOCKSTEP`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp#L79) | `0` | `1` |
| State and clock | PX4 odometry, [10 ms timer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L49-L54) with [supplied settings](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json#L11) | Simulated state and time per [Step](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv), 1 ms for the example [mission](Running-in-SIL-for-the-First-Time#3-load-the-nominal-mission) |
| Evidence to retain | Actual callback times, state timestamps and PX4 records | Handshake interval, ordered requests and replies, simulation and controller logs |

Rebuild after changing the controller and mode for the exercise. Check which executable the launcher resolves. If you want to compare a 100 Hz controller with a simulation, verify a 10 ms update interval in each record.

### Follow one experiment from setup to results

| Step | What to do | What to keep |
|---|---|---|
| 1 | [Select an aircraft](Aircraft-and-Controller-Coverage) and [choose a controller](Choosing-a-Controller). Check the client registry too. | Pair of keys, active build and [configuration](Configuration-Reference) |
| 2 | [Define the trajectory](Defining-a-Reference-Trajectory). Establish which side supplies it. | Exact file, timing, reference samples and frame |
| 3 | [Run in SIL](Running-in-SIL-for-the-First-Time). Check the nominal run before changing anything. | Accepted handshake, completed step count and baseline folder |
| 4 | [Prepare the companion](ODroid-Setup) and [repeat in HIL](Running-in-HIL-for-the-First-Time) when measuring the target processor. | Same inputs, companion build and elapsed times |
| 5 | [Identify the gain](Controller-Parameters-and-Gain-Tuning), predict what it changes and [run an A/B test](Your-First-Control-Experiment). | Archived parameters and one documented difference |
| 6 | [Compare controllers](Comparing-Controllers-in-SIL-and-HIL) or test a [reset](Testing-Hybrid-Reference-Model-Resets), [mass error](Testing-with-an-Incorrect-Mass-Estimate) or [motor loss](Testing-Robustness-to-Partial-Loss-of-Motor-Effectiveness) separately. | A nominal trial paired with each change |
| 7 | [Preserve each trial](Preserving-a-Flight-Stack-Experiment#one-record-per-trial) as it finishes. [Check comparability](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#when-can-two-runs-be-compared) before scoring. | Results, units, rejected cases and the analysis used |

A workstation alone is enough to study the gain change in SIL. Add the companion runs to study processor effects. A native MIL record has its [own collection procedure](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results).

The HIL tutorials use the physical companion and a simulated aircraft. For the physical flight-control-unit and sensor route, follow [Pixhawk setup](Pixhawk-Setup) and the corresponding [state](Sensor-and-State-Estimation-Reference) and [actuator](Actuator-Command-and-PX4-Interface-Reference) references.

## Developing a controller

Compare [controllers for your aircraft](Choosing-a-Controller), then use the [repository map](Repository-Folder-Map) to find the header, code, logger and gains together. Use [the selector](Configuration-Reference#2-platform-controller-and-mode-selection) to confirm what will be compiled.

Choose an exercise that fits your implementation.

- **Unmodified implementation.** Use the [gain experiment](Your-First-Control-Experiment) or [compare geometric MRAC and NMPC](Comparing-Controllers-in-SIL-and-HIL). Neither requires the lab patches.
- **Modify an existing law.** [Implement a fixed outer loop](Implementing-and-Testing-a-Fixed-Outer-Loop) if the controller has a separable adaptive force. The example edits QUADM geometric MRAC in a disposable checkout.
- **Separate controller class.** Start from a clean copy of the revision named in the [QUADM lab kit](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip). Apply patch 01 for the [selectable copy](Registering-and-Testing-a-Controller-Copy). Establish agreement before applying patch 02 for the [mass experiment](Testing-with-an-Incorrect-Mass-Estimate). These are lockstep exercises. A prescribed host replay checks the implementation for a fixed input history. Closed-loop tracking also depends on how the simulated plant responds.

[Preserve the runs](Preserving-a-Flight-Stack-Experiment) with each build, reference, gains and analysis settings.

## Preparing a contribution

Use [Adding a new controller](Adding-a-New-Controller) for general registration and interface requirements, [Porting from native simulation](Porting-a-Controller-from-the-Chrono-Simulator) for a transfer from native simulation, [Porting to another aircraft](Porting-a-Controller-to-Another-Aircraft) for an aircraft change, and [Adding a new aircraft](Adding-a-New-Aircraft) for plant and actuator integration. Prepare evidence with [Validation and benchmarking](Validation-and-Benchmarking), then follow the [review checklist](Contribution-Review-Checklist).

## Reading evidence and conventions

Current flight-stack references follow [`main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main). Save the full revision and local changes for each run. Use the [SIL and HIL guide](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) for simulation setup, [the service reference](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) for the wire format and [the results guide](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) for the workstation output. Record the simulation revision separately.

For a recorded run, identify the [trajectory source](Trajectory-and-Reference-Generation) and [flight-stack record layout](Logging-and-Data-Reference). Use the [lockstep reference](SIL-and-HIL-Lockstep-Reference) for the simulation connection and the [PX4 interface](Actuator-Command-and-PX4-Interface-Reference) for the onboard path. The [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) include header and exchange checks. Match them to the revision used in the experiment.

Inline code denotes literal names, paths, commands, and configuration keys. Some literal identifiers and startup messages retain “winged” or “Winged”. Use them as printed. Reader-facing prose uses **[ACSL](https://lafflitto.com/) Flight Stack**.

Notes and tips provide context. Important, warning and caution callouts identify prerequisites or consequences within the setup procedure. Consult [Troubleshooting](Troubleshooting) at the point where an expected observation fails, and use the [reference index](Technical-Reference-Index) to trace the producing component.

For AI-assisted documentation work, start with the [AI reader and handover](AI-Reader-and-Handover).

---

[← Previous · Home](Home) · [Next · Why a research flight stack? →](Why-a-Research-Flight-Stack)
