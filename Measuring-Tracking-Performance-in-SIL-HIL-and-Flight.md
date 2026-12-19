<a id="measuring-tracking-performance-in-sil-hil-and-flight"></a>

# Measuring tracking performance in MIL, SIL, HIL and flight

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

How closely does an aircraft follow its commanded path? Start with the actual command and measured position for one trial. Compare model-in-the-loop (MIL), software-in-the-loop (SIL), hardware-in-the-loop (HIL) and flight trials once you have matched the inputs for the question at hand. A single run gives an error history. A matched pair lets you examine the effect of changing one condition.

For a timing study, hold the path geometry fixed and change the traversal time. Compare **slow with fast in each environment**, then compare **the same traversal time across environments**. If you have a single traversal time, keep the second comparison and omit the first.

**QUADM example.** The geometric model reference adaptive controller (MRAC) follows the two bean trajectories from the [reference trajectory tutorial](Defining-a-Reference-Trajectory). The 14.4 s and 7.2 s commands trace the same curve. Halving the traversal time doubles the commanded velocity and quadruples the commanded acceleration at corresponding points.

This is an analysis procedure. Use a separate [manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json) for each actual trial. Calculated command values in the [trajectory example](Defining-a-Reference-Trajectory) provide checkpoints for the input, with no implied flight result.

## What each comparison tells you

| Environment | Where the controller runs and where its state comes from | Question to ask |
|---|---|---|
| Model-in-the-loop (MIL) | A native controller and aircraft model run together in the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). | What does the native implementation predict with these settings? Which signals have the same meaning in the flight-stack implementation? |
| Software-in-the-loop (SIL) | The workstation runs the flight-stack controller and the simulated aircraft. The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies the state and reference at each lockstep update. | Where along the path does tracking error grow as the trajectory gets faster? What does each motor command do there? |
| Hardware-in-the-loop (HIL) | The companion computer runs the flight-stack controller. The workstation still supplies the simulated aircraft, state, and reference. | With the same plant, gains, initial conditions, and simulation step, does moving the controller change its outputs? How long does the calculation take on the target processor? |
| Flight test | The companion computer runs the controller on the physical aircraft. It receives the flight control unit’s state estimate and computes motor commands. An external tracking system, when available, supplies another record of the motion. | How closely does the aircraft follow the command? How much of the difference from simulation is visible in the state estimate, actuator demand, or timing? |

For SIL and HIL, compare the controller outputs as well as the paths. Because lockstep waits for a reply before advancing simulated time, a slower calculation on the companion can produce essentially the same path while taking longer in wall-clock time. If equal-duration SIL and HIL paths diverge, compare the commanded trajectories, time steps, and per-motor outputs before interpreting the difference as a processor effect. Flight introduces sensor and estimator dynamics, physical actuator response, and real scheduling deadlines. [Flight-stack architecture](Flight-Stack-Architecture) · [Lockstep state and controller update][lockstep]

## When can two runs be compared?

Both [the native example](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) and [the flight-stack comparison](Comparing-Controllers-in-SIL-and-HIL) pair QUADM NMPC with geometric MRAC. Consider how much would change if you took one controller from each example.

| Setting | Native MIL example | Flight-stack SIL or HIL example |
|---|---|---|
| Mission | `Default` | `SIL_HIL Default` |
| Polynomial trajectory | `bean_trajectory_modified0p8.json` | `bean_trajectory0p2` |
| Physics step | 5 ms | 1 ms |
| Evaluation interval | 0.005 through 27.5 s in a nominal 41.8 s mission | Moving segment of the 7.2 s bean, using the trajectory clock |
| Controller | Native implementation with its own parameters | Selected flight-stack executable and the gains it loads |

These examples support **within-mission comparisons**. A difference between their published procedures also includes the trajectory, the clock and the controller implementation. Resampling the two position logs cannot undo those differences.

### Construct a common test

1. **Choose one question.** To test a port from MIL to SIL, fix the modeled plant and controller design. For SIL to HIL, change the host. For a flight record, identify the actual airframe, estimation path and intervention history.
2. **Adopt one reference.** For example, use the [7.2 s bean](Defining-a-Reference-Trajectory) on both sides if each implementation supports it. Match coefficients, start event, yaw, velocity and acceleration. Check the resulting reference samples at the start, in a turn and at the end. Verify the full sample series before scoring. Equal filenames alone are insufficient.
3. **Check the clock.** Record the physics step, controller update times and any slower solver intervals separately. For a 10 ms comparison, verify 10 ms controller updates in each record. If the builds cannot realize the same schedule, report the timing difference as an experimental factor.
4. **Check one update.** For a port, align the initial model, filters, estimates, state, reference and integration step. Compare [effective gains](Controller-Parameters-and-Gain-Tuning), force and moment where available, motor order, limits and calibrated outputs. Trace the first discrepancy before comparing two trajectories.
5. **Select the evidence.** Keep native logs, controller logs and [request and reply data](SIL-and-HIL-Lockstep-Reference) with [one record per trial](Preserving-a-Flight-Stack-Experiment#one-record-per-trial). In flight distinguish odometry supplied to the controller from an independent position measurement. State any missing channels.
6. **Choose the same interval and metric.** Use each record’s event time, frame and units. Compare only an interval covered by all trials with acceptable timing and completeness. Record the planned tolerance and treatment of gaps before computing the result.

If a common test is impossible, report each trial with its settings and identify what differs. A valid description of one trial can still be useful when a ranking would be misleading.

## Build a matched set of runs

1. **Identify the controller and command.** Record the [ACSL](https://lafflitto.com/) Flight Stack commit, the aircraft and controller keys (`quadm / mrac_geometric` in the example), the archived gain file, and the exact trajectory JSON. For a locally modified law, archive the patch and effective settings. The same controller key is used in both trials. For SIL and HIL, also retain the simulation revision and active mission. Give each run a label that identifies the environment, traversal time, and trial, such as `HIL-slow-01`. [Choosing a controller](Choosing-a-Controller)
2. **Record the update rates.** In lockstep, the controller uses the step supplied by the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). In flight, the companion schedules the controller using the configured `controller_rate` period in milliseconds. Record both settings and inspect the intervals between logged updates. If the periods differ, a HIL-to-flight comparison also includes a change in discretization. [Lockstep update][lockstep] · [Onboard controller timer][timer]
3. **Keep the records that explain the comparison.** For each run, retain the selected controller’s `controller_log.log` and its archived parameters. For SIL and HIL, retain the client’s completion message and, when enabled, `network.log`. For flight, retain the corresponding PX4 ULog or external pose record when available. Record the state-estimation source, takeoff frame, aircraft configuration, and any intervention or mode transition affecting the maneuver. Treat repeated flights as separate trials. A useful run summary lists the traversal time, state source, 3D RMS and peak error, peak-error phase, time at a motor limit, and controller timing for each trial. [Controller log and parameter archive][archive] · [Lockstep network log][network] · [PX4 ULog format][ulog]

### Check whether the runs answer the same question

| Check | Minimum evidence | What to do when it differs |
|---|---|---|
| Same implementation | Executable hash, source revision and changes, concrete controller and gains for each target | Explain architecture-specific builds. Confirm the actual selection even when both records have the same width. |
| Same experiment | Trajectory hash or equivalent coefficients and time scaling, actual reference samples, plant, initial conditions, sensor model, payload, motor order and disturbances | Name the changed factors. Do not attribute a mixed comparison to processor placement alone. |
| Same controller timing | Handshake step or onboard period, measured timestamps and any solver update records | The introductory 1 ms example and a 10 ms flight controller differ by a factor of ten. A new time axis cannot undo a different integration step. |
| Complete record | Ordered request and reply pairs, validity flags, timing, finish counts, expected versus observed rows, and missing intervals | Retain every failed attempt. Restrict conclusions to intervals with the required evidence. |

For lockstep, first check [each service exchange](SIL-and-HIL-Lockstep-Reference). Verify the echo, finite motors, accepted reference and increasing timestamps before aligning the outputs. For flight, keep the acquisition, estimator, control and publication clocks separate. A [controller log](Logging-and-Data-Reference) can describe what the law requested even when the wrapper sent zeros. Use [the simulation log reference](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulation-Logs-Reference) and [result archive](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) for the simulated plant.

## Put the records on a common time and coordinate system

Let $`t_m=t_c-t_0`$ be maneuver time. In SIL and HIL use the recorded simulation time $`t_c`$ and the client’s actual maneuver origin $`t_0`$ (zero in the introductory example). In flight use controller time and the configured `FlightMainParams.start_time`. Verify the origin from the user position and velocity. The first flight row can occur after the threshold. Shifting it to zero can hide one update of delay.

Compare the maneuver over $`0\le t_m<T`$. Exclude hover and landing from this score. The normalized phase $`u=t_m/T`$ aligns corresponding turns. Retain seconds for lag and processor cost. For the [matched bean inputs](Defining-a-Reference-Trajectory), the same waypoint occurs at 3.2 s in the fast case and 6.4 s in the slow one. Aligning measured peaks would suppress the lag being studied.

**Register position and heading together.** In the external-vision path the [odometry reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp) subtracts the initial position and rotates inertial coordinates by the negative initial heading. For initial position $`p_{0,N}`$ and heading $`\psi_0`$ in the original NED frame $N$, use $`p_I=R_{I\leftarrow N}(p_N-p_{0,N})`$ with $`R_{I\leftarrow N}=R_z(-\psi_0)`$ to obtain working coordinates in $I$. The path without external vision retains heading. For lockstep verify the supplied axes. Avoid applying the transform a second time to controller data.

**Correct for marker placement.** Let $P$ be the point tracked by the controller, $M$ the marker, and $E$ the external tracking frame. Measure the displacement $`r_{P\to M}^{B}`$ from $P$ to $M$ in body coordinates. Recover the position of $P$ in the external frame before registering it with the controller record.

```math
p_P^E=p_M^E-R_{E\leftarrow B}\,r_{P\to M}^{B}.
```

The arrow in $`r_{P\to M}^{B}`$ gives the direction of the displacement between points. The arrow in $`R_{E\leftarrow B}`$ tells you how to express that displacement in $E$ so that both terms use the same axes. Check the units, axis directions and attitude convention. Keep the rigid transform and uncertainty in the run record. Align clocks using independent events or shared timestamps, document offset and drift, and break the record at resets, mode changes and missing intervals. [Frames and clocks](Coordinate-Frames-Units-and-Timing) · [PX4 odometry](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleOdometry.msg)

## Measure tracking error, motor demand, and computation separately

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 2, §§2.6.4–2.6.5 and 2.8.4–2.8.5. A peak over a recorded interval is a statistic of one trial. A statement of ultimate boundedness also specifies the allowed initial conditions and how the transient is treated.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

For your [controller record](Logging-and-Data-Reference), locate the user command, position supplied to the law, clock, per-motor request and execution timer. For each thrust field, check whether the logger captured it before or after clipping. For example, X8 geometric MRAC has eight normalized channels in fields 102–109. The QRBP rate-feedback controller logs requested thrust before limiting. Use the [actuator reference](Actuator-Command-and-PX4-Interface-Reference) to determine which limits you can assess.

**QUADM example.** The following names and signal locations apply to ordinary geometric MRAC.

| Quantity | How to measure it | How to interpret it |
|---|---|---|
| **Trajectory tracking** | Subtract `User Position x/y/z [m]` from `Position x/y/z [m]` component by component. Report 3D RMS error, peak 3D error, and the phase of that peak. Keep the signed vertical error as well. | In SIL and HIL, `Position` is the state supplied by the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). In flight it is the position estimate supplied to the controller. The geometric MRAC log’s `Reference Position` and `Error in x` concern its internal reference model. |
| **Motor demand** | Plot `Normalized Thrust 1 [-]` through `Normalized Thrust 4 [-]` separately. Use `Thrust Motor 1 [N]` through `Thrust Motor 4 [N]` to find intervals at the configured `MIN_THRUST` or `MAX_THRUST`. Report the affected motor and duration at the limit. | The newton-valued channels are the controller’s allocated thrusts **after clipping**. They show when a command reaches a bound. Establishing delivered thrust or motor response requires a separate measurement. |
| **Computation and timing** | Report the median, 95th percentile, and maximum of `Algorithm Execution Time [us]`, alongside the distribution of intervals between controller updates. For SIL/HIL, report `rtt_us` from the client’s `network.log` separately. | The algorithm timer covers the timed portion of controller execution and stops before logging. The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) measures the round trip at the workstation. To evaluate a flight deadline, use acquisition and output timestamps that span the delay being assessed. |

[Geometric MRAC log fields and values][logger] · [QUADM thrust bounds][limits] · [Start of the algorithm timer][timing-start] · [Allocation, timing, and logging order][timing-end] · [Round-trip measurement][rtt]

For position error $`e(t)=p(t)-r_d(t)`$, use timestamps when computing RMS, especially for flight records with uneven sampling. For consecutive valid samples on a common comparison interval, a trapezoidal estimate is

```math
E_{\mathrm{RMS}} =
\sqrt{\frac{1}{t_N-t_1}
\sum_{k=1}^{N-1}\frac{t_{k+1}-t_k}{2}
\left(\lVert e(t_k)\rVert^2+\lVert e(t_{k+1})\rVert^2\right)}.
```

Report $`E_{\mathrm{peak}}=\max_k\lVert e(t_k)\rVert`$ in meters. If a flight ends early or a record has a substantial gap, identify the covered interval and compare the other runs over that same interval. For a motor at a limit, sum elapsed time across the affected samples. Raw sample counts depend on the logging rate.

### Report coverage and loss of effectiveness

Use only valid adjacent pairs in the integral. If there are gaps, accumulate the trapezoid numerator on each contiguous interval and divide by the **sum of covered durations**. Report that duration, the intended window, omitted intervals and the common coverage of both runs. A single sample has no duration. For motor dwell, state the tolerance and the interval convention, for example holding the left sample until the next valid one. Report lower and upper limits separately.

For QUADM geometric MRAC, compare force fields 94–97 with normalized fields 98–101, then compare the latter with the recorded post-scaling response or motor topic. When a loss starts at a specified time, inspect the preceding pair and the first affected pair. Use time since maneuver start in the flight wrapper and the request time in lockstep. Preserve the [motor channel map](Actuator-Command-and-PX4-Interface-Reference) and any additional client-side scaling.

For a predictive comparison report the requested solve interval, the prediction step, actual solve timestamps and held ticks separately. In the hybrid record, fields 73 and 78 identify outer and inner solves. At a 10 ms controller period an inner loop requested faster than the callback can execute at most once per callback in this implementation. A small algorithm duration alone cannot establish the acquisition-to-command deadline.

### A numerical check on the scoring rule

Suppose two equally spaced samples have position errors $`(0.03,0.04,0)`$ m and $`(0,0,0.12)`$ m. The Euclidean distances are 0.05 and 0.12 m. The three-dimensional RMS distance is $`\sqrt{(0.05^2+0.12^2)/2}=0.0919`$ m and the peak is 0.12 m. Averaging the distances gives 0.085 m, a different statistic.

With irregular samples, a uniform average gives more weight to densely sampled portions of a run. For a time-weighted result, integrate the squared distance over the agreed interval, divide by the duration and take the square root. Record the integration method and handle gaps explicitly. Do not interpolate across a reset or a missing maneuver segment.

## Interpret the flight test

When an external position measurement is available, let $`p_{\mathrm{est}}`$ denote the position the controller received, $`p_{\mathrm{ext}}`$ the registered external measurement, and $`r_d`$ the commanded trajectory. Compare three signed traces at matched times.

| Trace | Question it answers |
|---|---|
| $`p_{\mathrm{est}}-r_d`$ | What tracking error did the onboard estimate show? |
| $`p_{\mathrm{ext}}-r_d`$ | What tracking error did the external measurement show? |
| $`p_{\mathrm{est}}-p_{\mathrm{ext}}`$ | How far apart were the two position records? |

If both position records show lag in the same turn, inspect motor demand and timing over that interval. If the discrepancy appears mainly between the two position records, examine frame registration, clock alignment, and estimator latency before attributing it to the control law. Document whether the external sensor also aided the onboard estimate. A second record from the same sensing chain provides a consistency check with shared errors. If only onboard odometry is available, label the result **estimated-position tracking error**.

Present the comparison in three views. Overlay the **commanded and achieved horizontal paths**, with a companion height trace so vertical error remains visible. Plot **3D tracking error against maneuver phase** for equal-duration SIL, HIL, and flight runs. Finally, choose the same turn in every run and plot **all active motor commands** over that interval. For repeated flights, compute the metrics per trial first, then report the number of trials and their spread. This preserves the distinction between a reproducible loss of tracking in one turn and a single excursion on one flight.

## Record one result per trial

| Result to report | Include |
|---|---|
| Trial and conditions | Run ID, environment, path duration, controller, gains, period, timing origin and comparison partner |
| Data quality | Frame and point, valid duration, missing pairs, state age, clock uncertainty and rejected intervals |
| Tracking | 3D time-weighted RMS and peak in m, peak time and phase, signed vertical residual, and reference used |
| Delivery and timing | Per-motor bound durations, computed versus transmitted commands, solve intervals and end-to-end deadline misses |
| Interpretation | Observed differences, changed factors, failed or incomplete trials and what remains unmeasured |

When a tracking system also feeds the estimator, identify the dependence before treating it as a validation reference. If a record is missing, report which comparison is unavailable. Use the [validation report](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Validation-Report.md) to distinguish completed checks from unrun cases.

## Implementation references

- [Logs and data](Logging-and-Data-Reference).
- [Frames and timing](Coordinate-Frames-Units-and-Timing).
- [Actuator output](Actuator-Command-and-PX4-Interface-Reference).

[lockstep]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L251-L289
[archive]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp
[timer]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp
[network]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-lockstep/sim-lockstep.cpp#L98-L109
[logger]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp
[limits]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L68-L78
[timing-start]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp
[timing-end]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L705-L756
[rtt]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-lockstep/sim-lockstep.cpp#L266-L289
[ulog]: https://docs.px4.io/main/en/dev_log/ulog_file_format.html

---

[← Previous · Preserve the experiment](Preserving-a-Flight-Stack-Experiment) · [Next · Equipment and setup →](Recommended-Configuration-And-Parts)
