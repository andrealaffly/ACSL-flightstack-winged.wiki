# Logging and data reference

> [Home](Home) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

Suppose QUADM’s controller record shows a normalized motor command of 0.27 and the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) receives 0.135. Both records can be correct. The controller writes its row **before** the wrapper applies the configured loss of motor effectiveness. To find the cause, compare the computed output, the returned or published message and the input used by the plant at the same step.

[Download the record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) or open `downloads/ACSL_Flight_Stack_Record_Tools.zip` in this wiki. The archive includes a searchable field dictionary, an inventory of the trajectory files and three offline Python utilities.

To trace a signal from its equation to the column, start with the [question and signal table](Technical-Reference-Index#from-a-question-to-a-measured-signal). Use [one record per trial](Preserving-a-Flight-Stack-Experiment#one-record-per-trial) when archiving the files.

## 1. Locate and preserve a run

The [bridge](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_bridge/flight_bridge.hpp#L193-L225) creates a local-time directory under the working directory. For a QUADM geometric MRAC run, substitute the recorded date and time into the following path.

```text
src/acsl_flight/flight_log/quadm/YYYY_MM_DD/flight_run_HH_MM_SS/
```

| Relative location | Contents and limitations |
|---|---|
| `MRAC_GEOMETRIC/controller_log.log` | The [logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp#L196-L244) opens the stream and writes a header during initialization. A header can exist before the first control update. |
| `MRAC_GEOMETRIC/params/` | The [copy operations](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp#L246-L288) preserve `flight_main_params.json` and the selected gains. A trajectory filename alone cannot reproduce the input. |
| `mocap_log.log`, `vio_log.log`, `weather_log.log` | Separate records from enabled and active acquisition paths. Each resides directly in the run directory. |
| Separate evidence | Preserve the trajectory itself, simulation configuration, initial state, disturbances, binary hash, source changes, command capture and any independent measurements. |

Substitute the uppercase controller directory selected in the build. The run name has one-second resolution. Two starts in the same second can reuse a path. Give each archived run a unique identifier, check that the final rows are present, and retain interrupted runs with their outcome. A synchronous logging backend by itself does not show that the last buffered data reached disk.

## 2. Decode a row

A [typical Boost prefix](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp#L224-L232) contains host timestamp, thread ID, tag, process ID and line ID in brackets. The first comma separates the prefix from the payload. A final comma and whitespace produce one empty trailing cell when split. Exclude the prefix and that single terminal cell. Preserve all internal fields and their order. Treat an empty interior cell as a defect.

Controller field **1** is `Controller Time [s]`. Field **2** is `Algorithm Execution Time [us]`. For [QUADM geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L307-L319) the timer starts during `update`. The [end of the timed interval](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L723-L755) follows the integration call and precedes the logging call. Neither the host timestamp nor the algorithm duration measures state age, the complete callback, network latency or a motor’s physical response.

Use `fields.csv` to map `platform`, `record` and `field_1_based` to the literal trimmed header, C++ value expression and source links. It contains 2,502 controller fields and 44 auxiliary fields. The widths below were checked by executing the extracted C++ formatting statements with numbered stand-ins and the declared matrix shapes. Check the actual file header for each experiment, especially when using another revision.

## 3. Controller field map

For a worked check of one QUADM record, first [reconstruct the error and force](Outer-Loop-Position-Control#inspect-one-controller-update), then [reconstruct the moment and motor requests](Inner-Loop-Attitude-Control#check-a-controller-record). For a predictive controller, [identify the two motor layouts](Nonlinear-Model-Predictive-Control#two-predictive-architectures).

All ranges are inclusive and **one-based after the prefix**. “Raw” is the requested force in N. “Limited” is the force after bounding in N. “Command” is the calibrated normalized value before wrapper changes. A dash means that stage lacks its own per-motor fields. Each controller link opens the corresponding header writer. The last column links to the row writer.

| Platform | Controller key | Width | Raw | Limited | Command | Matrix fields |
|---|---|---:|---|---|---|---|
| QRBP | [`pid_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA_logger.cpp#L66) | 68 | 61–64 | — | 65–68 | [None](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA_logger.cpp#L242) |
| QRBP | [`mrac_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_logger.cpp#L66) | 258 | 126–129 | — | 130–133 | [142–258](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_logger.cpp#L323) |
| QRBP | [`mrac_observer`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp#L68) | 542 | 126–129 | — | 130–133 | [142–258, 351–542](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp#L442) |
| QRBP | [`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_logger.cpp#L55) | 247 | — | 94–97 | 98–101 | [131–247](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_logger.cpp#L305) |
| QUADM | [`pid`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD_logger.cpp#L65) | 65 | 55–58 | — | 59–62 | [None](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD_logger.cpp#L239) |
| QUADM | [`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp#L67) | 217 | — | 94–97 | 98–101 | [110–217](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp#L295) |
| QUADM | [`mrac_geometric_2l`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_logger.cpp#L67) | 251 | — | 94–97 | 98–101 | [126–251](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_logger.cpp#L313) |
| QUADM | [`mrac_geometric_na_ebci`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_logger.cpp#L67) | 217 | — | 94–97 | 98–101 | [110–217](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_logger.cpp#L295) |
| QUADM | [`backstepping_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_logger.cpp#L68) | 205 | 85–88 | 89–92 | 93–96 | [107–205](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_logger.cpp#L299) |
| QUADM | [`nmpc`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_logger.cpp#L70) | 77 | 48–51 | 52–55 | 56–59 | [60–77](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_logger.cpp#L239) |
| QUADM | [`nmpc_hybrid`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_logger.cpp#L72) | 130 | 98–101 | 102–105 | 106–109 | [110–127](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_logger.cpp#L294) |
| X8 | [`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_logger.cpp#L56) | 225 | — | 94–101 | 102–109 | [118–225](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_logger.cpp#L292) |

**Verify controller identity separately.** QUADM `mrac_geometric` and `mrac_geometric_na_ebci` have identical 217-field headers. Resolve the implementation from the binary, [selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) and actual gain file. Other platforms also share controller names. A width or directory alone cannot establish a law.

The [matrix helpers](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flight_log/flight_log.hpp#L124-L141) label zero-based row and column indices. Read one column from top to bottom before advancing to the next. For QUADM geometric MRAC, entries 110, 111 and 112 are the first column of $`R_{I\leftarrow B_d}`$, the desired body axes expressed in the working inertial frame. Entry 113 begins column two. Matrix labels take the form `R_d index-(0|0) [-]`. Use the row and column fields in the dictionary to reconstruct a matrix. The observer and hybrid records have scalars **after** matrix entries.

### Read the right force and moment

The heading `Thrust Motor 1 [N]` refers to requested force for [QRBP PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA_logger.cpp#L242), [QRBP MRAC with rate feedback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_logger.cpp#L323), [QRBP with observers](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp#L442) and [QUADM PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD_logger.cpp#L239). The same words refer to bounded force in [QUADM geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp#L295). Compare the field expression with [allocation and normalization](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L707-L719). A value at the force limit cannot tell you how far the original demand exceeded it.

Seven writers print `Control input 2` through `Control input 4` with `[N]`. Those three values are **body moments in N·m**. Keep the raw strings for parsing and correct the physical units in the analysis. `Control input 1` is collective thrust in N. The [unit cross-check](Controller-Implementation-Reference#11-reading-a-record-without-losing-the-units) identifies the seven implementations.

## 4. Work one tracking example

For [QUADM geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) the controller distinguishes the position it receives, $p$, the adaptive reference-model position, $`p_m`$, and the user’s commanded position, $r$.

| Fields | Interpretation | Use |
|---|---|---|
| 3–8 | Position and velocity presented to the controller | Establish the measured or simulated state and its frame. |
| 9–17 | Reference-model position, velocity and acceleration | Examine the model’s response to the maneuver. |
| 18–26 | User position, velocity and acceleration | Check the commanded curve and its timing. |
| 27–32, 36–38 | Model-tracking errors and model-to-user position error | Check the [two differences](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L375-L386) separately. |
| 90–93 | Collective thrust and three moments | Check the commanded wrench and the unit correction above. |
| 94–101 | Four bounded motor forces followed by four normalized commands | Compare with the [wrapper output](Actuator-Command-and-PX4-Interface-Reference) at the same time. |
| 102–109 | Translational and rotational dead-zone values followed by six projection indicators | Relate changes in the adaptation law to the effective parameters and errors. |
| 110–217 | Rotation and adaptive matrices | Reassemble using the recorded indices. |

For one row the signed position residual satisfies

```math
p-r=(p-p_m)+(p_m-r).
```

Check fields 3–5 minus 18–20 against the sum of 27–29 and 36–38, allowing for text precision. For example, if the north positions are 2.46, 2.49 and 2.50 m, respectively, the tracking error is $`-0.04`$ m. The model-tracking part alone gives $`-0.03`$ m. This arithmetic example illustrates why two plausible tracking plots can differ.

## 5. Read controller-specific diagnostics

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 3, 7 and 9, §§3.3, 7.4 and 9.4. Identify the state used in each logged error. A command, a model state and a state after a reset can have the same units and different meanings.
>
> **Lecture slides (PDF)** · [Ch. 3](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [Ch. 7](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf) · [Ch. 9](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf)  
> **MATLAB examples** · [Ch. 3](https://adaptiveexamples.com/#ch03) · [Ch. 7](https://adaptiveexamples.com/#ch07) · [Ch. 9](https://adaptiveexamples.com/#ch09)

| Implementation | Where to look | What to check |
|---|---|---|
| [QRBP observers and differentiators](Model-Reference-Adaptive-Observers-and-Differentiators) | Controller fields 1–258, observer and differentiator scalars 259–350, then 20 more matrices in 351–542 | Match four observer variants and four differentiator variants to their own inputs. Logging an estimate does not show that it closed the feedback loop. |
| [Two-layer MRAC](Two-Layer-MRAC) | Additional states and indicators in 110–125 and the final gain block in 234–251 | Compare the auxiliary error, initial condition and actual adaptation signal. |
| [Backstepping](Geometric-Adaptive-Backstepping) | 97–101 for adaptation, 102–106 for constraint and scaling | When enabled, compare field 104 to 103 minus 102. With the [constraint disabled](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L620-L652) the code assigns zero to the margin. Check the switch before inferring a boundary crossing. |
| [Standalone NMPC](Nonlinear-Model-Predictive-Control) | 37–39 for the disturbance estimate, 40–43 for costs, iteration count and line-search step | Compare initial and final costs within a solve. Record termination information separately where needed. |
| [Hybrid NMPC](NMPC-with-Hybrid-MRAC) | 73 and 78 for outer and inner solves, 83–85 for resets, 88–93 for projection and 128–130 for filtered force | Difference timestamps only on rows flagged for that solve. Held rows can repeat prior costs. The two matrix blocks contain rotation matrices. |
| [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_logger.cpp) | 94–101 for eight bounded forces, 102–109 for eight normalized values | Keep all eight logical channels and verify the physical mapping. |

Projection flags, dead zones, hybrid resets, command limits and barrier margins describe different events. A projection flag alone cannot establish a numerical bound. Pair it with the relevant gain, matrix and configured set.

For both QUADM NMPC variants, field 18 records user yaw. Use [the low-speed bean example](Trajectory-and-Reference-Generation#6-check-heading-when-the-maneuver-starts) to distinguish a changed heading target from a measured attitude change. Compare simulation and flight only after identifying the active reference path.

## 6. Interpret auxiliary files

These records use `Controller time [s]` with a lowercase “t”. The acquisition callbacks read the shared control clock. Two packets may have equal values. Keep source timestamps and clock registration separately when measuring latency.

| File and writer | Fields after the prefix | Interpretation |
|---|---|---|
| [`mocap_log.log`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/mocap/mocap.cpp#L143-L166) | 1 time, 2–4 position, 5–8 scalar-first quaternion, 9–11 velocity, 12–14 angular velocity | The [receiver](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/mocap/mocap.cpp#L311-L380) records the received rates but the outbound vision message sets angular velocity to zero. |
| [`vio_log.log`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vio/vio.cpp#L153-L183) | 1 time, 2–10 position, velocity and acceleration, 11–14 quaternion, 15–20 angular velocity and acceleration, 21–22 tracker and mapper confidence | Check the [camera transformations](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vio/vio.cpp#L430-L556) and confidence before registering with the flight estimate. |
| [`weather_log.log`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/WeatherAPP/weatherapp.cpp#L135-L153) | 1 time, 2 pressure, 3 temperature, 4 speed, 5 gust, 6 vane, 7–8 wind components | The [receiver](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/WeatherAPP/weatherapp.cpp#L278-L298) reads the values from a packet. Confirm source units and wind convention before interpreting the labels. |

A sensor record, the vision message offered to the flight controller and the returned odometry can describe different processing stages. See [sensors and state estimation](Sensor-and-State-Estimation-Reference).

## 7. Check an archive

Run these commands in the extracted tools directory with paths to the actual files. Use the period option only when the declared spacing and tolerance apply. The example tests a regular 10 ms record with a 0.1 ms tolerance.

```bash
python3 check_record.py --platform quadm --record mrac_geometric controller_log.log
python3 check_record.py --platform quadm --record mrac_geometric --period 0.010 --tolerance 0.0001 controller_log.log
python3 check_record.py --platform aux --record mocap mocap_log.log
```

Record missing samples, timing gaps, failed rows and the usable interval. An identical header can survive a changed controller build. A complete-looking file can still lack its last rows. Validate the [service exchange](SIL-and-HIL-Lockstep-Reference), [simulation results](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) and the [run manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json) separately before making a [performance comparison](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight).

---

[← Previous · SIL and HIL lockstep](SIL-and-HIL-Lockstep-Reference) · [Next · Publications →](Publications)
