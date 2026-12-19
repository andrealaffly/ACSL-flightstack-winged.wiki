# Comparing controllers in SIL and HIL

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

Which controller follows the same path more closely, and what motor demand and computation time accompany that result? Compare two complete controllers on one aircraft. Use the same maneuver, plant and time step for both. Start on a workstation in software-in-the-loop (SIL), then repeat both runs on the companion computer in hardware-in-the-loop (HIL).

To isolate one setting within a law, use the [gain experiment](Your-First-Control-Experiment) first. To compare native MIL with either flight-stack run, [match the example missions](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#when-can-two-runs-be-compared) before using the scores. The two defaults differ in both the trajectory and the physics step.

## Choose a pair and a question

Check [which controllers exist for the aircraft](Choosing-a-Controller) and which external keys the simulation client accepts. If the two laws belong to different airframes, a difference in tracking also reflects the plant. Use one airframe with both implementations for this comparison.

| Comparison | Keep fixed | Measure |
|---|---|---|
| A against B on the workstation | Aircraft, mission, time step, initial state and host | Error relative to the user command, per-motor demand and computation time |
| A against B on the companion | The same inputs on the target processor | Whether the same tradeoffs appear in HIL |
| SIL against HIL for each law | Implementation, gains, reference and plant | Changes in output and execution time when the host changes |

**QUADM example.** Take geometric model reference adaptive control (MRAC) as A and standalone nonlinear model predictive control (NMPC) as B. The [current registrations](Aircraft-and-Controller-Coverage) provide this pair on QUADM. An alternative comparison on QRBP could use `pid_omega` and `mrac_omega` if both are available in the client. X8 has one registered controller, so a comparison of two stock X8 laws is unavailable.

In the QUADM example, geometric MRAC uses an outer translational loop and an inner attitude loop. Each adds an adaptive correction to its baseline control. Standalone NMPC predicts translation and rotation together, optimizes four bounded rotor thrusts, and applies the first four thrusts in its plan. Its supplied prediction grid has 30 intervals of 0.03 s. The optimizer runs on each [ACSL](https://lafflitto.com/) Flight Stack controller call. In this mission the simulated aircraft advances by 0.001 s per call. The experiment compares **two complete controllers with their supplied tuning**. A difference in tracking cannot by itself isolate the effect of adaptation or prediction. [Controller choices](Choosing-a-Controller) · [Geometric MRAC control step][mrac] · [NMPC control step][nmpc]

For the model, objective and motor constraints behind this experiment, read the [standalone NMPC foundation](Nonlinear-Model-Predictive-Control) alongside [geometric MRAC](Geometric-MRAC). The separate [NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC) architecture is used by the reset experiment.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 3 and 4, §§3.8 and 4.3–4.6. Identify the baseline and adaptive correction in geometric MRAC. Use the [constrained MPC paper](Publications#m2-constrained-model-predictive-control) for the distinct question of how a horizon and constraints shape an optimized command.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)  
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04)

## 1. Choose a matched mission

Choose a [reference](Defining-a-Reference-Trajectory) both controllers can follow. Record the parts of the command each consumes, including derivatives and any future samples. Use each law’s documented gains unchanged across hosts. Set the scoring interval before collecting data.

**QUADM example.** Start with **SIL_HIL Default** from the first-run guides. Use the same simulation revision (`d8c90e6`), [ACSL](https://lafflitto.com/) Flight Stack revision recorded from [`main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main), aircraft `quadm`, and `bean_trajectory0p2` reference throughout. Keep the initial state, mass and inertia, physics settings, and reference file identical. Keep the flight-stack loop enabled, the ROS domain at `49`, the solver step at `0.001` s, and the random origin, timed debug stop, and motor-efficiency reduction off. On each controller host check that `MotorFailureParams.enabled` is `false`. Save the active simulation configuration with each run. Loading the original preset restores its geometric MRAC selection. [First SIL run](Running-in-SIL-for-the-First-Time) · [First HIL run](Running-in-HIL-for-the-First-Time) · [Simulation preset][mission]

| Run directory to keep | [ACSL](https://lafflitto.com/) Flight Stack controller host | `SELECTED_CONTROLLER` | Mission key under `controller.quadm` | Archived gain file |
|---|---|---|---|---|
| `SIL-MRAC` | Workstation | `__MRAC_GEOMETRIC__` | `mrac_geometric` | `gains_MRAC_GEOMETRIC.json` |
| `SIL-NMPC` | Workstation | `__NMPC__` | `nmpc` | `gains_NMPC.json` |
| `HIL-MRAC` | Companion | `__MRAC_GEOMETRIC__` | `mrac_geometric` | `gains_MRAC_GEOMETRIC.json` |
| `HIL-NMPC` | Companion | `__NMPC__` | `nmpc` | `gains_NMPC.json` |

You may reuse nominal MRAC runs from the first-run tutorials if their archived settings, mission, and completion checks match. For each controller, use its own repository gain file. After the gain-change tutorial, check the **whole** MRAC file against the supplied version, including the nominal x proportional gain of 18.50. Keep each controller’s gains identical between its SIL and HIL runs. [MRAC gains][mrac-gains] · [NMPC gains][nmpc-gains]

## 2. Run each controller

For each case, match the build selector to the mission key and verify the responding executable. Start from the same plant and controller initialization procedure. Keep four separate result directories with the active settings, trajectories, archived gains and completion records.

**QUADM procedure**

1. **On the controller host**, set `SIMULATION_LOCKSTEP 1` in `src/acsl_flight/include/config/global_config.hpp`. In the adjacent `control_config.hpp`, keep `SELECTED_PLATFORM __QUADM__` and set `SELECTED_CONTROLLER` to the entry in the table. Build from that host’s [ACSL](https://lafflitto.com/) Flight Stack workspace with `colcon build --packages-up-to acsl_flight` after each selector change.
2. **On the workstation**, open the Control Panel in the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). In the active `sim-config.yaml` settings, select exactly one QUADM controller. For standalone NMPC, turn `mrac_geometric` off and `nmpc` on, leave `nmpc_hybrid` off, and save the active file. The mission key must match the compiled [ACSL](https://lafflitto.com/) Flight Stack selector for the handshake to succeed.
3. Start `./utils/start_lockstep.sh` from the [ACSL](https://lafflitto.com/) Flight Stack workspace on the selected host, then choose `Simulator → Run` on the workstation. Start a fresh [ACSL](https://lafflitto.com/) Flight Stack process and a fresh mission for every case. During HIL, the companion is the only lockstep server.
4. Check for the accepted handshake, cached trajectory, scheduled mission end near 15.2 s, and equal positive steps sent and computed. Set aside interrupted runs. Copy the entire `MRAC_GEOMETRIC/` or `NMPC/` directory from the controller host under the run name in the table. Each copy should contain `controller_log.log` and `params/`. Also retain the simulation network log when available and note the processor and build used. [Controller selector][selector] · [Simulation controller registry][registry] · [Flight-stack handshake][node]

## 3. Score the same samples

Map each [record layout](Logging-and-Data-Reference) to physical quantities before subtracting signals. Check frames and units, identify which stage of allocation each logger captures and include every active motor. Use a common interval and [time-weighted errors](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) if the sample spacing varies.

**QUADM example.** Use `Controller Time [s]` as the time coordinate. Overlay the commanded x, y, and z positions first. The traces and time grid should match across the runs. For each sample $k$, let $`p_k`$ be the three logged `Position` components and $`r_k`$ the three `User Position` components. Score $`\lVert p_k-r_k\rVert_2`$. Geometric MRAC also records an internal reference-model position. The physical tracking question here concerns the user-commanded trajectory.

| Quantity | Calculation and interpretation |
|---|---|
| Tracking during the moving part of the bean, 0–7.2 s | Compute $`\sqrt{N^{-1}\sum_k\lVert p_k-r_k\rVert_2^2}`$ and $`\max_k\lVert p_k-r_k\rVert_2`$, in meters. Plot error versus simulation time to locate the peak. Including the subsequent hover and landing answers a different question. |
| Motor demand during the same interval | Report the minimum and maximum of each `Normalized Thrust 1 [-]` through `Normalized Thrust 4 [-]`. Inspect individual traces near peak tracking error. These are dimensionless commands. A physical saturation claim requires checking the corresponding thrust limit in the controller. |
| Computation over the complete mission | Report the median, 95th percentile, and maximum of `Algorithm Execution Time [us]` for each controller **on each host**. Compare like host with like host. For communication timing, report the client’s `rtt_us` separately. |

[Geometric MRAC log fields][mrac-log] · [Standalone NMPC log fields][nmpc-log] · [Timing and comparison with flight tests](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight)

### Compare the signals each QUADM controller used

Extract the [QUADM lab kit](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip), [prepare the scoring environment](Preserving-a-Flight-Stack-Experiment#4-score-only-comparable-runs) and supply the verified common step count for this pair. The stock geometric and standalone predictive logs contain 217 and 77 numeric fields respectively.

```bash
LAB="$HOME/quadm-lab"
read -r -p "Verified SIL steps per run " steps
python3 "$LAB/score_quadm.py" compare --steps "$steps" --plot SIL.png SIL-MRAC SIL-NMPC
```

Repeat for `HIL-MRAC HIL-NMPC` with the corresponding count. The script compares recorded user position, velocity and acceleration. Save the actual yaw and higher derivatives supplied by the peer too. Check the initial body rates and attitude independently. Use each host’s *own* gain files for each controller and verify each against its intended baseline.

| At a chosen step | Geometric MRAC | Standalone NMPC |
|---|---|---|
| Current command | Compare the user command with the Step request. Keep the internal reference model separate. | Compare the user command with the same request. |
| Future command | Geometric feedback uses the current reference and its own dynamic states. | Inspect future query times, selected cache indices and endpoint handling against the uploaded data. |
| Optimization | No NMPC iterations | Retain `Initial Cost [-]`, `Final Cost [-]` and `Iterations [-]` together with command limits and duration. |

Check the [preview calculation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L251-L312) on both sides of 7.2 s and the landing transition. An identical current position can conceal a different velocity or a different last preview sample. Record a short diagnostic trace of horizon queries when the result depends on these values.

### A timing example from a prescribed replay

One 15,201-call, 1 ms host replay used identical translation inputs and a populated preview cache. All 77 predictive fields were finite. The NMPC logger reported two iterations on every call.

| Controller | Median (µs) | 95th percentile (µs) | Maximum (µs) |
|---|---:|---:|---:|
| Geometric MRAC | 1 | 2 | 673 |
| Standalone NMPC | 162 | 252 | 4,292 |

These are internal durations on one development host with a GNU C++17 `-O1` build. In this run 41 of 15,201 predictive calls exceeded 1 ms, with none above 10 ms. An elapsed time on this host cannot establish a deadline on another processor. The solver’s iteration count alone gives no convergence or deadline guarantee. Preserve the CPU, compiler flags and load when reporting timing. This replay lacked a plant, ROS transport and target scheduling. Obtain tracking results and target timing from your own paired missions.

Report the tracking and motor-command differences **within SIL**, then **within HIL**. Compare each controller’s execution-time distribution across the two hosts. If a controller reduces RMS error but increases the peak command or the longest computation time, report all three observations. Lockstep completion alone does not establish onboard deadline compliance. To isolate a single design choice, keep the controller fixed and switch only that feature. [Test hybrid reference-model resets](Testing-Hybrid-Reference-Model-Resets)

## Implementation references

- [Controller implementation](Controller-Implementation-Reference).
- [Logs and data](Logging-and-Data-Reference).

[selector]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp
[registry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/include/sim-uav/sim-platforms/sim-controllers.hpp#L190-L209
[node]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp
[mission]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/SIL_HIL%20Default/sim-config.yaml
[mrac]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L723-L755
[nmpc]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L524-L558
[mrac-gains]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json
[nmpc-gains]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC/gains_NMPC.json
[mrac-log]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp
[nmpc-log]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_logger.cpp

---

[← Previous · First control experiment](Your-First-Control-Experiment) · [Next · Test hybrid resets →](Testing-Hybrid-Reference-Model-Resets)
