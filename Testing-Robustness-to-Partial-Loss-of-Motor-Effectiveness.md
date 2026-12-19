# Testing robustness to partial loss of motor effectiveness

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

How much tracking accuracy does an aircraft lose when one motor receives a smaller command, and does tracking recover while the reduction is still active? Run a nominal mission and repeat it with a reduction on one active channel. Use a simulated plant for both runs. Check the reduction independently of the trajectory error.

## Choose the motor, onset and reduction

1. **Identify the channel.** Trace a logical motor number from the [allocation matrix](Actuator-Command-and-PX4-Interface-Reference) through the returned command to the simulated actuator. The flight stack numbers motors from 1 and applies the reduction at array index `motor_id - 1`. Select an active slot. On X8, identify the intended propeller in its counter-rotating pair. An arm has two distinct commands.
2. **Choose the interval.** Mark a time during motion that leaves enough data before and after the change. Define the end of the scoring interval, a recovery tolerance and the time the error must stay within it. In lockstep, use the request’s simulation time.
3. **Choose the fraction retained.** For a reduction of 15%, retain 0.85 of the requested normalized command. This experiment changes the command. A claim about the percentage of thrust lost requires a thrust measurement or an appropriate calibrated model.
4. **Apply the loss in one place.** Use the [flight-stack parameters](Configuration-Reference) and keep the client disturbance disabled. Hold the controller, trajectory, time step, plant, initial conditions and other disturbances fixed between runs.

**QUADM example.** Use geometric model reference adaptive control (MRAC) to track the 14.4 s bean path in software-in-the-loop (SIL). Reduce the command to motor 1 by 15% starting at 7.2 s. The remaining 7.2 s of motion provide the recovery interval.

## Run the matched pair in SIL

Build the selected aircraft and controller for [SIL](Running-in-SIL-for-the-First-Time). Save one set of nominal settings, duplicate it and enable the planned reduction in the second set. Confirm the two archives differ only in that switch.

**QUADM settings**

1. Start with the [first control experiment](Your-First-Control-Experiment). Build the flight stack for `__QUADM__` and `__MRAC_GEOMETRIC__` with `SIMULATION_LOCKSTEP` set to `1`. On the simulation workstation, load **SIL_HIL Default**, select `quadm` and `mrac_geometric`, and set `poly.filename` to `bean_14p4s` in the active mission. The [trajectory tutorial](Defining-a-Reference-Trajectory) creates that file from the supplied bean path.
2. In the active simulation configuration, set `mode.enable_flightstack_loop` and `debug.log_network` to `true`. Keep `motor_disturbances.reduce_efficiency` set to `false`. The flight stack applies the reduction in lockstep. The client rejects a lockstep mission that also enables its own motor disturbance. [SIL/HIL mission settings][mission] · [Simulation startup check][guard]
3. On the host running the controller, edit the existing `MotorFailureParams` section in `src/acsl_flight/params/flight_params/flight_main_params.json` using the two rows below. The supplied onset of 17 s falls after this trajectory’s 14.4 s of motion. In lockstep, the maneuver starts at simulation time zero, so 7.2 s places the change halfway through the path. [Supplied flight parameters][params] · [Lockstep clock and motor outputs][step]

| SIL run | `enabled` | `motor_id` | `failure_time_after_takeoff` (s) | `total_efficiency` |
|---|---|---|---:|---:|
| Nominal | `false` | 1 | 7.2 | 0.85 |
| Motor loss | `true` | 1 | 7.2 | 0.85 |

Start a fresh lockstep process (`./utils/start_lockstep.sh` from the flight-stack workspace) and reset the simulated aircraft for each run. Keep the gains, initial state, physics settings, and simulation step identical. Save each run’s `controller_log.log`, `network.log`, active configurations, and software revisions under its own label. Check for an accepted handshake and a completed mission. If the run stops early, retain the final valid time.

## Verify what reached the simulated motor

Match `Controller Time [s]` in the flight-stack log to `time` in the client’s network log. Use simulation time for both. Check the network sequence numbers for gaps and allow for rounding in the text logs. [Controller log fields][fields] · [Network log header][header] · [Network log writer][network]

For each active channel compare the command before scaling with the reply for the same step. The nominal run should preserve every request. In the loss run only the selected channel should change, starting at the first applicable step. Verify that the client uses the returned value. A missing post-scaling record leaves the injection unverified.

| QUADM geometric MRAC signal | What it measures |
|---|---|
| `Normalized Thrust 1 [-]` through `Normalized Thrust 4 [-]` in `controller_log.log` | The four normalized commands the controller requests, before the reduction. |
| `motor1` through `motor4` in `network.log` | The four commands returned by the flight stack and passed to the simulated actuators. |
| `Thrust Motor 1 [N]` through `Thrust Motor 4 [N]` in `controller_log.log` | The thrust requests after the controller applies its allocation limits and before it converts them into normalized commands. |

For QUADM, check equality in the loss run up to the last step before 7.2 s. From the first step at or after 7.2 s, `motor1` should equal 0.85 times that step’s `Normalized Thrust 1 [-]`. Motors 2–4 should still match their own requests *within that run*. Their requests can diverge from the nominal run as feedback responds. The factor 0.85 specifies the fraction of normalized command retained. Relating that factor to physical thrust requires a calibrated command-to-thrust curve or thrust measurements at the operating point. [Reduction rule][rule] · [Thrust allocation and normalization][allocation] · [Simulation actuator inputs][dispatch]

### Verify the injection independently of tracking

Match by Step sequence first and check the associated simulation times. Use the **first sample at or after** the requested onset. For each paired sample let $`u_i`$ be the requested normalized command and $`v_i`$ the value after [the failure helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_params/flight_params.hpp#L112-L122). Use a multiplier of one for unaffected channels and the retained fraction for the selected channel after onset. For the QUADM run, evaluate the residual

```math
r_i=v_i-\alpha_i u_i,\qquad
\alpha_i=\begin{cases}
0.85 & i=1,\ t\ge 7.2\ \mathrm{s}\ \text{in the loss case},\\
1 & \text{otherwise}.
\end{cases}
```

Compare the residual with the precision of both recordings. Use a nonzero request to demonstrate the change. A ratio near zero input is unreliable. QUADM uses slots 1–4. Verify 5–8 stay inactive and that the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) applies the expected actuator mapping. Reject a test that modifies an unused slot, changes two channels, or also reduces efficiency in the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki).

| Prescribed replay | Requested slot 1 at 7.2 s | Returned after the helper | Other seven slots |
|---|---:|---:|---|
| 1 ms | 0.208278 | 0.177036 | Unchanged |
| 10 ms | 0.249457 | 0.212038 | Unchanged |

This small check used the 7.2 s bean fixture with a hold, independent of the **14.4 s** experiment above. The two controller logs at a given period agreed apart from timing because the prescribed input never reacted to the command. Only the recorded output after the helper revealed the loss. The 1 ms lab scorer expects loss disabled and the shorter mission. Use [the general record tools](Logging-and-Data-Reference) and the paired residual here.

In [lockstep](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L287-L305) the helper receives request time. The [onboard path](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L420-L433) subtracts the configured start time. Keep this exercise in simulation and restore the disabled setting in the working copy afterward.

## Measure the tracking penalty and recovery

Compare the same moving interval in both runs. Report the change in tracking error, time to recover and time at each motor limit. Replace the onset, end time and channel names below with those in your records. Use the [field dictionary](Logging-and-Data-Reference) to check whether a thrust field is recorded before or after allocation limits.

**QUADM example.** Let $`p(t)`$ be the three logged `Position` components and $`r_d(t)`$ the three `User Position` components, both in meters. Use $`d(t)=\lVert p(t)-r_d(t)\rVert_2`$ for path tracking. The geometric MRAC log also contains `Reference Position`, which belongs to the controller’s internal reference model. [Position channels][position]

| Question | Comparison to make |
|---|---|
| How much tracking accuracy did the loss cost? | Overlay $`d(t)`$ for both runs and mark 7.2 s. First check that the commanded paths and pre-onset errors agree to the precision of the logs. Over the common 7.2–14.4 s interval, report the time-weighted RMS and peak of $`d(t)`$ for each run, and the loss-minus-nominal difference. A peak in both traces at the same turn also reflects the maneuver’s ordinary tracking demand. |
| Did tracking recover while the reduction remained active? | Before running the pair, choose a position-error tolerance $`\epsilon`$ in meters and a dwell time $D$ in seconds appropriate to the experiment. After the first post-onset excursion above $`\epsilon`$, find the first time $`t_r`$ when all samples stay within tolerance for the next $D$ seconds. Report $`t_r-7.2`$ s. Distinguish “within tolerance throughout,” “no sustained return by 14.4 s,” and “insufficient coverage.” Score only the moving trajectory. |
| Which motors took on additional demand? | Overlay the two runs’ requested commands for each motor separately. Record where demand rises or falls, and the time each allocated thrust spends at its lower or upper limit. Compare those intervals with peaks in $`d(t)`$. A motor pinned at its limit has no further command margin in that direction. |

The [tracking-performance guide](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) gives the time-weighted RMS calculation. If either run ends early, report the common interval alongside its metrics and flag the incomplete maneuver. Use uninterrupted samples to establish the recovery dwell. If the aircraft was already outside tolerance at 7.2 s, identify that pre-existing error when reporting recovery. [QUADM allocation limits][bounds]

## Separate the effect of adaptation from the effect of hardware

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 3 and 4, §§3.2–3.4 and 4.2. Check whether the change in actuator effectiveness fits the assumed uncertainty model before attributing recovery to adaptation.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03)  
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [matched nonparametric uncertainty](https://adaptiveexamples.com/#ch04/matched_uncertainty)

To isolate one controller feature, repeat the nominal and loss runs with only that feature changed. Subtract each configuration’s nominal error from its own loss-case error over the same interval. If the controller has no independent switch, report the original pair as a result for the complete controller.

**QUADM example.** To study translational adaptation, repeat both runs with the [fixed outer-loop variant](Implementing-and-Testing-a-Fixed-Outer-Loop). In the modified [ACSL](https://lafflitto.com/) Flight Stack controller, set `TRANSLATIONAL.outer_adaptation_enabled` to `false` for this pair and keep the same mission, gains, and geometric rotational loop. Archive the gain and motor-loss settings for all four runs. Compare the two RMS penalties alongside the absolute errors and time at the motor limits. This four-run comparison accounts for differences in how well the two controllers track the healthy aircraft.

To repeat the experiment in **hardware-in-the-loop (HIL)**, run the same flight-stack controller on the companion computer and leave the simulated aircraft and trajectory on the workstation. Apply the nominal and loss settings on the companion in turn. Compare SIL and HIL at the same motor setting, including the motor-command check above. When flight data become available, compare a healthy aircraft flight against the nominal runs. A flight record with independently documented motor degradation could support a comparison with the loss runs if its onset and severity can be matched. [Comparing SIL, HIL, and flight](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight)

### Preserve the loss schedule

The [7.2 s baseline used for gain tuning](Your-First-Control-Experiment) ends its moving segment just as the example loss would start. Use a **14.4 s nominal run** to match this 14.4 s loss trial. Retain [both records](Preserving-a-Flight-Stack-Experiment#one-record-per-trial), the onset clock, motor index, scale and the first affected request and reply. [Report the recovery interval](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) alongside the whole-path score.

## Implementation references

- [Actuator output and failure emulation](Actuator-Command-and-PX4-Interface-Reference).
- [Logs and data](Logging-and-Data-Reference).

[mission]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/SIL_HIL%20Default/sim-config.yaml
[guard]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-bridge/sim-bridge.cpp#L1513-L1525
[params]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json#L13-L18
[step]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp
[fields]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp
[header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-lockstep/sim-lockstep.cpp#L98-L109
[network]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-lockstep/sim-lockstep.cpp#L265-L289
[rule]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_params/flight_params.hpp#L103-L121
[allocation]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L705-L756
[dispatch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-bridge/sim-bridge.cpp#L979-L994
[position]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp#L295-L322
[bounds]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L68-L78

---

[← Previous · Test an incorrect mass estimate](Testing-with-an-Incorrect-Mass-Estimate) · [Next · Preserve the experiment →](Preserving-a-Flight-Stack-Experiment)
