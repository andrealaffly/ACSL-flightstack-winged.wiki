# Your first control experiment

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

How does changing one gain affect tracking and motor demand? Choose one [controller](Choosing-a-Controller) and a maneuver that exercises the term you want to change. Run a baseline (A) and a single gain change (B) in software-in-the-loop (SIL). Repeat both runs in hardware-in-the-loop (HIL). Comparing A with B on each host isolates the gain change. Comparing the same case across hosts lets you examine processor timing.

Before editing anything, identify the error signal that the gain multiplies, its units, the axis and any scale factor. Choose a measurable outcome in advance. For a rate gain, inspect the requested and measured body rates. For a position gain, measure the displacement from the commanded path. In either case, inspect actuator limits as well as tracking.

**QUADM example.** Increase the x-axis proportional gain in the translational baseline of geometric model reference adaptive control (MRAC) by 10%. Its translational baseline includes proportional, integral, and derivative feedback. The flight stack also contains a standalone QUADM PID controller, but `pid` has no QUADM entry in the client’s controller registry at the revisions used here. The supplied SIL/HIL mission already selects the supported pair `quadm` and `mrac_geometric`. [Flight-stack controller choices](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) · [Simulation controller registry](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/include/sim-uav/sim-platforms/sim-controllers.hpp#L192-L208)

Use [the tuning guide](Controller-Parameters-and-Gain-Tuning#predict-one-change-and-test-it) to predict the immediate force change. Read across each row of the diagram to compare gains, and down each column to compare hosts. Start with the top row if only a workstation is available.

![Compare SIL-A with SIL-B and HIL-A with HIL-B for the gain effect. Compare the same letter across SIL and HIL for the host effect. The gains shown are for QUADM.](images/architecture/paired-trials.png)

## 1. Set up one repeatable maneuver

If this is your first [ACSL](https://lafflitto.com/) Flight Stack run, complete [Running in SIL for the first time](Running-in-SIL-for-the-First-Time) to build the selected controller, run a nominal mission on your workstation and locate its log. The C++ controller, its gain file, and `controller_log.log` all belong to the [ACSL](https://lafflitto.com/) Flight Stack workspace. For HIL, prepare the companion computer as described in its setup guide. The simulated plant is the same in both tests. [Companion Computer Setup](ODroid-Setup) · [Simulation setup for SIL and HIL](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations)

| Setting | QUADM example for all four runs |
|---|---|
| Simulation mission | Load **SIL_HIL Default**. Keep the flight-stack loop enabled, the platform at `quadm`, the controller at `mrac_geometric`, and the ROS domain at `49`. |
| Maneuver | Keep the supplied polynomial trajectory `bean_trajectory0p2`. Its commanded x waypoints include **+2.5 m** and **−2.8 m**, so the aircraft has to track motion in both directions along the axis under study. |
| Plant and clock | Use the same initial state, aircraft parameters, solver settings, and mission end condition. The supplied physics step is **0.001 s**. Keep the random origin and motor disturbances disabled. Also check `MotorFailureParams.enabled = false` in the flight stack’s `flight_main_params.json`. |
| Controller build | In `src/acsl_flight/include/config/global_config.hpp`, set `SIMULATION_LOCKSTEP` to `1`. In `control_config.hpp`, set `SELECTED_PLATFORM` to `__QUADM__` and `SELECTED_CONTROLLER` to `__MRAC_GEOMETRIC__`. Rebuild from the flight-stack workspace root with `colcon build --packages-up-to acsl_flight` after changing these definitions. |

In lockstep, the simulation client sends the reference and time for each step. To reproduce the maneuver, retain the mission and trajectory along with the flight-stack revision. Editing the aircraft’s onboard trajectory filename has no effect on this test. [Mission settings](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/SIL_HIL%20Default/sim-config.yaml) · [Physics settings](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/SIL_HIL%20Default/phy-config.yaml) · [Trajectory waypoints](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/chrono-assets/trajectories/minjerkpoly/bean_trajectory0p2.json)

## 2. Change one gain and run the SIL pair

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.6, 3.8 and 3.9. Identify which gain acts on the baseline and which gains change the adaptive update. Varying one baseline gain allows you to interpret the effect of that change.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [pendulum regulation](https://adaptiveexamples.com/#ch03/pendulum)

Locate the gain source for your implementation. Preserve A, change only the selected entry for B and verify the effective values in the run archives. Check whether the controller loads the file at startup or uses a compiled constant. Rebuild if needed and restart the process for each run.

**QUADM example.** Open the following file in the **flight-stack checkout on the computer running the controller**.

```text
src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json
```

Under `TRANSLATIONAL → KP_translational → matrix`, edit the **first row, first column**. The block’s `scaling_coef` is 1.0. Leave the other two diagonal entries at 20.5 and 34.5. Keep the reference-model gains (`KP_refmod_translational`), the adaptation gains, and the rotational controller identical in both cases. The adaptive estimates are free to evolve in each run. [QUADM gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) · [Translational control law](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp)

| Case | X proportional gain | Purpose |
|---|---:|---|
| A | 18.50 | Repository value. Establish the reference result. |
| B | 20.35 | Increase that entry by 10% as a test perturbation. Its effect is to be measured. |

1. **Run SIL-A.** If you saved a completed run from the first SIL tutorial, check its archived gains and flight parameters against case A and confirm the same simulation mission and settings listed above. If they match, use that run as SIL-A and proceed to step 2. Otherwise, with case A selected, start the lockstep node from the flight-stack workspace root on the workstation using `./utils/start_lockstep.sh`. Start the mission on the same workstation. Look for an accepted handshake, a cached trajectory, and a completed mission with a positive step count matching the client’s. Keep an interrupted or non-finite run with the [reason for exclusion](Preserving-a-Flight-Stack-Experiment#one-record-per-trial). Exclude it from the completed pairs.
2. **Preserve SIL-A.** In the run directory below, record the path or copy the entire `MRAC_GEOMETRIC` directory into a results folder labeled `SIL-A`. It contains `controller_log.log` and a `params` subdirectory with copies of the gains and flight parameters. Inspect the gain copy to confirm which case actually ran.
3. **Run SIL-B.** Edit the live gain file to 20.35, start a fresh lockstep process, reset the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) to the same initial state, and run the same mission. Preserve the new result as `SIL-B`. The controller reads the JSON in its constructor, so restarting loads the new gain without a C++ rebuild.

```text
src/acsl_flight/flight_log/quadm/YYYY_MM_DD/flight_run_HH_MM_SS/MRAC_GEOMETRIC/
```

[Controller initialization](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) · [Log directory and archived parameters](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp)

## 3. Measure tracking error and motor demand

Use the [logger for your controller](Logging-and-Data-Reference) to identify the measured state, the user command and any internal reference. Score the same part of the maneuver in both runs and report the full set of active motor channels.

**QUADM example.** The logger records **three different x positions**. Let $`x(t)`$ be the simulated aircraft position, $`x_{\mathrm{m}}(t)`$ the adaptive controller’s reference-model position, and $`x_{\mathrm{d}}(t)`$ the commanded trajectory. The gain you changed multiplies $`x-x_{\mathrm{m}}`$ in the baseline control law. The mission question concerns $`x-x_{\mathrm{d}}`$. A controller can follow its reference model closely while the model is still catching up with the maneuver.

| Quantity | Flight-stack log field or calculation |
|---|---|
| Mission tracking error $`e_x=x-x_{\mathrm{d}}`$ | Subtract `User Position x [m]` from `Position x [m]`. This is the error to plot and score. |
| Error seen by the proportional feedback term | `Error in x [m]` equals $`x-x_{\mathrm{m}}`$. The field `Reference Position x [m]` gives $`x_{\mathrm{m}}`$. |
| Motor-command range | Take the minimum and maximum of each of `Normalized Thrust 1 [-]` through `Normalized Thrust 4 [-]` over the same interval. These are dimensionless commands. Electrical power would require additional measurements. |
| Time taken by the control calculation | `Algorithm Execution Time [us]` gives the controller’s internally timed computation. `Controller Time [s]` is the simulation time for aligning runs. |

Over the same $N$ uniformly spaced samples, report the RMS error $`\sqrt{N^{-1}\sum_{k=1}^{N}e_x(t_k)^2}`$ and the peak absolute error $`\max_k |e_x(t_k)|`$, both in meters. A lower RMS can coincide with a larger peak error or a wider command range on one rotor. Plotting the signed error shows where in the maneuver that tradeoff occurs. [Logger fields and values](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp)

### Check and plot the QUADM pair

Extract the [QUADM lab kit](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip) and follow [the analysis setup](Preserving-a-Flight-Stack-Experiment#4-score-only-comparable-runs). In your results folder use the independently verified common count. The scorer checks the flight settings and all remaining gain entries after accounting for the one intended change. It reports x and three-dimensional errors on the moving segment, then plots the complete record with the phase boundaries marked.

```bash
LAB="$HOME/quadm-lab"
read -r -p "Verified steps per run " steps
python3 "$LAB/score_quadm.py" gain --steps "$steps" --plot SIL-gain.png SIL-A SIL-B
```

Use `HIL-A HIL-B` and a separate filename for the companion. If any unrelated gain or input differs, document the extra variable and run a new matched pair.

### Check the sign before interpreting tracking

With identical initial state, integrator and reference, the first change in x baseline force is $`-m(20.35-18.50)(x-x_{\mathrm{m}})`$. For a positive 0.018 m model error and the [QUADM mass](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp) it is **−0.04294 N**. The C++ logger gave −0.042937 N on both the 1 ms and 10 ms prescribed traces. The largest absolute change in any returned motor slot was 0.02095 and 0.02076 respectively.

This replay fixes the state seen by both controllers. It checks the selected gain, direction and effect on motor demand. Measure the tracking change in closed loop. Compare peak error and time at allocation limits alongside RMS before drawing a conclusion.

## 4. Repeat on the companion computer

If this is your first companion run, follow [Running in HIL for the first time](Running-in-HIL-for-the-First-Time). A completed nominal HIL run can serve as HIL-A when its archived settings and mission match case A. Keep the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) on the workstation. Stop the workstation’s lockstep node and start the same flight-stack revision and controller build on the companion. If you need to collect **HIL-A**, transfer the exact A gain file to the companion’s live gains path, run the mission, and save its result. Repeat with B for **HIL-B**. The companion needs network access to the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) on the same ROS domain. This HIL test uses the physical companion processor and simulated vehicle dynamics.

Compare **A against B on each host** to assess the gain change. Compare **SIL-A against HIL-A**, and then **SIL-B against HIL-B**, to assess moving the same implementation to the companion. Use the archived gain files to verify that SIL-A and HIL-A are identical, that SIL-B and HIL-B are identical, and that A and B differ only at the selected entry. Report the HIL computation times alongside the intended onboard control period. For example, a 10 ms period gives a 10,000 µs budget, whereas the supplied simulation step is 1,000 µs. The internal timer ends before logging and excludes the ROS 2 round trip. Lockstep waits for each response, so completing the mission alone cannot establish that the aircraft’s real-time deadline would be met. [Controller timing](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L723-L755) · [Onboard timer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp)

## Implementation references

- [Configuration](Configuration-Reference).
- [Controller implementation](Controller-Implementation-Reference).
- [Logs and data](Logging-and-Data-Reference).

---

[← Previous · Controller parameters and gain tuning](Controller-Parameters-and-Gain-Tuning) · [Next · Compare controllers in SIL and HIL →](Comparing-Controllers-in-SIL-and-HIL)
