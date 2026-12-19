# Testing with an incorrect mass estimate

> [Home](Home) · [Selectable controller](Registering-and-Testing-a-Controller-Copy) · [Geometric MRAC](Geometric-MRAC)

How much does tracking change when the controller uses the wrong mass? Keep the simulated aircraft, payload, inertia, actuator model and trajectory fixed. Vary only the **mass used by the controller**. Changing the plant mass would answer a different question about the payload.

## Choose the comparison

Start with the mass specified in the active plant model. Pick a fractional error and record both the assumed mass and the true mass in kilograms. For a 20% underestimate, the controller should use 0.8 times the plant mass. Check where the controller uses that value, including gravity compensation, force conversion and any model dynamics.

| Question | Runs on one host | What to compare |
|---|---|---|
| How sensitive is this controller to the assumed mass? | One matched estimate and one biased estimate, with the same control law | Subtract the matched run’s tracking error from the biased run’s error. Inspect height bias, peak error and motor demand. |
| Does adaptation reduce the penalty? | Repeat the same two estimates with the selected adaptive correction off and on. | Compare the two penalties. Check that the correction actually acted in the enabled case. |

Use the first pair alone for a fixed controller or one without an independent adaptation switch. If the estimate shares a constant with the plant, separate the two inputs before testing. Save the effective value for each trial, including the build revision if the estimate is compiled into the executable.

**QUADM example.** This exercise uses the lockstep-only `LAB_QUADM` copy of geometric MRAC. The two patches add the copy, an assumed-mass parameter and an independent switch for translational adaptation. These settings belong to the exercise. Other [aircraft and controllers](Choosing-a-Controller) need their own implementation and log checks.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.2, 3.8 and 3.11.4.1. Separate the assumed mass in the feedforward calculation from the mass in the plant and the correction made by the adaptive controller.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

## 1. Make assumed mass a recorded run parameter

Verify that the nominal setting reproduces the original controller on identical inputs. If you have added a new mass parameter, make sure it reaches every intended calculation and leaves unrelated gains, inertia and allocation limits unchanged.

**QUADM setup.** Complete the [selectable controller exercise](Registering-and-Testing-a-Controller-Copy) first. From the root of the same disposable checkout, apply patch 02 from the [QUADM lab kit](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip) after patch 01. Keep `__QUADM__`, `ACSL_LAB_QUADM` and `SIMULATION_LOCKSTEP 1` selected.

```bash
git apply --check --whitespace=error "$LAB/02-assumed-mass-and-outer-adaptation.patch" &&
  git apply --whitespace=error "$LAB/02-assumed-mass-and-outer-adaptation.patch"
```

Inspect the changes and rebuild once with `colcon build --packages-up-to acsl_flight`. Source `install/setup.bash`. In `src/acsl_flight/params/control_algorithms/quadm/LAB_QUADM/gains_LAB_QUADM.json` the following two fields now belong to the existing `TRANSLATIONAL` object. Retain all its other gains.

```json
{
  "assumed_mass_kg": 1.28941154,
  "outer_adaptation_enabled": true
}
```

The constructor checks that the mass is numeric, positive and finite with a finite reciprocal. The switch takes a JSON Boolean. Check both values in the startup messages and the archived gain file. Use the same binary for the four cases, restarting the process after each JSON edit.

### Where does the mass enter?

Write $`\hat m`$ for assumed mass, $`e_3`$ for the positive down direction and $`a_b`$ for the baseline acceleration before gravity compensation. The [stock outer loop](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) uses the [platform mass](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp). Patch 02 changes the baseline and the reference-model input consistently.

```math
\mu_b=\hat m(a_b-g e_3),\qquad
B_m=\begin{bmatrix}
0_{3\times3}\\
I_3/\hat m
\end{bmatrix},\qquad
r_m=\hat m\,a_m .
```

Here $`a_m`$ collects the terms inside the reference command. In $`B_m r_m`$ the two mass factors cancel. In the baseline force they remain. For the same instantaneous states and reference, a 20% reduction in $`\hat m`$ scales that baseline by 0.8. Once the simulated states diverge, the force ratio need no longer stay at 0.8.

With the switch off, the controller freezes all three outer parameter derivatives, clears the adaptive force and associated diagnostics, sets $`\mu_I=\mu_b`$ and returns from the **outer force calculation**. The reference model, integral feedback, attitude commands, filters, rotational adaptation and allocation still run. This is a fixed translational law with an adaptive inner loop.

## 2. Run the matched cases on one host

Start a fresh controller and restore the same initial state for each trial. Compare the saved plant settings as well as the gains. If the estimate is a build setting, preserve the executable for each value.

**QUADM example.** Use the nominal [first SIL mission](Running-in-SIL-for-the-First-Time) for all runs. Keep `mrac_geometric` as the mission key, the 7.2 s bean, the 1 ms physics step, the same initial pose, and both motor disturbances off. Confirm the actual mass in the chosen simulation configuration. The nominal value below is the flight-stack constant. The lower value is 80% of that constant. If the plant mass differs, label the two actual biases and add a run with the correct estimate before reporting a penalty relative to a matched mass.

| Results directory | `assumed_mass_kg` | `outer_adaptation_enabled` | Comparison |
|---|---:|---|---|
| `nominal-off` | 1.28941154 | `false` | Fixed outer baseline |
| `nominal-on` | 1.28941154 | `true` | Reproduce patch 01 |
| `low-off` | 1.031529232 | `false` | Underestimate with fixed outer loop |
| `low-on` | 1.031529232 | `true` | Same underestimate with adaptation |

Start `./utils/start_lockstep.sh` and reset the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) for each run. Save the entire `LAB_QUADM/` directory under the indicated name. Keep [the client and server records](Preserving-a-Flight-Stack-Experiment) separately for each trial. Before interpreting differences, require the nominal-on case to reproduce patch 01 with matched controller inputs. Compare the resulting commands with the [equivalence criteria](Registering-and-Testing-a-Controller-Copy#3-decide-whether-the-copy-reproduces-the-baseline) after accounting for the two additional JSON keys.

## 3. Measure altitude bias, tracking and motor demand

Choose a common moving interval for [trajectory error](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) and a steady hover interval for signed height bias if one exists. Exclude landing from both. Compare each motor against its own bounds. Use the two-run difference for one controller, or compare the differences across the two adaptation settings.

**QUADM analysis.** In the results directory, supply the independently verified common number of successful steps to the lab scorer. Its case names, fields and time windows assume the example above.

```bash
read -r -p "Verified steps per run " steps
python3 "$LAB/score_quadm.py" mass --steps "$steps" --plot mass.png \
  nominal-off nominal-on low-off low-on
```

Let $J$ be the RMS Euclidean position error over the moving path from 0 through 7.2 s. Compute the extra error due to the low assumed mass with and without adaptation.

```math
D_{\mathrm{off}}=J_{\mathrm{low,off}}-J_{\mathrm{nominal,off}},\qquad
D_{\mathrm{on}}=J_{\mathrm{low,on}}-J_{\mathrm{nominal,on}}.
```

A negative $`D_{\mathrm{on}}-D_{\mathrm{off}}`$ means the penalty is smaller with adaptation for these trials. Also report the four individual $J$ values. Inspect the peak error and motor limits. For positive-up height error use $`z_d-z`$ in NED. A negative mean during $`8.2\le t<9.2`$ s means the vehicle was below the commanded height during late hover. Keep landing out of that average.

Check `mu_adaptive`, the outer estimates and the difference between `mu_I` and `mu_baseline`. In the off cases with zero initialization, the adaptive force, outer estimates and force difference should all remain zero. An enabled adaptive law can still remain inactive inside its dead zone. Establish whether it acted before interpreting similar curves.

### QUADM replay on identical inputs

On identical prescribed inputs the initial fixed-law vertical force changed from −13.1829 N to −10.5464 N. Both the 1 ms and 10 ms replays reproduced the stock commands at nominal mass with adaptation enabled. A smooth position excursion excited the adaptive term. The fixed cases retained zero outer estimates while the rotational estimates evolved. The prescribed position is identical in all four records by construction, so this check cannot measure a tracking improvement.

![Outer adaptive force at nominal and reduced mass on a common prescribed input](images/quadm-outer-replay.png)

In the 1 ms replay, the x excursion from 4 to 5 s first produced a nonzero adaptive force at 4.026 s. Its magnitude reached 1.647 N at nominal mass and 1.055 N at the lower assumed mass. The fixed law remained at zero. This plot shows the force correction, independent of how a vehicle would move in response.

### Preserve the mass comparison

Keep the assumed and plant masses separately in [each trial record](Preserving-a-Flight-Stack-Experiment#one-record-per-trial). Compare nominal and biased cases within one law before comparing penalties across laws. Preserve the [effective gains](Controller-Parameters-and-Gain-Tuning) and local patch for each build. A simultaneous change of plant mass would confound the result.

## 4. Repeat on the companion

Repeat the same pair or all four trials on the [HIL controller host](Running-in-HIL-for-the-First-Time). Compare the two penalties within each host before comparing hosts. Preserve timing and [simulation results](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results). A change in commanded force alone gives no evidence of how an aircraft with an uncertain payload would respond.

---

[← Previous · Test hybrid resets](Testing-Hybrid-Reference-Model-Resets) · [Next · Test a partial loss of motor effectiveness →](Testing-Robustness-to-Partial-Loss-of-Motor-Effectiveness)
