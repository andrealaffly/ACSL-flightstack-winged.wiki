# Registering and testing a controller copy

> [Home](Home) · [Compare controllers](Comparing-Controllers-in-SIL-and-HIL) · [Controller reference](Controller-Implementation-Reference) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

Can a separately selectable copy reproduce the original controller before you change an equation? Start from a [verified SIL run](Running-in-SIL-for-the-First-Time). Save the original executable, mission, gains, initial conditions and complete records. Then give the copy an independent build identity and test it on the same inputs. This is useful when you want to vary one implementation while keeping an unchanged baseline.

## What to duplicate

| Part of the controller | What the copy needs | What should still agree |
|---|---|---|
| Selection and build | An unused selector, a distinct class and namespace, and the matching source and logger entries in the build | Aircraft, execution mode and external interface |
| Parameters and logging | Its own gain file, archive path, logger identity and output directory | Effective gains, units, field meanings and initial controller state |
| Behavior | A reproducible build and a separate result for each invocation | State and reference inputs, computed forces and moments, and every active motor output |

Follow the [registration procedure](Adding-a-New-Controller) for the selected aircraft. Decide whether the client needs a new key. A shared key is appropriate only when the external contract is identical and you can identify the executable independently. Verify the copy before making a [design change](Testing-with-an-Incorrect-Mass-Estimate).

**QUADM example.** Duplicate geometric MRAC under `LAB_QUADM`. The selector number, code patch, paths and scoring script below are specific to QUADM at the stated revision. For another implementation, trace its [source, gains and logger](Choosing-a-Controller) and use its own build and comparison checks.

Download the [QUADM lab kit](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip) or open `downloads/ACSL_Flight_Stack_QUADM_Lab.zip` in your wiki copy. Extract it outside the checkout. Set `LAB` to that directory. Keep `headers.json` beside `score_quadm.py`. The patches target [flight-stack main](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) at `0ec7e6c9a64be0d2299957de6ab78cf9c675a9b4`. They are teaching material for **lockstep only**. The unmodified repository has 12 platform and controller combinations.

## 1. Give the copy a separate identity

Use a disposable checkout with the same submodule revisions as your baseline. Check for local changes and read the QUADM patch before applying it. Start without any earlier lab patch. Confirm that selector 13 is free on the revision you intend to build. ID 10 selects `__MRAC_GEOMETRIC_2L__`.

```bash
LAB="$HOME/quadm-lab"
git rev-parse HEAD
git status --short
git apply --stat "$LAB/01-register-lab-quadm.patch"
git apply --check --whitespace=error "$LAB/01-register-lab-quadm.patch" &&
  git apply --whitespace=error "$LAB/01-register-lab-quadm.patch"
git status --short
```

If the preflight check fails, stop and compare the current [selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp), [CMake source list](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/CMakeLists.txt) and [geometric implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) with the patch. The patch leaves the selected controller unchanged. Check the following differences in your working tree.

| Where to look under `src/acsl_flight` | What the copy adds |
|---|---|
| `include/config/control_config.hpp` | `ACSL_LAB_QUADM` binds `_quadm_::_lab_quadm_::lab_quadm` inside the QUADM branch. The selector rejects this choice with lockstep disabled. |
| `include/control/platforms/quadm/control_algorithms/LAB_QUADM/` | The class, members and logger headers use their own names. |
| `src/control/platforms/quadm/control_algorithms/LAB_QUADM/` | `LAB_QUADM_TD.cpp` and `LAB_QUADM_TD_logger.cpp` are both in the common build list. |
| `params/control_algorithms/quadm/LAB_QUADM/` | `gains_LAB_QUADM.json` starts with the same parameters as the [stock gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json). The logger archives the lab file. |

A shared mission key lets you hold the mission fixed. It also makes the two builds indistinguishable at the handshake. [Record the executable and run files](Preserving-a-Flight-Stack-Experiment) for each build.

## 2. Run the unmodified equations twice

Compile and run each selection separately. Capture the controller input, the actual reply and the plant input. Keep every other build and mission choice fixed.

**QUADM example.** Select `__QUADM__` and `SIMULATION_LOCKSTEP 1` in the [configuration headers](Configuration-Reference). Set `SELECTED_CONTROLLER` explicitly for each row below. Keep motor loss off. Rebuild and source the result after each selection.

| Trial | Controller selection | Copy this whole directory to the results folder |
|---|---|---|
| Stock | `__MRAC_GEOMETRIC__` | `MRAC_GEOMETRIC/` as `SIL-stock/` |
| Copy | `ACSL_LAB_QUADM` | `LAB_QUADM/` as `SIL-copy/` |

```bash
colcon build --packages-up-to acsl_flight &&
  source install/setup.bash &&
  sha256sum "$(ros2 pkg prefix acsl_flight)/lib/acsl_flight/start"
```

For each successful build, run `./utils/start_lockstep.sh` from the workspace root and start a fresh [mission settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations). Use **SIL_HIL Default**, `quadm / mrac_geometric`, `bean_trajectory0p2`, a 0.001 s step and identical initial state and disturbances. Check [all four services](SIL-and-HIL-Lockstep-Reference), including each sequence number and successful response. Confirm that the two positive completed counts agree. Store the active settings, uploaded reference and returned motors with the logs. A lab run that writes into `MRAC_GEOMETRIC/` needs investigation before comparison.

## 3. Decide whether the copy reproduces the baseline

Compare time-aligned samples with tolerances chosen from numerical precision and baseline repeatability. Compare execution times separately. An equal number of rows alone says nothing about agreement between commands.

**QUADM example.** In the results folder use the agreed count from the two runs. Install the [lab dependencies](Preserving-a-Flight-Stack-Experiment#4-score-only-comparable-runs) first.

```bash
read -r -p "Verified steps per run " steps
python3 "$LAB/score_quadm.py" equivalence --steps "$steps" SIL-stock SIL-copy
```

The script checks the archived configurations, the recorded time and translation commands, then compares position in meters, velocity in meters per second and the four dimensionless motor commands sample by sample. Its illustrative same-host absolute tolerance is `1e-5` in each respective unit. The maximum and its time help locate a discrepancy. Set tolerances from repeatability and numerical precision for your own experiment. Check yaw, initial attitude, rates, all eight reply slots and actual plant inputs separately.

When the first unequal sample occurs, compare the incoming state, reference, integrator state, force, torque and allocation in that order. If the commands agree up to the point where the states first differ, investigate the plant and input stream before changing gains.

### A check you can repeat without a simulated aircraft

A host replay fed both C++ controllers identical states and references, with independent initialization. Each controller returned four active slots and four zeros. The 216 logged values other than internal execution time agreed at file precision. The maximum absolute difference over all eight direct outputs was zero on both grids.

| Prescribed period | Calls per implementation | Maximum command difference |
|---|---:|---:|
| 1 ms | 15,201 | 0 |
| 10 ms | 1,521 | 0 |

These counts include both endpoints of a prescribed 15.2 s record. Use your own service counts for SIL. The replay checks the controller and logger in isolation. It cannot establish correct ROS discovery, a successful workspace build or closed-loop tracking.

## 4. Change one equation

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.3–3.4 and 3.8. Locate the term you are changing in the control law, reference model or adaptive law. This determines which signal should change first.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [pendulum regulation](https://adaptiveexamples.com/#ch03/pendulum)

Keep the stock folder intact. Make one change in the copy (`LAB_QUADM/` for this example), record the diff and repeat the matched experiment. Try [varying assumed mass](Testing-with-an-Incorrect-Mass-Estimate) first. Repeat on the [companion](Running-in-HIL-for-the-First-Time) only after explaining any differences on the workstation. For a separate controller key or a contribution to the repository, follow [Adding a new controller](Adding-a-New-Controller) and the [review checklist](Contribution-Review-Checklist).

---

[← Previous · Implement a fixed outer loop](Implementing-and-Testing-a-Fixed-Outer-Loop) · [Next · Contributing →](Contributing)
