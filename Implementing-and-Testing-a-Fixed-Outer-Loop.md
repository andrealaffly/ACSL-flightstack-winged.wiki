# Implementing and testing a fixed outer loop

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

What does translational adaptation contribute to path tracking? Use a controller that combines a fixed translational baseline with a separable adaptive force. Keep the reference model, attitude and rate control, filters and motor allocation unchanged. Compare the original law with a second version that returns the baseline force alone. The inner loop can still adapt.

Before changing the implementation, identify [which target defines the position error](Outer-Loop-Position-Control#from-a-target-to-a-force) and the [quantities the inner loop needs](Inner-Loop-Attitude-Control#which-rates-are-compared).

## Define the boundary of the change

Find where the [translational loop](Translational-and-Rotational-Control) hands its force to the attitude command generator. Identify the force frame, units, sign convention and all terms in the baseline. Locate the adaptive states, their derivatives and any stored correction. In the fixed case, suppress the correction and stop the corresponding updates. Retain the baseline integrator and all downstream calls. If a law directly optimizes motor thrusts without a separate adaptive force, this particular switch does not apply.

**QUADM example.** The geometric model reference adaptive controller (MRAC) tracks its reference model using fixed-gain PID feedback, acceleration feedforward and gravity compensation. Both cases retain the same adaptive geometric inner loop and four-motor allocation. The switch below is a local modification for a lockstep experiment.

| Outer-loop law | Translational force | Setting added by this tutorial |
|---|---|---|
| A · Supplied geometric MRAC | PID and feedforward baseline plus the adaptive force | `outer_adaptation_enabled: true` |
| B · Fixed outer loop | PID and feedforward baseline alone | `outer_adaptation_enabled: false` |

Start with a working QUADM software-in-the-loop (SIL) run. Repeat the matched pair in hardware-in-the-loop (HIL) after verifying the change on the workstation. Make the edits below in `ACSL-flightstack-winged/src/acsl_flight/`. Both laws use the existing `quadm` / `mrac_geometric` lockstep interface and the supplied simulation mission. The [ACSL](https://lafflitto.com/) Flight Stack controller selects the outer-loop law at startup and records the configuration with the run. [First control experiment](Your-First-Control-Experiment) · [Flight-stack architecture](Flight-Stack-Architecture)

To give a new controller its own build selector, gain file, and log directory, follow the separately selectable controller tutorial. The mass-error experiment applies the outer-loop switch below to that lab copy. [Register and test a controller copy](Registering-and-Testing-a-Controller-Copy) · [Test an incorrect mass estimate](Testing-with-an-Incorrect-Mass-Estimate)

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.3 and 3.8. Isolate the baseline force from the adaptive correction. To keep the comparison interpretable, hold the inner-loop law fixed.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [pendulum regulation](https://adaptiveexamples.com/#ch03/pendulum)

## 1. Identify the signal the outer loop must produce

In `mrac_geometric::compute_translational_control_in_I()`, let $`r,v\in\mathbb{R}^3`$ denote vehicle position and velocity, and let $`r_m,v_m,a_m\in\mathbb{R}^3`$ denote the corresponding reference-model position, velocity, and acceleration. These vectors use the local north–east–down (NED) frame. The mission supplies a separate trajectory $`r_d(t)`$, which drives the reference model. The feedback errors are $`e_p=r-r_m`$ and $`e_v=v-v_m`$.

| Signal | Flight-stack member | Units |
|---|---|---|
| Vehicle position and velocity | `cim.x_tran_pos`, `cim.x_tran_vel` | m, m/s |
| Commanded position, velocity, and acceleration | `cim.r_user`, `cim.r_dot_user`, `cim.r_ddot_user` | m, m/s, m/s² |
| Reference-model position, velocity, and acceleration | `csm.x_tran_ref.head<3>()`, `csm.x_tran_ref.tail<3>()`, `cim.x_tran_ref_dot.tail<3>()` | m, m/s, m/s² |
| Force passed to the attitude calculation | `cim.mu_tran_I` | N in NED |
| Heading and heading rate used with that force | `cim.psi_user`, `cim.psi_dot_user` | rad, rad/s |

With nominal mass $m$, gravitational acceleration $g$, and $`e_3=(0,0,1)^\top`$, the existing baseline computes

```math
\mu_{\mathrm{base}}
=m\left(-K_p e_p-K_d e_v-K_i\int_0^t e_p(s)\,ds+a_m\right)-mg e_3.
```

Controller A returns $`\mu_I=\mu_{\mathrm{base}}+\mu_{\mathrm{ad}}`$. Controller B returns $`\mu_I=\mu_{\mathrm{base}}`$. At nominal level hover with zero error, zero integral, and zero reference acceleration, B must return $`(0,0,-mg)^\top`$. With the QUADM nominal mass of 1.28941154 kg, this is approximately 12.65 N upward. Downstream, `compute_u1_R_d()` forms the thrust magnitude $`u_1=\lVert\mu_I\rVert`$ and desired body axis $`b_{3d}=-\mu_I/u_1`$, then uses the heading to construct $`R_{I\leftarrow B_d}`$, the rotation from the desired body frame into the working inertial frame. A replacement law must supply a finite, nonzero force. Its desired body axis must also have a nonzero cross product with the horizontal heading vector $`(\cos\psi_d,\sin\psi_d,0)^\top`$. [QUADM outer loop, force differentiator, and attitude construction](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp)

## 2. Implement the fixed outer loop in the flight stack

Make the switch observable at startup and archive its value with the gains. Verify that the fixed case returns from the force calculation only. Identify the corresponding [implementation files](Choosing-a-Controller) for a different aircraft before editing.

**QUADM example.** The controller header and implementation are under `include/` and `src/`, respectively, at `control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/`. The gain file is `params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json`. All three paths start at `src/acsl_flight/`.

In `MRAC_GEOMETRIC_TD.hpp`, add a member to the private section of `class mrac_geometric`.

```cpp
bool outer_adaptation_enabled_ = true;
```

In `MRAC_GEOMETRIC_TD.cpp`, insert these lines immediately after `file >> j;` inside `mrac_geometric::read_params()`. Existing gain files that omit the new field select the supplied adaptive law.

```cpp
outer_adaptation_enabled_ = j.at("TRANSLATIONAL").value("outer_adaptation_enabled", true);
FLIGHTSTACK_INFO(MsgSource::CONTROL, "QUADM translational control",
                 outer_adaptation_enabled_ ? "adaptive" : "fixed-gain");
```

[Geometric controller and parameter reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp)

**Return the fixed-gain force and freeze the outer adaptive estimates.** In `MRAC_GEOMETRIC_TD.cpp`, insert the following immediately after the complete assignment to `cim.mu_tran_baseline` and before the comment `// Outer loop regressor` in `compute_translational_control_in_I()`.

```cpp
if (!outer_adaptation_enabled_) {
    cim.K_hat_x_tran_dot.setZero();
    cim.K_hat_r_tran_dot.setZero();
    cim.Theta_hat_tran_dot.setZero();

    cim.dead_zone_value_translational = 0.0;
    cim.proj_op_activated_K_hat_x_translational = false;
    cim.proj_op_activated_K_hat_r_translational = false;
    cim.proj_op_activated_Theta_hat_translational = false;

    cim.mu_tran_adaptive.setZero();
    cim.mu_tran_I = cim.mu_tran_baseline;
    return;
}
```

The three zero derivatives keep the translational estimates at their initial values across Runge–Kutta steps. The zero dead-zone value and false projection flags tell the logger that those operations were inactive. The return exits only the outer-loop function. The caller still differentiates the force, computes the desired attitude and body moments, allocates motor thrust, integrates the controller state, and logs the step. [Integrated states and derivatives](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) · [Controller execution order](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L705-L757)

## 3. Run the two laws with the same mission

Run the original and fixed versions on both hosts with the same initial conditions, trajectory and time step. Confirm the control law in each archive before comparing the pairs.

**QUADM example.** In the [ACSL](https://lafflitto.com/) Flight Stack build, select `__QUADM__` and `__MRAC_GEOMETRIC__` in `include/config/control_config.hpp` and set `SIMULATION_LOCKSTEP` to `1` in `include/config/global_config.hpp`. Build once on each host that will run the controller, from the [ACSL](https://lafflitto.com/) Flight Stack workspace root.

```bash
colcon build --packages-up-to acsl_flight
```

For each trial, add `"outer_adaptation_enabled": true` or `false` inside the existing `TRANSLATIONAL` object of the geometric MRAC gains JSON on the controller host. Keep all numerical gains identical, including the original x proportional gain of 18.50 if you previously changed it. Restart the node with `./utils/start_lockstep.sh` after each change. The setting is read when the controller starts.

| Run | Host running the [ACSL](https://lafflitto.com/) Flight Stack controller | Setting | Expected startup label |
|---|---|---|---|
| SIL-A | Workstation | `true` | `adaptive` |
| SIL-B | Workstation | `false` | `fixed-gain` |
| HIL-A | Companion computer | `true` | `adaptive` |
| HIL-B | Companion computer | `false` | `fixed-gain` |

Reset the simulated aircraft for each run. Keep the workstation mission at **SIL_HIL Default**, `quadm` / `mrac_geometric`, with the supplied `bean_trajectory0p2`, 0.001 s simulation step, and ROS domain 49. The handshake checks the platform and controller family. The new startup label and archived gain file identify the outer-loop law. [Flight-stack controller selection](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) · [Flight-stack lockstep handshake](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp)

## 4. Check which law actually executed

For the fixed case, verify that the force sent downstream equals the baseline and that the disabled adaptive states do not evolve. Inspect every active output and check the aircraft’s own allocation limits. In the enabled case, establish whether the adaptive force became nonzero.

**QUADM example.** Save each `MRAC_GEOMETRIC` run directory under its trial label. It contains `controller_log.log` and a `params/` copy of the gains JSON. In B, first verify that the archive contains `"outer_adaptation_enabled": false`. Then check the force identity below. Together these checks distinguish a working fixed-gain law from a run in which an older binary ignored the new setting. [Flight-stack log and parameter archive](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp)

| Question | Evidence in `controller_log.log` |
|---|---|
| Did B execute the intended law? | On all three axes, every `mu_adaptive … [N]` sample must be zero and `mu_I … [N]` must equal `mu_baseline … [N]`. For A, plot the adaptive force over time to see when adaptation contributed. |
| Did adaptation improve tracking on this maneuver? | Align runs by `Controller Time [s]` and check that the three `User Position` histories agree. Compute RMS and peak absolute errors of `Position` minus `User Position` on each axis. The logged `Error in x [m]` measures deviation from the reference model. |
| What did tracking cost in motor demand? | Compare the range of `Normalized Thrust 1 [-]` through `Normalized Thrust 4 [-]` for A and B. Use each `Thrust Motor … [N]` channel to count samples at the QUADM thrust limits (0.3 N and 18 N per motor at this revision), allowing for printed precision. |
| What did the target processor change? | Compare SIL-A with HIL-A and SIL-B with HIL-B. Report the 95th percentile and maximum of `Algorithm Execution Time [us]`. The timer ends before logging and excludes the ROS round trip. The lockstep client waits for each reply, so use a separate end-to-end measurement to assess a real-time deadline. |

Compare **A against B on each host** before interpreting differences between hosts. If the supplied controller produces little adaptive force on this maneuver, similar tracking is an informative result. The strongest check on the implementation is the force identity in B, which must hold whether the two trajectories visibly diverge or overlap. [QUADM mass and thrust limits](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp) · [Log field definitions](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp)

## 5. Cross-check against a separate implementation

The three snippets above modify the geometric controller directly in a disposable checkout. The [mass lab](Testing-with-an-Incorrect-Mass-Estimate) provides a second implementation under `LAB_QUADM`. Use a separate checkout for that exercise. With nominal mass, match **A to nominal-on** and **B to nominal-off**. Both settings should reproduce the same outputs on common inputs. In the [force calculation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L398-L410), returning before the baseline assignment would lose gravity compensation. Returning from the entire controller step would skip attitude control and allocation.

In an offline build, the three snippets were inserted into the current geometric source and compiled. The eight direct outputs matched the respective lab variants at every call for 1,521 samples at 10 ms and 15,201 samples at 1 ms. For the two **lab** directories you can check the archived switch, estimates and force components with the [kit](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip). Supply the fixed case first.

```bash
LAB="$HOME/quadm-lab"
read -r -p "Verified 1 ms steps per run " steps
python3 "$LAB/score_quadm.py" fixed --steps "$steps" nominal-off nominal-on
```

The scorer expects the lab gain filename and mass field. Use the signal checks in section 4 for manual `MRAC_GEOMETRIC` builds. If the enabled law produces zero adaptive force throughout, inspect the dead-zone signal. A separate prescribed input can establish whether the enabled path executes.

## Implementation references

- [Controller implementation](Controller-Implementation-Reference).
- [Repository map](Repository-Folder-Map).
- [Reference generation](Trajectory-and-Reference-Generation).

---

[← Previous · Reading material](Reading-Material) · [Next · Register a controller copy →](Registering-and-Testing-a-Controller-Copy)
