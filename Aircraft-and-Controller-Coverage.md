# Supported aircraft and controllers

> [Home](Home) · [UAV control system architecture](Flight-Stack-Architecture) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

The [flight-stack selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) registers **12 platform and controller combinations**. Choose the aircraft first. For example, `mrac_geometric` is available on all three aircraft, and each selection has its own source, tuning and motor allocation.

The [project history](Milestones-of-the-Flight-Stack) dates the introduction of several selections. To compare the same law across airframes, start with the [QUADM and X8 gain calculation](Controller-Parameters-and-Gain-Tuning#read-the-effective-matrix).

## Aircraft geometry and motor order

![QRBP with two wings and four rotors, QUADM with four single rotors, and X8 with four pairs of counter-rotating rotors. Numbers identify mixer rows.](images/architecture/aircraft.png)

The drawings look down the positive body $z$ axis, with $x$ forward and $y$ right. QRBP is shown in its quadrotor frame. The numbers count **software mixer rows from 1**. The positions follow the roll and pitch signs for an upward force. Teal and rust blades identify positive and negative coefficients in the yaw column, respectively. On X8 each pair shares a horizontal location and has opposite yaw coefficients. Pair order does not specify which propeller is physically above the other.

[QRBP mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L282-L312) · [QUADM mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L192-L223) · [X8 mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp#L180-L233) · [Aircraft descriptions and parameters](Adding-a-New-Aircraft#aircraft-already-in-the-flight-stack)

The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) lists [`qrbp` and `tailsitter` separately](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Supported-Platforms-and-Controllers). QRBP describes a tailsitter airframe here. Its flight-stack key is `qrbp`. Check actual wiring and the channel map independently of these illustrations.

## Aircraft × controller

A linked entry opens the implementation selected for that aircraft. A dash means that `control_config.hpp` has no selection for the pair. The table records software availability. Flight experience and simulation support must be established for the specific pair and revision.

| Controller key | QRBP · quadrotor biplane | QUADM · quadcopter | X8 · eight motors |
|---|---|---|---|
| `pid` | — | [PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp) | — |
| `pid_omega` | [PID with body-rate feedback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp) | — | — |
| `mrac_omega` | [Body-rate MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp) | — | — |
| `mrac_observer` | [MRAC with parallel estimators](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) | — | — |
| `mrac_geometric` | [Wing aerodynamics](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp) | [Quadcopter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) | [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) |
| `mrac_geometric_2l` | — | [Two-layer MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp) | — |
| `mrac_geometric_na_ebci` | — | [Error-bounding input](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp) | — |
| `backstepping_geometric` | — | [Geometric backstepping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp) | — |
| `nmpc` | — | [Coupled NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp) | — |
| `nmpc_hybrid` | — | [NMPC with hybrid MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp) | — |
| **Registered combinations** | **4** | **7** | **1** |

The selector on `main` specifies **QUADM with NMPC**. The running example in the [first SIL experiment](Running-in-SIL-for-the-First-Time) uses **QUADM with geometric MRAC**. Both the controller and the execution mode must be selected before building that experiment. See the [configuration reference](Configuration-Reference) for the exact definitions.

## What runs in each selection

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 3, 7 and 8, §§3.8, 7.4 and 8.3. An adaptive correction, an auxiliary error model and an observer serve different purposes. Use their inputs and outputs to tell them apart in the table.
>
> **Lecture slides (PDF)** · [Ch. 3](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [Ch. 7](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf) · [Ch. 8](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf)  
> **MATLAB examples** · [Ch. 3](https://adaptiveexamples.com/#ch03) · [Ch. 7](https://adaptiveexamples.com/#ch07) · [Ch. 8](https://adaptiveexamples.com/#ch08)

### QRBP

The QRBP carries two wings. The [aerodynamic routines](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp) provide the flight variables and load terms used by the QRBP control laws.

- [`pid_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp) generates a translational command and follows a desired angular velocity. It provides a baseline for comparison with rate-based adaptation.
- [`mrac_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp) combines translational and angular-rate reference models with adaptive terms. The translational regressors include drag, side-force and lift directions.
- [`mrac_observer`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) adds four adaptive observers and four differentiators. The controller continues using the measured state while the additional estimates are integrated and logged. See [the estimator signal path](Sensor-and-State-Estimation-Reference#6-controller-internal-estimates-and-filters).
- [`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp) represents orientation by a rotation matrix and accounts for wing forces, including a regressor transformed by a direction cosine matrix.

The QRBP rate-feedback selection is `pid_omega`. The plain `pid` key belongs to QUADM. Older QRBP examples using `pid` or `mrac_pid` describe retired selections.

### QUADM

| Selection | Research question | Distinguishing mechanism |
|---|---|---|
| [`pid`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp) | What tracking can fixed gains achieve? | Position PID, desired Euler angles and filtered derivatives, followed by a rotational controller. |
| [`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) | How do the adaptive corrections change tracking? | Translational and angular-rate models, geometric attitude error and a rigid-body feedforward torque. |
| [`mrac_geometric_2l`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp) | How can a separate transient-error model shape adaptation? | An auxiliary translational model and additional adaptive terms. The second layer is distinct from the physical inner and outer loops. |
| [`mrac_geometric_na_ebci`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp) | How does adding an error-bounding input change the two loops? | The `EBCI` group configures the translational and rotational contributions. |
| [`backstepping_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp) | How does the rotational law handle a constraint on the angular-rate tracking error? | A rotation logarithm, virtual rate and optional barrier. The translational law remains adaptive. |
| [`nmpc`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp) | What happens when the optimizer selects four forces jointly? | A coupled prediction and a bounded disturbance estimate based on integrated position error. |
| [`nmpc_hybrid`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp) | How do predictive planning and adaptive corrections interact? | Separate force and torque plans, adaptive corrections and an optional jump of the translational reference state. |

### X8

[`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) uses the X8 inertia, nominal mass and [eight-row mixer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp). All eight motor slots are active. To compare this implementation with QUADM, keep track of the changes in allocation, calibration and [gain matrices](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) as well as the change in plant.

For equations and state counts, open the [implementation reference](Controller-Implementation-Reference). On QUADM compare [two-layer MRAC](Two-Layer-MRAC), [error-bounding inputs](Adaptive-Control-with-Error-Bounding-Control-Inputs) and [geometric backstepping](Geometric-Adaptive-Backstepping). On QRBP see how [the eight parallel estimators](Model-Reference-Adaptive-Observers-and-Differentiators) relate to measured-state control.

## Platform-specific behavior

| Model property | [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp) | [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp) | [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp) |
|---|---:|---:|---:|
| Platform key for lockstep | `qrbp` | `quadm` | `x8` |
| Nominal mass in kg | 1.68817748 | 1.28941154 | 1.54952076 |
| Active motors | 4 | 4 | 8 |
| Allocation matrix | 4 × 4 | 4 × 4 | 8 × 4 |
| Minimum per-motor force in N | 0.3 | 0.3 | 0.6275 |
| Maximum per-motor force in N | 18 | 18 | 9.9 |

QRBP uses `ZEDF9P=1` in the supplied model. Setting it to zero selects the alternative mass of 1.66037326 kg and corresponding inertia data. Force limits apply to the controller’s motor-force path. The idle setting, failure scaling and zero commands are applied at different points in the [actuator interface](Actuator-Command-and-PX4-Interface-Reference).

## Choosing a pair for SIL or HIL

1. Use the [platform and controller guide](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Supported-Platforms-and-Controllers) to identify the available airframes and experiment settings. Native MIL coverage can differ from the available external-controller choices.
2. Match the lower-case `platform_of_choice` and `controller_of_choice` emitted by the [flight-stack selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp). Confirm the chosen host has the intended lockstep build.
3. Check the attitude convention, active motor count and order, trajectory and time grid separately. A [successful handshake](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Handshake.srv) verifies only part of this agreement.

The [configuration table](Configuration-Reference#2-platform-controller-and-mode-selection) links each C++ type to its gains and logger. For a new pairing, see [porting to another aircraft](Porting-a-Controller-to-Another-Aircraft) and [adding an aircraft](Adding-a-New-Aircraft).

### Interpreting a matching name

[the native controller table](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Supported-Platforms-and-Controllers) and the external flight-stack selector describe different executables. For QRBP the four flight-stack names also occur in the platform table for native simulation. For QUADM the two lists share six names, with `pid` absent from the client’s QUADM row. For X8 the shared selection is `mrac_geometric`. This gives eleven matching aircraft and controller names across the twelve flight-stack rows. It does not measure numerical agreement or count completed lockstep tests.

[The SIL and HIL setup guide](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) describes an older flight-stack revision for `mrac_geometric_2l`. The [current QUADM selection](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) and [two-layer source](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp) include it. Verify the actual client and server revisions for an experiment.

---

[← Previous · Milestones of the flight stack](Milestones-of-the-Flight-Stack) · [Next · Choose a controller →](Choosing-a-Controller)
