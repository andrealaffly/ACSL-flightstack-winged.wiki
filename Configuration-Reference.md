# Configuration reference

> [Home](Home) · [UAV control system architecture](Flight-Stack-Architecture) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main)

To reproduce a run, identify the **executable**, the **inputs read at startup** and the **source of the state and clock**. For example, changing `controller_rate` in the flight JSON will not slow down a SIL experiment. The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies the integration interval in that experiment. Changing the executable's controller, on the other hand, requires rebuilding it.

This guide follows [`main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main). The defaults below were checked on 18 December 2026 at `0ec7e6c`. Record the commit and local edits for the executable you use.

## 1. Where a change takes effect

| Change | File or program | When it takes effect |
|---|---|---|
| Aircraft, controller class, handshake names and active motor count | [`control_config.hpp`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) | Compile time. Rebuild the application. |
| Flight versus lockstep, output switch, UDP endpoints, projection switch and VIO mounting | [`global_config.hpp`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp) | Compile time. Rebuild after editing. |
| Aircraft geometry, nominal inertia, thrust limits and calibration | [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp) · [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp) · [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp) | Compile time. A change can affect multiple laws. |
| Flight schedule, external vision, weather and motor loss | [`flight_main_params.json`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json) | The flight program reads these at startup. Only some affect lockstep computations. |
| Local position reference | [Trajectory JSON files](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/acsl_flight/params/user_defined_trajectory) | The reader loads one file at startup. The flight build evaluates it. |
| Controller matrices and feature flags | [Per-controller gains](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/acsl_flight/params/control_algorithms) | The selected controller reads its own file when constructed. Restart the process after edits. |
| Simulation plant, initial conditions, reference and physics interval | [mission settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Configuration-Reference) | The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) loads them. In SIL/HIL it transmits the external controller's inputs. |
| ROS domain and launch environment | [Lockstep launcher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh) and [workstation setup](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) | Both processes must discover one another on the configured domain. |

The [startup code](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_main/flight_main.cpp#L53-L77) resolves paths relative to the workspace root. Run the application from the directory containing `src/` and `utils/`. A compiled executable alone does not contain the JSON inputs.

## 2. Platform, controller and mode selection

[`control_config.hpp`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) defines `SELECTED_PLATFORM` and `SELECTED_CONTROLLER`. The preprocessor binds the concrete type `_picked_controller_`, two lower-case keys and `motors_in_use`. Unsupported pairs produce a compile-time error. Use `__QRBP__`, `__QUADM__` or `__X8__` for the platform. See [aircraft and controller coverage](Aircraft-and-Controller-Coverage) for the roles of the supported laws.

| Platform | Controller macro | Key sent in the handshake | Header and implementation | Data |
|---|---|---|---|---|
| QRBP | `__PID_OMEGA__` | `pid_omega` | [`PID_OMEGA`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/PID_OMEGA/gains_PID_OMEGA.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA_logger.cpp) |
| QRBP | `__MRAC_OMEGA__` | `mrac_omega` | [`MRAC_OMEGA`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_logger.cpp) |
| QRBP | `__MRAC_OBSERVER__` | `mrac_observer` | [`MRAC_OBSERVER`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp) |
| QRBP | `__MRAC_GEOMETRIC__` | `mrac_geometric` | [`MRAC_GEOMETRIC`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_logger.cpp) |
| QUADM | `__PID__` | `pid` | [`PID_TD`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/PID/PID_TD.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/PID/gains_PID.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD_logger.cpp) |
| QUADM | `__MRAC_GEOMETRIC__` | `mrac_geometric` | [`MRAC_GEOMETRIC_TD`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) |
| QUADM | `__MRAC_GEOMETRIC_2L__` | `mrac_geometric_2l` | [`MRAC_GEOMETRIC_2L_TD`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD_logger.cpp) |
| QUADM | `__MRAC_GEOMETRIC_NA_EBCI__` | `mrac_geometric_na_ebci` | [`MRAC_GEOMETRIC_NA_EBCI_TD`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_NA_EBCI/gains_MRAC_GEOMETRIC_NA_EBCI.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD_logger.cpp) |
| QUADM | `__BACKSTEPPING_GEOMETRIC__` | `backstepping_geometric` | [`BACKSTEPPING_GEOMETRIC_TD`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_logger.cpp) |
| QUADM | `__NMPC__` | `nmpc` | [`NMPC_TD`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC/gains_NMPC.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_logger.cpp) |
| QUADM | `__NMPC_HYBRID__` | `nmpc_hybrid` | [`NMPC_HYBRID_TD`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_logger.cpp) |
| X8 | `__MRAC_GEOMETRIC__` | `mrac_geometric` | [`MRAC_GEOMETRIC_X8`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.hpp) · [Implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) | [Gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) · [Logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8_logger.cpp) |

### Example selection for the first SIL and HIL runs

In [`control_config.hpp`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp#L69-L74), the checked-in selection is `__QUADM__` and `__NMPC__`. Match the two selectors to the aircraft and controller in your external mission. For the QUADM geometric MRAC example use

```cpp
#define SELECTED_PLATFORM __QUADM__
#define SELECTED_CONTROLLER __MRAC_GEOMETRIC__
```

In [`global_config.hpp`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp#L64-L81), change the existing mode definition from 0 to 1.

```cpp
#define SIMULATION_LOCKSTEP 1
```

Rebuild from the workspace root in a prepared ROS 2 shell. Compare the actual keys printed by the lockstep server with the mission keys (`quadm` and `mrac_geometric` in this example). For the detailed procedure see [first SIL run](Running-in-SIL-for-the-First-Time) and [first HIL run](Running-in-HIL-for-the-First-Time). A flight build uses `SIMULATION_LOCKSTEP 0` and starts a different set of nodes.

### Other compiled switches

| Setting | Supplied value | Actual scope |
|---|---|---|
| `PUBLISH_ACTUATOR` | `true` | With `false`, the flight node still requests offboard mode and arming, runs the controller and publishes zero motor commands. This switch does not disable the lockstep response. |
| `USE_PROJECTION_OPERATOR` | `true` | Gates the main translational and rotational projection blocks of QRBP [MRAC_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp) and [MRAC_OBSERVER](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp). Other adaptive laws can invoke projection independently. |
| `TESTING_UDP_COMMUNICATION` | `false` | Selects the configured companion address. With `true` it selects the loopback test address. |
| `MOCAP_PORT` and `WEATHER_PORT` | 52000 and 53000 | UDP receive ports for the external data sources. These are separate from the ROS domain ID. |
| `VIO_MOUNT_ROLL_DEG`, `VIO_MOUNT_PITCH_DEG`, `VIO_MOUNT_YAW_DEG` | 0°, 30°, 0° | T265 mounting angles in degrees. The [adapter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/vio/vio.hpp#L98-L112) builds the transformations in radians. |

See [global definitions](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp#L54-L103) and the [flight output branch](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L410-L438). In particular, `PUBLISH_ACTUATOR=false` still leaves the mode and arming command path active.

## 3. Flight parameters and derived schedule

The [mission reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_params/flight_params.cpp#L43-L110) expects the following entries under `FlightMainParams`. The table is also a guide to which local values can explain a change in SIL or HIL.

| JSON field | Supplied value | Meaning in flight | Lockstep relevance |
|---|---|---|---|
| `arm_time` | 5 s | Threshold for the offboard and arm requests. | Read and checked with `start_time`. No arm sequence. |
| `min_thrust_after_arm` | 0.05 | Normalized idle command for active slots when enabled. | No idle state. |
| `start_time` | 10 s | Threshold for entering active control and origin of the local trajectory clock. | The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies time directly. |
| `user_defined_trajectory_file` | `takeoff_1meter.json` | Filename under `params/user_defined_trajectory/`. | The local file must load. The uploaded trajectory supplies the actual references. |
| `hover_after_trajectory_time_seconds` | 10 s | Duration of the hold between the final waypoint and scheduled landing. | The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) sets the simulated maneuver and end time. |
| `mocap` | `true` | Enables motion capture through the UDP receiver. | No vision node is started. |
| `vio` | `false` | Enables the T265 visual-inertial adapter. It cannot be combined with mocap in flight. | No camera node is started. |
| `weatherApp` | `false` | Enables environmental logging independently of the selected vision source. | No weather node is started. |
| `controller_rate` | 10 ms | Wall-timer period and nominal integration interval. The implied rate is 100 Hz. | `Handshake.step_size` is used instead. |

The reader requires `start_time > arm_time`. With both vision sources disabled it issues a warning and counts down before returning the parameters. This startup delay precedes creation of the flight timer. In flight the [sensor combination](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_bridge/flight_bridge.cpp) controls both the input nodes and, through the [odometry reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L54-L73), whether the initial heading is removed.

Let $`t_s`$ denote `start_time`, $T$ the final local waypoint time and $`T_h`$ the hover duration. [The reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_params/flight_params.cpp#L82-L96) calculates

```math
t_{\mathrm{land}}=t_s+T+T_h,\qquad
t_{\mathrm{touch}}=t_{\mathrm{land}}+4,\qquad
t_{\mathrm{end}}=t_{\mathrm{touch}}+2 .
```

The [takeoff file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/user_defined_trajectory/takeoff_1meter.json) gives $`T=4`$ s. The resulting thresholds are 14 s for hover, 24 s for landing, 28 s for the end of the landing polynomial and 30 s for the transition toward disarming. The [two constants](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_params/flight_params.hpp#L63-L68) are in seconds. These are scheduled events. They do not measure touchdown or certify disarm. See [the flight states](Flight-Stack-Architecture-and-Execution-Flow#5-normal-flight-timer-and-mission-state-machine).

### Motor effectiveness

The optional `MotorFailureParams` group defaults to disabled when absent. If present the reader extracts all four fields.

| Field | Supplied value | Interpretation |
|---|---:|---|
| `enabled` | `false` | Enables the multiplication in the output wrapper when true. |
| `motor_id` | 1 | One-based ID from 1 through 8. Select an active channel for the aircraft. |
| `failure_time_after_takeoff` | 17.0 s | Nonnegative threshold relative to the local trajectory start in flight, or to simulation time zero in lockstep. |
| `total_efficiency` | 0.5 | Remaining fraction from 0 to 1. A value of 0.5 halves the normalized command. |

With these values enabled, the [scaling helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_params/flight_params.hpp#L106-L121) would act at flight time 27 s or simulation time 17 s. A 15.2 s demonstration would finish before the event. This setting multiplies a normalized command after the controller logs it. For a simulated disturbance, use [the external-controller settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) to avoid applying a second loss inside the plant.

## 4. Trajectory and timing inputs

[`readTrajectoryConfig`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_params/flight_params.cpp#L188-L217) loads `waypoint_times` and `piecewise_polynomial_coefficients`. Each segment has three rows, in x, y, z order. The [flight evaluator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L63-L147) uses descending powers of the time measured from that segment's start. The separate `waypoints` field present in the files can be useful for inspecting them. Editing only that field leaves the coefficients unchanged.

All 36 supplied files have eight coefficients per row. The local landing polynomial starts at $`z=-1`$ m. Check the endpoint before combining a trajectory with that landing. For example, [`landing_1meter.json`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/user_defined_trajectory/landing_1meter.json) already ends near zero. The [frames and timing guide](Coordinate-Frames-Units-and-Timing) illustrates the consequence of appending another landing.

In lockstep, choose the trajectory on the [mission configuration page](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Configuring-Missions-and-Running-Batches). The simulation client sends both its cache for future-time queries and the current reference with each step. Compare the actual sample arrays when matching a simulation run to a flight.

## 5. Matrix encoding and startup checks

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 2, §2.8.3. The stability argument identifies the matrix and sign conditions to check. A test on a configuration file covers only the conditions it explicitly evaluates.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

For a scaled matrix the effective value is `scaling_coef × matrix`. The [fixed-size reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp#L216-L268) and [dynamic reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp#L614-L626) check the requested row and column counts. Preserve the nested arrays even for one row or one column. For example, the following [QUADM geometric MRAC gain](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) belongs under `TRANSLATIONAL`.

```json
{
  "KP_translational": {
    "scaling_coef": 1.0,
    "matrix": [[18.5, 0, 0], [0, 20.5, 0], [0, 0, 34.5]]
  }
}
```

The first effective diagonal entry is 18.5. In the same file, the first entry of `Gamma_x_translational` is 0.05 before its scale factor of 0.5, hence 0.025 afterward. Preserve both fields in the run record.

Ten implementations call `validateGains()`. The [shared checks](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/control_law_helpers.hpp#L148-L203) include positive definiteness, Hurwitz conditions and axiswise PID tests. The selected implementation decides which checks apply. For example, [geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L209-L245) checks distinct positive attitude weights and several positive-definite matrices. The two predictive implementations have their own parameter readers. A file accepted by one implementation cannot be assumed valid for another.

Use the [read-only matrix comparison](Controller-Parameters-and-Gain-Tuning#check-two-files-without-changing-them) to compare two archived geometric MRAC files. Record the effective values with the [trial identifier](Preserving-a-Flight-Stack-Experiment#one-record-per-trial).

## 6. PID and adaptive gain families

> **Theory.** [Chapters 3 and 4, §§3.6, 3.9 and 4.3–4.6](https://link.springer.com/book/9783032503237). Relate each gain to the reference dynamics, update rate, leakage or projection operator before changing it.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03)  
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04)

| Implementation | Blocks to inspect | What the blocks affect |
|---|---|---|
| [QUADM PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/PID/gains_PID.json) | Six root-level `KP`, `KI` and `KD` matrices for translation and rotation. | Three axes per 3 × 3 matrix. |
| [QRBP PID_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/PID_OMEGA/gains_PID_OMEGA.json) | `BASELINE` | Position and body-rate feedback. The JSON nesting differs from QUADM PID. |
| [QRBP MRAC_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json) and [MRAC_OBSERVER](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json) | `TRANSLATIONAL`, `ROTATIONAL`, `ROBUSTIFICATION` | Reference dynamics, feedback, adaptive rates, modulation and projection. The observer file additionally supplies `OBSERVER` and `DIFFERENTIATOR` settings. |
| Geometric MRAC on [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json), [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) and [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json) | `TRANSLATIONAL`, `ROTATIONAL`, `FILTERS` and `ROBUSTIFICATION` | Model and baseline gains, attitude weights, force and rate filter matrices and law-specific regressor dimensions. |
| [Two-layer MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json) | `KP_aux_translational`, `KD_aux_translational` and `Gamma_g_translational` | Auxiliary translational model and adaptive rate. The [initialization](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L190-L205) compares decay rates with those of the main reference model. |
| [NA-EBCI](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_NA_EBCI/gains_MRAC_GEOMETRIC_NA_EBCI.json) | `EBCI` | `use_error_bounding_control_input` is true. Separate bounds and regularization values apply to translation and rotation. |
| [Backstepping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json) | `BACKSTEPPING` | `use_constraint` is true. `s_max` is 0.5, `M_constraint` defines the metric and `Gamma_adap` is 9 × 9. |

In the ordinary QUADM geometric law the translational state and input adaptive-rate matrices are 6 × 6 and 3 × 3. QRBP geometric MRAC has a 4 × 4 `Gamma_Theta_translational` and a separate 2 × 2 `Gamma_Theta1_translational`. QRBP MRAC_OBSERVER has a 12 × 12 `Gamma_Theta_translational`. Reusing a block by name can therefore change its meaning or fail shape validation.

For an adaptive term, trace its [signed update](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/adaptive_laws.hpp), [dead-zone operator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/operators/deadzone_opertator.hpp) and [projection](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp). In the matrix-ball function the boundary expression uses the **squared** Frobenius norm. A configured `x_max` in that function is compared with the squared norm. The columnwise operator used by the backstepping law treats each column separately.

### Reading a gain file with its equations

Use the [implementation table](Controller-Implementation-Reference) to find the constructor and its checks. Follow the auxiliary dynamics in [two-layer MRAC](Two-Layer-MRAC), the bound and switch in [error-bounding inputs](Adaptive-Control-with-Error-Bounding-Control-Inputs), the constraint metric in [backstepping](Geometric-Adaptive-Backstepping) and the separate output matrices in [the QRBP estimators](Model-Reference-Adaptive-Observers-and-Differentiators). For [matrix projection](Classical-and-Robust-MRAC#4-weighted-matrix-projection) the effective radii are the square roots of `x_max` and `x_max + epsilon`. For [filter scaling](Command-Filters-and-Reference-Derivatives), read the matrices after multiplication by the JSON coefficient.

## 7. Coupled QUADM NMPC

The [NMPC gain file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC/gains_NMPC.json), [parameter reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L91-L117) and [compiled dimensions](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_members.hpp#L60-L69) define different parts of the problem.

| Group | Meaning |
|---|---|
| `HORIZON` | `dt_mpc = 0.03` s, up to 2 iterations, 6 line-search steps and regularization $`10^{-6}`$. Thirty compiled intervals span 0.9 s. |
| `COST` | `Q_diagonal` and `Qf_diagonal` are 1 × 12 rows for position, velocity, attitude error and body-rate error. `R_diagonal` is a 1 × 4 row for motor forces. |
| `DISTURBANCE` | `KI_translational` acts on integrated position error. `d_hat_max` is a 1 × 3 row with component limits of 3 m/s². |

The controller replans at each invocation. A 30 ms prediction interval can coexist with a 10 ms timer.

## 8. QUADM NMPC with hybrid MRAC

> **Theory.** [Chapter 9, §§9.2 and 9.4–9.6](https://link.springer.com/book/9783032503237). Separate the conditions for a jump in the reference state from the numerical limits on each prediction.
>
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

Read the [hybrid gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json) alongside the [compiled horizon sizes](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_members.hpp#L58-L69).

| Setting | Supplied value and meaning |
|---|---|
| `OUTER_NMPC` | 30 intervals of 0.02 s, spanning 0.60 s. Force planning uses 1.2–60 N thrust bounds and a 35° tilt limit. |
| `INNER_NMPC` | 20 intervals of 0.005 s, spanning 0.10 s. The attitude planner computes torque. |
| Both planners | Each uses 1 × 6 state-weight rows and a 1 × 3 input-weight row. Both enable `terminal_cost_from_lqr`. |
| `HYBRID` | Enabled. A 0.3 m position-error threshold and 1 s dwell govern the outer reset. `rho = 0.5` sets the reference-state jump. |
| `DISTURBANCE` and `ROBUSTIFICATION` | `use_nmpc_disturbance_estimate` and `use_dead_zone_emod` are false. The separate adaptive corrections remain part of the controller. |

The [inner solve test](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1029-L1053) runs at most once per controller call. A 10 ms timer offers at most 100 nominal solve opportunities per second even though the inner prediction grid uses 5 ms. Compare the [outer solve condition](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L519-L548) and the measured solve timestamps before interpreting results.

## 9. Preserving a configuration

Record `git rev-parse HEAD`, `git status --short` and `git submodule status --recursive` in the actual build directory. Keep the selected headers, local edits, executable hash and build output. The controller logger copies the mission and its own gain file. Preserve the trajectory contents separately. In SIL/HIL also retain the mission, revision, active frame option, time grid and network log if enabled.

Use the [manual run manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json) with [validation and benchmarking](Validation-and-Benchmarking). See [the repository map](Repository-Folder-Map) for compiled constants and [the first gain experiment](Your-First-Control-Experiment) for a controlled change.

---

[← Previous · Choose a controller](Choosing-a-Controller) · [Next · Define a reference trajectory →](Defining-a-Reference-Trajectory)
