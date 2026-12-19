# Flight stack architecture and execution flow

> [Home](Home) · [UAV control system architecture](Flight-Stack-Architecture) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main)

A controller computes the next command when something calls it. During flight, a periodic callback on the companion computer makes that call. During software-in-the-loop (SIL) or hardware-in-the-loop (HIL) simulation, a request from the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) makes it. This difference determines which clock, state and reference the controller sees.

For the feedback loops behind the call, see [UAV control system architecture](Flight-Stack-Architecture). For the other end of the service exchange, see [simulation architecture and execution flow](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulator-Architecture-and-Execution-Flow).

## 1. Two execution modes, one selected controller

| Responsibility | Flight · `SIMULATION_LOCKSTEP 0` | SIL and HIL · `SIMULATION_LOCKSTEP 1` |
|---|---|---|
| Schedule | [Control node](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp) wall timer | [Lockstep node](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp) handling one `Step` request |
| State | A single snapshot from the [PX4 reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp) | State in the current request |
| Reference | [Local polynomial, hold and landing](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp) | [Current request and uploaded trajectory](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep_trajectory/lockstep_trajectory.cpp) |
| Controller time | Seconds elapsed since control-node initialization, measured with its ROS clock | Simulation time in `Step.time` |
| Integration interval | `0.001 × controller_rate` seconds | `Handshake.step_size` seconds |
| Output | Offboard signal, vehicle commands and motor topic | `Step` response with eight normalized entries, sequence and validity flag |

The [global header](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp) selects the mode at compilation. The [controller header](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) binds `_picked_controller_` to one concrete class and supplies platform and controller keys and the number of active motors. The repository defaults are QUADM, NMPC and flight mode. To reproduce the geometric MRAC tutorial use [the simulation settings](Configuration-Reference#2-platform-controller-and-mode-selection) and rebuild.

```mermaid
flowchart TD
    A["Read mission and local trajectory"] --> B["Create flight bridge and run directory"]
    B --> C{"Compiled mode"}
    C -->|Flight| D["Odometry reader"]
    D --> E["Vehicle snapshot"]
    C -->|Flight| F["Control timer"]
    E --> F
    P["PX4 status"] --> F
    C -->|Lockstep| G["Service executor"]
    H["Model state, reference and time"] --> G
    F --> I["Controller update and run"]
    G --> I
    I --> L["Controller log"]
    I --> J{"Output path"}
    J -->|Flight| K["PX4 motor topic"]
    J -->|Lockstep| M["Step response"]
```

The two paths represent separate builds. Only one path runs in a given process. The controller call on the flight branch occurs during the `FLIGHT` phase.

## 2. Startup and object ownership

1. [`flight_main.cpp`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_main/flight_main.cpp#L45-L81) creates a `FlightConfigReader`. It reads `flight_main_params.json`, resolves its trajectory filename and constructs the parameters for the run. This happens before the mode-specific startup banner.
2. Main initializes ROS 2 and constructs [`flight_bridge`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_bridge/flight_bridge.cpp#L60-L83). The main routine keeps the parameters alive while the bridge and nodes use them. The bridge holds a [vehicle-state object and common run path](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_bridge/flight_bridge.hpp).
3. The [directory builder](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_bridge/flight_bridge.hpp#L193-L225) creates `./src/acsl_flight/flight_log/<platform>/<date>/flight_run_<time>/`. Controllers and sensor nodes receive this directory. A controller-specific child directory holds the controller log and copied settings.
4. The bridge selects the executors. The [flight node](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L44-L80) or the [lockstep node](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L50-L76) constructs the selected controller, which reads its gains and prepares its working memory and logger. The bridge then spins the executors and joins their threads when they return.

**Why a simulation can stop before the handshake.** The [parameter reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_params/flight_params.cpp#L43-L96) calls [`readTrajectoryConfig`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_params/flight_params.cpp#L188-L217) even in a lockstep build. A missing local file can prevent startup although the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies the trajectory used during the run. Start from the workspace root and retain a readable local mission, trajectory and gain file.

<a id="3-lockstep-execution-and-the-chrono-simulator"></a>

## 3. Lockstep execution in SIL and HIL

<a id="3-lockstep-execution-services-own-the-schedule"></a>

In SIL, both processes run on one workstation. In the HIL setup used here, the server runs on the physical companion computer and the workstation simulates the aircraft. The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) owns the simulation clock, vehicle dynamics and trajectory. In each case, [`init_lockstep()`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_bridge/flight_bridge.cpp#L753-L791) creates one service executor. It omits the flight timer, PX4 interface and sensor nodes.

```mermaid
sequenceDiagram
    participant C as Model client
    participant S as Flight stack server
    participant K as Controller
    C->>S: Handshake with keys and step size
    S-->>C: Acceptance and compiled identity
    loop Ordered trajectory chunks
        C->>S: Sample triples and first index
        S-->>C: Upload result
    end
    loop Each simulated step
        C->>S: Sequence, time, state and reference
        S->>K: Update state and reference
        S->>K: Run with agreed interval
        K-->>S: Normalized motor commands
        S-->>C: Sequence, status and commands
        C->>C: Advance the simulated aircraft
    end
    C->>S: Finish with sent count
    S-->>C: Computed count and status
```

The [SIL and HIL lockstep reference](SIL-and-HIL-Lockstep-Reference) follows the four messages in order. It gives a worked current-versus-cache example and shows why equal final counts can coexist with repeated or failed steps. Check the [simulation client](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) alongside this server.

### What each service establishes

| Service under `/acsl_lockstep/` | What the flight stack checks and does | What to compare on the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) |
|---|---|---|
| [`handshake`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Handshake.srv) | [Compares](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L82-L138) protocol version 3 and the exact platform and controller keys. Accepts a finite positive `step_size`. A new run after computation has begun requires a fresh server. | Compare the intended configuration with the server's returned keys. Check attitude convention, executable and gains separately. |
| [`trajectory`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Trajectory.srv) | [Allocates the cache](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L143-L218) on the first chunk. Requires an ordered upload with the same total and eight flattened arrays of three values per sample. A first index of zero restarts the upload before stepping. | Sample `i` represents time `i × dt`. Match the upload spacing to the simulation step as specified by the interface. |
| [`step`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv) | [Requires the handshake and a complete cache](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L223-L310). Loads the sample, runs the controller, scales an affected motor if configured, echoes the sequence and reports whether all output entries are finite. | Check every reply and its sequence. A jump causes a warning. A repeated request may run the controller a second time and advance its memory. |
| [`finish`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Finish.srv) | [Compares the received and computed counts](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L315-L335) after handshake and schedules shutdown 500 ms later. | Compare the counts, successful responses and time history. Even a computation returning nonfinite outputs increments the computed count. |

The first upload supplies the cache interval. The server does not compare that interval with the handshake step or enforce identical intervals on subsequent chunks. Preserve both values with the run.

### Tracking one step

For a request at time $`t_k`$, the server stores all eight reference triples before calling `update`. The [reference adapter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep_trajectory/lockstep_trajectory.cpp#L55-L73) returns the live reference when the queried time equals $`t_k`$. For a different time, such as an optimizer's preview, it rounds the requested time divided by the cache interval and clamps the index to the available sample range.

For example, suppose `dt = 0.001` s and the current request is at 2.000 s. A present-time lookup uses `Step`. A query at 2.030 s uses cached sample 2030, provided that sample exists. Near the end of the mission an out-of-range future query returns the final cached sample. The preview needs no additional network transaction.

Follow [the SIL and HIL instructions](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) for the client settings, [its interface reference](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) for the matching service definitions, and the [SIL](Running-in-SIL-for-the-First-Time) or [HIL](Running-in-HIL-for-the-First-Time) tutorial for this server.

## 4. Normal-flight input routing and concurrency

[`flight_bridge::init()`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_bridge/flight_bridge.cpp) chooses the sensor configuration from `mocap`, `vio` and `weatherApp`. The first two select at most one source of external vision. Weather logging is independent.

| Node or service | Responsibility | Requested CPU |
|---|---|---:|
| Odometry | Receives PX4 estimates and updates the shared snapshot. | 0 |
| Control | Processes the flight timer and PX4 status. Owns the controller. | 1 |
| Optional mocap or VIO | Supplies external vision to PX4. | 2 |
| Optional weather receiver and UDP I/O contexts | Service the configured environmental and network streams. | 3 |

This gives six accepted combinations. [Both combinations with mocap and VIO together](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_bridge/flight_bridge.cpp#L735-L748) terminate startup. The bridge configures and activates the selected lifecycle nodes and requests scheduling and processor affinity for the worker threads. Actual priorities, timing and processor load are properties of the running system.

### A consistent sample can still be old

The [odometry reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L145-L199) rejects nonfinite position, velocity, quaternion or body-rate values. It reports changes to the estimator reset counter. The [state writer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vehicle_class/vehicle_class.cpp#L39-L112) surrounds the individual stores with a sequence count. A reader retries if a write overlaps the read. Thus the [control callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L388-L412) obtains one consistent state object for the call, while it obtains the control time independently.

When no new message arrives, a later timer tick can read the same state again. The callback does not demand a new odometry message on each tick or check a maximum age. See [sensor processing and initialization](Sensor-and-State-Estimation-Reference) for how offsets and timestamps enter the snapshot.

## 5. Normal-flight timer and mission state machine

The [control timer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L44-L98) is a wall timer. At the start of a callback the node updates elapsed time using its ROS clock. The [mission state machine](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L298-L382) executes one branch per callback.

```mermaid
flowchart TD
    A["PREARM"] -->|Arm time reached| B["IDLE"]
    B -->|Start time reached| C["FLIGHT"]
    C -->|End time reached| D["DISARMING"]
    D -->|Disarmed status| E["RETURN_MANUAL"]
    D -->|Await status| D
    E -->|Manual status| F["DONE"]
    E -->|Await status| E
```

For the [supplied mission](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json), the node requests offboard mode and arming at 5 s, changes to `FLIGHT` at 10 s and reaches the end threshold at 30 s. On an ideal 10 ms grid the 10.00 s callback still publishes idle commands. The first control calculation occurs at 10.01 s. The callback reaching 30 s still computes the controller output before changing state.

A missing armed/offboard report produces a warning at the scheduled start. The application still enters `FLIGHT`. At the end, the node waits for a reported disarm before requesting manual mode and for manual status before entering `DONE`. The state names describe the companion software. Use [the PX4 interface reference](Actuator-Command-and-PX4-Interface-Reference) to distinguish application transitions from vehicle confirmations.

## 6. The controller call and the selected NMPC path

The [flight caller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L388-L438) and [service caller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L266-L307) use the same ordering. They pass time, position, velocity, a scalar-first quaternion, Euler angles and body angular velocity to `update(...)`. Then `run(h)` computes the response and the caller reads `get_t1()` through `get_t8()`.

For the supplied [QUADM NMPC implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp), `update` also obtains the current user reference. The controller forms a disturbance estimate from the position-error integral, [samples a prediction horizon](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L251-L288), solves for a sequence of four motor forces and converts the first force command for each motor into a normalized output. The [geometric MRAC tutorial controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) first computes a force and desired rotation, then a body torque and a motor allocation. Both satisfy the same calling convention.

## 7. Numerical state and logging phases

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 2, §2.2 and Appendix J, §§J.1–J.3. Compare a state derivative, its integration over one interval and the instant at which a logged quantity was evaluated.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

The main controller callbacks pack derivatives computed earlier in the tick. For finite, fully assigned entries the Runge–Kutta stages see the same derivative. The effective update for this memory is $`y_{k+1}=y_k+h d_k`$, up to roundoff. See the [integral example](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L218-L237) and the [stored filter derivatives](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/command_filter.hpp#L134-L145). The [QRBP observer’s additional estimator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L564-L628) instead reevaluates its dynamics at intermediate states. Optimizer prediction intervals are another distinct quantity.

The controller logs its working variables during `run`. A command logged there precedes the caller's failure scaling and flight output switch. A row can contain working values loaded before integration even if the log write follows the integration call. Check the selected logger when interpreting individual fields.

## 8. Output boundaries

- In flight the wrapper publishes the direct-actuator heartbeat and either the controller outputs with optional loss scaling or zero commands. PX4 handles physical outputs.
- In lockstep the wrapper returns the normalized array to the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) after applying configured loss scaling. The flight output switch and mission sequencing are outside this path.

For comparison, keep the [time origins](Coordinate-Frames-Units-and-Timing), [motor records](Actuator-Command-and-PX4-Interface-Reference), [simulation results](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) and [flight-stack settings](Configuration-Reference) together. Confirm that both experiments used the same input before interpreting a tracking difference.

---

[← Previous · Repository map](Repository-Folder-Map) · [Next · Frames, units and timing →](Coordinate-Frames-Units-and-Timing)
