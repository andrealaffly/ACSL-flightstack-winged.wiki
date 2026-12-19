# Actuator commands and the PX4 interface

> [Home](Home) · [UAV control system architecture](Flight-Stack-Architecture) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main)

A QUADM log shows 3.16 on one column and 0.27 on another. Both numbers can describe the same motor at the same instant. The first is a thrust in newtons. The second is the command obtained from the platform’s calibration polynomial. A third value may appear at the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) if the experiment emulates a loss of motor effectiveness.

Use the [aircraft and controller table](Aircraft-and-Controller-Coverage) to identify the selected implementation. The example below follows a QUADM command through allocation, conversion and delivery.

## 1. Output routes and quantities

| Stage | Quantity | Where to look |
|---|---|---|
| Control | Collective thrust $T$ in N and body moments $`\tau_x,\tau_y,\tau_z`$ in N·m, or a vector of individual motor forces | [QUADM PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp) and [standalone NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp) |
| Allocation and limits | Requested motor force $`f_i`$ and bounded force $`\bar f_i`$ in N | Selected controller and platform header |
| Normalization | Dimensionless $`u_i=P(\bar f_i)`$ | [QUADM coefficients](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L175-L187) and controller getters |
| Flight | Heartbeat, vehicle command and motor topics | [PX4 publication functions](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L100-L182) |
| SIL or HIL | Sequence number, success flag and an eight-element array | [Step response](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv) and [service implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L280-L307) |

Here $i$ is a **logical motor number starting at 1**. Before comparing records, write down the aircraft, controller and corresponding column order. A row of a mixing matrix identifies a software channel. Physical placement and wiring require a separate aircraft-specific mapping.

## 2. From controller output to motor forces

[See a numerical pitch allocation](Inner-Loop-Attitude-Control#follow-a-pitch-moment-to-four-motors) and [compare the mixer row conventions](Aircraft-and-Controller-Coverage#aircraft-geometry-and-motor-order) before mapping indices across aircraft.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §3.11.4.1. The plant equations use a net force and moment. Check how the allocation and the rotor limits below determine which net inputs can be produced.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

In the forward–right–down body convention, a positive collective magnitude produces thrust along the negative body $z$ axis in the multirotor model. For an implementation that forms a wrench, the platform matrices give

```math
f_i=\frac{1}{n}\left(T+s_{ix}\frac{\tau_x}{L_y}
+s_{iy}\frac{\tau_y}{L_x}+s_{iz}\frac{\tau_z}{c_T}\right).
```

Here $n$ is the motor count, $`L_x`$ and $`L_y`$ are the two arm dimensions in metres and $`c_T`$ is `CT_MOTOR`. Each triplet below gives the signs in **roll, pitch, yaw** order.

| Matrix row / motor | [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L289-L315) and [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L199-L225) | [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp#L192-L236) |
|---|---|---|
| 1 | `− + +` | `− + +` |
| 2 | `+ − +` | `+ + −` |
| 3 | `+ + −` | `+ − +` |
| 4 | `− − −` | `− − −` |
| 5 | — | `+ + +` |
| 6 | — | `− + −` |
| 7 | — | `− − +` |
| 8 | — | `+ − −` |

A simple check is to hold $T$ fixed and increase only $`\tau_x`$. QUADM rows 2 and 3 increase by the same amount that rows 1 and 4 decrease, until a limit binds. A yaw-only perturbation separates rows 1 and 2 from 3 and 4. Check each column independently because a collective-only test gives no information about permutations.

[Standalone NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L497-L527) uses individual forces from the first optimized input and recovers the wrench through the inverse matrix. It also uses the forward matrix for its reference inputs. Applying the mixer again to the optimizer output would mix forces twice. [Hybrid NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1488-L1520) forms the final command through the forward mixer. Inspect the final allocation separately from any constraints used in the prediction model.

## 3. Force limits and command normalization

| Platform | $`L_x`$ (m) | $`L_y`$ (m) | $`c_T`$ | Interval per motor (N) | Command polynomial |
|---|---:|---:|---:|---:|---|
| [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp) | 0.097509 | 0.110688 | 0.1017 | 0.3 to 18 | [Coefficients](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L269-L281) |
| [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp) | 0.09667602 | 0.11074982 | 0.1017 | 0.3 to 18 | [Coefficients](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L175-L187) |
| [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp) | 0.0881269 | 0.1083450 | 0.1 | 0.6275 to 9.9 | [Coefficients](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/x8/x8.hpp#L163-L175) |

For the controller path, limit each motor force and evaluate the eight coefficients in descending powers. The polynomial represents a calibration. Dividing by maximum thrust would give a different result.

```math
\bar f_i=\min(f_{\max},\max(f_{\min},f_i)),\qquad
u_i=\sum_{j=0}^{7}a_j\,\bar f_i^{\,7-j}.
```

For a level QUADM with zero moments and $`T=mg`$, the [platform constants](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L60-L77) give $`1.28941154(9.81)/4=3.1623`$ N per motor. The polynomial gives approximately **0.2717**. At 0.3 N and 18 N it gives approximately 0.0440 and 0.9800. These are calculation checks. The flight node supplies idle and zero commands separately. The publication function itself applies no additional range clamp.

## 4. Normal PX4 message interface

| Topic | Direction at the flight stack | Function |
|---|---|---|
| `/fmu/in/offboard_control_mode` | Publish [OffboardControlMode](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/OffboardControlMode.msg) | `direct_actuator` is true. The position, velocity, acceleration, attitude, body-rate and thrust-and-torque flags are false. |
| `/fmu/in/vehicle_command` | Publish [VehicleCommand](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleCommand.msg) | Request Offboard or Manual with `VEHICLE_CMD_DO_SET_MODE`, or arm/disarm with `VEHICLE_CMD_COMPONENT_ARM_DISARM`. |
| `/fmu/in/actuator_motors` | Publish [ActuatorMotors](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/ActuatorMotors.msg) | Copy `get_t1()` through `get_t8()` or substitute idle or zero values. |
| `/fmu/out/vehicle_status` | Subscribe to [VehicleStatus](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleStatus.msg) | Store the latest arming and navigation states and whether any status has arrived. |

The [mode constants](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/px4_defines.hpp) and [publisher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L100-L182) give `(param1, param2)=(1,6)` for Offboard and `(1,1)` for Manual. Arm and disarm use `param1` equal to 1 and 0 respectively. Source and target system and component identifiers are 1. The message is marked external. This path uses a topic even though a [service definition](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/srv/VehicleCommand.srv) also exists.

Motor $i$ maps to `control[i-1]`. The node writes indices 0–7, with unused controller slots normally zero for a four-motor aircraft. Indices 8–11 retain the message initialization values. The node sets `reversible_flags=0` and timestamps in microseconds from the ROS clock. It does not fill `timestamp_sample` separately. The message definition describes the range $`[-1,1]`$ and identifies NaN as a disarmed output. **Publishing zeros and confirming disarm are different events.**

### Trace a recorded flight callback

1. Locate the [status subscription and publishers](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L53-L80). The status subscription uses the sensor-data QoS profile with history depth 5. Preserve the receive time and the message time alongside the current state.
2. Follow the [control callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L388-L437). It takes one vehicle-state snapshot, reads the control clock, invokes the law and publishes the heartbeat. In the enabled path it copies eight outputs, applies the optional loss and publishes the motor message. In the disabled path it publishes zeros.
3. Compare the raw controller row with a capture of `/fmu/in/actuator_motors`. On QUADM geometric MRAC, fields 98–101 correspond to software slots 1–4 before any change. On X8 they are fields 102–109 for slots 1–8. Use the [full dictionary](Logging-and-Data-Reference) for another implementation.
4. Reconcile the FCU record with the command and its operating mode. The [message definitions](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/px4_msgs/msg) describe the fields in this source tree. Confirm that the onboard firmware and bridge use compatible definitions and routing. A controller record has no evidence of firmware acceptance or actual thrust.

## 5. Flight sequencing and output substitution

With the [checked-in mission](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json), the [timer callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L298-L382) performs the current state’s output before changing states.

| State | Output and transition |
|---|---|
| `PREARM` | Heartbeat and zeros. At or after 5 s, request Offboard and arm once, then enter `IDLE`. |
| `IDLE` | Heartbeat and 0.05 on active slots when enabled. At or after 10 s the node warns if armed Offboard status is missing and enters `FLIGHT` even in that case. |
| `FLIGHT` | Compute, log and publish. The callback reaching the end threshold still computes a command before entering `DISARMING`. |
| `DISARMING` | Heartbeat and zeros. Retry disarm until the stored vehicle status reports disarmed. |
| `RETURN_MANUAL` | Heartbeat and zeros. Request Manual until the stored navigation state reports Manual. |
| `DONE` | The timer ceases these publications. Process lifetime is a separate concern. |

The [retry logic](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L276-L293) uses a [0.5 s interval](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/control.hpp#L142-L154). The [status checks](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L207-L232) use the latest received values without a separate age test. Missing status can therefore prevent completion. At takeoff the check only reports a warning.

**`PUBLISH_ACTUATOR=false` still permits mode and arm requests.** It substitutes zero motor messages in idle and active flight. The [controller call and logging path](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L388-L440) still runs. This switch provides no isolation from a connected aircraft.

### Example at the state transitions

With callbacks exactly on a 10 ms grid, 5.00 s still sends zero motors, 5.01 s is the first idle output, 10.00 s still sends idle and 10.01 s is the first computed command. The 30.00 s callback computes the final command. At 30.01 s the node publishes zeros and checks for disarm. With another grid, identify the first callback at or beyond each threshold and then the following callback. Record the actual mode and arming messages independently of this example.

The [reviewed state machine](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L305-L383) contains no separate age check for status and no flight-state transition driven by loss of armed Offboard status. The warning at the start threshold is especially important when interpreting logs. A `FLIGHT` row identifies an internal software state. Check timestamped [vehicle status](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleStatus.msg) for the aircraft state.

## 6. Lockstep motor response

In SIL and HIL, the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies state, reference, time and step size. After an accepted handshake and the required trajectory upload, [the service](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L220-L308) calls the selected controller, copies all eight normalized outputs, applies any configured loss and tests the results for finiteness. Match the echoed `seq` to the request and require `ok=true` before treating a reply as a valid command. A finite value can still be outside an expected calibration range.

This branch bypasses the PX4 mission states and the flight publication switch. See [the client lockstep reference](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) for the client and [SIL and HIL simulations](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) for where each process runs.

The [flight-stack lockstep reference](SIL-and-HIL-Lockstep-Reference) explains requests before readiness, duplicates and nonfinite responses. The latter can leave a nonfinite slot in the reply and still increment the count. Compare the ordered `Step` pairs with the actual simulation input. Use the `Finish` count as a separate reconciliation check.

## 7. Motor-failure emulation

The [failure helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_params/flight_params.hpp#L112-L122) multiplies slot `motor_id - 1` by `total_efficiency` after the chosen delay. The [default configuration](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json) disables this operation. With the example fields enabled, motor 1 would be multiplied by 0.5 at 17 s after the flight reference starts, or 27 s on the supplied flight schedule. Lockstep uses request time directly. A 15.2 s simulation would finish before that event.

In the hover calculation, the outgoing value would change from 0.2717 to about 0.1359. Because the calibration is nonlinear, this calculation alone does not establish a 50% change in force. Compare [controller logging](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) with a recorded motor message or the corresponding [simulation network log](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulation-Logs-Reference). Check whether the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) also applies an efficiency change before interpreting the combined effect.

The [parameter reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_params/flight_params.cpp#L66-L78) accepts software IDs 1–8. The [helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_params/flight_params.hpp#L112-L120) uses the corresponding zero-based array index. Verify that the selected slot belongs to the airframe. Multiplying an unused zero slot has no visible effect on the active motors. The [flight call](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L417-L436) applies the loss only to enabled computed outputs. The [service callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L281-L306) applies it to the reply independently of the flight publication switch. A downstream loss model can change the signal again.

## 8. PX4 deployment and evidence boundaries

A controller log shows a computed command. A topic capture or service record shows what crossed the interface. A [vehicle status](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleStatus.msg) sample identifies a reported mode and arming state. Determining what an individual motor actually produced requires downstream evidence. This control node does not consume [command acknowledgments](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleCommandAck.msg) or measured rotor thrust.

See also [execution flow](Flight-Stack-Architecture-and-Execution-Flow), [sensors and state estimation](Sensor-and-State-Estimation-Reference) or the [tracking comparison](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight).

---

[← Previous · Controller implementation](Controller-Implementation-Reference) · [Next · SIL and HIL lockstep →](SIL-and-HIL-Lockstep-Reference)
