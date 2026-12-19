# Sensor and state estimation reference

> [Home](Home) · [UAV control system architecture](Flight-Stack-Architecture) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main)

Which position did the controller actually use? A motion-capture packet, a PX4 odometry estimate, a value in the controller's working frame and an adaptive observer output can all represent position. They come from different stages of the calculation. Start with the source of the state for the selected execution mode.

## 1. Two state-input paths

In flight the companion can send motion capture or visual-inertial odometry to PX4. The controller then reads the estimate returned by PX4. In SIL and HIL the server receives a state directly from the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki).

```mermaid
flowchart TD
    M["Motion capture"] --> V["External vision topic"]
    T["T265 visual odometry"] --> V
    V --> P["PX4 estimator"]
    H["Onboard measurements"] --> P
    P --> O["PX4 vehicle odometry"]
    O --> R["Validity and frame conversion"]
    R --> S["Vehicle snapshot"]
    S --> F["Flight control timer"]
    F --> U["Controller update"]
    C["Client Step request"] --> L["Lockstep callback"]
    L --> U
```

Motion capture and T265 are alternative inputs. The flight timer and the lockstep callback represent mutually exclusive builds. The diagram shows where measurements can enter. Which external signals PX4 actually fuses depends on the installed firmware and estimator configuration.

| `mocap` | `vio` | External source in flight | Position origin | Initial heading |
|---|---|---|---|---|
| `false` | `false` | No companion vision source | Translated | Retained |
| `true` | `false` | UDP motion capture | Translated | Removed |
| `false` | `true` | T265 pose stream | Translated | Removed |
| `true` | `true` | [Rejected by the flight bridge](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_bridge/flight_bridge.cpp#L735-L748) | — | — |

`weatherApp` independently enables a weather logger. The [mission file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json) enables mocap and disables both VIO and weather. The [lockstep executor](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_bridge/flight_bridge.cpp#L753-L791) bypasses these nodes.

## 2. The state that reaches a controller

[`controlNode::compute_and_publish_control`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L388-L412) reads the [shared vehicle object](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/vehicle_class/vehicle_class.hpp) and passes the following arguments to the selected controller. The [lockstep caller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L266-L282) constructs the same argument sequence from the incoming request.

| Argument group | Flight source | Lockstep source | Units |
|---|---|---|---|
| Time | Elapsed control time | `time` | s |
| Position | Corrected `position[0..2]` | `x, y, z` | m |
| Velocity | Inertial velocity in the working axes | `vx, vy, vz` | m/s |
| Quaternion | Corrected `q[0..3]`, scalar first | `q0, q1, q2, q3` | dimensionless |
| Euler angles | Derived by the reader | `roll, pitch, yaw` | rad |
| Angular velocity | Body components of `angular_velocity` | `p, q, r` | rad/s |

`pixhawktime` accompanies the stored odometry. The controller receives elapsed control time as its first argument. It does not receive the PX4 timestamp in that argument.

### Which attitude representation is used?

| Implementations | Attitude path in `update` |
|---|---|
| [QRBP PID_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp), [MRAC_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp), [MRAC_OBSERVER](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) and [QUADM PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp) | Use incoming Euler angles to form rotations and also store the scalar-first quaternion. |
| Geometric MRAC on [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp), [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) and [X8](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp), [two-layer MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp), [NA-EBCI](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp) and [backstepping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp) | Normalize the quaternion and use its rotation matrix. |
| [NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L173-L207) and [hybrid NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L342-L370) | Form the body-to-inertial rotation from a normalized quaternion and also retain Euler angles. |

An external client should supply mutually consistent representations even if its current controller uses only one. A later switch of controller can expose discrepancies between the two fields.

## 3. PX4 odometry and startup corrections

### Message fields and retained metadata

[The reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L44-L73) subscribes to `/fmu/out/vehicle_odometry` with the ROS 2 sensor-data QoS profile and a depth setting of five. The [message definition](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleOdometry.msg) contains timestamps, frame identifiers, state fields, variances, a reset counter and quality. The control path consumes a subset.

- [The finite-value check](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L145-L190) covers position, velocity, angular velocity and all four quaternion components. An invalid sample is skipped. The last accepted state remains available.
- A change in `reset_counter` after the first observation produces a warning. The reader continues processing the finite message. Look for this warning when a position or heading trace jumps.
- The reader expects NED position and inertial velocity and body rates. It does not use the message frame identifiers to convert an arbitrary alternative representation. A finite quaternion can still have the wrong norm or component order.
- The reader copies `timestamp` into `pixhawktime`. Quality, sample time and variance do not become additional feedback arguments.

### Origin acquisition is repeated until the start threshold

[The acquisition branches](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L193-L300) update the position offset on each accepted sample. With external vision they update the heading correction too. Position is reported as zero during acquisition. Velocity can be nonzero. With heading correction, the reader rotates velocity and recomputes Euler angles from the corrected quaternion.

At the **end** of the first accepted callback for which `control_time > start_time`, the reader marks acquisition complete. The [following callbacks](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L301-L392) use the saved origin. This ordering matters when control and odometry arrive at different rates. A timer callback at the scheduled start does not itself freeze the offsets.

With external vision, $`R_{I\leftarrow N}=R_z(-\psi_0)`$ takes the original NED components into the working frame. Its quaternion is $`q_{I\leftarrow N}=q_z(\psi_0)^{-1}`$. The reader applies

```math
\begin{aligned}
p_I&=R_{I\leftarrow N}(p_N-p_{0,N}),\\
v_I&=R_{I\leftarrow N}v_N,\\
q_{I\leftarrow B}&=q_{I\leftarrow N}\otimes q_{N\leftarrow B}.
\end{aligned}
```

Here $`p_{0,N}`$ is the initial position in the original axes and $B$ is the body frame. For position-only correction, subtract the origin and retain attitude and velocity. Body rates retain their body basis in both cases. See the [worked 90° example](Coordinate-Frames-Units-and-Timing#worked-check-with-a-90-degree-startup-heading).

### Shared-state timing

The [writer and reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vehicle_class/vehicle_class.cpp#L39-L112) use a sequence counter around atomic fields. The writer updates the snapshot between successive counter changes. A reader retries on an overlapping update. A controller call therefore consumes one consistent snapshot, but another timer tick may consume that same snapshot again.

Before the first valid update, the [initial values](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/vehicle_class/vehicle_class.hpp) include zero position, velocity and rates and an identity quaternion. The application does not require a new or sufficiently recent state before running the controller. When evaluating a run, inspect incoming message timing and startup status in addition to controller values.

## 4. External odometry drivers

### Motion-capture UDP adapter

The [mocap receiver](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/mocap/mocap.cpp#L311-L382) uses the [configured UDP endpoint](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp#L54-L61). Its expected text packet has this field order.

```text
R,x,y,z,q0,q1,q2,q3,vx,vy,vz,rollspeed,pitchspeed,yawspeed
```

The receiver checks the `R,` prefix and drops a mismatched packet with a throttled warning. It parses the remaining fields in order. The prefix check alone does not establish the number, validity or physical units of every field. The sender must supply NED position and velocity, a scalar-first quaternion and body rates compatible with the logged units.

The adapter records the parsed rates in [`mocap_log.log`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/mocap/mocap.cpp#L60-L100). The outgoing visual-odometry message instead contains zero angular velocity. The rates subsequently used in the controller come from PX4's vehicle-odometry output.

### T265 visual-inertial odometry adapter

The [T265 callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vio/vio.cpp#L425-L554) remaps an incoming vector $`(x,y,z)`$ to $`(-z,x,-y)`$. The translational position, velocity and acceleration use this remapping. The adapter forms a quaternion $`(w,-z,x,-y)`$ from the camera orientation and right-multiplies it by the inverse mounting quaternion.

[The mounting constants](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/vio/vio.hpp#L98-L112) come from [the global header](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp#L95-L103). The adapter maps the camera angular velocity and angular acceleration into the required axes and applies the mounting rotation. Translation and attitude follow different operations. The visual-odometry publisher does not apply an additional centre-of-mass lever-arm translation here. Check the configured sensor position on the flight controller when comparing different physical points.

The [VIO logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vio/vio.cpp) records acceleration, angular acceleration and tracking and mapping confidence alongside pose and rate data. These diagnostic columns are distinct from the fields returned by PX4.

### What both external-vision publishers send

| Field in `/fmu/in/vehicle_visual_odometry` | Motion capture | T265 |
|---|---|---|
| `position` and `velocity` | Incoming triples | Remapped translation and velocity |
| `q` | Incoming scalar-first orientation | Remapped orientation with mounting correction |
| `angular_velocity` | Zeros | Transformed camera rates |
| Pose and velocity frames | NED | NED |
| `timestamp` and `timestamp_sample` at publication | Zero | Zero |
| Position, orientation and velocity variance arrays | Zero | Zero |

These are the companion's message assignments. The zero variance arrays alone do not characterize sensor precision. The adapters log the shared control time around reception. That value cannot establish the sensor exposure time or the one-way transport latency.

### Weather measurements

[The weather adapter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/WeatherAPP/weatherapp.cpp) reads `W,` followed by pressure, temperature, wind speed, ten-minute gust speed, wind-vane angle and two horizontal wind components. The headings in `weather_log.log` use Pa, °C, m/s and radians as applicable. This receiver supplies a separate environmental record. A weather log is independent of any disturbance estimate inside a controller.

## 5. Lockstep state delivery

[`Step.srv`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv) supplies the complete state and eight reference triples together. The [callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L223-L310) injects the reference, calls the selected law with the supplied state and time, and returns the normalized outputs. The local odometry correction, PX4 reset metadata and external vision messages do not participate in this exchange.

On the [Simulation side](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations), verify `mode.enable_biplane_frame_data`, the physical point represented by position and velocity, the attitude convention and the reference frame. Inspect [the shared definitions](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) if one implementation of a controller behaves differently after switching from MIL to SIL. A handshake verifies keys and protocol. It does not compare state samples.

## 6. Controller-internal estimates and filters

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 8, §§8.2–8.6 and Appendix K, §K.2. For each internal estimate, locate the measured output and its injection into the observer. Check separately whether feedback consumes the estimate.
>
> [Chapter 8 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch08) including [adaptive observation of a pendulum](https://adaptiveexamples.com/#ch08/pendulum)

### QRBP adaptive observation

[MRAC_OBSERVER](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) integrates a set of estimators alongside the measured-state controller. The [gain file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json) has separate `OBSERVER` and `DIFFERENTIATOR` groups. Each family contains a basic variant, a variable-structure variant, a two-layer variant and a combined variable-structure two-layer variant.

- [The translational observers](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L979-L1008) use a measured output $`C x`$ formed from the position and velocity state. In the supplied configuration $`C=[0_{3\times3}\ I_3]`$, so this output selects velocity. The estimates include both position and velocity.
- [The differentiators](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1144-L1173) operate on angular signals. The [initialization path](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L395-L440) unwraps yaw across the $`\pm\pi`$ boundary and starts the estimator states from the initial measurement.
- The [estimator callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L564-L628) recomputes derivatives at intermediate states. Its [267-state array](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.hpp#L81-L84) is separate from the 148-state controller array. With maximum substep 2.5 ms the number of substeps is $`\lceil h/0.0025\rceil`$. For a 10 ms step this gives four RK4 substeps.

The [run sequence](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1318-L1358) uses the measured state for control and records [the parallel estimates](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp). To study an observer, compare its signal with the corresponding measured quantity in the same coordinates. Substituting the estimate into feedback would be a separate experimental change.

### Disturbance estimates and command filters

[Coupled NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L239-L249) uses integrated position error to form a component-limited disturbance acceleration. [Hybrid NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json) has a separate enable flag for this estimate, false in the supplied file. A [command filter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/command_filter.hpp#L82-L150) starts at the steady state of its initial input and computes desired derivatives. None of these quantities is a replacement for the incoming vehicle pose.

The [QRBP observer and differentiator equations](Model-Reference-Adaptive-Observers-and-Differentiators) show why a velocity innovation cannot by itself establish absolute position accuracy. Use the [estimation examples](State-Estimation-and-Internal-Estimates) to separate body rates from Euler derivatives at a yaw crossing. The [command filters](Command-Filters-and-Reference-Derivatives) process requested motion separately.

## 7. Checking a recorded discrepancy

| Observation | First comparison to make |
|---|---|
| Mocap position differs from the controller's position | Compare raw coordinates, the PX4 estimate, the saved startup origin and the initial yaw. |
| Logged angular velocity differs from a yaw derivative | Check body versus Euler rates and whether you are reading a raw packet, the published visual message or PX4 output. |
| State repeats over several control ticks | Inspect input timestamps, estimator resets and skipped samples. |
| A simulation diverges only after switching controller | Check agreement between the supplied quaternion and Euler angles and the selected body convention. |
| An observer appears to track well | Identify whether the plot shows a measured, estimated or reference-model state and which one enters feedback. |

See also [timing and coordinate examples](Coordinate-Frames-Units-and-Timing), [PX4 commands](Actuator-Command-and-PX4-Interface-Reference) or [the first HIL run](Running-in-HIL-for-the-First-Time).

---

[← Previous · Frames, units and timing](Coordinate-Frames-Units-and-Timing) · [Next · Reference generation →](Trajectory-and-Reference-Generation)
