# Coordinate frames, units, and timing

> [Home](Home) · [UAV control system architecture](Flight-Stack-Architecture) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main)

A vehicle can travel east while its controller reports positive $x$ and nearly zero $y$. If the aircraft started facing east and the controller removed that initial heading, both records can describe the same motion. This page shows how to compare them and how to align a simulation record with a flight record.

For the client side, keep [the frames, units and timing guide](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Coordinate-Frames-Units-and-Timing) open alongside the [external-controller interface](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference).

## 1. State coordinates and rotations

For applications of this convention, see [force and desired attitude](Outer-Loop-Position-Control#from-force-to-attitude) and [transport of desired angular velocity](Inner-Loop-Attitude-Control#geometric-feedback-and-the-rate-model).

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §3.11.4.1. The rigid-body example distinguishes inertial and body coordinates. Use the explicit axis conventions below for this interface.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

Use $N$ for the original PX4 local north–east–down (NED) axes, $I$ for the controller’s working inertial frame and $B$ for the forward–right–down (FRD) body frame. The controller can remove the initial heading, so $I$ and $N$ may have different horizontal axes.

**Read the arrow from right to left.** In $`R_{A\leftarrow B}`$ the input components are in $B$ and the output components are in $A$. The physical vector stays the same. For frames named $j$ and $k$, write $`v_j=R_{j\leftarrow k}v_k`$.

```math
v_A=R_{A\leftarrow B}v_B,\qquad
R_{B\leftarrow A}=R_{A\leftarrow B}^{\top},\qquad
R_{A\leftarrow C}=R_{A\leftarrow B}R_{B\leftarrow C}.
```

To check a product, start at the right. The rightmost matrix takes components from $C$ into $B$. The next takes them from $B$ into $A$. The two inner frame labels must agree. A unit quaternion $`q_{A\leftarrow B}`$ represents the same map as $`R_{A\leftarrow B}`$.

Use $`B_d`$ for the desired body axes and $`B_r`$ for the reference body axes in a prediction. The subscripts in $`R_x`$, $`R_y`$ and $`R_z`$ name elementary rotation axes. In a [predicted attitude](State-Estimation-and-Internal-Estimates#standalone-quadm-nmpc) such as $`R_{I\leftarrow B}(j\mid k)`$, the arrow identifies the frames and the argument identifies prediction stage $j$ for the plan computed at update $k$.

| Quantity | Coordinates | Units and order |
|---|---|---|
| Position and velocity | Working inertial frame $I$. Its vertical axis points down. | m and m/s in x, y, z order. Height above the chosen origin is $`-z`$. |
| Attitude quaternion | $`q_{I\leftarrow B}`$, body to working inertial frame | Dimensionless, scalar first, $`(q_0,q_1,q_2,q_3)=(w,x,y,z)`$. |
| Euler angles | Roll, pitch and yaw, with a 3–2–1 rotation | rad, $`(\phi,\theta,\psi)`$. |
| Angular velocity | Body frame $B$ | rad/s, $`(p,q,r)`$. The scalar $q$ here is a rate component. |
| Desired translational derivatives | Same inertial frame as the position reference | m/s, m/s² and, where used, m/s³. |
| Desired angular derivatives | Distinguish Euler derivatives from components of angular velocity and acceleration. | rad/s and rad/s². Verify the expressing frame in the selected control law. |

The [PX4 message](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleOdometry.msg) and the [lockstep request](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv) give the wire formats. The [local state structure](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/vehicle_class/vehicle_class.hpp#L43-L66) and [controller call](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L388-L412) show the values used on the companion.

### Body rates and Euler rates

For the 3–2–1 convention $`R_{I\leftarrow B}=R_z(\psi)R_y(\theta)R_x(\phi)`$, differentiation gives

```math
\begin{bmatrix}
p\\
q\\
r
\end{bmatrix}=
\begin{bmatrix}
1 & 0 & -\sin\theta\\
0 & \cos\phi & \sin\phi\cos\theta\\
0 & -\sin\phi & \cos\phi\cos\theta
\end{bmatrix}
\begin{bmatrix}
\dot\phi\\
\dot\theta\\
\dot\psi
\end{bmatrix}.
```

The inverse becomes singular at $`\cos\theta=0`$. A recorded yaw rate $`\dot\psi`$ can differ from $r$ even when the sensors agree. The [rotation and rate helpers](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp) and [odometry conversion](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L80-L143) use this convention. In a service request, `ref_angular_rate` holds Euler derivatives and `ref_angular_velocity` holds angular-velocity components.

## 2. Normal-flight measurement preparation

The [odometry reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L54-L73) always selects a position origin. It removes startup yaw when either motion capture or visual-inertial odometry is enabled. With neither enabled, it retains the original horizontal orientation. These choices follow the flight configuration flags.

### PX4 odometry and origin acquisition

Let $`p_{0,N}`$ and $`\psi_0`$ be the stored initial position and yaw. With external vision, the change of horizontal axes is $`R_{I\leftarrow N}=R_z(-\psi_0)`$. [The reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L301-L392) uses

```math
\begin{aligned}
p_I&=R_{I\leftarrow N}(p_N-p_{0,N}),\\
v_I&=R_{I\leftarrow N}v_N,\\
R_{I\leftarrow B}&=R_{I\leftarrow N}R_{N\leftarrow B}.
\end{aligned}
```

Only position is translated. With $`q_z(\psi_0)=(\cos(\psi_0/2),0,0,\sin(\psi_0/2))`$, the corresponding quaternion operation is

```math
q_{I\leftarrow N}=q_z(\psi_0)^{-1},\qquad q_{I\leftarrow B}=q_{I\leftarrow N}\otimes q_{N\leftarrow B}.
```

The correction multiplies **on the left** because it changes the inertial axes. Body rates retain their components in the vehicle frame. When neither vision source is enabled, use $`R_{I\leftarrow N}=I_3`$ and the identity quaternion for $`q_{I\leftarrow N}`$. The trajectory is written directly in the controller frame and receives no second heading correction.

During acquisition the reader refreshes its offsets on accepted messages and reports zero position. At the end of the first accepted callback for which the shared control time exceeds `start_time` it latches the correction. Subsequent messages use the retained offsets. Thus offset capture belongs to the odometry callback, whereas the `IDLE` to `FLIGHT` transition belongs to the control timer. See [the acquisition sequence](Sensor-and-State-Estimation-Reference#origin-acquisition-is-repeated-until-the-start-threshold).

### Worked check with a 90-degree startup heading

Consider an initial heading of $`+\pi/2`$ and a displacement of two metres east and one metre up. In NED, the displacement is $`(0,2,-1)`$ m. Suppose the inertial velocity is $`(0,0.5,0)`$ m/s and the vehicle has remained level at its original heading.

| Signal | Vision enabled | Neither vision source enabled |
|---|---|---|
| Working position in m | $`(2,0,-1)`$ | $`(0,2,-1)`$ |
| Working velocity in m/s | $`(0.5,0,0)`$ | $`(0,0.5,0)`$ |
| Working yaw | $0$ | $`+\pi/2`$ |
| Height above origin | 1 m | 1 m |
| Body angular velocity | Same measured components | Same measured components |

To reconstruct a point in the original axes, use $`p_N=p_{0,N}+R_{N\leftarrow I}p_I`$ with $`R_{N\leftarrow I}=R_{I\leftarrow N}^{\top}`$. A reference along positive controller $x$ corresponds to east in the first case and north in the second. Retain the initial position and heading if the experiment must be reconstructed in a room or survey frame.

For an attitude comparison, account for the fact that $q$ and $`-q`$ describe the same rotation. For two normalized quaternions in the same convention, a shortest angular discrepancy is $`2\arccos(\min(1,|q_1^T q_2|))`$. Compare yaw using a wrapped angular difference, especially near the $`-\pi`$ to $`\pi`$ boundary.

## 3. QRBP body conventions and simulated state

The [QRBP parameter header](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L147-L170) contains both a quadrotor representation $`J_q`$ and a biplane representation $`J_b`$. The matrix named `R_Jq_Jb` in C++ maps quadrotor components into biplane components. In the wiki this is $`R_{J_b\leftarrow J_q}`$. For angular velocity,

```math
\omega_{J_b}=R_{J_b\leftarrow J_q}\,\omega_{J_q}
=\begin{bmatrix}
0&0&1\\
0&1&0\\
-1&0&0
\end{bmatrix}
\begin{bmatrix}
\omega_x\\
\omega_y\\
\omega_z
\end{bmatrix}
=\begin{bmatrix}
\omega_z\\
\omega_y\\
-\omega_x
\end{bmatrix}.
```

The inverse `R_Jb_Jq` is $`R_{J_q\leftarrow J_b}=R_{J_b\leftarrow J_q}^{\top}`$. The [quaternion conversion helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp#L441-L494) changes the body basis by right multiplication and maps the angular-velocity components to that basis. For attitude, $`R_{I\leftarrow J_b}=R_{I\leftarrow J_q}R_{J_q\leftarrow J_b}`$. Changing the body basis acts on the right of the attitude matrix. Removing the initial inertial heading acts on the left.

A platform helper does not establish that every controller calls it. The current [QRBP PID_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp), [MRAC_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp) and [MRAC_OBSERVER](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) form rotations from incoming Euler angles. [Geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp) constructs a rotation from a normalized quaternion. Check the actual `update` path before converting a state.

In the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki), the lockstep option `mode.enable_biplane_frame_data` concerns the attitude and body-rate representation. The [server](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L249-L282) forwards the incoming attitude and rate values to the controller. There is no flight origin-acquisition step in this path. Select the convention once, then verify that the Euler angles and quaternion encode the same orientation and that the rates use the same body basis. The handshake does not exchange a frame choice.

## 4. Force, moment and motor-command units

Let $`e_3=(0,0,1)^T`$. A collective thrust of magnitude $T$ along the negative body vertical gives the inertial thrust vector $`-T R_{I\leftarrow B}e_3`$. Gravity acts in the positive inertial vertical direction. In a level hover with no external loads the two cancel at $`T=mg`$.

| Stage | Unit | Interpretation |
|---|---|---|
| Inertial force request | N | Three-component vector. Its sign and name depend on the implementation. |
| Collective and body torque | N and N·m | The mixer input is ordered $`T,\tau_x,\tau_y,\tau_z`$. |
| Allocated motor force | N | One value per active motor before or after the platform bounds. Identify which value was logged. |
| Normalized command | Dimensionless | Result of the calibration polynomial. The caller may still scale or replace it. |
| Applied load | N and N·m | Requires the actuator model or measurements. A normalized command alone cannot establish this quantity. |

Follow [allocation and PX4 message indexing](Actuator-Command-and-PX4-Interface-Reference) before comparing a force trace with a motor channel. The five QUADM/X8 geometric and backstepping implementations that use the chassis drag regressor form it from inertial velocity. Check [QUADM geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp) and [X8 geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) before combining a body-velocity log with a force correction.

## 5. Reference units and time origins

### Normal-flight polynomial references

[The flight generator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L149-L224) uses $`t_{\mathrm{traj}}=t_{\mathrm{control}}-t_{\mathrm{start}}`$. At a segment beginning at waypoint time $`t_i`$, the polynomial argument is $`t_{\mathrm{traj}}-t_i`$. Position, velocity and acceleration refer to the same segment. The [heading calculation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L228-L269) follows the direction of horizontal velocity and holds previous yaw at low speed or after the final waypoint.

The hover phase retains the previous sampled position. The [built-in landing](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.hpp#L137-L168) holds x and y while z moves from −1 m to 0 m in four seconds. Afterward the generator holds its last sampled position. A trajectory ending at a different height needs an explicit check at the phase boundary.

**Why the order of queries matters.** The [coupled NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L251-L288) and [hybrid outer planner](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L563-L587) ask this object for future samples, then ask for the present time again. Each evaluation updates the previous position. If the future request enters landing while the present time is still in hover, the stored position can change. For example, at 23.50 s a 0.90 s preview reaches 24.40 s, inside the default landing. The landing polynomial there gives $`z=-0.997272`$ m. A subsequent hold can retain this value instead of $`-1`$ m. This is a reference-sampling effect. It gives no measurement of the aircraft’s tracking error.

A [low-speed heading example](Trajectory-and-Reference-Generation#6-check-heading-when-the-maneuver-starts) shows how a future tangent can enter the current yaw hold. For standalone and hybrid QUADM NMPC, compare `User Yaw [rad]` in field 18 with the [current reference source](Logging-and-Data-Reference).

### Lockstep references

The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies `Step.time` directly. A lookup at that time uses the live reference. Other queries use the [nearest cached sample](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep_trajectory/lockstep_trajectory.cpp#L55-L73), with the index limited to the first and last available entries. There is no subtraction of the local flight `start_time`. A 7.2 s simulated path and a 7.2 s flight path can have different absolute timestamps, hold conditions and end behavior.

## 6. Clocks and numerical steps

> **Theory.** [Chapter 2, §2.2 and Appendix J, §§J.1–J.3](https://link.springer.com/book/9783032503237). Distinguish a continuous state equation from its numerical update and an event that occurs between two samples.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

| Time quantity | Unit | Source and use |
|---|---|---|
| PX4 `timestamp` | µs | Source message time copied into `pixhawktime`. It is separate from elapsed control time. |
| PX4 input message timestamp generated by the companion | µs | [Vehicle commands, heartbeat and motors](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L102-L185) use the ROS clock in nanoseconds divided by 1000. External-vision publishers populate their timing fields differently. |
| Flight timer | ms | `controller_rate = 10` requests one callback every 10 ms. |
| Elapsed flight control time | s | [Current ROS clock minus the initial value](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L80-L98). Governs mission transitions and local references. |
| Flight integration interval | s | [Configured milliseconds × 0.001](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L187-L191). A late callback does not automatically change this interval. |
| Simulation time and step | s | `Step.time` and `Handshake.step_size` from the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). Record `Trajectory.dt` separately. |
| Prediction spacing | s | Coupled NMPC uses 0.030. Hybrid outer and inner planners use 0.020 and 0.005. These are configuration values. |
| Computation duration | µs in the controller log | A local timed section of the algorithm. End-to-end service time also includes communication and other work. |

With a 1 ms simulated step a ten-second maneuver has 10,000 intervals. With a 10 ms flight period it has 1,000 nominal intervals. Including both endpoints adds a sample. When comparing records, determine which endpoint each logger includes and use the event times themselves. Resampling a log onto a new grid leaves the original closed-loop update rate unchanged.

## 7. Comparing records

1. Identify the same physical point, origin, axes, attitude convention and motor order on both vehicles or models.
2. Align on a defined event such as the start of the commanded maneuver. Convert units explicitly. Keep the original timestamps.
3. Compare commanded trajectories, initial states, controller periods, gain files and disturbance onset before measuring errors.
4. Pair the [flight-stack record](Logging-and-Data-Reference) with [the network and simulation records](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulation-Logs-Reference). Distinguish commands logged inside a law from the commands actually returned to the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki).

For a worked comparison, see [measuring tracking performance](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight).

---

[← Previous · Execution flow](Flight-Stack-Architecture-and-Execution-Flow) · [Next · Sensors and state estimation →](Sensor-and-State-Estimation-Reference)
