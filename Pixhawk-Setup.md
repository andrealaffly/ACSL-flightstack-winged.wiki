# Flight controller setup

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

By the end of this procedure, you should be able to lift or rotate a disarmed aircraft by hand and see the expected change in its estimated state on the companion computer. This tests the signal the research controller will receive. The worked configuration uses a **Holybro Pixhawk 6C running PX4 v1.15.0** and a Linux companion computer with the `ACSL-flightstack-winged` workspace built. Use the `px4_msgs` definitions from that workspace in the checks below. In HIL the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplied both state and time. Here the physical sensors and PX4’s EKF2 estimator supply the state. [hardware and firmware reference](https://github.com/andrealaffly/ACSL-flightstack-winged#hardware-requirements) · [Companion Computer Setup](ODroid-Setup)

**Bench configuration.** Remove the propellers, keep the propulsion power disconnected, and power the FCU and required sensors from their appropriate avionics supplies. Connect QGroundControl (QGC) to the Pixhawk by USB. Use the DDS agent and a ROS 2 subscriber for the observations below. The normal [ACSL](https://lafflitto.com/) flight executable runs a timed sequence that requests Offboard mode and arming, including when motor-command publication is disabled. Keep that executable off the FCU’s ROS domain during this test. [flight control sequence](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp)

### Establish the installation you have

Record the FCU model and board target, firmware build, QGC version, parameter export, serial device and companion message package. The v1.15 values below describe one reference installation. Use the [PX4 ROS 2 guide](https://docs.px4.io/v1.15/en/ros2/user_guide) and [DDS topic configuration](https://docs.px4.io/v1.15/en/middleware/uxrce_dds) for that version. Check the corresponding release for a different target. A screenshot cannot identify the firmware or confirm sensor fusion.

## 1. Configure PX4 for this aircraft

| Task | What to do in QGroundControl | What to check on the bench |
|---|---|---|
| **Firmware** | On an already configured FCU, save a parameter backup and read the installed firmware version first. For a new Pixhawk 6C reproducing the [ACSL](https://lafflitto.com/) setup, use **Firmware → Advanced settings → Custom firmware file** and select the v1.15.0 release asset `px4_fmu-v6c_default.px4`. For another FCU, select its own board target. | Reconnect and confirm the displayed board and PX4 version. [PX4 v1.15.0 release](https://github.com/PX4/PX4-Autopilot/releases/tag/v1.15.0) · [Firmware installation](https://docs.px4.io/v1.15/en/config/firmware) |
| **Airframe and orientation** | Select the airframe that matches the vehicle’s geometry. Set the FCU and external compass orientations to match their physical mounting. For a tailsitter, PX4 defines sensor orientation in its hover attitude. | With the aircraft level in its reference attitude, check the artificial horizon. Tilt one axis at a time and verify the indicated roll and pitch. [Airframe setup](https://docs.px4.io/v1.15/en/config/airframe) · [Board and sensor orientation](https://docs.px4.io/v1.15/en/config/flight_controller_orientation.html) |
| **Sensors and power** | In **Sensors**, perform the accelerometer, gyroscope, level-horizon, and applicable compass calibrations. In **Power**, enter the settings for the installed battery and power module. | Keep the vehicle still during gyro calibration. Check that QGC reports completed calibrations and plausible attitude and voltage for the hardware being powered. [Accelerometer calibration](https://docs.px4.io/v1.15/en/config/accelerometer) · [Power setup](https://docs.px4.io/v1.15/en/config/battery) |
| **Radio and outputs** | Bind the receiver and calibrate roll, pitch, yaw, and throttle. The [ACSL](https://lafflitto.com/) radio example assigns a three-position switch to Manual, Stabilized, and Offboard and a separate motor-kill switch. In **Actuators**, review the geometry and output assignments against the physical motor numbering and [ACSL](https://lafflitto.com/) mixer. | Use the radio channel monitor to verify the four stick axes, three distinct switch positions, and independent kill switch. An Offboard switch assignment can be checked while disarmed. Motor rotation and ESC calibration belong to a separate propeller-off actuator test and depend on the ESC protocol. [Radio and modes](https://docs.px4.io/v1.15/en/config/flight_mode) · [Actuator setup](https://docs.px4.io/v1.15/en/config/actuators) · [ESC calibration](https://docs.px4.io/v1.15/en/advanced_config/esc_calibration) |

The earlier [ACSL](https://lafflitto.com/) guide records the lab’s calibration sequence and QGC screenshots. Its auto-disarm overrides are unnecessary for observing odometry with the FCU disarmed. [Original setup and screenshots](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Pixhawk-Setup/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908)

## 2. Configure the positioning source

PX4 combines its inertial measurements with the selected aiding source. In an [ACSL](https://lafflitto.com/) flight build, the `mocap` and `vio` entries in `flight_main_params.json` select the companion-side data path. PX4’s own parameters determine which measurements EKF2 fuses. Changing the JSON alone does not configure the estimator. [Flight parameters](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json) · [PX4 EKF2 guide](https://docs.px4.io/v1.15/en/advanced_config/tuning_the_ecl_ekf)

| Positioning source | Measurement path | Configuration specific to this source |
|---|---|---|
| **Motion capture** | The tracking workstation sends the vehicle’s rigid-body measurements over UDP to the companion. The [ACSL](https://lafflitto.com/) receiver publishes `px4_msgs/msg/VehicleOdometry` on `/fmu/in/vehicle_visual_odometry`. | Select `mocap=true`, `vio=false` in the flight configuration. Check the rigid-body identity, lab axes, scale in meters, UDP destination, and the receiver’s configured bind address and port. A moving marker on the tracking display verifies only the workstation end of this path. [receiver](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/mocap/mocap.cpp) · [Network settings](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp) |
| **Visual-inertial odometry (VIO)** | The onboard tracking system estimates its motion. The [ACSL](https://lafflitto.com/) T265 driver transforms the measurements and publishes to the same visual-odometry input. | Select `mocap=false`, `vio=true`. For the T265, enter the installed camera’s serial number and mounting orientation. Measure the sensor offset relative to the aircraft center of gravity. PX4’s `EKF2_EV_POS_X/Y/Z` use body axes forward, right, down, in meters. [camera configuration](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/vio/vio.hpp) · [VIO publisher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vio/vio.cpp) |
| **RTK GNSS** | A rover supplies GNSS observations to PX4. In the [ACSL](https://lafflitto.com/) configuration a ground base supplies corrections over the telemetry link, and PX4 forwards them to the DroneCAN rover. | Select `mocap=false`, `vio=false`. For the documented rover, enable GNSS and set `UAVCAN_ENABLE` to sensor operation with automatic node configuration. Enable `UAVCAN_SUB_GPS` for rover measurements and `UAVCAN_PUB_RTCM` for corrections over CAN, and measure `EKF2_GPS_POS_X/Y/Z` in the same body axes. Select the installed GNSS aiding with `EKF2_GPS_CTRL`. The [ACSL](https://lafflitto.com/) reference uses GNSS as the height reference. Test outdoors with clear sky and a correction link. Verify **RTK fixed** when evaluating RTK accuracy. A single-antenna position fix does not establish a stationary heading. [RTK setup](https://docs.px4.io/v1.15/en/gps_compass/rtk_gps) · [DroneCAN sensors](https://docs.px4.io/v1.15/en/dronecan/) |

**What the [ACSL](https://lafflitto.com/) external-vision setting actually uses.** For both motion capture and VIO, the documented setup uses `EKF2_HGT_REF = Vision` and `EKF2_EV_CTRL = 11`. In PX4 v1.15, 11 is the sum of 1 for horizontal position, 2 for vertical position, and 8 for yaw. The 3D velocity bit, worth 4, is clear. The companion can send measured velocity and PX4 can publish estimated velocity even with external velocity fusion disabled. For an indoor installation relying entirely on external positioning, review GNSS aiding and the heading source for that installation. For tuning, `EKF2_EVA_NOISE` is **angle** observation noise in radians. `EKF2_TAU_POS` and `EKF2_TAU_VEL` govern output prediction and smoothing. [PX4 v1.15 parameter definitions](https://docs.px4.io/v1.15/en/advanced_config/parameter_reference#EKF2_EV_CTRL)

## 3. Verify the serial link and the state received on the companion

**Connect the serial link.** The [ACSL](https://lafflitto.com/) example connects a 3.3 V USB–UART adapter to the Pixhawk’s **TELEM 2** port. Match TX to RX and RX to TX, connect the signal ground, and power the companion and FCU through their intended supplies. Check the connector pinout on the actual board. On the companion the [ACSL](https://lafflitto.com/) udev rule names the adapter `/dev/ttyPixhawk`. [6C ports and pinout](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports) · [Companion serial setup](ODroid-Setup)

In QGC **Parameters**, set `UXRCE_DDS_CFG` to **TELEM 2** and `SER_TEL2_BAUD` to **921600**. Reassign or disable any MAVLink instance using that same port. Keep the workstation’s QGC link available, including the correction path if using RTK. Reboot the FCU and confirm the settings. Use `UXRCE_DDS_DOM_ID = 0` for this example. The HIL launcher’s domain 49 belongs to the simulation test. [PX4 v1.15 serial client and agent](https://docs.px4.io/v1.15/en/middleware/uxrce_dds)

The installed message definitions from the HIL build suffice for passive observation. **On the companion**, start the Micro XRCE-DDS Agent in one terminal. The PX4 v1.15 guide documents Agent v2.4.2. The example assumes the current account has permission to open the serial device. Leave the agent running during the test.

```bash
ls -l /dev/ttyPixhawk
MicroXRCEAgent serial --dev /dev/ttyPixhawk -b 921600
```

Open a second terminal in the flight-stack workspace. Run each echo separately, using Ctrl+C to stop it. The workspace contains the PX4 message definitions. Best-effort subscriber QoS is compatible with PX4’s sensor-data publisher. [Firmware DDS topic list](https://github.com/PX4/PX4-Autopilot/blob/v1.15.0/src/modules/uxrce_dds_client/dds_topics.yaml) · [odometry reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp#L44-L78)

```bash
source install/setup.bash
export ROS_DOMAIN_ID=0
ros2 topic list
ros2 topic echo /fmu/out/vehicle_local_position px4_msgs/msg/VehicleLocalPosition --qos-reliability best_effort
ros2 topic echo /fmu/out/vehicle_odometry px4_msgs/msg/VehicleOdometry --qos-reliability best_effort
```

### Verify the actual interfaces

In the example domain, check the installed [message definitions](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/px4_msgs/msg) against those used to build the firmware. Compare the actual DDS topic list and any namespace with the [odometry reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp) and [command node](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp). A message definition on disk does not establish a live publisher.

```bash
ros2 pkg prefix px4_msgs
ros2 topic list -t
ros2 topic info /fmu/out/vehicle_odometry --verbose
ros2 topic info /fmu/out/vehicle_status --verbose
ros2 topic echo /fmu/out/vehicle_status px4_msgs/msg/VehicleStatus --once --qos-reliability best_effort
```

The flight code subscribes to odometry and status. The local-position topic provides an additional diagnostic where available. Inspect `arming_state` and `nav_state` using the installed [VehicleStatus constants](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleStatus.msg). Keep the FCU disarmed throughout this observation. A requested mode, command acknowledgment and reported state answer different questions. If status or odometry is unavailable, stop at the interface check and reconcile the firmware topic set, message revision, domain, namespace and QoS.

Do not launch the onboard controller to obtain these observations. Its [timed state machine](Actuator-Command-and-PX4-Interface-Reference) can issue commands. The preceding read-only checks establish only message availability and the reported state.

### Check the selected source on the FCU

**Check reception and fusion separately.** In QGC’s **Analyze Tools → MAVLink Console**, use the following read-only PX4 shell commands for the selected source. With external vision, first establish a live measurement feed. If your lab has a standalone sensor-only publisher, direct it to the visual-odometry input. The collapsible procedure below is an alternative for labs using the integrated [ACSL](https://lafflitto.com/) drivers. [QGC MAVLink console](https://docs.px4.io/v1.15/en/debug/mavlink_shell)

| Source | PX4 console check | Evidence to look for |
|---|---|---|
| Motion capture or VIO | `listener vehicle_visual_odometry`, then `listener estimator_status_flags` | The **input** position and attitude follow the motion. For the 11 mask, look for `cs_ev_pos`, `cs_ev_hgt`, and `cs_ev_yaw` active, with `cs_ev_vel` clear. To check that an individual observation was accepted, inspect `listener estimator_aid_src_ev_pos` for a recent sample with `fused: True`. The height and yaw equivalents end in `_ev_hgt` and `_ev_yaw`. |
| RTK GNSS | `listener vehicle_gps_position`, then `listener estimator_status_flags` | The rover reports fresh observations and `fix_type = 6` for RTK fixed (5 is float). Check `cs_gps` and, for the GNSS height configuration, `cs_gps_hgt`. A recent fused sample on `estimator_aid_src_gnss_pos` confirms that EKF2 accepted a horizontal position observation. |

[PX4 estimator status flags](https://github.com/PX4/PX4-Autopilot/blob/v1.15.0/msg/EstimatorStatusFlags.msg) · [PX4 horizontal aiding status](https://github.com/PX4/PX4-Autopilot/blob/v1.15.0/msg/EstimatorAidSource2d.msg)

<details>
<summary>Bench option for the integrated motion-capture or VIO driver</summary>

The repository starts its sensor driver and flight control node together. To exercise that driver on a disarmed bench, isolate the [ACSL](https://lafflitto.com/) process on a separate ROS domain and forward **only the external-vision measurement** to the FCU. The example below uses domain **41** for the source and domain **0** for the physical FCU. Use 41 only when it is free of flight controllers and other bridges on your lab network. This option requires a flight-path build (`SIMULATION_LOCKSTEP = 0`), the appropriate `mocap` or `vio` selection, and the serial agent running on domain 0. The return path carries fused odometry to the isolated reader. [node startup](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_bridge/flight_bridge.cpp) · [ROS 2 domain bridge](https://github.com/ros2/domain_bridge)

1. With the normal flight process stopped, keep the FCU and serial agent on domain 0. From the companion workspace root, source `install/setup.bash`. Check the graphs with `ROS_DOMAIN_ID=0 ros2 topic list` and `ROS_DOMAIN_ID=41 ros2 topic list`. The physical FCU’s `/fmu/out/` topics should appear only on 0. Keep the propellers removed and propulsion disconnected.
2. Save the following as `vision-bench.yaml` in the workspace root. This is the entire forwarding configuration.

```yaml
name: acsl_vision_bench
from_domain: 41
to_domain: 0
topics:
  fmu/in/vehicle_visual_odometry:
    type: px4_msgs/msg/VehicleOdometry
    qos:
      reliability: best_effort
  fmu/out/vehicle_odometry:
    type: px4_msgs/msg/VehicleOdometry
    from_domain: 0
    to_domain: 41
    qos:
      reliability: best_effort
```

3. For a binary ROS installation, install the bridge if needed with `sudo apt install "ros-$ROS_DISTRO-domain-bridge"`. For a source-built ROS distribution, use the domain-bridge source-build instructions linked above. Start `ros2 run domain_bridge domain_bridge ./vision-bench.yaml` in the sourced shell. In a second terminal, from the same workspace root, start the integrated source with its domain set explicitly **inside** the privileged shell the [ACSL](https://lafflitto.com/) executor uses.

```bash
sudo bash -c 'source ./install/setup.bash && export ROS_DOMAIN_ID=41 && exec ros2 run acsl_flight start'
```

4. On domain 0, check that the vision messages arrive and that QGC continues to show **Disarmed**. Use `ros2 topic info --verbose /fmu/in/vehicle_command` and `ros2 topic info --verbose /fmu/in/actuator_motors` to confirm that neither the [ACSL](https://lafflitto.com/) controller nor the bridge is a publisher on those topics in domain 0. Stop the isolated source and bridge with Ctrl+C when the observations are complete.

</details>

### Check the motion at the controller input

First confirm that `xy_valid` and `z_valid` are true for the position checks. In odometry, look for advancing sample timestamps and finite values. For the PX4 v1.15 EKF2 output, `pose_frame = 1` and `velocity_frame = 1` designate north–east–down (NED). The body axes are forward–right–down (FRD). For an indoor heading established by the tracking system, identify the physical directions assigned to the local horizontal axes. Use changes from the initial reading to carry out the following checks. [Odometry fields and units](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/px4_msgs/msg/VehicleOdometry.msg)

| Move the disarmed aircraft by hand | Expected response on `/fmu/out/vehicle_odometry` |
|---|---|
| Keep it still and level. | Position remains near its initial value within the source’s accuracy. Linear velocity (m/s) and body angular velocity (rad/s) settle near zero. |
| Lift it through a measured vertical distance and hold. | `position[2]` **decreases** by approximately the lift distance in meters. A 0.30 m lift gives a change near −0.30 m if the source resolves it. `velocity[2]` is negative while rising and approaches zero after stopping. |
| Keeping heading fixed, translate it a measured distance first along local +X, then along local +Y. | The first motion mainly increases `position[0]`. The second mainly increases `position[1]`. For geographically aligned NED these directions are north and east. Choose a displacement large enough to resolve with the selected source. |
| Keep it level and turn the nose clockwise as seen from above, then stop. | `angular_velocity[2]` is **positive during the turn** and returns near zero when stationary. Attitude `q` changes and then holds the new orientation. It is a scalar-first quaternion. |

**Completion criterion.** The FCU remains disarmed, the selected source is being fused, and the companion sees repeatable motion on the correct axis, with the expected sign and scale. If the agent connects but ROS shows no samples, check the domain, message definitions, and subscriber QoS. If samples arrive but a motion check fails, compare the source measurement on the FCU with the fused output before changing controller gains. The [ACSL](https://lafflitto.com/) flight reader later subtracts an initial position offset and, for motion capture or VIO, an initial yaw offset. The bench echo shows the PX4 estimate **before** those corrections. [state processing](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp)

## Implementation references

- [State interfaces](Sensor-and-State-Estimation-Reference).
- [Frames and timing](Coordinate-Frames-Units-and-Timing).
- [PX4 command interface](Actuator-Command-and-PX4-Interface-Reference).

---

[← Previous · Companion computer setup](ODroid-Setup) · [Next · Troubleshooting →](Troubleshooting)
