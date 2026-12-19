# Equipment and recommended configurations

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

To fly [ACSL](https://lafflitto.com/) Flight Stack on an existing aircraft, start with a PX4-compatible flight control unit, a Linux companion computer, and a link between them. Then choose the positioning equipment for your test site. The **Holybro Pixhawk 6C** and **Hardkernel ODROID-M1S** are the examples used in the [ACSL](https://lafflitto.com/) setup guides. If your lab already owns either component, check its interfaces against the tables below before ordering hardware.

For a first software-in-the-loop experiment, the controller and simulated aircraft both run on the workstation. Add the companion computer for hardware-in-the-loop testing. The FCU, positioning equipment, and pilot radio below apply when preparing a physical aircraft. [First control experiment](Your-First-Control-Experiment)

## 1. What goes aboard the aircraft?

| Item | What to check | [ACSL](https://lafflitto.com/) configuration |
|---|---|---|
| Flight control unit (FCU) | Runs PX4, estimates the vehicle state, and applies the motor commands received from the companion computer. Check that a telemetry port is available for the companion link. | [Holybro Pixhawk 6C](https://holybro.com/products/pixhawk-6c) |
| Companion computer | Runs Linux, ROS 2, and the C++ control law. If substituting a board, check its ports and verify that your controller completes each update within the selected control period. | [Hardkernel ODROID-M1S, 8 GB RAM](https://www.hardkernel.com/shop/odroid-m1s-with-8gbyte-ram-us-plug/) |
| FCU–companion data link | The documented connection uses a USB-to-UART adapter between the companion computer’s USB port and the 3.3 V serial interface on the Pixhawk’s **TELEM 2** port. Account for both the adapter and the mating lead. | FTDI **TTL-232R-3V3-PCB**. [FTDI datasheet](https://ftdichip.com/wp-content/uploads/2023/10/DS_TTL-232R_PCB.pdf) · [Pixhawk 6C ports](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports) |
| Avionics power and mounting | Check that the aircraft can supply regulated power to the FCU, companion computer, and selected sensors, and has space to secure them and their cables. | Select the power module, regulator, and mounts for your airframe and installed electronics. |
| Pilot radio | The pilot uses a ground transmitter and an onboard receiver for manual input and flight-mode selection. Check that the receiver works with both the transmitter and the FCU. | [ACSL](https://lafflitto.com/) uses a **Spektrum DX9** with a DSMX receiver connected to the Pixhawk’s DSM port. The original DX9 is discontinued. See [Choosing a replacement radio](#choosing-a-replacement-radio). [Spektrum DX9](https://www.spektrumrc.com/product/spektrum-dx9-9-channel-dsmx-transmitter-only/SPMR9900.html) |

Two ODROID accessories serve specific purposes. The **WiFi Module 5BK** provides the wireless access point used to reach the companion computer from the ground station. The **real-time clock (RTC) backup battery** keeps time between power cycles, which is useful for timestamping flight logs at sites without network time. Check whether your board already provides these functions. [Hardkernel WiFi Module 5BK](https://www.hardkernel.com/shop/wifi-module-5bk/) · [Hardkernel RTC battery](https://www.hardkernel.com/shop/rtc-backup-battery/)

## 2. Which positioning equipment does your lab need?

The flight controller supplies the state estimate to the research controller in all three configurations. The choice below determines where PX4 gets its external positioning measurements.

| Test environment | Equipment on the aircraft | Equipment or service at the test site |
|---|---|---|
| **Indoor flight in a motion-capture volume** | A tracked marker arrangement and a network connection to the companion computer. The flight stack receives the tracking data over UDP and forwards odometry to PX4. | Reuse the lab’s calibrated motion-capture cameras and tracking workstation. Verify that the workstation can send the aircraft data in the format expected by the [ACSL](https://lafflitto.com/) receiver. [ACSL](https://lafflitto.com/) uses Vicon. [Vicon tracking software](https://www.vicon.com/software/tracker/) · [motion-capture receiver](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/mocap/mocap.cpp) |
| **Flight with onboard visual-inertial odometry (VIO)** | [ACSL](https://lafflitto.com/) uses an **Intel RealSense T265** USB tracking camera and the companion computer’s VIO driver. | The camera estimates motion aboard the aircraft. Intel has discontinued the T265. See [Choosing a replacement tracking system](#choosing-a-replacement-tracking-system) for the outputs and software a replacement needs. [Intel discontinuation notice](https://cdrdv2-public.intel.com/807360/PCN807360-01.pdf) |
| **Outdoor flight with real-time kinematic GNSS (RTK)** | A GNSS rover and antenna. [ACSL](https://lafflitto.com/) uses the **DroneCAN** variant of the Holybro H-RTK ZED-F9P rover, connected to a CAN port on the Pixhawk. Check the interface when selecting a rover variant. | The documented setup uses a Holybro H-RTK F9P base at the ground station and a data link to carry its corrections to the aircraft. A lab with an existing RTK base can check correction-message and link compatibility before purchasing another. [Holybro rover](https://holybro.com/products/h-rtk-zed-f9p-rover?variant=44449054884029) · [Holybro base](https://holybro.com/products/h-rtk-f9p-base) · [PX4 RTK guide](https://docs.px4.io/v1.15/en/gps_compass/rtk_gps) |

## 3. How do I replace discontinued equipment?

### Choosing a replacement tracking system

**Look for a system that delivers real-time, metric six-degree-of-freedom odometry to Linux on the companion computer.** This purchase applies only if you choose onboard VIO. A tracking camera can compute the estimate internally, as the T265 does. A stereo camera and IMU can also form the basis of a replacement if you supply a compatible VIO estimator and enough computing capacity to run it alongside the controller. A specification sheet listing depth images, video, and IMU samples alone does not establish that the system delivers odometry.

| What to check before purchasing | What the [ACSL](https://lafflitto.com/) implementation uses |
|---|---|
| **Odometry output** | To reproduce the T265 interface, the device and its software together should provide 3D position in meters, orientation as a quaternion or convertible to one, 3D linear velocity in m/s, and body angular velocity in rad/s. These are the motion fields the driver publishes to PX4. The RealSense tracking and mapping confidence scores are used for logging. |
| **Linux driver and ROS 2 interface** | Check support for the companion computer’s processor and operating system. The [ACSL](https://lafflitto.com/) driver specifically requests the RealSense six-degree-of-freedom pose stream and disables both fisheye image streams. A device with a different API needs a driver or ROS 2 bridge that publishes `px4_msgs/msg/VehicleOdometry` on `/fmu/in/vehicle_visual_odometry`. Even another T265 needs its own serial number in the driver configuration. |
| **Coordinate frames and timing** | Obtain the axes, mounting convention, odometry update rate, and latency from the supplier. The [ACSL](https://lafflitto.com/) publisher expresses position and linear velocity in a local north–east–down frame and angular velocity in the forward–right–down body frame. Its T265 reference stream is 200 Hz. Use the **odometry** rate when comparing products, then verify the delivered rate, delay, and axis directions on the bench. |

The shipped publisher sends more information than the documented PX4 estimator configuration uses. For PX4 v1.15, the [ACSL](https://lafflitto.com/) guide’s value of `EKF2_EV_CTRL = 11` selects horizontal position, vertical position, and yaw. The velocity-fusion bit is clear. A lab reproducing that estimator setting needs external position and heading. A lab reproducing the complete [ACSL](https://lafflitto.com/) data interface should also look for the velocity outputs listed above. [VIO publisher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vio/vio.cpp) · [camera configuration](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/vio/vio.hpp) · [Pixhawk setup](Pixhawk-Setup) · [PX4 v1.15 parameter reference](https://docs.px4.io/v1.15/en/advanced_config/parameter_reference#EKF2_EV_CTRL)

### Choosing a replacement radio

**Look for an aircraft transmitter and receiver that together deliver at least six independent channels for the documented stick, flight-mode, and kill-switch functions.** Count the channels available at the receiver output as well as those advertised for the transmitter.

| Pilot function | What to look for |
|---|---|
| **Manual input** | Two control sticks providing four independent channels for roll, pitch, yaw, and throttle. |
| **Flight-mode selection** | A three-position switch on a fifth channel. The [ACSL](https://lafflitto.com/) guide assigns the three positions to **Manual**, **Stabilized**, and **Offboard**. |
| **Motor kill** | A separate, independently assignable switch on a sixth channel. The [ACSL](https://lafflitto.com/) guide calls for a kill switch but does not specify a channel number. Five and six here illustrate the channel count. The actual assignments are configurable. |

**Check both radio interfaces before ordering.** If you keep the installed DSMX receiver, the replacement transmitter must bind to that particular receiver. If you replace both, match the transmitter and receiver over the air, then match the receiver’s output protocol and cable to the FCU. For example, the Pixhawk 6C accepts a Spektrum/DSM receiver at its DSM input or an S.Bus receiver at its PPM/SBUS input. With propellers removed, use QGroundControl to confirm that PX4 recognizes all four stick axes, distinguishes the three modes, and detects the kill switch independently. [radio and flight-mode setup](Pixhawk-Setup) · [PX4 Pixhawk 6C receiver interfaces](https://docs.px4.io/v1.15/en/assembly/quick_start_pixhawk6c#radio-control) · [PX4 kill-switch configuration](https://docs.px4.io/v1.15/en/config/safety#kill-switch)

## What evidence supports a substitution?

| Role | Example in the lab | Acceptance check before integration |
|---|---|---|
| Companion computer | ODROID-M1S | Resolve the full build, including Boost and librealsense, and measure the intended controller’s execution on this CPU. Record the selected ROS installation, network interface and time base. |
| Flight controller and link | Pixhawk 6C with a serial adapter | Verify firmware, DDS messages, topic direction, baud rate and the actual device path. [The example launcher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_uxrce.sh) uses `/dev/ttyPixhawk`. That alias is local to the installation. |
| External odometry | RealSense T265 or lab motion capture | The [VIO source](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vio/vio.cpp) requests a specific pose stream and applies a mounting transform. A new camera needs a compatible data path, orientation, lever arm, timestamps and reset handling. Test against known movements. |
| Manual input | Spektrum DX9 and a compatible receiver | Document the receiver protocol, channel mapping and mode indications using the chosen FCU. A transmitter model alone cannot establish compatibility. |

Start with [SIL](Running-in-SIL-for-the-First-Time) if you only need a simulated plant. [Companion HIL](Running-in-HIL-for-the-First-Time) adds the target computer and network. It does not qualify the FCU, airframe, radio or positioning equipment. Use the [disarmed setup checks](Pixhawk-Setup) for the state path on the actual installation.

## 4. What should be on the bench?

| Task | Equipment to have ready |
|---|---|
| Prepare the ODROID-M1S | A ground-station PC, a microSD card of **8 GB or larger**, a card reader if the PC lacks one, and a **USB-A to Micro-B OTG data cable**. The board boots from the prepared card so the PC can write the operating system directly to its onboard eMMC storage. |
| Power and configure the ODROID | A **5 V, 3 A USB-C bench supply** for the M1S, a monitor and HDMI cable, a USB keyboard, and an Ethernet cable with network access. Check the M1S bundle for the supply before buying one separately. [Hardkernel power supply](https://www.hardkernel.com/shop/5v-3a-type-c-power-supply-us-plug/) |
| Configure the Pixhawk 6C | The ground-station PC running **QGroundControl** and a **USB-C data cable**. This is the bench connection for firmware and configuration. The onboard companion link uses the serial adapter listed above. [QGroundControl](https://qgroundcontrol.com/) |

## Software and setup guides

The [ACSL](https://lafflitto.com/) reference setup uses **Ubuntu 20.04**, **ROS 2 Galactic**, and **PX4 v1.15.0**. The flight-stack README also lists ROS 2 Humble, and the ODROID guide describes building Humble on Ubuntu 20.04. The guide specifies CMake 3.26.x, Boost 1.86, and librealsense 2.53.1. The current build requires the RealSense library even when you choose motion capture or GNSS and leave the camera off the aircraft. [Flight-stack README](https://github.com/andrealaffly/ACSL-flightstack-winged#hardware-requirements) · [Build dependencies](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/CMakeLists.txt)

Start with [ODROID Setup](ODroid-Setup) to prepare the companion computer. Then follow [Pixhawk Setup](Pixhawk-Setup), including the sensor-fusion section for your positioning configuration. For known setup issues, see [Troubleshooting](Troubleshooting).

## Implementation references

- [Architecture](Flight-Stack-Architecture-and-Execution-Flow).
- [State interfaces](Sensor-and-State-Estimation-Reference).
- [PX4 command interface](Actuator-Command-and-PX4-Interface-Reference).

---

[← Previous · Measure tracking performance](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) · [Next · Companion computer setup →](ODroid-Setup)
