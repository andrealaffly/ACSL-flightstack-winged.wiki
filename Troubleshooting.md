# Troubleshooting

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

Start at the first point where the observed result differs from the setup guide. Check where the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) stopped. Waiting for a service, rejecting a controller during the handshake and completing a run with poor tracking each call for different checks.

| What you observe | Start here |
|---|---|
| Compilation stops or ROS cannot find the installed executable | [Build and ROS environment](#build-and-ros-environment) |
| The clock stays at zero, the handshake fails, or the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) stops early | [SIL and HIL startup](#sil-and-hil) |
| The Pixhawk connects but the companion receives no usable state | [Pixhawk and state estimation](#pixhawk-and-state-estimation) |
| The mission finishes but two runs disagree | [Comparing experiment results](#comparing-experiment-results) |
| The nominal and motor-loss runs diverge before the scheduled loss | [Find the first difference between runs](#the-runs-diverge-before-the-scheduled-motor-loss) |
| A returned motor command differs from the controller’s request | [Compare the two motor logs](#the-returned-motor-command-differs-from-the-request) |
| An ODROID USB drive, kernel, Boost.Python, or CMake installation needs attention | [ODROID reference procedures](#odroid-reference-procedures) |

## Build and ROS environment

Run these checks from the **flight-stack workspace root**, in a shell with the intended ROS 2 distribution sourced. The [ACSL](https://lafflitto.com/) M1S reference uses Ubuntu 20.04 on ARM64 with ROS 2 Galactic. The repository also lists Humble. Record the first package and error reported by colcon. Other packages can be skipped as a consequence of that first failure. [Companion Computer Setup](ODroid-Setup)

| Symptom | Check and expected result | Corrective action |
|---|---|---|
| CMake cannot find `ament_cmake`, or `ros2` is unavailable | Run `printenv ROS_DISTRO` and `command -v ros2 colcon`. Expect the intended distribution and both tools. | In a fresh terminal, source that ROS installation, such as `source /opt/ros/galactic/setup.bash` for binary Galactic, then rebuild. |
| Eigen or `nlohmann/json.hpp` is missing | Run `git submodule status --recursive`. A leading minus sign marks an uninitialized submodule. | Run `git submodule update --init --recursive` from the checkout and rebuild. [Submodule paths](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/.gitmodules) |
| CMake reports the wrong Boost version or missing Boost libraries | Inspect the first Boost error and the include or library path CMake selected. The flight package requests Boost **1.86 or later** with Log, Log Setup, System, Filesystem, and Thread. | Install the development headers and compiled components in one prefix. If CMake retained an older installation, rebuild with `colcon build --packages-up-to acsl_flight --cmake-clean-cache` after making the intended prefix discoverable. |
| CMake cannot find `realsense2`, even for a camera-free HIL test | Check whether the SDK development files are installed. For the lab’s local installation, `find /usr/local -iname 'realsense2config.cmake'` should return a path. | Install the librealsense 2.53.1 SDK used by the lab, or point CMake’s `realsense2_DIR` at the directory containing the existing package configuration. The flight package links the SDK in its HIL build. |
| CMake reports an incompatible version | Run `type -a cmake` and `cmake --version` in the **build shell**. The [ACSL](https://lafflitto.com/) reference uses 3.26.x. | If the correct version is installed elsewhere, put its `bin` directory first on `PATH`. Otherwise use the [CMake 3.26 procedure](#14-installing-cmake-326-from-source). |
| Compilation succeeded but `acsl_flight start` or the step interface is missing | Source `install/setup.bash`, then run `ros2 pkg executables acsl_flight` and `ros2 interface show acsl_lockstep_interfaces/srv/Step`. Expect `acsl_flight start` and a response containing `float64[8] motors`. | If either is absent, confirm that colcon finished `acsl_flight`, `px4_msgs`, and `acsl_lockstep_interfaces` in this checkout. Build with `--packages-up-to acsl_flight`, then source this checkout’s overlay. |

[Flight-package requirements](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/CMakeLists.txt#L54-L69) · [Lockstep step interface](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv)

## SIL and HIL

In SIL the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) and flight stack are separate processes on one computer. In HIL the flight-stack process runs on the companion. For the supplied mission, both use **ROS domain 49**. On each machine, use a shell with its workspace sourced and run the following **while the lockstep node is running**. In SIL, use a second terminal on the workstation.

```bash
ROS_DOMAIN_ID=49 ros2 service list -t
```

**If the clock stays at zero**, look for all four services on the simulation workstation. Under `/acsl_lockstep/` their names are `handshake`, `step`, `trajectory`, and `finish`. The client waits for all four before it sends the handshake. Once the flight stack reports `handshake ACCEPTED`, discovery has succeeded. The next confirmation is `HIL/SIL trajectory cached` on the controller host. With `debug.log_network` enabled, the first data row in the client’s `network.log` confirms that a control step returned successfully. [Service readiness check][ts-services] · [Simulation startup sequence][ts-startup] · [Step reply and logging][ts-network]

| Observation | What it means and what to do |
|---|---|
| The launcher refuses to start, or reports a missing ROS installation | Check `SIMULATION_LOCKSTEP` in `src/acsl_flight/include/config/global_config.hpp`. Set it to `1` for SIL/HIL and rebuild after changing it. The launcher checks the source definition and the ROS installation recorded in `install/setup.bash`. If that installation moved, rebuild against its current location. |
| The client waits and a service is missing on the controller host | The launcher prints its waiting banner before starting the executable. Read the next messages from `./utils/start_lockstep.sh`. Confirm that the node reports the compiled platform and controller, and that all four services appear locally. If only some appear, check which build is running and which lockstep interfaces it provides. |
| The services appear on the companion only | ROS discovery has reached the local node. Check network reachability between the two machines, the domain in the mission and launcher, and settings such as `ROS_LOCALHOST_ONLY` that can restrict discovery. Repeat the service listing on the workstation. If both machines see the services but the client still waits, verify that the running mission has its **flight-stack loop enabled** on that domain. |
| The client reports a handshake **timeout** | The services were discovered, but the request received no reply before the timeout. Check the controller terminal for a process exit or error. In HIL, repeat the service listing from the workstation with the companion node running. |
| The handshake is **rejected** | The two processes have communicated. Read the reported reason. For a platform or controller mismatch, compare the names in the rejection. Match the active mission’s `sim-config.yaml` to the selections in `src/acsl_flight/include/config/control_config.hpp`. Rebuild on the controller host if a C++ selection changed. The supplied mission uses `quadm` / `mrac_geometric`. The linked flight-stack checkout initially selects QUADM / NMPC. For a protocol mismatch, match the interface definitions in both workspaces and rebuild them. For “Invalid step size,” check `solver.StepSize` in the active `phy-config.yaml`. It must be finite and positive. Start a fresh lockstep process for the retry. |
| The handshake is accepted but no usable run follows | Look next for `HIL/SIL trajectory cached`. If upload failed, check the earlier trajectory error and the interface versions. If the node reports a non-finite output, record the first simulation time reported and inspect the state, reference, and gains at that step. For a complete result, the mission should reach its intended end with a positive step count matching the client’s and finite motor commands. Start a fresh process for each run. |

[Launcher checks](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh) · [Handshake, step, and finish callbacks](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp) · [Workstation settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations)

### The count matches but the simulation is suspect

Start with the [service contract](SIL-and-HIL-Lockstep-Reference) and find the first missing or invalid exchange in **capture order**.

| Evidence | Diagnosis and next check |
|---|---|
| Wrong executable or missing service type | Record the executable path and digest. Check the sourced overlay, both interface revisions and the selection compiled into this binary. A launcher can read a newer header than the installed executable. |
| Handshake rejection | Read the server’s version, keys and message. Compare `step_size` with a finite positive simulation step. Rejection schedules shutdown. Correct the setup and start a fresh session. |
| Trajectory rejection | Inspect `first_index`, `total_samples` and the eight array lengths. A failed index-zero restart can discard the prior cache. Check every chunk’s spacing independently. |
| Duplicate, skipped or reordered step | Compare sequence and echo with the expected ordinal. The callback may have advanced internal state despite a warning. Preserve the attempt and reproduce it in a fresh session. |
| `Step.ok=false` | Separate a request before readiness from one with a computed nonfinite output. Inspect the eight returned values and the first invalid state or reference. |
| `Finish.ok=false` | Check the handshake and reconcile computations with requests sent. Early rejected requests do not count. Even on a matching count, check every reply independently. |
| Matching trajectory files but different commands | Check the current reference, cache origin, first chunk spacing, preview times and clamped indices. Inspect the [onboard hold behavior](Trajectory-and-Reference-Generation) if comparing with flight. |

For a paired export, use the [offline exchange checker](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip). A record containing only motor samples cannot establish an echoed sequence or reply status.

## Pixhawk and state estimation

These are **disarmed bench checks** for the Pixhawk 6C and PX4 v1.15. Remove propellers and disconnect propulsion power. For passive observation use the serial agent and a ROS subscriber. The normal flight executable can request Offboard mode and arming. [Flight Controller Setup](Pixhawk-Setup)

| Symptom | First check | If that check fails |
|---|---|---|
| QGroundControl sees the FCU over USB, but the companion agent cannot open the serial device | On the companion run `ls -l /dev/ttyPixhawk` and `ls -l /dev/serial/by-id/`. Look for the FTDI adapter and verify that the [ACSL](https://lafflitto.com/) alias resolves to its actual device. | If the adapter is absent, check the USB connection. If it appears under another name, correct the udev match. For “permission denied,” compare the device’s group with the output of `id` and start a new login session after a group change. |
| The agent opens the device but establishes no PX4 session | Check the FCU port assignment and baud rate against the agent command. The [ACSL](https://lafflitto.com/) example uses **TELEM 2 at 921600 baud** and `MicroXRCEAgent serial --dev /dev/ttyPixhawk -b 921600`. | Confirm that another serial service has not claimed TELEM 2, apply any required FCU reboot, and verify TX/RX and signal ground against the board pinout. A working QGC USB connection tests a different port. |
| The agent connects but the companion shows no odometry samples | In the sourced flight-stack workspace run the command below. The physical FCU example uses domain **0** and a best-effort subscriber. Expect advancing sample timestamps. | Check `UXRCE_DDS_DOM_ID` on the FCU, the shell’s domain, the installed `px4_msgs` definitions, and the topic name. In QGC’s MAVLink Console, run `listener vehicle_odometry` to see whether PX4 itself is producing updates. |
| Motion capture or VIO shows motion, but the fused estimate does not follow it | On the FCU run `listener vehicle_visual_odometry`. Move one axis by hand and check whether the **input** changes in meters in the expected direction. | If the input is absent or wrong, inspect the tracked rigid body or camera, the publisher, and the frame conversion. If the input is correct, inspect `listener estimator_status_flags` and `listener estimator_aid_src_ev_pos`. A recent horizontal observation with `fused: True` gives evidence that EKF2 accepted it. |
| Outdoor RTK positions wander, or a short displacement is hard to resolve | In the PX4 console run `listener vehicle_gps_position`. For the RTK accuracy check, expect fresh data with `fix_type = 6` (fixed). A value of 5 means float. | Check the correction stream, rover reception, and sky view. If the rover has a fixed solution, inspect `estimator_aid_src_gnss_pos` for accepted measurements before diagnosing the controller. |

```bash
ROS_DOMAIN_ID=0 ros2 topic echo /fmu/out/vehicle_odometry px4_msgs/msg/VehicleOdometry --qos-reliability best_effort
```

**If samples arrive but the sign looks wrong**, compare the physical motion, the source measurement, and the fused estimate in that order. In the PX4 north–east–down frame, lifting the stationary aircraft by 0.30 m should *decrease* `position[2]` by about 0.30 m if the source resolves it. Check the local horizontal axes against their surveyed or lab-defined directions. With the documented `EKF2_EV_CTRL = 11`, EKF2 selects external horizontal position, vertical position, and yaw. A changing velocity in PX4’s output can coexist with `cs_ev_vel` being false. [PX4 parameter reference](https://docs.px4.io/v1.15/en/advanced_config/parameter_reference#EKF2_EV_CTRL) · [PX4 serial bridge](https://docs.px4.io/v1.15/en/middleware/uxrce_dds)

### The companion reports flight or waits at shutdown

The [flight state machine](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L299-L383) requests mode and arm at the first threshold. At the start threshold it can report missing armed Offboard status and still enter `FLIGHT`. Treat this as a discrepancy. Verify the timestamped FCU status and the request trace separately from the timer label. Disabling actuator output substitutes zeros and still permits mode and arm requests.

During `DISARMING` the node checks for disarmed status. During `RETURN_MANUAL` it checks the navigation state. It retries commands at 0.5 s intervals when the confirmation is absent. Inspect the most recent status and its age. The [control interface](Actuator-Command-and-PX4-Interface-Reference) explains why a zero command cannot establish completion. In `DONE` the timer stops publishing even if the process remains alive.

### The state looks consistent but does not change

A [snapshot](Flight-Stack-Architecture-and-Execution-Flow#a-consistent-sample-can-still-be-old) can contain internally consistent fields from an earlier callback. Compare successive odometry source and receipt times with the control times. Repeated source times suggest sample reuse. Investigate a possible mixed read only with evidence tying the fields to different source samples. Check clock conversion and reset events before differencing times.

<a id="quadm-experiment-results"></a>

## Comparing experiment results

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 3 and 9, §§3.8 and 9.4. Compare a change in the adaptive correction with a change in the reference-model state. They leave different signatures in the logs.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03)  
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

Recover the actual aircraft, controller, build, mission and saved parameters for each trial. Compare the time grid, commands and initial state first. Use the [record layout](Logging-and-Data-Reference) for the controller that ran.

**QUADM example.** Use the `MRAC_GEOMETRIC` folder for **each individual run**. It contains `controller_log.log` and the `params` directory copied when the controller started. [Your first control experiment](Your-First-Control-Experiment)

| Unexpected result | Check and remedy |
|---|---|
| Changing the x gain appears to have no effect | Compare the two **archived** `params/gains_MRAC_GEOMETRIC.json` files. The worked example changes `TRANSLATIONAL → KP_translational → matrix[0][0]` from **18.50 to 20.35**. If both copies show the same value, edit the live JSON on the host running the controller and restart the lockstep process. If the archived values differ, check whether the maneuver actually commands x motion. |
| Two plots both say “x error” but give different numbers | For **mission tracking**, subtract `User Position x [m]` from `Position x [m]`. The field `Error in x [m]` compares the vehicle with the **internal MRAC reference model**. Recompute both plots using the same definition and the same simulation-time interval. |
| SIL and HIL give different trajectories with nominally identical gains | Compare SIL-A with HIL-A first. Verify that the archived gain and flight-parameter files match, including the motor-failure setting. Compare `Controller Time [s]` and all three `User Position` columns sample by sample. If they differ, align the mission, trajectory, physics step, and end condition. If they match, compare the initial vehicle state and find the first step where the motor commands diverge. |
| HIL completed, but the companion appears too slow | Compare `Algorithm Execution Time [us]` with the intended onboard control period in the same units. For example, 10 ms is 10,000 µs. The client waits for each reply. The internal timer finishes before logging and excludes the network exchange. Use end-to-end timing measurements if the question is whether the entire loop meets a deadline. |

[QUADM logger fields and archived parameters](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) · [Error calculation and controller timer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp)

### A gain edit had no visible effect

Check the active aircraft and controller, the working directory and the startup copy of the gains. [Compare the scaled matrices](Controller-Parameters-and-Gain-Tuning#check-two-files-without-changing-them) from both runs. If the edited entry changed, inspect the error that multiplies it during the selected maneuver and identify any active limits.

### The log parses but the comparison is inconsistent

Check the full [field map](Logging-and-Data-Reference) for this build. An identical header cannot distinguish the two 217-field QUADM laws. Confirm the executable, controller directory and gains. Compare the controller position with `User Position` for path tracking. Check actual solver flags before interpreting repeated costs. For a rotation-dependent position discrepancy, verify initial heading, body-fixed marker offset and the coordinate change used for external vision.

### The runs diverge before the scheduled motor loss

Locate the onset in the actual run settings and find the first affected step. In the QUADM example from the [motor-loss experiment](Testing-Robustness-to-Partial-Loss-of-Motor-Effectiveness), both runs follow the same 14.4 s bean trajectory. The loss starts on the first simulation step at or after 7.2 s. Compare the two `controller_log.log` files at common simulation times and use the table to find which signal differs first. Use `Controller Time [s]` and allow for the precision of the text logs.

| First difference | What to check |
|---|---|
| The simulated times or commanded trajectories differ | Compare the step sizes reported at the handshakes. Overlay all three `User Position` and `User Velocity` components. On the workstation, verify that the active mission selects `poly.filename: bean_14p4s` and that both runs used the same trajectory JSON. The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies the reference at each lockstep update. |
| The commanded trajectory agrees, but the aircraft states differ at the start | Compare the first logged position, velocity, and body angular velocity (`w_x`, `w_y`, `w_z`). Reset the simulated aircraft to the same initial state, restore the same physics settings, and start a fresh controller process for each run. |
| The reference and initial state agree, but the motor requests begin to differ | Compare the compiled controller names and the two archived `params/gains_MRAC_GEOMETRIC.json` files. If using the [selectable outer loop](Implementing-and-Testing-a-Fixed-Outer-Loop), check `outer_adaptation_enabled` and its startup label in both runs. Both settings use the `mrac_geometric` handshake name. In the two archived `params/flight_main_params.json` files, only `MotorFailureParams.enabled` should differ for this pair. If these checks agree, compare state and command at the first differing step and its predecessor. An earlier change in state can explain a later change in motor demand. |

[State and reference supplied to each step][ts-input] · [Controller log fields][ts-fields] · [Archived parameter files][ts-archive]

### The returned motor command differs from the request

Compare the two logs from **one run**. Match `Controller Time [s]` in `controller_log.log` to `time` in the client’s `network.log`. Check the network sequence numbers (`seq`) for gaps before matching rows. Identify every active slot in the [motor map](Actuator-Command-and-PX4-Interface-Reference). In the QUADM geometric MRAC example use `Normalized Thrust 1 [-]` through `Normalized Thrust 4 [-]` for the requested commands. The `Thrust Motor` columns use newtons, while the network’s `motor1` through `motor4` columns contain normalized commands.

| Condition in the worked example | Expected result at the same step |
|---|---|
| Nominal run, or loss run before 7.2 s | Each returned command matches its own request to the precision of the logs. |
| Loss run from the first step at or after 7.2 s | `motor1` equals 0.85 times the requested motor 1 command. Motors 2–4 each match their own requests. Their requests can change as the aircraft responds. |

If the change is **absent, early, or on another motor**, check four fields in the run’s archived `MotorFailureParams` block. Read `enabled`, `motor_id` (numbered from 1), `failure_time_after_takeoff`, and `total_efficiency`. The supplied onset is 17 s, beyond the end of this maneuver. Correct the active flight-stack JSON on the controller host and restart the process. In lockstep the client requires `motor_disturbances.reduce_efficiency` to be `false`.

If **`network.log` is missing**, enable `debug.log_network` in the active simulation mission and repeat the run. Look for the file beside the client’s `physics.log`. A header with no data after the run ends means no successful step was recorded there. Read the startup or step error in the simulation terminal. The two command logs establish what the simulated actuator was asked to do. Establishing physical thrust requires a separate measurement or calibration. [Motor-loss settings][ts-config] · [Command reduction][ts-reduction] · [Network log location][ts-network-file] · [Simulation disturbance check][ts-guard]

## ODROID reference procedures

The following board-specific notes preserve the original lab environment. Verify the board, installed operating system and package versions before applying them.

These entries preserve the four topics in the original guide. The lab reference is the **ODROID-M1S, ARM64, Ubuntu 20.04**. On another board or OS image, first identify the installed package, kernel, or device implicated by the error. [Original troubleshooting notes](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Troubleshooting/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908)

### 1.1 USB Pendrives

Insert the drive and run `lsblk -o NAME,RM,SIZE,FSTYPE,MOUNTPOINT`. Identify it by size. If it is missing, check whether it enumerates with `lsusb` and try another working port. If it appears with a filesystem but no mount point, mount it using the board image’s normal removable-media procedure. For a mounted drive that returns “permission denied,” inspect the mount permissions and run `id -nG`. On a lab image whose removable-media policy uses `plugdev`, confirm the group exists with `getent group plugdev`, then add the affected user with `sudo usermod -aG plugdev "$(id -un)"`. Log out and back in and check access again.

### 1.2 Changing the kernel version

Run `uname -r` and `dpkg --print-architecture`, then read the first driver or module error. If it asks for headers, compare the active kernel release with `ls -ld "/lib/modules/$(uname -r)/build"` and obtain matching headers through the board image’s package source. The older [ACSL](https://lafflitto.com/) camera notes cite a 5.15-series setup. A missing `realsense2Config.cmake` points to the SDK installation described above. If the evidence identifies a kernel or driver incompatibility, use an M1S-compatible image/kernel and its vendor boot procedure. The historical desktop GRUB recipe assumes a different boot environment. [M1S camera setup](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/ODroid-Setup/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908#4-setup-vio-packages) · [Hardkernel M1S image documentation](https://wiki.odroid.com/odroid-m1s/os_images/ubuntu/20231030)

### 1.3 Boost-python

Boost.Python is relevant when a **separate Python extension** reports a missing `boost_python` library or `Python.h`. The flight package’s Boost requirements are listed in the build table. On the Ubuntu 20.04 reference image, install the matching Python 3 development headers (`python3-dev` for the system interpreter). For a source build of Boost 1.86, configure a clean Boost source directory with the same interpreter used by the extension. The bootstrap script is named `bootstrap.sh`.

```bash
./bootstrap.sh --with-python="$(command -v python3)" --with-libraries=python --prefix="$HOME/.local"
./b2 -j2 --with-python install
```

Point the extension’s build at that install prefix and repeat its import test with the same Python interpreter. [Boost.Python 1.86 build guide](https://www.boost.org/doc/libs/1_86_0/libs/python/doc/html/building.html)

### 1.4 Installing CMake 3.26 from source

Use this procedure when reproducing the lab toolchain and `cmake --version` in the build shell reports a different release. Kitware provides source and prebuilt Linux ARM64 archives. The example installs **3.26.6** under `$HOME/.local/opt` for use in the flight-stack build shell. [Kitware 3.26.6 release and checksums](https://github.com/Kitware/CMake/releases/tag/v3.26.6)

```bash
sudo apt install build-essential libssl-dev curl ca-certificates
mkdir -p ~/acsl-deps
cd ~/acsl-deps
curl -fLO https://github.com/Kitware/CMake/releases/download/v3.26.6/cmake-3.26.6.tar.gz
tar -xzf cmake-3.26.6.tar.gz
cd cmake-3.26.6
./bootstrap --prefix="$HOME/.local/opt/cmake-3.26.6" --parallel=2
make -j2
make install
export PATH="$HOME/.local/opt/cmake-3.26.6/bin:$PATH"
cmake --version
```

Expect `cmake version 3.26.6`. Use the same `PATH` setting in any new shell used to build the flight stack. If the M1S runs out of memory during compilation, repeat the build with one job.

## Implementation references

- [Execution flow](Flight-Stack-Architecture-and-Execution-Flow).
- [State interfaces](Sensor-and-State-Estimation-Reference).
- [Actuator output](Actuator-Command-and-PX4-Interface-Reference).
- [Logs and data](Logging-and-Data-Reference).

[ts-services]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-lockstep/sim-lockstep.cpp#L133-L141
[ts-startup]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-bridge/sim-bridge.cpp#L1526-L1583
[ts-network]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-lockstep/sim-lockstep.cpp#L246-L289
[ts-input]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L251-L278
[ts-fields]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp
[ts-archive]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp
[ts-config]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json#L13-L18
[ts-reduction]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_params/flight_params.hpp#L103-L121
[ts-network-file]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-lockstep/sim-lockstep.cpp#L98-L109
[ts-guard]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-bridge/sim-bridge.cpp#L1513-L1525

---

[← Previous · Pixhawk setup](Pixhawk-Setup) · [Next · Control architecture →](Flight-Stack-Architecture)
