# Companion computer setup

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

This guide takes a Linux companion computer from its first boot to a hardware-in-the-loop (HIL) test. The worked example uses the **ODROID-M1S**. At the end, the companion computer will have executed a C++ flight controller against a simulated aircraft and returned motor commands for an entire run. The bench equipment for this test consists of the companion computer, a network connection, and a workstation running the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). The Pixhawk enters the setup on the next page. [Equipment and recommended configurations](Recommended-Configuration-And-Parts)

If your board already runs Linux and can reach the workstation, start at [Build the flight stack](#2-build-the-flight-stack). If it already has a lockstep build, go to [Verify a HIL run](#3-verify-a-hil-run).

## 1. Prepare the companion computer

### Choose the route for your board

An existing supported Linux installation can go directly to the network and dependency checks. The M1S imaging steps below describe the original lab setup. Check the exact board revision, vendor image and supported ROS packages before reimaging. Imaging overwrites the target storage. Back up the board and identify the eMMC by model and capacity first.

### Install Ubuntu on a new ODROID-M1S

The [ACSL](https://lafflitto.com/) reference image is **64-bit Ubuntu 20.04 Server** for the M1S. The board boots the installer utility from a microSD card, but the operating system lives on the onboard **eMMC**. You will write two different images to two different storage devices. Flashing overwrites the selected target, so identify it by capacity before each write. [Hardkernel M1S Ubuntu images](https://wiki.odroid.com/odroid-m1s/os_images/ubuntu/20231030) · [Board setup notes](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/ODroid-Setup/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908)

1. On the workstation, write Hardkernel’s `ODROID-M1S_EMMC2UMS.img` to a microSD card of at least 8 GB with an image writer such as balenaEtcher. [Hardkernel eMMC utility](https://dn.odroid.com/RK3566/ODROID-M1S/Installer/ODROID-M1S_EMMC2UMS.img) · [balenaEtcher](https://etcher.balena.io/)
2. Insert the card with the M1S powered off. Power the board, then connect its Micro-B OTG port to the workstation using a data cable. The eMMC should appear on the workstation as a new USB storage device.
3. Write the **Ubuntu server image** to that new eMMC device. Wait for the image writer to finish verification, power down the board, remove the microSD card, and disconnect the OTG cable.
4. Connect HDMI and Ethernet, then boot the M1S from eMMC using its USB-C supply. Connect the keyboard after startup. Use the image’s login instructions and set a password for your account. The lab’s board-specific first-boot notes cover the keyboard and Wi-Fi adapter if the board stalls. [First-boot notes](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/ODroid-Setup/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908#2-configuration-of-os-image)

### Check the board and network

Run these commands on the companion computer. For the M1S reference image, expect Ubuntu `20.04` and architecture `arm64`. Note the board’s address on the interface connected to the workstation. Confirm the workstation can reach that address and that both machines use the intended network. Ethernet is sufficient for the first run.

```bash
cat /etc/os-release
dpkg --print-architecture
ip -br address
timedatectl status
df -h "$HOME"
```

Correct the system clock before installing packages so repository checks and log timestamps use the right date. The lab also uses an RTC battery for sites without network time. The last section links the M1S clock and wireless access-point procedures.

## 2. Build the flight stack

### Choose one ROS 2 installation

| Your companion computer | ROS 2 environment to use |
|---|---|
| M1S with the [ACSL](https://lafflitto.com/) Ubuntu 20.04 image | **Galactic** is the lab’s original binary installation. Galactic has reached end of life. Retain its environment record when reproducing earlier tests. |
| M1S with an existing Humble source build on Ubuntu 20.04 | Source the setup file from that build, typically `~/ros2_humble/install/setup.bash`. The original guide includes the source-build procedure and the headless package selection. [Humble build notes](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/ODroid-Setup/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908#33-setup-ros2-humble) |
| Another Linux computer with a supported ROS 2 environment | The flight-stack README also lists **Humble**. Its upstream Ubuntu binary target is **22.04**. Check that your board vendor supports the chosen OS, then use that distribution’s installation instructions. [Flight-stack requirements](https://github.com/andrealaffly/ACSL-flightstack-winged#hardware-requirements) · [ROS 2 target platforms](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst) |

Treat the original Focal/Galactic installation as a historical configuration. For a maintained image, follow the installation instructions for its supported architecture and ROS release. For example, a matching Ubuntu 22.04 image can use [ROS 2 Humble packages](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). On an existing board, record the underlay already used to compile the workspace before changing it.

```bash
uname -m
cat /etc/os-release
printenv ROS_DISTRO
command -v ros2
command -v colcon
```

If the ROS commands are unavailable, install the relevant ROS base and development tools, then source that installation’s setup script. For a binary Humble installation the usual command is `source /opt/ros/humble/setup.bash`.

For every route, open a shell with only the chosen ROS 2 installation sourced. `printenv ROS_DISTRO` should report the distribution you intend to build against. `command -v ros2 colcon rosdep` should list all three tools.

### Install the development libraries

| Dependency | What the build expects |
|---|---|
| C++ toolchain and Asio | The package builds as C++17. Its UDP code includes the standalone Asio headers supplied by `libasio-dev`. |
| CMake | The lab uses **3.26.x**. Check with `cmake --version`. If needed on Focal, follow the existing CMake 3.26 installation procedure or use Kitware’s ARM64 release. [CMake guide](Troubleshooting#14-installing-cmake-326-from-source) · [Kitware CMake 3.26.6](https://github.com/Kitware/CMake/releases/tag/v3.26.6) |
| Boost | CMake requests **1.86 or later**, including Log, Log Setup, System, Filesystem, and Thread. The lab uses **1.86.0**. |
| RealSense SDK | The lab uses **librealsense 2.53.1**. The build compiles the visual-inertial odometry code and links this library even for a camera-free HIL run. The camera hardware and its USB permissions are needed only for camera use. |

If Boost and librealsense are already installed, ensure the compiler and standalone Asio are present with `sudo apt install build-essential git libasio-dev`. [Flight-package build dependencies](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/CMakeLists.txt#L34-L71) · [RealSense setup](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/ODroid-Setup/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908#4-setup-vio-packages)

<details>
<summary>Install Boost 1.86.0 and librealsense 2.53.1 on the reference board</summary>

Run the following on the companion computer if these versions are missing. The build uses two jobs to limit memory use on the M1S. With less available memory, use one job.

```bash
sudo apt install build-essential git curl ca-certificates bzip2 libasio-dev \
  libssl-dev libusb-1.0-0-dev libudev-dev pkg-config
mkdir -p ~/acsl-deps
cd ~/acsl-deps
curl -fLO https://archives.boost.io/release/1.86.0/source/boost_1_86_0.tar.bz2
tar -xjf boost_1_86_0.tar.bz2
cd boost_1_86_0
./bootstrap.sh --prefix=/usr/local --with-libraries=log,system,filesystem,thread
./b2 -j2
sudo ./b2 -j2 install
```

For the headless SDK build, enable the USB backend used by the lab and turn off graphical examples. A camera can remain disconnected throughout.

```bash
cd ~/acsl-deps
git clone --branch v2.53.1 --recurse-submodules https://github.com/IntelRealSense/librealsense.git
cmake -S librealsense -B librealsense/build -DCMAKE_BUILD_TYPE=Release \
  -DFORCE_RSUSB_BACKEND=ON -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF \
  -DBUILD_TOOLS=OFF -DIMPORT_DEPTH_CAM_FW=OFF
cmake --build librealsense/build --parallel 2
sudo cmake --install librealsense/build
sudo ldconfig
```

[Boost 1.86.0 release](https://www.boost.org/releases/1.86.0/) · [RealSense 2.53.1 build options](https://github.com/realsenseai/librealsense/blob/v2.53.1/CMake/lrs_options.cmake)

</details>

### Select the controller and compile

Clone `andrealaffly/ACSL-flightstack-winged` on the companion computer. Its workspace root contains `src/acsl_flight/` and `utils/start_lockstep.sh`. Eigen and the JSON library are Git submodules. For an existing checkout, enter its root and run `git submodule update --init --recursive` to populate them. Run all subsequent flight-stack commands from that root.

```bash
cd ~
git clone --branch main --recurse-submodules https://github.com/andrealaffly/ACSL-flightstack-winged.git
cd ~/ACSL-flightstack-winged
git submodule status --recursive
```

Match the platform and controller to your workstation mission and enable lockstep on the companion. For a comparison with SIL, reproduce the archived gains and build settings.

**QUADM example.** Load the mission **SIL_HIL Default** on the workstation. The versions linked here have **different initial controller selections**. The mission selects `quadm` with `mrac_geometric`. The flight-stack checkout selects `quadm` with `nmpc`. Match the mission by setting these three definitions on the companion **before building**. [Example mission settings](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/SIL_HIL%20Default/sim-config.yaml) · [Flight-stack controller selection](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp)

| File relative to `src/acsl_flight/include/config/` | Definition for this run |
|---|---|
| `global_config.hpp` | `#define SIMULATION_LOCKSTEP 1` |
| `control_config.hpp` | `#define SELECTED_PLATFORM __QUADM__` |
| `control_config.hpp` | `#define SELECTED_CONTROLLER __MRAC_GEOMETRIC__` |

Resolve the ROS dependencies and build. On a fresh system, run `sudo rosdep init` once if rosdep has not been initialized. Including end-of-life distributions in the update allows rosdep to load Galactic’s rules.

```bash
rosdep update --include-eol-distros
rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -y
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-up-to acsl_flight
source install/setup.bash
ros2 pkg executables acsl_flight
ros2 interface show acsl_lockstep_interfaces/srv/Step
```

**Build checkpoint.** Colcon should finish `px4_msgs`, `acsl_lockstep_interfaces`, and `acsl_flight` successfully. The executable listing should include `acsl_flight start`. The step interface should show state and reference fields in the request and `float64[8] motors` in the reply. The lockstep interface reserves eight slots. The QUADM quadcopter in this example uses channels 1–4. These checks establish that the program and its interface are installed. The next milestone exercises them together. [Step interface](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv)

### Check the actual target

From the workspace root, confirm which packages and libraries were selected. Keep the output with the [build and run identity](Preserving-a-Flight-Stack-Experiment). A dependency that was present on the workstation may be absent on the companion.

```bash
pwd
ros2 pkg prefix acsl_flight
ros2 pkg prefix acsl_lockstep_interfaces
grep -Ei 'boost|realsense|CMAKE_CXX_COMPILER:' build/acsl_flight/CMakeCache.txt
test -r src/acsl_flight/params/flight_params/flight_main_params.json
ip -br addr
ip route
```

Check the selected versions against [CMake](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/CMakeLists.txt) and confirm the Eigen and JSON submodule revisions. The controllers read workspace-relative paths. The [lockstep launcher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh) changes to its own workspace, sources its installation, invokes a privileged shell, requests UDPv4 on domain 49 and changes ownership of the entire flight-log tree back to the invoking user on exit. Use a dedicated workspace and approved lab privileges. Review launch scripts on the target before use. Keep credentials out of scripts and run records.

Verify that the route to the workstation uses the intended interface. [Motion capture](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/mocap/mocap.cpp) and [weather](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/WeatherAPP/weatherapp.cpp) have their own UDP settings. Inspect their local addresses and ports for the target network before enabling either input. A working lockstep exchange exercises a different data path.

## 3. Verify a HIL run

1. **On the companion**, run `./utils/start_lockstep.sh` from the repository root. The supplied launcher uses `sudo` internally and may prompt for your password. It prints the host, ROS distribution, and domain. Check that the host is the companion and that the node reports the selected controller (`mrac_geometric` in this example). The launcher checks the lockstep definition in the source tree, so rebuild after changing any of the three definitions above. [Lockstep launcher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh)
2. **On the workstation**, use the matching mission with its flight-stack loop enabled. For this QUADM example use **SIL_HIL Default** and check the platform and controller against the table above. Use the same ROS domain on both machines. The supplied launcher and mission use **49**. Start the simulation and let the mission finish. [Workstation HIL instructions](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations)
3. **On the companion**, use the messages below to determine how far the test progressed. The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies state and reference inputs, waits for the motor-command reply, and then advances the aircraft model. [Lockstep callbacks](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp)

| What the companion reports | What you have verified |
|---|---|
| `Waiting for the simulator handshake...` | The launcher has reached startup. Look for the node’s ready message next. A controller step has yet to run. |
| `HIL/SIL Lockstep handshake ACCEPTED` followed by `HIL/SIL trajectory cached` | The two machines exchanged messages, agreed on the platform and controller, and transferred the reference. |
| `HIL/SIL Simulation finished` and `HIL/SIL Steps computed` | For a **successful full run**, confirm that the simulation reached the intended mission end, the count is positive and matches the steps sent, and neither side reported a non-finite motor output or a step-count mismatch. This is the bench checkpoint for returning motor commands from the companion computer. |

If the system stays at **waiting**, first check the workstation’s flight-stack loop, the network interfaces, and the two domain IDs. If it reports a **handshake rejection**, use the reported mismatch to check the platform, controller, or interface version. Rebuild after changing a selection, and start a fresh lockstep process for each run. If you see a **non-finite motor output**, the controller has run and the failure is in the returned values. Check the selected controller’s gains, reference, and state inputs for that step.

## When you connect the flight controller

The bench test uses the companion computer’s network interface. The aircraft configuration adds a serial link to PX4. The original M1S guide contains several procedures worth keeping for that transition.

| When you need it | Which procedure to use |
|---|---|
| The lab operates without an existing network or network time | Set up the M1S Wi-Fi adapter as a ground-station access point and use the RTC battery to retain time across power cycles. Use your lab’s own network name and passphrase. [M1S access point](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/ODroid-Setup/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908#27-setup-the-access-point) · [M1S RTC](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/ODroid-Setup/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908#25-set-up-the-rtc-circuit) |
| You are connecting the FTDI USB–UART adapter to a Pixhawk | Identify the adapter and give it a stable device name. The [ACSL](https://lafflitto.com/) scripts use `/dev/ttyPixhawk`. If multiple FTDI adapters share vendor and product IDs, distinguish the intended one by its USB serial number. [adapter and udev procedure](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/ODroid-Setup/bb44fcd0b2a52dd7a4f3ce3ebebf144415153908#28-usb-uart-communication-and-system-rule-for-pixhawk) |
| You are exchanging ROS 2 data with the physical FCU | Install the Micro XRCE-DDS Agent version compatible with the PX4 firmware, then configure the flight controller and serial link. The HIL lockstep test above communicates directly with the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). For the onboard PX4 path, set `SIMULATION_LOCKSTEP` to `0` and rebuild. [PX4 v1.15 ROS 2 guide](https://docs.px4.io/v1.15/en/ros2/user_guide) · [Pixhawk Setup](Pixhawk-Setup) |

## Implementation references

- [Repository map](Repository-Folder-Map).
- [Execution flow](Flight-Stack-Architecture-and-Execution-Flow).
- [Configuration](Configuration-Reference).

---

[← Previous · Equipment and setup](Recommended-Configuration-And-Parts) · [Next · Pixhawk setup →](Pixhawk-Setup)
