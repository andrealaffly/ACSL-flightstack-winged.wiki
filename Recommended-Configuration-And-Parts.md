# Recommended Configuration and Parts

This section lists the **verified and flight-tested components** for a fully functional ACSL Flightstack setup. These configurations have been validated for compatibility with the Pixhawk, ODroid M1S, and ROS2 Galactic environments.

---

## 🎛️ Recommended Hardware Configuration

| Component | Model / Description | Link |
|------------|---------------------|------|
| **Companion Computer** | ODroid M1S (8 GB RAM, US Plug) | [Hardkernel – ODroid M1S](https://www.hardkernel.com/shop/odroid-m1s-with-8gbyte-ram-us-plug/) |
| **Flight Controller** | Pixhawk 6C | [Holybro – Pixhawk 6C](https://holybro.com/products/pixhawk-6c?variant=42783569871037) |
| **VIO System** | Intel RealSense T265 | [Intel – RealSense T265](https://www.intelrealsense.com/visual-inertial-tracking-case-study/) |
| **Motion Capture System** | VICON Motion Capture | [Vicon – Mocap Systems](https://www.vicon.com/motion-capture-systems/) |
| **USB–UART Module** | TTL-232R-3V3-PCB | [FTDI – TTL-232R-3V3-PCB](https://ftdichip.com/products/ttl-232r-3v3-pcb/) |
| **WiFi Module (ODroid)** | 5BK | [Hardkernel – WiFi Module 5BK](https://www.hardkernel.com/shop/wifi-module-5bk/) |
| **RTC Backup Battery** | Battery Backup for M1S RTC | [Hardkernel – RTC Backup Battery](https://www.hardkernel.com/shop/rtc-backup-battery/) |

---

## 💻 Recommended Software

| Software | Version / Details | Link |
|-----------|--------------------|------|
| **Operating System** | Ubuntu 20.04 (Server Image) | [Ubuntu 20.04 Focal Fossa](https://releases.ubuntu.com/focal/) |
| **ROS2 Distribution** | ROS2 Galactic | [ROS2 Galactic Documentation](https://docs.ros.org/en/galactic/index.html) |
| **Autopilot Firmware** | PX4 v1.15+ | [PX4 – Official Repository](https://github.com/px4/px4-autopilot/) |
| **Realsense Library** | Librealsense2 SDK v2.53.1 | [Intel RealSense – librealsense](https://github.com/IntelRealSense/librealsense/tree/v2.53.1) |
| **CMake** | 3.20 or higher | [CMake – Official Website](https://cmake.org/) |
| **IDE** | Visual Studio Code | [VS Code](https://code.visualstudio.com/) |

---

## 📡 GPS RTK Modules

| Role | Module | Features | Link |
|------|---------|-----------|------|
| **Rover** | H-RTK ZED-F9P Rover | IP66 rated, RM3100 compass, DroneCAN 4-Pin (CAN port) | [Holybro – H-RTK ZED-F9P Rover](https://holybro.com/products/h-rtk-zed-f9p-rover?variant=44449054884029) |
| **Base Station** | H-RTK F9P GNSS Series | IST8310 compass, F9P Base compatible | [Holybro – H-RTK F9P GNSS Base](https://holybro.com/products/h-rtk-f9p-gnss-series?variant=41466787201213) |

---

> [!TIP]
> Alternative GPS RTK modules may be used if the recommended hardware is unavailable. However, it is strongly advised to select the **ZED-F9P series** or newer for reliable performance. Ensure that the **frequency bandwidth** and **channel configuration** between the rover and base station are compatible — confirm with Holybro support if unsure.

> [!NOTE]
> All listed hardware and software components have been **flight-tested** and verified to operate correctly with the ACSL Flightstack system.
