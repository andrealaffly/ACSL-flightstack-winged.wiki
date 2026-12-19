# Running in HIL for the first time

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

In **hardware-in-the-loop (HIL)**, move the flight-stack controller from the workstation to the physical companion computer. Keep the aircraft model on the workstation. At each step the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies the state and reference, waits for the companion’s motor commands and advances the dynamics. This arrangement measures controller behavior on the target processor with a simulated aircraft.

## What moves to the companion?

Start with a completed [SIL run](Running-in-SIL-for-the-First-Time). Keep its aircraft, control law, trajectory, initial conditions, physics and time step fixed. Change only the host that runs the controller. Use one networked Linux companion and one workstation. The ODROID-M1S is the [ACSL](https://lafflitto.com/) example.

| Check | For your aircraft | QUADM example |
|---|---|---|
| Rebuild on the companion | Use the same source, selectors, local edits and gains as SIL. Enable lockstep. | `__QUADM__` and `__MRAC_GEOMETRIC__` |
| Keep the mission on the workstation | Restore the archived client settings, reference and interface definitions. | `quadm / mrac_geometric` with `bean_trajectory0p2` at 1 ms |
| Identify the responding host | Stop the workstation server. Match the companion’s handshake, step count and new log to the client. | The geometric model reference adaptive control (MRAC) log appears under `quadm/.../MRAC_GEOMETRIC/` on the companion. |
| Compare the outputs | Align by simulation step. Check every active command and the inactive slots against the [actuator map](Actuator-Command-and-PX4-Interface-Reference). | Slots 1–4 carry commands. Slots 5–8 are inactive. |

For another [supported pair](Choosing-a-Controller), retain its own SIL settings throughout the procedure. For instance, an X8 comparison includes all eight commanded motors. Use the log directory and [field map](Logging-and-Data-Reference) for that pair.

**Use the two wikis together.** Keep [the SIL and HIL guide](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) open for the simulation settings and [the flight-stack build example](Configuration-Reference#example-selection-for-the-first-sil-and-hil-runs) for the controller. Record both revisions. This exercise runs a simulated aircraft and requires no connected flight controller.

## 1. Prepare the two computers

| | Simulation workstation | Companion computer |
|---|---|---|
| Software | The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) and its SIL/HIL ROS 2 interfaces. The SIL tutorial uses Ubuntu 22.04 with ROS 2 Humble. | The [ACSL](https://lafflitto.com/) Flight Stack checkout, its submodules and build dependencies, and ROS 2. Follow the companion setup for your board and OS. |
| Process during the test | One simulation client. Close the workstation’s [ACSL](https://lafflitto.com/) Flight Stack lockstep process if it is still running after SIL. | One [ACSL](https://lafflitto.com/) Flight Stack lockstep server. For a new run start a fresh server. |
| Files to retain | Active mission settings, physics settings and, when enabled, `network.log` in the directory printed by the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). | The complete timestamped controller directory (`MRAC_GEOMETRIC/` in the example), including `controller_log.log` and `params/`. |

Connect both hosts to the same network. Wired Ethernet is convenient for the first test. On the companion, run `hostname` and `ip -br addr` and note the address of the connected interface. From the workstation, check that you can reach that address, for example with `ssh USER@COMPANION_IP` using your login and address. SSH gives you a console on the board. The simulation traffic uses ROS 2 discovery and UDP between the machines. The bench run uses the companion and workstation alone, so you can leave the FCU, RC transmitter, and tracking camera disconnected. [Companion setup and dependencies](ODroid-Setup) · [Simulation installation](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Install-Chrono)

## 2. Build the same controller on the companion

Use the same [ACSL](https://lafflitto.com/) Flight Stack source revision as the SIL run. For a fresh checkout, run the following **on the companion**. For an existing development checkout with local edits, use a separate directory for this nominal build.

```bash
cd ~
git clone --branch main https://github.com/andrealaffly/ACSL-flightstack-winged.git winged-hil
cd ~/winged-hil
git rev-parse HEAD
git submodule update --init --recursive
git submodule status --recursive
```

Check these three settings before compiling. Compare the full revision and submodule IDs with SIL-A. If `main` has advanced, repeat SIL on the same source as HIL before attributing differences to the processor. Compare the configuration edits and gain files too.

**QUADM example.** The default build selects QUADM NMPC and `SIMULATION_LOCKSTEP 0`. To reproduce the first SIL example, change the controller and enable lockstep.

| File under `src/acsl_flight/` | QUADM example for HIL |
|---|---|
| `include/config/global_config.hpp` | `SIMULATION_LOCKSTEP 1` |
| `include/config/control_config.hpp` | `SELECTED_PLATFORM __QUADM__` and `SELECTED_CONTROLLER __MRAC_GEOMETRIC__` |
| `params/flight_params/flight_main_params.json` | `MotorFailureParams.enabled` is `false`. Keep the supplied geometric MRAC gains. |

Source the ROS 2 installation for **this board** before building. For example, on Ubuntu 22.04 with a binary Humble installation, run `source /opt/ros/humble/setup.bash`. For a source-built Humble underlay, use its own `install/setup.bash`. Install the development dependencies described in the companion guide, including Boost and librealsense. From `~/winged-hil` run the following. [Development libraries](ODroid-Setup#install-the-development-libraries) · [Controller selection][selector]

```bash
colcon build --packages-up-to acsl_flight
source install/setup.bash
ros2 pkg executables acsl_flight
ros2 interface show acsl_lockstep_interfaces/srv/Handshake
```

The executable list should contain `acsl_flight start`. The handshake advertises `PROTOCOL_VERSION=3`. Compare [the four interface files][interfaces] with [the client service definitions and checksums](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference). Rebuild on the companion after changing either header or any interface. The launcher checks a source header, so an old executable can still have the wrong mode.

### Identify the companion build

Record the host, architecture, workspace and binary **on the companion**. Keep the files from the [run identity procedure](Preserving-a-Flight-Stack-Experiment) with the build transcript and the exact source changes.

```bash
hostname
uname -m
ros2 pkg prefix acsl_flight
sha256sum "$(ros2 pkg prefix acsl_flight)/lib/acsl_flight/start"
ip -br addr
```

On different CPU architectures the two executable hashes will usually differ. Match each digest to its own build and source tree. Compare the active parameter files and interface definitions across hosts. Stop any local workstation controller before starting the companion. This experiment places the controller on the companion and keeps the vehicle dynamics on the workstation. It exercises neither PX4 nor a sensor, RC receiver, ESC or motor.

## 3. Load the nominal mission on the workstation

Open the Control Panel from the simulation checkout on the workstation.

```bash
cd ~/acsl-chrono-simulator
python3 scripts/gui.py
```

Select `Simulator → Build` if this revision still needs building. Restore the mission used in SIL. Check the saved configuration against the active settings after loading.

**QUADM example.** Under **Settings → Load Mission**, select **SIL_HIL Default**. Review the active settings before pressing **Run**. Keep `enable_flightstack_loop: true`, ROS domain `49`, aircraft `quadm`, controller `mrac_geometric`, and polynomial trajectory `bean_trajectory0p2`. The physics step is `0.001` s. Keep random origin, motor-efficiency reduction, and timed debug stop off. If comparing to an existing SIL run, use the same initial state, trajectory file, and aircraft and physics settings. [Mission preset][mission] · [Physics preset][physics]

### Verify the experiment before starting the client

For this QUADM example, keep `mode.enable_biplane_frame_data` false. Leave **Reduce Efficiency** and **Treat As Rigid Body** off. Enable **Log Network** for a step-by-step record of round-trip time and motor responses. Check the active values after loading the preset. [mission settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Configuring-Missions-and-Running-Batches) · [Frame conventions](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Coordinate-Frames-Units-and-Timing) · [Simulation logs](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulation-Logs-Reference)

The example’s 0.001 s physics step is distinct from the normal flight timer’s 0.010 s period. Check the step reported at the handshake. [The service callback](Flight-Stack-Architecture-and-Execution-Flow#3-lockstep-execution-and-the-chrono-simulator) uses that interval for the controller and the request’s simulation time for each sample. For a 100 Hz comparison, establish a separate matched pair of runs and verify 0.010 s in the recorded control intervals.

## 4. Verify that the workstation reaches the companion

**On the companion**, open a shell in the HIL checkout and start [ACSL](https://lafflitto.com/) Flight Stack. Keep this shell open through the end of the run.

```bash
cd ~/winged-hil
run_marker=$(mktemp)
hostname
./utils/start_lockstep.sh
```

The launcher may prompt for sudo. Its banner should identify the **companion hostname** and ROS domain `49`. On the **workstation**, in a separate shell with its ROS 2 environment sourced, check discovery before starting the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki).

```bash
export ROS_DOMAIN_ID=49
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 service list -t | grep '/acsl_lockstep/'
```

Look for `handshake`, `trajectory`, `step`, and `finish`. If they are absent, confirm the companion node is running, both machines permit ROS 2 discovery on the same network, and neither ROS installation is configured for localhost-only discovery. A successful SSH login checks IP connectivity only. If another [ACSL](https://lafflitto.com/) Flight Stack server is running on this domain, close it before the test so the workstation sends requests to the intended companion. [Flight-stack launcher][launcher] · [SIL and HIL troubleshooting](Troubleshooting#sil-and-hil)

The [launcher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh) sets domain 49 and requests UDPv4 through the Fast DDS environment. Confirm the actual middleware on both computers. A shell export applies only to processes started from that environment. Verify the service types against the [interface reference](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) and identify the serving host from its own handshake, step counts and new log. The banner is printed before the program starts.

**On the workstation**, select `Simulator → Run`. Look for an accepted handshake and a cached trajectory **in the companion console**. Let the mission run to its natural end, which depends on the active mission. The QUADM example takes about 15.2 s of simulation time including hover, landing and the end buffer. The duration on the clock can be longer. Before checking the saved exchange, confirm that the client reports `HIL / SIL finished`, the steps sent and computed are positive and equal, and the companion reports the corresponding finish time and count without sequence or non-finite-output errors. Record the count. The companion process exits after the finish reply. [Handshake, step, and finish checks][node]

## 5. Recover the HIL log and compare it with SIL

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §3.8 and Appendix J, §J.2. For this MRAC example, compare the baseline and adaptive commands at the same simulated instant. A change of processor can affect wall time even when the integration step remains fixed.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [pendulum regulation](https://adaptiveexamples.com/#ch03/pendulum)

Find the new file under the selected platform and controller. Copy the complete directory, including the settings that were actually loaded. Validate the record against the HIL count and timing, then compare it with the matching SIL record.

**QUADM example.** In the **same companion shell** after [ACSL](https://lafflitto.com/) Flight Stack exits, locate the log from this launch.

```bash
find "$PWD/src/acsl_flight/flight_log/quadm" -type f \
  -path '*/MRAC_GEOMETRIC/controller_log.log' -newer "$run_marker"
```

A single launch should yield one path. Copy its parent `MRAC_GEOMETRIC` directory, including `params/`, to the workstation. For example, in a **workstation** terminal, enter the SSH login and the absolute log path printed above. This creates a uniquely named results directory.

```bash
read -r -p "Companion login (user@address): " companion
read -r -p "Absolute controller_log.log path on the companion: " remote_log
results=$(mktemp -d "$HOME/quadm-hil-XXXXXX")
scp -r "$companion:$(dirname "$remote_log")" "$results/HIL-A"
ls "$results/HIL-A" "$results/HIL-A/params"
```

The copied directory should contain `controller_log.log`, `params/flight_main_params.json`, and `params/gains_MRAC_GEOMETRIC.json`. Run the sample check from the SIL tutorial on the copied log and enter the **HIL** completed step count. It checks the number of samples, increasing simulation time, and finite values in the four active command fields for this example. Verify the archived translational x proportional gain is 18.50 with scale 1.0 and that motor failure was disabled. If the run settings match the gain experiment’s nominal case, retain this directory as **HIL-A**. [Log check](Running-in-SIL-for-the-First-Time#5-find-and-check-your-controller-log) · [Gain experiment](Your-First-Control-Experiment)

Compare position, reference and every active motor command at the same **simulation time** in SIL-A and HIL-A. Compare `Algorithm Execution Time [us]` on the two processors. When network logging is enabled, the workstation’s `network.log` records `rtt_us` for a complete step request and reply. That interval includes communication and service processing. Lockstep waits for the reply before advancing, so a completed HIL mission can still contain controller calls longer than the intended onboard period. [Tracking and timing in SIL, HIL, and flight](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) · [Simulation round-trip measurement][rtt]

Preserve the client’s [results and active settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) with the controller directory. Match records by simulation time and step. The controller log can precede [output scaling](Actuator-Command-and-PX4-Interface-Reference#7-motor-failure-emulation).

## Verify the saved exchange

Use the [lockstep reference](SIL-and-HIL-Lockstep-Reference) to check the actual handshake, complete upload, ordered pairs and finish counts. Even an accepted finish can include duplicate steps or a failed computed reply. If the capture lacks an echoed sequence or status, record that limitation. The [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) include an independent header check for QUADM `mrac_geometric` and a checker for an explicitly exported series of paired requests and replies.

For a comparison, retain the controller log, both exact configurations, gains, actual trajectory, source changes, executable hash and the [simulation records](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results). Use the [run manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json). Record the simulation step separately from the uploaded reference spacing and the 10 ms onboard example.

### Account for time on two machines

Pair the controller samples with the verified client requests. For the same completed interval, record the number of replies, simulation-time span, elapsed workstation time, and median, 95th percentile and maximum of each available duration. Keep the controller’s internal microseconds separate from the client’s `rtt_us`. The latter also covers serialization, scheduling and service handling. Subtraction cannot isolate wire delay. Report missing samples and slow calls individually.

For example, 15.2 s of simulated time completed in 30.4 s on the workstation corresponds to a real-time factor of 0.50. The controller still advanced by the negotiated step. A lockstep mission can finish even when calls exceed that interval. Evaluate the 10 ms onboard timer separately on the intended installation.

### Reuse the nominal pair

Once the nominal SIL and HIL records agree on the inputs and timing, preserve them as [two separate trials](Preserving-a-Flight-Stack-Experiment#one-record-per-trial). They may serve as the A cases of [the gain experiment](Your-First-Control-Experiment) if the build and settings match. Verify the [effective gain on each host](Controller-Parameters-and-Gain-Tuning#check-two-files-without-changing-them) before changing one entry.

## Implementation references

- [Execution flow](Flight-Stack-Architecture-and-Execution-Flow).
- [State inputs](Sensor-and-State-Estimation-Reference).
- [Motor response](Actuator-Command-and-PX4-Interface-Reference).

[selector]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp
[interfaces]: https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/acsl_lockstep_interfaces/srv

[mission]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/SIL_HIL%20Default/sim-config.yaml
[physics]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/SIL_HIL%20Default/phy-config.yaml
[launcher]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh
[node]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp
[rtt]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-lockstep/sim-lockstep.cpp#L235-L285

---

[← Previous · First SIL run](Running-in-SIL-for-the-First-Time) · [Next · Controller parameters and gain tuning →](Controller-Parameters-and-Gain-Tuning)
