# Running in SIL for the first time

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

In **software-in-the-loop (SIL)**, the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) runs an aircraft model on a workstation. A separate flight-stack process on that workstation receives the simulated state, time and desired motion, then returns motor commands. A first run should establish which executable answered, whether the two processes completed every step, and which inputs produced the record. You need one workstation. The flight controller and companion computer can stay disconnected.

## Choose the aircraft, controller and mission

Start with an [aircraft and controller combination](Aircraft-and-Controller-Coverage) registered in the flight stack. Check the external controller choices in the client for that aircraft. Both programs must agree on the platform key, controller key, state convention and service definitions. A flight-stack registration alone establishes only the server side.

**QUADM example.** The supplied mission pairs the quadcopter with geometric model reference adaptive control (MRAC). Its log separates the baseline and adaptive contributions. The commands below follow that preset through a bean-shaped maneuver. The same sequence works for another compatible pair after you substitute its settings.

| What to establish for each run | QUADM example |
|---|---|
| Build the flight stack in lockstep mode. | `SIMULATION_LOCKSTEP 1` |
| Match both build selectors to the external mission keys. | `__QUADM__` and `__MRAC_GEOMETRIC__` correspond to `quadm` and `mrac_geometric`. |
| Check [state coordinates](Coordinate-Frames-Units-and-Timing) and the [motor order](Actuator-Command-and-PX4-Interface-Reference) against the plant. | Biplane frame data off, four active slots in order 1–4. |
| Agree on the time step and provide the reference. | `0.001` s and `bean_trajectory0p2` |
| Locate the gain file and the [record layout](Logging-and-Data-Reference) for this exact implementation. | `gains_MRAC_GEOMETRIC.json` and a 217-field controller record. |

**For a different aircraft or controller**, choose a [registered implementation](Aircraft-and-Controller-Coverage), select a compatible external controller in the [mission settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) and rebuild the flight stack. Retain the same [service sequence](SIL-and-HIL-Lockstep-Reference). Substitute the matching keys, gains, log path and checker arguments in the steps below. A change to the JSON gain file alone cannot select another controller.

Keep [the build settings](Configuration-Reference#example-selection-for-the-first-sil-and-hil-runs) open alongside the [simulation setup guide](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations). Record both source revisions.

## 1. Prepare one workstation

The commands below use native Ubuntu 22.04, ROS 2 Humble, and Bash. The workstation requirements include an NVIDIA GPU and at least 16 GB of RAM. Install the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) in `~/acsl-chrono-simulator` using its installation guide, including Git LFS, its submodules, and the ROS 2 components for SIL/HIL. If you have already installed it, you can start with the [ACSL](https://lafflitto.com/) Flight Stack checkout below. The mission settings on this page correspond to simulation revision `d8c90e6`. [Simulation installation](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Install-Chrono) · [Simulation revision and workstation requirements](https://github.com/andrealaffly/acsl-chrono-simulator/tree/d8c90e6f41a02b87e8d07425aeece8f718d6a43e)

In **Terminal 1**, clone [ACSL](https://lafflitto.com/) Flight Stack alongside the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki). Use a new directory and save the revision printed by `git rev-parse HEAD` along with the submodule revisions. After configuring the build, save `git diff` as a record of the header changes.

```bash
cd ~
git clone --branch main https://github.com/andrealaffly/ACSL-flightstack-winged.git
cd ACSL-flightstack-winged
git rev-parse HEAD
git submodule update --init --recursive
git submodule status --recursive
```

The last command should list both `eigen` and `json` with a leading space before each revision. A leading minus sign means the corresponding headers have yet to be downloaded. [Flight-stack submodules](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/.gitmodules)

With Humble installed and its apt repository configured, prepare the [ACSL](https://lafflitto.com/) Flight Stack build tools.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install build-essential git libasio-dev python3-colcon-common-extensions python3-rosdep
```

[ACSL](https://lafflitto.com/) Flight Stack also links **Boost 1.86 or later** (Log, Log Setup, System, Filesystem, and Thread) and **librealsense2**. The latter is a build dependency even for this camera-free exercise. If either is missing, use the Boost 1.86.0 and librealsense 2.53.1 build commands in the linked development-libraries section on this workstation. If this is the workstation’s first use of `rosdep`, run `sudo rosdep init` once. Then resolve the dependencies declared by the ROS packages from the [ACSL](https://lafflitto.com/) Flight Stack workspace root. [Development libraries](ODroid-Setup#install-the-development-libraries) · [Flight-stack build requirements](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/CMakeLists.txt#L34-L72)

```bash
cd ~/ACSL-flightstack-winged
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
```

<a id="2-select-the-controller-and-build-winged"></a>

## 2. Select the controller and build [ACSL](https://lafflitto.com/) Flight Stack

Set `SELECTED_PLATFORM` and `SELECTED_CONTROLLER` for your pair. Set `SIMULATION_LOCKSTEP` independently of those choices. Check the [gain path](Choosing-a-Controller) and disable motor disturbances for a nominal run.

**QUADM example.** The checkout selects QUADM **NMPC** on the normal PX4 path. For this preset, select **geometric MRAC** and enable lockstep. These are separate choices. In `src/acsl_flight/include/config/control_config.hpp`, change the value of `SELECTED_CONTROLLER` from `__NMPC__` to `__MRAC_GEOMETRIC__`. Leave the controller ID definitions above it as supplied. In `src/acsl_flight/include/config/global_config.hpp` change `SIMULATION_LOCKSTEP` from `0` to `1`. The original build uses the PX4 flight path.

| File under `src/acsl_flight/` | Setting for this run |
|---|---|
| `include/config/control_config.hpp` | `SELECTED_PLATFORM __QUADM__` and `SELECTED_CONTROLLER __MRAC_GEOMETRIC__` |
| `include/config/global_config.hpp` | `SIMULATION_LOCKSTEP 1` |
| `params/flight_params/flight_main_params.json` | `MotorFailureParams.enabled` is `false` |

Keep the supplied geometric MRAC gains for this run. Compile after changing both headers, then check that the shell can find the executable and the lockstep service definition. [Controller selectors](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) · [Lockstep switch](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp)

```bash
colcon build --packages-up-to acsl_flight
source install/setup.bash
ros2 pkg executables acsl_flight
ros2 interface show acsl_lockstep_interfaces/srv/Step
```

Continue once the build succeeds, the executable listing includes `acsl_flight start`, and the last command displays the service request and response.

### Check which program will answer

Before starting the server, [record the installed executable](Preserving-a-Flight-Stack-Experiment) and verify that the resolved prefix belongs to this workspace. Open a clean shell if an older overlay wins. The [launcher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh) checks the source switch, then sources the local installation. A source edit alone cannot change the installed program.

```bash
ros2 pkg prefix acsl_flight
sha256sum "$(ros2 pkg prefix acsl_flight)/lib/acsl_flight/start"
for srv in Handshake Trajectory Step Finish
do
  ros2 interface show "acsl_lockstep_interfaces/srv/$srv"
done
```

Look for protocol 3 and compare all four definitions with [the lockstep client](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference). Before the first mission, decide how to retain every reply. Enable network logging and preserve the simulation settings. Where that log omits a sequence or status, capture the missing fields at the client.

<a id="3-load-the-nominal-mission"></a>

<a id="3-load-the-example-mission"></a>

## 3. Load the matching mission

In **Terminal 2**, open the Control Panel in the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki).

```bash
cd ~/acsl-chrono-simulator
source /opt/ros/humble/setup.bash
python3 scripts/gui.py
```

On the `Simulator` page, select **Build** if this simulation revision has not yet been built. When the build succeeds, open **Settings → Load Mission**. Select a mission for the aircraft you compiled. Check that its controller, initial state, frame, trajectory, step and disturbance settings still match your plan after loading.

**QUADM example.** Choose **SIL_HIL Default**. Loading the preset applies its configuration. Check the following values before starting the run. If you edit an active settings file, use its **Save** button.

| Simulation setting | Value for the nominal mission |
|---|---|
| Flight-stack loop and ROS domain | `enable_flightstack_loop: true`, `ros_domain_id: 49` |
| Aircraft and controller | `quadm` and `mrac_geometric` |
| Reference | Polynomial trajectory enabled, filename `bean_trajectory0p2` |
| Physics | Step size `0.001` s |
| Initial conditions and disturbances | Random origin off, motor-efficiency reduction off, timed debug stop off |

The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies the reference in SIL. Calculate the expected finish time from the active trajectory and end phases. For this example the polynomial reaches its last waypoint at **7.2 s**. The preset then allows 2 s to hover, 4 s for landing, and a 2 s end buffer. Expect the natural finish at about **15.2 s of simulation time**. Wall-clock duration depends on the workstation. [Mission settings](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/SIL_HIL%20Default/sim-config.yaml) · [Physics settings](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/SIL_HIL%20Default/phy-config.yaml) · [Trajectory and hover time](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/chrono-assets/trajectories/minjerkpoly/bean_trajectory0p2.json) · [Mission end calculation](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L298-L320)

### Verify the experiment before starting the client

For this QUADM example, keep `mode.enable_biplane_frame_data` false. Leave **Reduce Efficiency** and **Treat As Rigid Body** off. Enable **Log Network** for a step-by-step record of round-trip time and motor responses. Check the active values after loading the preset. [mission settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Configuring-Missions-and-Running-Batches) · [Frame conventions](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Coordinate-Frames-Units-and-Timing) · [Simulation logs](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulation-Logs-Reference)

The example’s 0.001 s physics step is distinct from the normal flight timer’s 0.010 s period. Check the step reported at the handshake. [The service callback](Flight-Stack-Architecture-and-Execution-Flow#3-lockstep-execution-and-the-chrono-simulator) uses that interval for the controller and the request’s simulation time for each sample. For a 100 Hz comparison, establish a separate matched pair of runs and verify 0.010 s in the recorded control intervals.

<a id="4-start-winged-then-run-the-simulator"></a>

<a id="4-start-acsl-flight-stack-then-run-the-simulator"></a>

## 4. Start the flight stack, then run the mission

In **Terminal 1**, from the [ACSL](https://lafflitto.com/) Flight Stack workspace root, start the controller. The temporary file marks the start of this run so you can identify its log later. The launcher may prompt for your workstation’s sudo password. Keep this terminal open.

```bash
run_marker=$(mktemp)
./utils/start_lockstep.sh
```

Confirm that both processes use the same ROS domain. In the **Control Panel**, select `Simulator → Run` once [ACSL](https://lafflitto.com/) Flight Stack is running on the configured domain (`49` with the supplied launcher). Watch Terminal 1 for `Lockstep handshake ACCEPTED` and `trajectory cached`. These messages identify the accepted keys and the server’s cache report. Confirm the actual binary and check all upload responses against the sent chunks.

Let the mission finish. Terminal 1 should report `Simulation finished at t [s]` and `Steps computed`. The simulation console should report `HIL / SIL finished`, followed by the steps sent and the steps computed by [ACSL](https://lafflitto.com/) Flight Stack. **Record that count.** Both numbers should be positive and equal, and the mission should reach its scheduled end without a non-finite motor command or an interrupted step.

If the client waits for a service, check that the launcher is still running and both processes use domain `49`. If the handshake rejects the controller, recheck the two selections in step 2, rebuild [ACSL](https://lafflitto.com/) Flight Stack, and restart the launcher before starting another simulation run. Each completed run closes its [ACSL](https://lafflitto.com/) Flight Stack process. [SIL and HIL troubleshooting](Troubleshooting#sil-and-hil) · [Flight-stack launcher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh) · [Flight-stack finish check](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp)

## 5. Find and check your controller log

Locate the new log under the platform and controller that actually ran. The directory name, archived gains and field names should agree with the build. Use the independently observed step count and negotiated period for the check.

**QUADM example.** After Terminal 1 returns to the prompt, run the following in **that same terminal**, from the [ACSL](https://lafflitto.com/) Flight Stack workspace root.

```bash
find src/acsl_flight/flight_log/quadm -type f \
  -path '*/MRAC_GEOMETRIC/controller_log.log' -newer "$run_marker"
```

For one launch, expect one path of the form `src/acsl_flight/flight_log/quadm/YYYY_MM_DD/flight_run_HH_MM_SS/MRAC_GEOMETRIC/controller_log.log`. In its sibling `params/` directory, check the archived `flight_main_params.json` and `gains_MRAC_GEOMETRIC.json`. The former should show motor failure disabled. In the latter, `TRANSLATIONAL → KP_translational → matrix` should have **18.50** in its first row and first column, with `scaling_coef` equal to **1.0**. These copies identify the settings used by this run. [QUADM log and archived parameters](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp)

Extract the [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) into `$HOME/flight-record-tools` and keep `fields.csv` with the script. In Terminal 1 enter the path above and the count obtained from the client and server. The checker reads the bracketed metadata and trailing delimiter, validates the exact 217-field schema and checks the numeric data, row count and sample period.

```bash
read -r -p "Controller log path " log_file
read -r -p "Agreed completed steps " steps
python3 "$HOME/flight-record-tools/check_record.py" \
  --platform quadm --record mrac_geometric --expected-rows "$steps" \
  --period 0.001 --tolerance 0.000002 "$log_file"
```

A clean record is one part of the result. Inspect the start time, 7.2 s endpoint, hover and descent against the actual requests. Never infer the number of accepted requests by counting controller rows.

Keep the entire `MRAC_GEOMETRIC/` directory and record the simulation revision, mission name, and any settings you changed. Once the exchange below is verified, a nominal run with the supplied gains and mission settings can serve as **SIL-A**. The next tutorial uses this baseline to measure what changes when you increase one outer-loop gain by 10 percent. You can also repeat this nominal mission on a physical companion computer to obtain HIL-A. [First HIL run](Running-in-HIL-for-the-First-Time) · [Your first control experiment](Your-First-Control-Experiment)

Preserve the client’s [results and active settings](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) with the controller directory. Match records by simulation time and step. The controller log can precede [output scaling](Actuator-Command-and-PX4-Interface-Reference#7-motor-failure-emulation).

## Verify the saved exchange

Use the [lockstep reference](SIL-and-HIL-Lockstep-Reference) to check the actual handshake, complete upload, ordered pairs and finish counts. Even an accepted finish can include duplicate steps or a failed computed reply. If the capture lacks an echoed sequence or status, record that limitation. The [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) include an independent header check for QUADM `mrac_geometric` and a checker for an explicitly exported series of paired requests and replies.

For a comparison, retain the controller log, both exact configurations, gains, actual trajectory, source changes, executable hash and the [simulation records](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results). Use the [run manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json). Record the simulation step separately from the uploaded reference spacing and the 10 ms onboard example.

### What can you conclude?

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §3.8. For the geometric MRAC example, compare the baseline and adaptive contributions to the force. A successful SIL exchange alone says nothing about how much either term contributed.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [pendulum regulation](https://adaptiveexamples.com/#ch03/pendulum)

| Evidence | Conclusion |
|---|---|
| Correct executable and four visible services | Ready to attempt the mission |
| Accepted handshake and complete preview with consistent interval and indices | Ready to check the controller calls |
| Ordered successful pairs, finite commands, matching finish counts, archived inputs and matching log | The intended SIL exchange completed |
| Matched trajectory, plant inputs and observed states | You can now [measure tracking](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) and change one gain |

Keep an incomplete run for troubleshooting and label the missing observation. Advance to [HIL](Running-in-HIL-for-the-First-Time) with a reproducible baseline.

## Repeat SIL with another aircraft or controller

**Change aircraft.** Review the [platform settings](Choosing-a-Controller), controller gains, reference, frame conventions and actuator map together. For example, the X8 geometric MRAC logger has 225 fields and eight active outputs. If the client supports the chosen X8 mission, set both platform selections accordingly, rebuild, and check the new log with `--platform x8 --record mrac_geometric`. Inspect all eight commands. For QRBP, confirm the flight regime and the [body frame](Coordinate-Frames-Units-and-Timing) before interpreting attitude.

**Change only the controller.** To study QUADM with standalone NMPC, select `__NMPC__` and keep `SIMULATION_LOCKSTEP` at `1`. Verify that your simulation build offers the matching external `quadm / nmpc` pair. Select it there, rebuild the flight stack and verify the keys in the handshake. Use the [NMPC gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC/gains_NMPC.json) and its [77-field record](Logging-and-Data-Reference#3-controller-field-map). For the log checker, change `--record mrac_geometric` to `--record nmpc` and supply the actual period and step count. Keep the reference and plant fixed for a [controller comparison](Comparing-Controllers-in-SIL-and-HIL).

### Reuse the workstation run

Preserve [the baseline trial](Preserving-a-Flight-Stack-Experiment#one-record-per-trial) before changing a parameter. To examine a processor change, [repeat in HIL](Running-in-HIL-for-the-First-Time) with the same nominal inputs. To study a gain on this workstation, [read its effective value](Controller-Parameters-and-Gain-Tuning) and run the [SIL pair](Your-First-Control-Experiment).

## Implementation references

- [Execution flow](Flight-Stack-Architecture-and-Execution-Flow).
- [Configuration](Configuration-Reference).
- [Logs and data](Logging-and-Data-Reference).

---

[← Previous · Define a reference trajectory](Defining-a-Reference-Trajectory) · [Next · First HIL run →](Running-in-HIL-for-the-First-Time)
