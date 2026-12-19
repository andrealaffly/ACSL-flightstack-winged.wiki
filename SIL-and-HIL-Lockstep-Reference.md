# SIL and HIL lockstep reference

> [Home](Home) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

**Which computer advances the aircraft?** In software-in-the-loop (SIL) and hardware-in-the-loop (HIL), the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) advances the simulated plant. [ACSL](https://lafflitto.com/) Flight Stack computes the controller output. SIL can place both processes on the workstation. In the companion-computer HIL configuration the controller runs on the target computer. In both cases the client waits for a reply before advancing. A run can follow simulated time accurately and still miss a wall-clock deadline.

Use [the SIL and HIL instructions](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/SIL-and-HIL-Simulations) for the client and [its lockstep reference](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) for the other side of the connection. Start with [the first SIL run](Running-in-SIL-for-the-First-Time) or [the first HIL run](Running-in-HIL-for-the-First-Time) for the worked experiment.

## 1. Identify the processes and interfaces

The flight-stack [build configuration](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp) selects the execution path. The [controller selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) supplies the case-sensitive platform and controller keys. The [lockstep node](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L50-L76) advertises four ROS 2 services under `/acsl_lockstep/`. For example, a QUADM geometric MRAC build identifies itself as `quadm` and `mrac_geometric`. Record the binary actually started by the [launcher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh), its hash, both source revisions, the local changes, the loaded gains and the simulation configuration.

| Service suffix and definition | Client sends | Flight stack returns | Check before continuing |
|---|---|---|---|
| [`handshake`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Handshake.srv) | Protocol version, platform, controller, `step_size` in seconds | `accepted`, server version and keys, `message` | Version 3, both keys equal, finite positive step |
| [`trajectory`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Trajectory.srv) | `total_samples`, `first_index`, `dt` and eight flat arrays per chunk | `ok`, `message` | All chunks accepted, complete index range and consistent sampling |
| [`step`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv) | `seq`, simulation time, current state and current reference | `ok`, echoed `seq` and eight motor slots | Validate every request and response |
| [`finish`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Finish.srv) | `steps_sent`, final simulation time | `ok` and `steps_done` | Reconcile the entire exchange with both counts |

Keep copies of the [four service definitions](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/acsl_lockstep_interfaces/srv) from both builds. Compare their contents and the interfaces resolved in the sourced ROS environments. A matching version number alone cannot establish that two workspaces generated identical message types.

```mermaid
sequenceDiagram
    participant C as Model client
    participant S as Lockstep node
    participant K as Controller
    C->>S: Handshake
    S-->>C: Accepted and build keys
    loop Contiguous chunks
        C->>S: Trajectory
        S-->>C: Chunk status
    end
    loop Each simulation step
        C->>S: State and current reference
        S->>K: Update and run
        opt Preview requested
            K->>S: Query another time
            S-->>K: Nearest cached sample
        end
        K-->>S: Normalized outputs
        S-->>C: Sequence, status and motors
    end
    C->>S: Finish
    S-->>C: Status and computed count
```

The preview exchange in the diagram is a local lookup in the flight-stack process. Only the four named services cross the ROS boundary.

### Interpreting version differences

A registry entry can change independently of the four service definitions. For example, check the [two-layer QUADM entry](Aircraft-and-Controller-Coverage) in the actual builds on both hosts and the [timeline of controller additions](Milestones-of-the-Flight-Stack). Keep the negotiated pair, the service definitions and the [complete exchange](Preserving-a-Flight-Stack-Experiment#one-record-per-trial). When comparing with native MIL, check the [active timing in both programs](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#construct-a-common-test). Native execution has no flight-stack handshake.

## 2. Prepare a complete reference

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.2–3.4 and Appendix J, §J.2. Separate the trajectory supplied to the controller from the reference dynamics it integrates and from the interval used for each update.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03)

The [handshake callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L82-L135) records the integration step $h$ and expects sequence zero. It rejects a new handshake after a computed step. Rejection schedules an exit. Restart with the corrected build or settings before a new run.

A [trajectory chunk](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L143-L218) supplies $`m>0`$ consecutive samples. Each array contains $3m$ values in sample order. For two position samples, the order is $`x_0,y_0,z_0,x_1,y_1,z_1`$. The current `Step` supplies a single triple for each of the same eight quantities.

| Reference fields | Meaning | Units |
|---|---|---|
| `ref_position`, `ref_velocity`, `ref_acceleration` | Inertial x, y, z components | m, m/s, m/s² |
| `ref_angle`, `ref_angular_rate`, `ref_angular_rate_dot` | Roll, pitch, yaw and their first and second time derivatives | rad, rad/s, rad/s² |
| `ref_angular_velocity`, `ref_angular_acceleration` | Body angular velocity and angular acceleration components | rad/s, rad/s² |

Use the [frame conventions](Coordinate-Frames-Units-and-Timing) at both ends. Euler angle derivatives and body rates generally differ.

Begin at index zero. Each subsequent chunk must start at the number already received, keep the same total and fit the allocated cache. An index-zero chunk with an accepted total and spacing reinitializes storage **before** all array lengths are checked. A rejected restart can therefore invalidate a previous upload. Retain the requests and replies, verify finite samples and spacing independently, and repeat the complete upload after a failed restart. The first spacing must pass `dt > 0`, which also admits positive infinity. Later chunks do not update or validate this spacing. Reject nonfinite values and conflicting spacings in the run review. Uploads close at the first computed step.

### Three times to keep separate

| Quantity | Where it enters | Observable consequence |
|---|---|---|
| $h$ | `Handshake.step_size` | Passed to `controller_.run` for every computed exchange |
| $t$ | `Step.time` | Used for the current controller update, reference and failure clock |
| $`\Delta`$ | First chunk’s `Trajectory.dt` | Spacing for lookups on the uploaded grid |

For a request at $t$, the [adapter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep_trajectory/lockstep_trajectory.cpp#L55-L73) returns the current `Step` reference when the query time equals $t$ exactly. For another time $q$ it uses the cached index

```math
i=\min\left(N-1,\max\left(0,\mathrm{lround}(q/\Delta)\right)\right).
```

The grid starts at time zero. Positive half steps round up. Lookup clamps at either end without interpolation. For $`h=0.001`$ s, $`\Delta=0.020`$ s and $`t=0`$, a current request can return $`x=5`$ m even if the first two uploaded values are 7 and 9 m. Queries at 0.001 s and 0.011 s then return 7 and 9 m. This deliberately inconsistent example exposes which source supplies each value. For a comparison, check whether both representations describe the intended command at corresponding times. Archive $`\Delta`$ separately from both $h$ and the [prediction grid](Trajectory-and-Reference-Generation).

## 3. Read one step

The [request](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv#L5-L34) contains position and velocity, a scalar-first quaternion, roll, pitch and yaw, and the body rates $`p,q,r`$. The [callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L223-L310) stores the eight current reference vectors, calls `update` with the state and time, calls `run(h)` and reads getters 1 through 8. It then applies any [motor-loss emulation](Actuator-Command-and-PX4-Interface-Reference#7-motor-failure-emulation) using simulation time and checks all eight values for finiteness. The reply carries dimensionless commands. Record which four or eight slots the plant uses.

| Observation | How to interpret it |
|---|---|
| `ok=false` and eight zeros before readiness | The callback echoes the sequence and returns early. It has not computed a step. |
| Sequence jump or duplicate | The server warns, computes and expects the received sequence plus one next. A retry can advance controller memory again. |
| `ok=false` after computation | A motor value is nonfinite. The computation still counts and the offending value can remain in the reply. |
| `ok=true` | All eight output values passed the finiteness check. Verify their range, slot order and plant application separately. |
| `Finish.ok=true` | An accepted handshake and equal sent and computed counts. This does not certify unique sequences, successful replies, time increments or command delivery. |

The [finish callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L315-L335) schedules shutdown after about 500 ms even on a count mismatch. For example, two requests numbered 0 and 0 can produce two computations and an accepted count of two. Record both sequence numbers in capture order. Sorting or removing duplicates before validation hides this failure.

## 4. Check a captured run

Use the [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) in `downloads/ACSL_Flight_Stack_Record_Tools.zip`. The README defines a CSV export for complete paired exchanges. This export must come from an independent capture. A controller log alone cannot supply the response flag or sequence. The example assumes an observed 1 ms step, a successful finish and 15,200 exchanges on both sides.

```bash
python3 check_steps.py steps.csv --step 0.001 --tolerance 0.000000001 --sent 15200 --done 15200 --finish-ok 1
```

Compare the first discrepant pair against the [controller record](Logging-and-Data-Reference), [the simulation logs](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulation-Logs-Reference) and the actual plant input. For HIL, measure wall-clock round-trip time, controller computation and the target deadline separately. Report any missing records in the [run manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json).

See also [tracking performance](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight), [validation](Validation-and-Benchmarking) or [troubleshooting](Troubleshooting#sil-and-hil).

---

[← Previous · Actuator commands and PX4](Actuator-Command-and-PX4-Interface-Reference) · [Next · Logging and data →](Logging-and-Data-Reference)
