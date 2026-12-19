# Contribution review checklist

> [Contributing](Contributing) · [Controller workflow](Adding-a-New-Controller) · [Validation and benchmarking](Validation-and-Benchmarking)

Use this checklist to prepare and review a contribution to `andrealaffly/ACSL-flightstack-winged`. Scale it to the change: a citation correction needs bibliographic/link verification, while a new controller needs implementation and numerical evidence. Mark irrelevant items **not applicable, with a reason**. This is recommended review guidance, not a claim about installed CI or enforced repository policy.

## Problem, scope, and identity

- [ ] State the concrete problem and resulting behavior. Identify the full source revision, platform/controller pair, execution mode, and affected files.
- [ ] Distinguish an implemented feature from a proposed extension, a tutorial patch, and an experimental result.
- [ ] Identify related public issues and pull requests. Record the exact revision, uncommitted changes, submodules and build environment.
- [ ] Explain external peer/interface dependencies and the exact paired revisions used in any reported run.
- [ ] Preserve source notices and identify the origin/license of added code, data, or media. Add appropriate method/software citations.

## Implementation contract

- [ ] Check registration, concrete class, header/namespace identity, build inclusion, parameter loading, logger naming, and source identification.
- [ ] State input/output dimensions, units, frames, quaternion convention, motor order, and required reference derivatives.
- [ ] Use the [frame convention](Coordinate-Frames-Units-and-Timing#1-state-coordinates-and-rotations) for rotations and quaternions. Check $`v_A=R_{A\leftarrow B}v_B`$ on a known vector. Preserve literal field names and keep time indices outside the frame subscript.
- [ ] Trace initialization, state packing, derivatives, resets, caches/warm starts, and the consumers of new estimates or filtered signals.
- [ ] Identify the integration step, sampling/timing assumptions, optimizer prediction interval, and any changed discrete algorithm.
- [ ] Review allocation, calibration, saturation, finite-value handling, fallback behavior, and unused channels at each affected output stage.
- [ ] Explain changes to shared helpers, message definitions, parameter schemas, or log schemas and the effects on existing users.

## Evidence

- [ ] State the claim, experiment/check, tolerance or acceptance criterion, and rationale before interpreting the result.
- [ ] List the configurations actually built and the checks actually run. Attach results for failed checks and explain not-run stages.
- [ ] For copies/refactors, establish baseline equivalence. For new laws, preserve matched conditions and report tuning differences.
- [ ] Separate source registration, compilation, numerical checks, SIL, companion HIL, and physical-flight evidence.
- [ ] Archive run manifests, raw records, inputs, checksums, analysis versions/commands, and the identity of the executable used.
- [ ] Distinguish user-trajectory error from reference-model error; identify command sampling stages and timing coverage.
- [ ] For a claimed issue resolution, provide its closure evidence. Keep undocumented or unvalidated limitations visible.

### Check every claimed mode separately

Mark each row **passed**, **failed**, **not run** or **outside scope**. Link the evidence and state the test conditions. A build log and an executed result belong in separate columns of the [validation report](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Validation-Report.md) or in an attached table.

| Case | Build evidence | Runtime evidence |
|---|---|---|
| Host replay | Controller class, headers, compiler and any mocked interfaces | Repeatable inputs, independent expected result and first differing sample |
| SIL | `SIMULATION_LOCKSTEP 1`, installed binary and four service definitions | Peer revision, keys, preview, ordered replies, command mapping and completed counts |
| Companion HIL | Target CPU, independent build, binary and ROS underlay | Actual serving machine, domain, transport, controller durations and client round-trip times |
| PX4 path | `SIMULATION_LOCKSTEP 0`, firmware and interface package | Separately authorized target evidence for state freshness, status, active outputs and timing |

- [ ] Trace position and velocity reference points, attitude direction, units, time origin and the sign of each tracking error at one sample.
- [ ] Verify the counted motors, idle mask, all eight returned slots, allocation and post-scaling command. Match the physical or simulated motor order.
- [ ] For a solver, record preview source, solve flags, latest held control, costs, iterations, constraint checks and elapsed time, including overrun or failure behavior.
- [ ] For an observer, identify its input, each consumer, initialization and side effects. Compare feedback with observer monitoring alone and with substitution enabled when the implementation supports both.
- [ ] For resets, compare the pre-jump guard, update, retained state and next output. For log changes, check header, payload, units, column indices and [archived inputs](Preserving-a-Flight-Stack-Experiment).

## Documentation impact map

For a theoretical claim, cite the relevant chapter of [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237) near the equation or explanation. For example, cite Chapter 5, §§5.3–5.4 for adaptive backstepping and Chapter 6, §6.5 for its constrained form. Check the [chapter guide](Reading-Material#b1-robust-adaptive-systems) and identify any additional paper needed for the particular design. Link the chapter’s lecture slides and MATLAB examples wherever they are available. For a particular calculation, include the relevant example page.

> [Chapter 5 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch05) including [DC motor control](https://adaptiveexamples.com/#ch05/dc_motor)  
> [Chapter 6 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch06) including [fixed current-error bounds](https://adaptiveexamples.com/#ch06/dc_motor_backstepping)

Update the rows affected by the contribution; leave unrelated technical derivations intact.

| Change | Pages or artifacts to review |
| --- | --- |
| New aircraft/controller or port | [Coverage](Aircraft-and-Controller-Coverage), [architecture](Flight-Stack-Architecture), [translational/rotational control](Translational-and-Rotational-Control), [repository map](Repository-Folder-Map), [controller implementation](Controller-Implementation-Reference). |
| New law or changed equations | Relevant [foundation page](Technical-Reference-Index), [reading material](Reading-Material), [publications](Publications), and shared bibliography. Distinguish theory assumptions from implementation claims. |
| New selection, parameter, or dependency | [Configuration](Configuration-Reference), [setup](Recommended-Configuration-And-Parts), [troubleshooting](Troubleshooting), and affected tutorial instructions. |
| State, reference, frame, timing, or numerical changes | [State inputs](Sensor-and-State-Estimation-Reference), [reference generation](Trajectory-and-Reference-Generation), [frames/timing](Coordinate-Frames-Units-and-Timing), [execution flow](Flight-Stack-Architecture-and-Execution-Flow), [filters](Command-Filters-and-Reference-Derivatives). |
| Actuator or protocol changes | [Actuator interface](Actuator-Command-and-PX4-Interface-Reference), configuration, execution flow, and the peer compatibility record. |
| Logging or experimental evidence | [Logging](Logging-and-Data-Reference), [measurement tutorial](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight), report, manifest, and analysis reader/schema notes. |
| New or renamed wiki page | [Home](Home), sidebar, [reader guide](How-To-Use-Wiki), [technical index](Technical-Reference-Index), and [AI handover](AI-Reader-and-Handover). Preserve the architecture/fundamentals sections and existing valid routes. |

## Package and review

The pull-request description should lead with the problem and resulting behavior, then identify the affected combinations, validation, and remaining limits. The downloadable [validation report](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Validation-Report.md) provides a reusable structure. Avoid claiming checks were run because a template lists them.

For a wiki batch, provide the changed wiki-relative files and a complete inventory of additions, modifications, and intentional removals. If a consolidated archive is supplied, check that applying the delta/removal list to the baseline reproduces it. Resolve internal pages, anchors, and packaged downloads; check source links against the stated revision; synchronize the portable handover while excluding its own nested archive.

Keep private review notes, local credentials and unpublished run data outside the public files, downloads and portable handover.

After acceptance, record the source commit and wiki commit separately, reconcile any intervening changes, and update evidence/capability descriptions. Repository publication and runtime validation are distinct outcomes.

---

[← Previous · Validation and benchmarking](Validation-and-Benchmarking) · [Next · Technical reference index →](Technical-Reference-Index)
