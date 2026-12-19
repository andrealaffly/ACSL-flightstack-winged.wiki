# Validation and benchmarking

> [Contributing](Contributing) · [Measure tracking performance](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) · [Logging reference](Logging-and-Data-Reference)

A useful contribution states a claim, defines a check capable of disproving it, and preserves enough information to repeat that check. This page supplies an evidence workflow for [ACSL](https://lafflitto.com/) Flight Stack. It does not report new test results or establish universal acceptance thresholds. Choose tolerances and operating conditions before the comparison and explain their engineering basis.

## Match evidence to the claim

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 2, §§2.6 and 2.8. Use the stability and boundedness definitions to specify the domain, time interval and error signal. A finite set of trials can test a prediction within its stated scope.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

| Evidence | What it can establish | What still needs separate evidence |
| --- | --- | --- |
| Source and mathematical review | The implemented equations, dimensions, assumptions, data flow, and correspondence to a stated method. | Successful execution, timing, or performance. |
| Build | The named platform/controller/mode compiled and linked in the recorded environment. | Execution of the intended law or correctness of numerical results. |
| Focused numerical/replay checks | Behavior for specified inputs, state transitions, boundary cases, and regression tolerances. | Coverage beyond those cases or closed-loop flight behavior. |
| SIL | Closed-loop response with a specified simulated plant, configuration, and flight-stack build. | Target-processor cost or physical sensor/actuator behavior. |
| Companion-computer HIL used by these tutorials | Controller execution on the named companion with an external simulated plant. | PX4 transport, FCU timing, or actuator behavior unless explicitly included and recorded. |
| Physical test/flight | Behavior observed on the stated hardware and conditions, with the corresponding records. | A general stability theorem or unrestricted operating envelope. |

Report each relevant stage as **passed, failed, not run, or not applicable**. Include failed and interrupted runs in the accounting. A documentation-only correction may need source/link checks only. A new aircraft or controller claim needs the stronger evidence appropriate to that claim. State explicitly when a flight result is unavailable.

## Capture the build and run identity

Use one [run manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json) per attempt and the [validation report](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Validation-Report.md) for the comparison. The manifest is a manual record. Version 3 preserves the earlier keys and adds space for both service definitions, cache spacing, observed timing, paired messages and the command at each processing stage. Leave unavailable values null and explain their impact.

Identify the build by the full commit, local changes, untracked source files, submodules, toolchain, platform, class, mode and hash of the executable actually loaded. For SIL and HIL identify the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) independently. Keep the selected gains, exact trajectory, flight settings, hardware and calibration. Hash the original inputs before producing derived data.

From a prepared flight-stack workspace, collect the following outputs.

```bash
git rev-parse HEAD
git status --short
git submodule status --recursive
git diff --binary HEAD
colcon build --packages-up-to acsl_flight
```

Archive the command outputs and untracked inputs separately. The diff covers tracked changes relative to `HEAD`. Save untracked files separately. Source the intended ROS underlay as described in the [setup and troubleshooting guidance](Troubleshooting). Rebuild after selector, mode, C++, or compiled-constant edits. Use separate build workspaces for distinct comparison configurations when that makes their provenance easier to establish.

The [CMake configuration][build] contains an explicit source list and an `ament_lint_auto` block under `BUILD_TESTING`. Identify the checks actually executed and their results before claiming numerical test coverage. The [lockstep launcher][launcher] inspects a source setting. Preserve the executable hash and build record to establish what ran.

## Choose checks that expose the changed behavior

| Change | Targeted evidence to supply |
| --- | --- |
| Copy or refactor | Same-input comparison with the baseline, parameter and reference equality, declared tolerances, first discrepancy if it fails. Preserve both implementations during the check. |
| Frames/quaternion handling | Identity and nonzero roll/pitch/yaw cases, consistent quaternion and Euler representations, known vector rotations, round trips, sensor-offset and frame-transition cases where applicable. |
| State packing/integration | All allocated states and derivative slots accounted for, initialization/restart, candidate-state dependence or held-derivative semantics, step-size study against an independent numerical reference. |
| Filters/observers | Zero/nonzero initial conditions, steady-state gain, derivative response, input timing, and the actual consumer of the output. For an observer, evaluate estimation error against an independent reference. |
| Adaptation | Effective gains, signed updates, zero-error behavior, boundary/projection cases, parameter trajectories, command contribution, and sensitivity to integration step. |
| Prediction/optimization | Constraint residuals, solution/status checks, warm starts, reference preview endpoints, infeasible/nonfinite cases, and measured deadline/fallback behavior. |
| Allocation/calibration | Hover or another justified trim, isolated wrench demands, limits, reconstructed wrench residual, calibration range, command order, defined unused channels. |
| State or service interface | Valid/invalid/late/repeated inputs, timestamps and sequence behavior, protocol compatibility, and the stated handling of rejected data. |
| Logging | Field count/order, units, frame, sampling stage, schema compatibility, and whether the available fields suffice for the claimed analysis. |

Where a correction addresses a recorded finding, use that finding's specific closure evidence in the separate review report. A source explanation or an illustrative plot does not substitute for the required behavior check.

## Validate one run before comparing it

The [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) can check the file structure and a paired Step export. They require the observed inputs and counts. Define the acceptance tolerances and common comparison window before examining the result.

| Evidence | Check | A failure can mean |
|---|---|---|
| Build identity and [log layout](Logging-and-Data-Reference) | Select the platform and controller from the executable and configuration. Validate header order, finite rows, width and expected count. | Identical 217-field headers can hide different QUADM implementations. A valid subset can hide a truncated tail. |
| [Trajectory](Trajectory-and-Reference-Generation) and phase | Compare times, polynomial coefficients, first and last samples, current versus cached references and the horizon across each boundary. | A timing offset or a preview can alter the command before the plant responds. |
| [Lockstep](SIL-and-HIL-Lockstep-Reference) | Retain the handshake and all accepted chunks. Check first sequence zero, unit increments, matching echoes, successful replies, finite motors, time increments, distinct pairs and both final counts. | A duplicate and a missed sequence can leave the total unchanged. A failed computed reply can also count. |
| State and timing | Relate acquisition, receive, entry and publication times on registered clocks. Report maximum age, repeats, missing samples, duration distribution and deadline misses. | A consistent state snapshot can be old. Simulated time can advance correctly despite a wall-clock overrun. |
| Solver activity | For coupled, outer and inner updates record the configured interval, prediction grid, actual solve timestamps, held values, termination and limits. | Repeating the last cost on a held row can be mistaken for another solve. |
| [Motor path](Actuator-Command-and-PX4-Interface-Reference) | Align requested and bounded forces, computed normalized outputs, post-loss response or topic, actual plant input and relevant status. | Downstream substitution, mapping or double application of a loss can change the command. |

For example, with two computed requests numbered 0 and 0 and a reported count of two, mark count reconciliation **passed** and sequence integrity **failed**. Keep the original capture and report the first discrepancy. If no exchange record exists, mark sequence integrity **not run**. Document a separate rationale when a check is **not applicable**.

### Example evidence for a change to the preview evaluator

Run two independent evaluators on the same times. Query only the present in the first. In the second, insert the controller’s complete preview and the return query at each due solve. Compare the current value before preview, the restored value and the next current value at hover entry, landing entry and the final hold. Record the maximum signed difference and when it occurred. Use [the isolated calculation](Trajectory-and-Reference-Generation#5-inspect-predictive-look-ahead-near-a-phase-boundary) to define the regression case. A subsequent closed-loop test needs its own simulation inputs and outcome.

For a comparison spanning two projects, first [match the native and flight-stack missions](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#construct-a-common-test). The [four-trial record](Preserving-a-Flight-Stack-Experiment#one-record-per-trial) separates the effect of changing the processor from the effect of changing one gain.

## Design matched experiments
 
For a transfer between implementations, first use the stages below to distinguish an equation/adaptation difference from a changed plant or interface.

### Controller transfer evidence

| Stage | Comparison and acceptance record |
|---|---|
| Source correspondence | Map donor equations, helper formulas, parameters, states, initialization and outputs to the target. List every intentional difference and inherited issue. Preserve file hashes and the donor-to-baseline diff separately from the target patch. |
| Identical-input execution | Feed both implementations the same state/reference samples, step sizes and initialized controller memory. Compare intermediate model/filter/adaptive states, requested wrench, allocated/limited thrust and normalized commands at corresponding phases. Report the first differing step and signal. Provide a suitable harness or instrumentation for the two controllers. |
| Closed-loop integration | With the same simulated plant, maneuver and uncertainty realization, compare native MIL with the target SIL route. Check first-sample timing, reference interpolation, motor calibration and delivered commands before attributing differences to the law or changing tuning. |
| Claimed hardware route | Repeat the relevant cases on the intended companion and separately check PX4/physical interfaces when those are claimed. Preserve the actual binaries and hardware configuration. |

Choose absolute and relative tolerances by signal, units, precision and comparison purpose. For example, declare a componentwise rule `abs(a-b) <= atol + rtol*max(abs(a),abs(b))`. Record both tolerances and the worst discrepancy. Do not compare unrelated integration phases or use a generic position tolerance for an adaptive coefficient. Reset/initialization tests must include a nonzero initial mismatch when that activates the mechanism being transferred.

If the existing logs lack the samples, internal memory or precision needed for identical-input replay, mark that stage as not run or describe a justified alternative. A successful closed-loop trajectory or handshake does not fill that gap. An intentional equation, discretization or plant change calls for a comparison against its declared behavior rather than a claim of numerical equivalence. Keep tuning and deferred source repairs separate until the transfer's discrepancies are explained.

Identify whether the claim concerns equivalence, performance under uncertainty, sensitivity to a parameter or implementation cost. Hold the plant, initial state, trajectory, clocks/steps, disturbances, actuator model, reference provider, machine, and measurement procedure fixed except for the independent variable. Save effective adaptation gains and optimizer/filter settings, not only the controller name. Document any tuning budget or per-controller tuning differences.

For deterministic cases, establish baseline repeatability before attributing a difference to the change. For randomized noise or uncertainty, retain seeds and pair conditions where useful. Report the number of attempts, successful completions, exclusions, and reasons. Choose repetitions based on variability and the claim; this guide does not invent a required run count.

For comparisons across environments, see the [tracking tutorial](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight). The [selectable-controller exercise](Registering-and-Testing-a-Controller-Copy) uses an illustrative same-host absolute tolerance of `1e-5` for position, velocity and normalized commands in their own units. Preserve independent [run evidence](Preserving-a-Flight-Stack-Experiment). Derive separate thresholds for different processors or a changed plant.

## Compute and label the metrics

For samples in a declared common window, let `e_k = p_k - p_u,k` be user-trajectory position error. Report per-axis errors and, when useful, the vector metric

```math
e_{\mathrm{RMS}}=\sqrt{\frac{1}{N}\sum_{k=1}^{N}\|e_k\|_2^2},\qquad
e_{\max}=\max_k\|e_k\|_2.
```

These are equally weighted sample metrics. Use a stated time-weighted calculation for irregular sampling. If resampling, state the interpolation, overlap window, dropped samples, and whether discontinuities were excluded. For an adaptive/reference-model controller, report `p - p_r` separately from `p - p_u`; a model reset can change model-following error without changing the vehicle's user-trajectory error.

For attitude, specify Euler-axis errors and wrapping or a rotation-error angle with the quaternion/rotation convention used. For actuator demand, identify whether each quantity is requested force, allocated/clipped rotor thrust, calibrated normalized command, transmitted command, or measured actuator response. Report limit activity or allocation residual only from data that observes that stage. Normalized command is not a measurement of energy, electrical power, or physical thrust.

Report controller compute duration separately from complete callback/transport latency. Use measured distributions (including maximum and deadline misses) with the hardware and sample count. Explain missing instrumentation. The existing controller duration fields exclude logging and transport, and motor-failure scaling occurs after controller logging. Consequently, controller logs alone do not establish end-to-end timing or the final delivered motor command. [Execution order](Flight-Stack-Architecture-and-Execution-Flow) · [Log limitations](Logging-and-Data-Reference) · [Output boundaries](Actuator-Command-and-PX4-Interface-Reference)

## Make the result reproducible

Provide the manifest, exact inputs, raw logs, analysis code/version and invocation, checksums, report, and plots with axes/units. Include measured-state and user-reference traces, any internal reference used in a metric, and relevant command/constraint/status traces. Explain unavailable fields and conclusions they prevent. Retain the conditions under which the proposed method did not improve the result.

The [review checklist](Contribution-Review-Checklist) connects these records to source and wiki changes. These checks document the observed scope of a result. Deployment approval requires its own evidence.

[build]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/CMakeLists.txt
[launcher]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/utils/start_lockstep.sh

---

[← Previous · Add an aircraft](Adding-a-New-Aircraft) · [Next · Review checklist →](Contribution-Review-Checklist)
