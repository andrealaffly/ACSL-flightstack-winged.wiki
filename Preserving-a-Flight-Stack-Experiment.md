# Preserving a flight-stack experiment

> [Home](Home) · [Validation](Validation-and-Benchmarking) · [Logging](Logging-and-Data-Reference) · [simulation results](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results)

A colleague wants to rerun your experiment. Which executable did the companion load, which trajectory did the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) send, and which commands did the plant receive? Give the run a unique name and keep the evidence from both computers together. This procedure also works in a lab with no Internet access.

| Question | Record on the controller host | Record on the simulation workstation |
|---|---|---|
| What ran? | Host, repository revision, local changes, dependencies, build output, selected headers, executable path and hash | Simulation revision, local changes, build, executable and active mission files |
| What entered the controller? | Gains, flight parameters, platform, controller, mode, estimator and sample times | Actual trajectory bytes, initial state, frame flags, physics step, state samples and uploaded preview |
| What came back? | Complete run folder, controller timing and output before any loss wrapper | Request and reply pairs, actuator mapping and input, plant state, network timing and termination reason |

The build capture commands below use `evidence.py` from the [QUADM lab kit](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip). For the controller logs, use the [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip). Keep both outside the repository. Use the [run manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json) to index each trial and the [validation report](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Validation-Report.md) for a comparison. For offline access the files are under `downloads/` in the wiki package. Keep private run records outside the published wiki.

## One record per trial

Copy the [manifest template](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json) for **each attempt**, including interrupted runs. Use stable identifiers so that a pair can be reconstructed from the archived folders. The entries below are a plan for the [one-gain example](Your-First-Control-Experiment). They contain no measured results.

| `run.id` | Controller host | Effective x gain in $`\mathrm{s}^{-2}`$ | `comparison.baseline_run_ids` | Comparison |
|---|---|---:|---|---|
| `SIL-A-01` | Workstation | 18.50 | `[]` | Nominal run |
| `SIL-B-01` | Workstation | 20.35 | `["SIL-A-01"]` | Change the gain |
| `HIL-A-01` | Companion | 18.50 | `["SIL-A-01"]` | Change the host |
| `HIL-B-01` | Companion | 20.35 | `["HIL-A-01", "SIL-B-01"]` | Compare gains against the first baseline and hosts against the second |

In `comparison.independent_variable` name the change for each pair. Keep `run.completion_status` at `not_run` until the trial starts. Record the outcome and any `run.failure_or_exclusion_reason`. Give a retry a new identifier. Keep unavailable observations null and describe the limitation.

- Under `inputs` retain the raw and [effective gains](Controller-Parameters-and-Gain-Tuning#read-the-effective-matrix), the aircraft constants, initial conditions, actual mission and trajectory. Preserve the loaded copies from the controller host.
- Under `timing` separate `controller_rate_ms`, `physics_step_s`, `lockstep_step_s` and observed intervals. State which clock was active. Under `interfaces` retain the peer revision, domain, service definitions and accepted exchanges for a lockstep run.
- Under `records` name the state supplied to the controller and distinguish the requested, returned and applied motor values. Store the analysis version, selected interval, alignment and treatment of missing samples with the [reported score](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight).
- For MIL, use the [native run folder](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) and its own software identity. For flight, keep the PX4 and external records that exist. Mark interfaces that did not participate as inapplicable. Never assign a flight-stack binary to a native run.

Before moving the archive, verify its checksums and open one row of each log using the archived schema. A later checkout may assign different meanings to the same field numbers.

## 1. Capture the build on the machine that runs it

From the flight-stack root, after setting the [build switches](Configuration-Reference) and successfully rebuilding in a fresh shell, collect the following. Adjust the two directories for your system. The temporary name below uses QUADM as an example. Give each directory a name that identifies your aircraft and trial. Use a unique results directory for every run.

```bash
LAB="$HOME/quadm-lab"
run=$(mktemp -d "$HOME/quadm-run.XXXXXXXX")
printf '%s\n' "$run"
source install/setup.bash
hostname > "$run/host.txt"
git rev-parse HEAD > "$run/revision.txt"
git submodule status --recursive > "$run/submodules.txt"
git status --short --untracked-files=all > "$run/status.txt"
git diff --binary HEAD > "$run/tracked.patch"
python3 "$LAB/evidence.py" snapshot . "$run/source.json"
exe="$(ros2 pkg prefix acsl_flight)/lib/acsl_flight/start"
realpath "$exe" > "$run/executable.txt"
test -x "$exe" && sha256sum "$exe" > "$run/executable.sha256"
```

Check the prefix against this workspace. Save the build transcript, compiler, OS, ROS distribution and middleware versions. When possible, record the live process executable path and digest as well. A launcher can source a different environment. A digest identifies bytes and cannot reconstruct a missing binary. Preserve a permitted copy of the actual executable, build inputs and linked library versions.

The source inventory covers `acsl_flight` headers, sources, parameters, CMake and package files, the two interface packages and `utils/`. It reports file paths and SHA-256 values. It excludes the run logs, build tree, and Eigen and JSON submodule trees. Preserve the original source snapshot separately. A tracked diff alone misses new files, including an untracked lab controller. Record the actual submodule contents and local modifications too. Keep credentials, host identifiers and private measurements out of shared examples.

## 2. Establish what crossed the interface

Use the [client service reference](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference) alongside the [flight-stack server](SIL-and-HIL-Lockstep-Reference). On a workstation containing both trees, run the following from the flight-stack root.

```bash
python3 "$LAB/evidence.py" services . "$HOME/acsl-chrono-simulator"
```

For separate hosts use a copy of the actual peer definitions with their directory layout intact. Omitting the second path checks only the local files. The four [service sources](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/acsl_lockstep_interfaces/srv) at `0ec7e6c` match the SHA-256 values documented for the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) `1d7f4ce`. The mission settings in the first-run guides come from a different simulation revision, `d8c90e6`. Recheck both local trees, the installed ROS interfaces and protocol version. A file comparison alone cannot verify a running peer.

1. Record the accepted version, two keys and step size. Preserve ordered trajectory chunks, offsets, sample count, interval and successful acknowledgments.
2. Capture each Step request and reply at the client or another observable boundary. Check sequence, simulation time, success flag, all eight finite outputs and the subset applied to the plant. Retain the returned commands even when a loss experiment changes only one.
3. Record Finish status, time and independently counted requests, replies and controller rows. Use `check_steps.py` on the [documented CSV export](SIL-and-HIL-Lockstep-Reference). A controller log alone leaves the exchange unverified. If you lack the pairs, say which observations are missing.
4. Copy the complete controller directory and [simulation results](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Reading-and-Preserving-Simulation-Results) before changing the next run. Compare the archived gains with the effective values, including scaling. A filename alone cannot identify a polynomial or an edited gain matrix.

For flight data, replace the client side with the appropriate firmware, parameter set, PX4 log, sensor records and mapping of clocks. Retain estimator resets, status transitions, actual output channels and any dropouts. Keep flight and simulated records labeled separately.

## 3. Reconcile an offline run with a later commit

If the field computer lacks Git metadata, record the revision as unknown and keep the source tree, `source.json`, binary and runtime inputs. Run the snapshot command there before the experiment. A later commit date or similar directory name cannot establish identity.

In a separate checkout of a candidate revision from [main](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main), restore the recorded submodules, tracked changes and new files. Use the same settings and the same inventory scope. Keep the original evidence unchanged.

```bash
python3 "$LAB/evidence.py" compare . "$run/source.json"
```

Inspect all **added**, **missing** and **changed** paths. For example, a changed `global_config.hpp` may switch the entire execution route. A difference confined to a gain file may identify a deliberate trial. Reconcile each difference with the record. Report an exact match only for the compared files. Record the candidate commit, remaining differences and independent binary check. If evidence is missing, leave provenance unresolved.

## 4. Score only comparable runs

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 2, §§2.6 and 2.8. State the error and time interval used for the comparison. A finite record alone cannot establish an asymptotic guarantee.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

For another controller, use its own fields and scoring interval in the [tracking procedure](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight). The lab scorer is specialized to the complete QUADM **7.2 s bean plus hover, landing and end buffer**, at 1 ms. Use Python 3.10 or later with NumPy and pandas. Matplotlib is needed for `--plot`. In an isolated environment you can prepare the following.

```bash
python3 -m venv "$HOME/quadm-analysis"
source "$HOME/quadm-analysis/bin/activate"
python3 -m pip install numpy pandas 'matplotlib>=3.6'
python3 "$LAB/score_quadm.py" --help
```

Each input directory must contain `controller_log.log` and its sibling `params/` directory. Supply the common verified step count with `--steps`. These cases require loss disabled and matching flight settings. Keep the original path order.

| Mode | Ordered inputs | What the comparison isolates |
|---|---|---|
| [gain](Your-First-Control-Experiment) | Stock A, stock B | One proportional gain |
| [equivalence](Registering-and-Testing-a-Controller-Copy) | Stock, patch 01 | Independent implementation with unchanged law |
| [fixed](Implementing-and-Testing-a-Fixed-Outer-Loop) | Patch 02 nominal off, nominal on | Outer adaptation only |
| [mass](Testing-with-an-Incorrect-Mass-Estimate) | Nominal off, nominal on, low off, low on | Effect of assumed mass with and without adaptation |
| [compare](Comparing-Controllers-in-SIL-and-HIL) | Geometric MRAC, standalone NMPC | Two complete controllers |
| [reset](Testing-Hybrid-Reference-Model-Resets) | Hybrid off, hybrid on | Reset option with both adaptive loops retained |

The scorer checks the full header, finite fields, row count, time grid, recorded translation commands and initial position and velocity. It uses an absolute tolerance of $`10^{-6}`$ in each corresponding unit for paired samples and 2 µs for the 1 ms grid. It accepts a first sample at 0 or 1 ms and an end within about 2 ms of 15.2 s. Check phase boundaries, yaw, initial orientation and body rates, preview samples, external inputs and actual actuator responses independently. For a different duration, onboard data or nonuniform samples use the [general measurement procedure](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight).

---

[← Previous · Test a partial loss of motor effectiveness](Testing-Robustness-to-Partial-Loss-of-Motor-Effectiveness) · [Next · Measure tracking performance →](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight)
