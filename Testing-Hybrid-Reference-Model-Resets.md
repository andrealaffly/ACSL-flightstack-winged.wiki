# Testing hybrid reference-model resets

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index)

Does resetting a reference model improve how closely the aircraft follows the commanded path? A jump can reduce the difference between the measured state and the internal model immediately. The aircraft’s position at that instant has not changed. Measure the subsequent path error and motor demand independently.

## Design a reset test

Choose a controller that can enable and disable the same reset rule while keeping the continuous control law fixed. Look up the condition that triggers the jump, any minimum time between events, the states that change and the point at which the logger samples them. If the controller has no such mechanism, this test requires an implementation change.

| Question | Evidence to collect | QUADM example |
|---|---|---|
| Did the controller execute a reset? | Event flag or counter, event time and reset setting | `HYBRID.use_hybrid` in `nmpc_hybrid`, event flag and count |
| Did the jump follow the rule? | Measured state and model state immediately before and after the event, plus the last event time | Check the position threshold, dwell time and all six position and velocity components. |
| Did the maneuver improve? | Position relative to the user command and demand on each active motor in both runs | Compare the bean trajectory and all four motor commands with resets off and on. |

**QUADM example.** The [current selector](Aircraft-and-Controller-Coverage) registers `nmpc_hybrid` only for QUADM. Start with a matched pair in software-in-the-loop (SIL) and repeat it in hardware-in-the-loop (HIL). The equations, parameter paths, numerical checks and plotting script below belong to this implementation.

Both cases use the outer force optimizer, inner torque optimizer, translational adaptive law, and rotational adaptive law. Only the outer reference-model reset changes. The standalone NMPC experiment compares a different pair of controllers. [Compare geometric MRAC and standalone NMPC](Comparing-Controllers-in-SIL-and-HIL) · [Hybrid controller execution order][run]

The [NMPC with hybrid MRAC foundation](NMPC-with-Hybrid-MRAC) explains both optimizers and adaptive loops. [Hybrid reference-model resets](Hybrid-Reference-Model-Resets) derives the jump map and shows how to interpret the event row separately from user-trajectory tracking.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 9, §§9.2 and 9.4.2–9.4.5. Specify which states can jump and how the event time is detected. Compare the error just before and after the event with the later trajectory error.
>
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

## 1. Understand what can jump

First distinguish the physical state from the internal state that can jump. For QUADM, let $`x=[p^\top,v^\top]^\top`$ be the simulated aircraft position and velocity, $`x_m=[p_m^\top,v_m^\top]^\top`$ the translational reference-model state, and $`r_d`$ the user-commanded position. At the beginning of a controller call at simulation time $t$, the code tests two conditions using the pre-reset error:

```math
\lVert p(t)-p_m(t^-)\rVert_2 \geq \delta,\qquad t-t_{\mathrm{last}}\geq T_d .
```

When both hold and resets are enabled, the code applies

```math
x_m(t^+)=x(t)-\rho\bigl(x(t)-x_m(t^-)\bigr).
```

The supplied values are $`\delta=0.30`$ m, $`T_d=1.0`$ s, and $`\rho=0.5`$. Position alone triggers the jump. The jump halves the full six-component model-following error at that instant. The physical state, the commanded path, and the learned adaptive gains are retained. The rotational reference model continues its usual update. At startup the translational reference model is initialized from the measured state and the last-reset time is initialized to $`-T_d`$. That initial timestamp is a sentinel. The reset count starts at zero. [Reset guard and map][rule] · [Initialization and reset in the flight stack][reset] · [Supplied gains][gains]

## 2. Run the off/on pair

Initialize both runs identically, including the controller’s memory. Keep the reference, plant, sample interval, gains, disturbance history and initial conditions fixed. Change only the reset switch. Archive the effective settings and complete [exchange](SIL-and-HIL-Lockstep-Reference) for each run.

**QUADM settings**

1. Load **SIL_HIL Default** on the workstation. Keep `quadm`, `bean_trajectory0p2`, the 0.001 s step, domain 49, initial conditions, and nominal motor settings used in the first-run tutorial. Under `controller.quadm` turn `mrac_geometric` off, select `nmpc_hybrid` alone, and save the active simulation configuration. Keep this selection for both runs.
2. On the [ACSL](https://lafflitto.com/) Flight Stack host, set `SIMULATION_LOCKSTEP 1`, `SELECTED_PLATFORM __QUADM__`, and `SELECTED_CONTROLLER __NMPC_HYBRID__` in the same headers used for the first run. Rebuild with `colcon build --packages-up-to acsl_flight`. Use the workstation for the SIL pair and build on the companion for the HIL pair. [First SIL run](Running-in-SIL-for-the-First-Time) · [First HIL run](Running-in-HIL-for-the-First-Time)
3. Edit the host’s live `src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json`. For **off** use `"use_hybrid": false` in `HYBRID`. For **on** use `"use_hybrid": true`. Keep `error_norm_threshold`, `rho`, `dwell_time`, all solver and adaptive parameters, and the simulation settings identical. Restart `./utils/start_lockstep.sh` for each case. The constructor reads the JSON at startup, so changing this flag alone takes effect without recompiling.
4. Start a fresh mission for each run. Confirm the handshake, cached trajectory, natural finish near 15.2 s, and equal positive step counts. Copy each complete `NMPC_HYBRID/` results directory, including `params/`, under `SIL-off` and `SIL-on`. Repeat on the companion as `HIL-off` and `HIL-on`. Record the step count from each console. The archived gains must differ within each pair only in `HYBRID.use_hybrid`. [Flight-stack gain loading][load] · [Logged signals and parameter archive][log]

## 3. Establish whether a reset occurred

Identify events from the controller’s own diagnostics. Verify that the disabled run has no events and that the event count agrees with the flags in the enabled run. Check the time since the preceding event using the rule for this controller. If the record contains only post-jump samples, establish which pre-jump quantities can be reconstructed before checking the trigger.

| QUADM controller log field | How to use it |
|---|---|
| `Hybrid Reset Triggered [-]` | A value of 1 marks the controller call on which the jump took place. Use its `Controller Time [s]` as the event time. |
| `Number of Hybrid Resets [-]` | Starts at zero and increments once per flagged event. In the off case it should stay zero. |
| `Time of Last Hybrid Reset [s]` | Updates to the simulation time of each event and holds between events. Read it together with the count to exclude the initialization sentinel. |
| `Position x [m]`, `Reference Model Position x [m]`, `User Position x [m]`, and corresponding y and z fields | Form $`p-p_m`$ to inspect model following and $`p-r_d`$ to measure mission tracking. These errors answer different questions. |
| `Normalized Thrust 1 [-]` through `Normalized Thrust 4 [-]` | Overlay each motor’s command from the off and on runs at matching simulation times. |

In the QUADM implementation, the reset executes **before** the adaptive outer-loop correction and the step’s log write. The reset row already contains the updated model state. Its position error can therefore be below 0.30 m even though the guard fired. With the supplied nonzero $`\rho`$, the post-reset error divided by $`\rho`$ reconstructs the same-instant pre-reset error up to log precision. The previous row belongs to an earlier controller call. The physical tracking error $`p-r_d`$ need not decrease on the event row. [Guard call][reset] · [Outer-loop error after the jump][error] · [Controller step and logger][run]

### Check event timing against the complete record

Use the [QUADM lab kit](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip) with the [verified common count](Preserving-a-Flight-Stack-Experiment#4-score-only-comparable-runs). The checker compares the archived switch, gains, first translation state, requested translation and yaw. It checks binary flags, count increments, last-event times and dwell intervals. Also inspect solver calls. The controller can hold an earlier solution between solves.

```bash
LAB="$HOME/quadm-lab"
read -r -p "Verified steps per run " steps
python3 "$LAB/score_quadm.py" reset --steps "$steps" SIL-off SIL-on
```

The initial dwell check alone permits an event at time zero because the [initial last-event time](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L314-L316) is minus one dwell interval. For a direct check capture $x$, $`x_m^-`$, $`x_m^+`$, the previous event time and both copies of the integration state immediately around [the jump](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L451-L485). Check the pre-jump position norm, elapsed time, all six residuals $`x-x_m^+-\rho(x-x_m^-)`$ and the six entries written back. Compare everything outside that six-element block across the jump. The routine retains the learned matrices. Normal integration later in the call can change them.

### QUADM replay with a prescribed position offset

A repeatable test added 0.45 m to the measured x coordinate for $`2.251\le t<2.451`$ s, leaving the measured velocity unchanged. Both cases received the same disturbance and a later smooth excursion. This is a synthetic measurement test. The unmodified bean mission need not trigger an event.

| Period | Calls | Outer solves | Inner solves | Off events | On event times (s) |
|---|---:|---:|---:|---:|---|
| 1 ms | 15,201 | 761 | 3,041 | 0 | 2.251 and 4.690 |
| 10 ms | 1,521 | 761 | 1,521 | 0 | 2.260 and 4.680 |

The first event moved to the first available sample at the coarser period. The outer and inner solve flags indicate whether the solver ran on this call. They give no independent certificate of convergence. The standard 130-field record cannot by itself establish persistence of the learned matrices.

At 2.251 s, a diagnostic build measured a position-error norm of **0.394031 m immediately before** and **0.197016 m immediately after** the jump. The second value alone would miss the 0.30 m trigger. Across the four observed jumps the six-state identity held to $`10^{-12}`$ in a numerical check. Every stored integrator entry outside the six-element reference block was unchanged at the write. The direct outputs of the diagnostic and original builds matched sample by sample.

![Same-instant position error falls from 0.394 to 0.197 m at the first reset](images/quadm-reset-replay.png)

The two markers refer to the same measured state at 2.251 s. Only the post-jump value appears in the ordinary enabled log. The disabled trace helps interpret the first jump because the two internal histories still agree just before that event.

## 4. Compare what happens after the first event

At the first verified event, overlay the off/on records on a common time axis, for example from 0.25 s before the jump to 0.25 s after. Compare the position error relative to the model, the position error relative to the command, and every active motor command. Check that the two runs agree up to the first event within log precision. Later differences can include the accumulated effects of earlier resets. Score whole-maneuver tracking and motor demand as in the controller comparison tutorial as well.

<details>
<summary>QUADM example · verify the reset records and plot an event window</summary>

Save this block as `inspect_quadm_resets.py` on the workstation. It uses NumPy, pandas, and Matplotlib. Run `python3 inspect_quadm_resets.py SIL-off SIL-on` from the results folder. For the companion pair substitute `HIL-off HIL-on`. Each argument names the copied directory containing `controller_log.log` and `params/`. Verify each full log’s row count against the controller’s finish count first.

```python
import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

if len(sys.argv) != 3:
    sys.exit("Supply the off directory followed by the on directory.")
off, on = (Path(arg) for arg in sys.argv[1:])
def archived(run, name):
    return json.loads((run / "params" / name).read_text())

a, b = [archived(run, "gains_NMPC_HYBRID.json") for run in (off, on)]
a_flag = a["HYBRID"].pop("use_hybrid")
b_flag = b["HYBRID"].pop("use_hybrid")
if a_flag is not False or b_flag is not True or a != b:
    sys.exit("The two archived gains must differ only in use_hybrid (off, then on).")
if archived(off, "flight_main_params.json") != archived(on, "flight_main_params.json"):
    sys.exit("The archived flight parameters differ.")

clock = "Controller Time [s]"
flag, count, last = "Hybrid Reset Triggered [-]", "Number of Hybrid Resets [-]", "Time of Last Hybrid Reset [s]"
pos = [f"Position {k} [m]" for k in "xyz"]
model = [f"Reference Model Position {k} [m]" for k in "xyz"]
cmd = [f"User Position {k} [m]" for k in "xyz"]
motor = [f"Normalized Thrust {i} [-]" for i in range(1, 5)]
cols = [clock, flag, count, last, *pos, *model, *cmd, *motor]
frames = []
for run in (off, on):
    d = pd.read_csv(run / "controller_log.log", skipinitialspace=True, usecols=cols)
    t = d[clock].to_numpy()
    if (len(t) < 2 or not np.isfinite(d.to_numpy()).all()
            or not np.allclose(np.diff(t), 0.001, rtol=0, atol=2e-6)
            or abs(t[0]) > 0.0011 or abs(t[-1] - 15.2) > 0.0021):
        sys.exit(f"{run}: check mission duration, step size, and finite data.")
    f = d[flag].to_numpy()
    if not np.isin(f, [0, 1]).all() or not np.array_equal(f.cumsum(), d[count]):
        sys.exit(f"{run}: event flags and cumulative count disagree.")
    event_times = t[f == 1]
    dwell = a["HYBRID"]["dwell_time"]
    last_expected = np.maximum.accumulate(np.where(f == 1, t, -dwell))
    if (not np.allclose(d[last], last_expected, rtol=0, atol=1e-5)
            or np.any(np.diff(event_times) < dwell - 1e-5)):
        sys.exit(f"{run}: last-event timestamps or dwell intervals disagree.")
    print(f"{run.name}: {len(event_times)} resets at simulation times", event_times)
    frames.append(d)

d0, d1 = frames
if d0[flag].any():
    sys.exit("Reset recorded in the off case.")
if (len(d0) != len(d1) or not np.allclose(d0[[clock, *cmd]], d1[[clock, *cmd]], rtol=0, atol=1e-6)):
    sys.exit("The time grids or commanded positions differ.")
events = np.flatnonzero(d1[flag].to_numpy())
if len(events) == 0:
    print("On case completed with zero resets. There is no event window to plot.")
    sys.exit(0)
te = d1[clock].iloc[events[0]]
fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
for d, run, style in zip(frames, (off, on), ("--", "-")):
    w = d.loc[d[clock].between(te - 0.25, te + 0.25)]
    tau = w[clock] - te
    p = w[pos].to_numpy()
    axes[0].plot(tau, np.linalg.norm(p - w[model].to_numpy(), axis=1), style, label=run.name)
    axes[1].plot(tau, np.linalg.norm(p - w[cmd].to_numpy(), axis=1), style, label=run.name)
    for i, name in enumerate(motor):
        axes[2].plot(tau, w[name], style, color=f"C{i}", label=f"{run.name} M{i+1}")
for ax, label in zip(axes, ("Model error (m)", "Path error (m)", "Motor command (–)")):
    ax.axvline(0, color="0.5", linewidth=0.8)
    ax.set_ylabel(label)
    ax.legend(fontsize=8, ncol=2)
axes[-1].set_xlabel("Simulation time relative to first reset (s)")
fig.tight_layout()
fig.savefig(f"{on.name}-first-reset.png", dpi=180)
```

</details>

**If no reset occurs**, report zero events with the archived threshold, dwell time, mission, and observation interval. With zero events the enabled controller followed its continuous dynamics throughout. Compare the traces as a reproducibility check. This run supplies no measured post-reset response. If a later study changes the threshold or maneuver, give that study its own off/on pair and retain the nominal result. Compare SIL and HIL event times using simulation time, and report any differences together with their near-threshold error traces.

### Preserve the event

Keep the [off and on records](Preserving-a-Flight-Stack-Experiment#one-record-per-trial), the first event time, pre-event and post-event states, logger sampling order and any subsequent triggers. If the guard never fires, report that outcome separately. [Compare path errors](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) on the same interval, including the segment before the event.

## Implementation references

- [Controller implementation](Controller-Implementation-Reference).
- [Logs and data](Logging-and-Data-Reference).

[rule]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/adaptive_laws/hybrid_functions.hpp#L287-L351
[load]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L72-L81
[reset]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp
[error]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L796-L807
[run]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1515-L1556
[log]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_logger.cpp
[gains]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json

---

[← Previous · Compare controllers in SIL and HIL](Comparing-Controllers-in-SIL-and-HIL) · [Next · Test an incorrect mass estimate →](Testing-with-an-Incorrect-Mass-Estimate)
