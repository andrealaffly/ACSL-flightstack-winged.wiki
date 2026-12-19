# Controller parameters and gain tuning

> [Choose a controller](Choosing-a-Controller) · [Configuration](Configuration-Reference) · [Implementation index](Technical-Reference-Index) · [First control experiment](Your-First-Control-Experiment)

A QUADM user and an X8 user compare files for `mrac_geometric`. Each finds **18.5** in the first entry of the position gain matrix. Yet for the same 10 cm error, the proportional term requests twice as much acceleration on QUADM. The difference is one line in the gain file.

Use this guide to identify the gain the executable applies, predict the effect of a change and design a controlled comparison. The numerical example uses **ordinary geometric model reference adaptive control (MRAC)**. Begin with your own aircraft and law. Use the [worked SIL and HIL experiment](Your-First-Control-Experiment) to test a change in simulation.

## Find the parameter that answers your question

Start at the [build selection](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp#L70-L73). The configuration on `main` at `0ec7e6c` selects QUADM and `__NMPC__`. To follow the example, select the [geometric MRAC build for lockstep](Running-in-SIL-for-the-First-Time) and confirm the handshake. A file in a neighboring controller directory can be edited without ever changing a command.

| What would you like to change? | Start with | What to keep fixed for the comparison |
|---|---|---|
| Position feedback with fixed gains | [QUADM PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/PID/gains_PID.json) uses root-level matrices. [QRBP PID_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/PID_OMEGA/gains_PID_OMEGA.json) groups feedback under `BASELINE`. | Target, orientation convention and the selected [inner loop](Inner-Loop-Attitude-Control). Confirm whether it tracks attitude or body rate. |
| How rapidly a model follows the path | Find `KP_refmod_translational` in the [QUADM geometric file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json#L3-L10). Plot model minus command. | Baseline gains, adaptive settings and input path |
| How strongly the aircraft corrects a position error relative to that model | Follow `KP_translational` from [the file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json#L27-L34) to [the force calculation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L398-L402). | Reference dynamics, other axes and all other feedback terms |
| How the adaptive correction develops | Trace the selected [update law](Classical-and-Robust-MRAC) and its [gain reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L62-L96). | Baseline, reference model, initial estimates, sampling interval and disturbance |
| The tradeoff between tracking and effort in a predictive law | Inspect the [coupled NMPC file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC/gains_NMPC.json) or the [hybrid file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json) with the [prediction architecture](Nonlinear-Model-Predictive-Control). | Grid, horizons, bounds, solver settings and update schedule. Record solver status and time. |

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.6, 3.8 and 3.9. Identify the target, feedback and adaptive terms before tuning. A cost used for an offline search describes how the candidates were ranked. Check the assumptions of the selected control law separately.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [genetic algorithm tuning](https://adaptiveexamples.com/#ch03/GAtuning) and [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

## Read the effective matrix

For a block read by [`jsonToScaledMatrix`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp#L249-L267), write $s$ for `scaling_coef` and $M$ for `matrix`. The gain is $`K=sM`$. The factor multiplies **every entry**, including any off-diagonal coupling. A change to one axis therefore belongs in the corresponding matrix entry. If $`s\ne0`$, a desired effective entry $k$ requires a stored entry $`k/s`$. If $`s=0`$, first determine why the block is disabled.

| Ordinary geometric MRAC | Stored diagonal | Scale | Effective diagonal in $`\mathrm{s}^{-2}`$ |
|---|---|---:|---|
| [QUADM file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json#L27-L34) · [reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L62-L96) | 18.5, 20.5, 34.5 | 1.0 | 18.5, 20.5, 34.5 |
| [X8 file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json#L27-L34) · [reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp#L51-L82) | 18.5, 20.5, 34.5 | 0.5 | 9.25, 10.25, 17.25 |

![Effective proportional gains for the x, y and z axes are 18.5, 20.5 and 34.5 on QUADM and 9.25, 10.25 and 17.25 on X8, in inverse seconds squared.](images/architecture/gains.png)

At the same positive $x$ error of $`0.10`$ m relative to the model, the contribution $`-K_{p,xx}e_x`$ is $`-1.85`$ m/s² for QUADM and $`-0.925`$ m/s² for X8. This calculation isolates **one term**. The aircraft also differ in mass, rotational dynamics, calibration and [motor layout](Aircraft-and-Controller-Coverage#aircraft-geometry-and-motor-order).

### Check two files without changing them

Run this from the flight-stack workspace root with Python 3. It reads the two files above. To compare archived trials, replace the two arguments with the actual gain files from cases A and B. The report includes off-diagonal entries. It checks only this block, so retain the complete JSON diff as well.

```bash
base=src/acsl_flight/params/control_algorithms
python3 - "$base/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json" \
          "$base/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json" <<'PY'
import json, math, sys

def number(x):
    if type(x) not in (float, int) or not math.isfinite(x):
        raise ValueError("expected a finite number")
    return x

def effective(path):
    with open(path, encoding="utf-8") as f:
        block = json.load(f)["TRANSLATIONAL"]["KP_translational"]
    m, s = block["matrix"], number(block["scaling_coef"])
    if len(m) != 3 or any(len(row) != 3 for row in m):
        raise ValueError("expected a 3 by 3 matrix")
    return [[number(s * number(x)) for x in row] for row in m]

a, b = map(effective, sys.argv[1:])
for i, row in enumerate(a):
    for j, x in enumerate(row):
        y = b[i][j]
        print(f"{i+1},{j+1}  A={x:g}  B={y:g}  B-A={y-x:g}")
PY
```

The first line should read `1,1  A=18.5  B=9.25  B-A=-9.25` for the files in the table. An unexpected value is a reason to check the checkout, the active aircraft and the copied files before interpreting a plot.

## Separate feedback from adaptation

In [QUADM geometric MRAC](Geometric-MRAC#2-baseline-and-adaptive-forces), the proportional term uses $`p-p_r`$, where $`p_r`$ is the model position. The model itself follows $`p_u`$, the user command. If the model already lags the requested turn, first determine which of $`p-p_r`$ and $`p_r-p_u`$ accounts for the path error. The [worked example](Why-a-Research-Flight-Stack#follow-one-turn) shows how to recover both terms.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 4, §§4.3–4.6. Modulation, a dead zone and projection influence different parts of the adaptive update. Use the error signal and the active bounds when interpreting an estimate history.
>
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [dead-zone MRAC](https://adaptiveexamples.com/#ch04/deadzone) and [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac)

| Parameter in the QUADM example | What to inspect before changing it |
|---|---|
| `Gamma_x_translational` | This is a 6 × 6 update gain. Its first effective entry is $`0.5\times0.05=0.025`$. Check the regressor, error and integration interval when comparing estimates. |
| `sigma_x_translational` | Trace the modulation term in the [adaptive law](Classical-and-Robust-MRAC) and compare the estimate history with the adaptive force. |
| `dead_zone_delta_translational` and `dead_zone_e0_translational` | Inspect the scalar that gates the update. A small position error alone does not determine that scalar. |
| `projection_x_max_x_translational` and `projection_epsilon_x_translational` | Check the bound, transition region, estimate initialization and direction of the proposed update. A projection indicator and a motor limit describe different events. |

Follow the [robustification settings](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json#L212-L225) into the [implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp). In its [logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp), fields **102–109** report dead-zone values and projection indicators. For the other aircraft and variants, use their own [parameter families](Configuration-Reference#6-pid-and-adaptive-gain-families) and [field dictionary](Logging-and-Data-Reference).

## Predict one change and test it

For QUADM, let A use $`K_{p,xx}=18.50`$ $`\mathrm{s}^{-2}`$ and B use $`20.35`$ $`\mathrm{s}^{-2}`$. This 10% perturbation is a **simulation exercise**. For the same $`e_x=+0.10`$ m and [configured mass](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp) of 1.28941154 kg, holding every other input and internal state fixed gives

```math
\Delta a_x=-(20.35-18.50)(0.10)=-0.185\ \mathrm{m/s^2},
\qquad \Delta \mu_{0,x}=m\,\Delta a_x\simeq-0.239\ \mathrm{N}.
```

This predicts the immediate difference in the baseline force. Once the aircraft move, both the tracking errors and adaptive corrections can differ. To interpret a later difference, compare the saved states and the other force terms at that time.

1. **Check startup.** Confirm the installed executable and working directory. The [QUADM constructor](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L62-L96) reads a relative path. Restart after a JSON edit and rebuild after changing a selector or compiled constant. Keep the [validation output](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L215-L247). The checks cover feedback and model dynamics, matrix properties and admissible robustification parameters. Check the [separate predictive readers](Controller-Implementation-Reference#6-what-startup-checks-establish) for NMPC.
2. **Run a controlled pair.** Use [SIL-A and SIL-B](Your-First-Control-Experiment) with a saved trajectory, identical initial conditions and one changed entry. Compare the two archived files. Decide the time window and the limits for accepting a run before looking at the results.
3. **Locate the effect.** For this [QUADM record](Logging-and-Data-Reference), compare fields 27–29 and 36–38, then baseline force 45–47, adaptive force 48–50 and total force 51–53. Compare bounded forces 94–97 with normalized outputs 98–101. Check what actually crossed the [Step interface](SIL-and-HIL-Lockstep-Reference).
4. **Repeat on the companion.** Compare HIL-A with HIL-B, then compare A across hosts and B across hosts. Report [tracking, actuator demand and calculation time](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) separately. A smaller position error can accompany longer computation or prolonged motor limiting.

## Transfer a candidate from simulation

The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supports [native gain tuning](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Controller-Parameters-and-Gain-Tuning) and an [offline Python search](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Python-Gain-Tuning-Reference). Its `GA_template` example adjusts X8 translational feedback. Keep the cost, penalties, ranges, seed, mission, versions and winning **effective values** from the search.

- Map each candidate to its equation, input, units, frame and output. Check whether the native and flight-stack implementations use the same target, axis order and update law. A predictive cost weight has no direct conversion to a proportional gain.
- Match the plant, sampled reference, controller updates, initialization and command limits [before comparing runs](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#when-can-two-runs-be-compared). For example, an effective entry of 9.25 requires a stored 18.5 at scale 0.5. Verify the loaded file on the host that runs the controller.
- Compare a common input sample, then a complete nominal SIL pair. Keep a second maneuver out of the search and use it to check the result. Repeat the comparison in HIL, including processor timing. Retain rejected candidates and the reasons for rejection in the [experiment record](Preserving-a-Flight-Stack-Experiment#one-record-per-trial).

A successful startup establishes only the checks that the selected class performs. A gain intended for a physical aircraft still needs the applicable [review and validation](Validation-and-Benchmarking).

---

[← Previous · First HIL run](Running-in-HIL-for-the-First-Time) · [Next · First control experiment →](Your-First-Control-Experiment)
