# Trajectory and reference generation

> [Home](Home) · [Technical reference](Technical-Reference-Index) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

At 14 s the supplied onboard mission asks QUADM to hover. Which position does the controller see? The answer depends on the **last sample evaluated**. The onboard evaluator holds the previous position when it enters hover. A controller that evaluates future times can change that stored position.

## 1. Find the source of the command

| Execution path | Current reference | Reference at a different time |
|---|---|---|
| Flight | [Mission JSON](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json) selects a [polynomial file](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/acsl_flight/params/user_defined_trajectory). Elapsed maneuver time is controller time minus `start_time`. | The [same evaluator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L149-L223) updates its stored position and heading. |
| [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) SIL or HIL | [`Step`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv) carries the reference at the exact request time. | The [lockstep adapter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep_trajectory/lockstep_trajectory.cpp#L55-L73) looks up the nearest sample on the uploaded grid and clamps at the ends. |

The [build selects the trajectory implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.hpp#L171-L175). In lockstep the flight package still reads its [startup parameters](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_params/flight_params.cpp#L44-L95). The onboard file named there cannot establish which trajectory the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) sent. Retain the client’s selected file, initial state, reference upload and step records. See [simulation trajectory modules](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Trajectory-Modules) and the [lockstep reference](SIL-and-HIL-Lockstep-Reference).

Keep three quantities distinct. The user trajectory describes the task. An adaptive controller may generate a reference-model state with its own dynamics. A predictive controller may construct a separate vector of planned states. For path tracking use the user command and the corresponding physical point in the [same frame](Coordinate-Frames-Units-and-Timing).

## 2. Evaluate one polynomial segment

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.2 and 3.11.4.3. Distinguish the commanded trajectory from a reference model driven by that command. The coefficient order and time origin below come from the flight stack.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

The [reader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_params/flight_params.cpp#L187-L216) consumes `waypoint_times` and `piecewise_polynomial_coefficients`. For $n$ segments supply $`n+1`$ finite, strictly increasing times $`T_0=0,\ldots,T_n`$ and $3n$ coefficient rows. Rows $`3i,3i+1,3i+2`$ give x, y and z for segment $i$ using zero-based indices. The `waypoints` array helps check the design. Editing it alone leaves the command unchanged.

Let $`s=t-t_{\mathrm{start}}`$ and $`\tau=s-T_i`$. For one axis with a row $`[a_d,\ldots,a_1,a_0]`$,

```math
r_i(\tau)=\sum_{k=0}^d a_k\tau^k,\qquad
v_i(\tau)=\sum_{k=1}^d k a_k\tau^{k-1},\qquad
a_i(\tau)=\sum_{k=2}^d k(k-1)a_k\tau^{k-2}.
```

The [coefficient setup](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L64-L118) also obtains jerk by differentiation. The [polynomial helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp#L83-L91) takes descending powers. The [segment search](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L128-L144) returns the first matching closed interval, so an interior knot uses the segment on the **left**. An unmatched search falls back to segment zero at local time zero. The phase logic below takes precedence from the final knot onward.

Check the data before a run. For every internal knot compare the left endpoint at $`T_{i+1}-T_i`$ with the right segment at zero, including velocity and acceleration. Compare both terminal conditions with the following phase. The flight reader does not perform this complete validation.

**Checked examples.** The [trajectory directory](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main/src/acsl_flight/params/user_defined_trajectory) contains 36 JSON files with 504 coefficient rows, eight coefficients per row. Evaluating the polynomials in double precision gives maximum internal position, velocity and acceleration gaps below $`10^{-10}`$ in their respective SI units. The [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) include `trajectory_inventory.csv` with the file hashes, boundary values and individual residuals. These values describe the mathematical curves. The next section explains why an actual sample may differ.

## 3. Follow the onboard clock

The [mission schedule](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_params/flight_params.cpp#L83-L95) sets landing start to $`t_L=t_{\mathrm{start}}+T_n+t_{\mathrm{hover}}`$. The [landing and final buffer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/flight_params/flight_params.hpp#L64-L67) last 4 s and 2 s. The example uses [`takeoff_1meter.json`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/user_defined_trajectory/takeoff_1meter.json), the [supplied mission](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/flight_params/flight_main_params.json) and an ideal 10 ms timer aligned to the thresholds.

| Controller time | Action | Position supplied to the controller |
|---|---|---|
| 5.00 s, then 10.00 s | Request mode and arm, then transition from idle to flight | The transition tick at 10.00 s still publishes idle. |
| 10.01 through 13.99 s | Evaluate the maneuver | Evaluate x, y and z at elapsed time 0.01 through 3.99 s. |
| $`14\le t<24`$ s | Hover | Hold the last position with zero velocity and acceleration. The evaluator skips a fresh endpoint evaluation at 14 s. |
| $`24\le t<28`$ s | Land | Hold horizontal position. Use the [fixed vertical polynomial](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.hpp#L138-L168) at $`t-24`$ s, beginning at $`z=-1`$ m. |
| $`28\le t\le30`$ s | Final hold | Retain the last sampled position with zero velocity and acceleration. The 30 s callback still computes before changing state. |

The [mission callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp#L299-L383) advances one state at a time. A late timer changes the sampled times. At 28 s the polynomial’s mathematical endpoint is zero, while a 27.99 s last sample is approximately $`-1.36\times10^{-9}`$ m. Verify the recorded times even for a simple vertical command.

> **Landing compatibility.** Thirty-five supplied curves end at approximately $`z=-1`$ m in the local north–east–down frame. [`landing_1meter.json`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/user_defined_trajectory/landing_1meter.json) ends near zero. Selecting it as the main maneuver still appends the built-in landing, which begins at $`-1`$ m. The resulting target can jump upward by almost a metre. Check the final sampled position and the first landing target together.

## 4. Interpret yaw and its derivatives

For horizontal speed $`v_h=\sqrt{v_x^2+v_y^2}`$ at least 0.001 m/s during the maneuver, the [yaw calculation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L228-L338) points the command along the horizontal tangent. With horizontal jerk components $`j_x,j_y`$,

```math
\psi=\mathrm{atan2}(v_y,v_x),\qquad
\dot\psi=\frac{v_xa_y-v_ya_x}{v_h^2},
```

```math
\ddot\psi=\frac{v_xj_y-v_yj_x}{v_h^2}
-2\frac{v_xa_x+v_ya_y}{v_h^2}\dot\psi .
```

Below the speed threshold or at and after the final knot, the code keeps the previous yaw and sets both derivatives to zero. The previous yaw starts at zero. A vertical maneuver alone supplies no horizontal heading. For comparisons wrap the angle difference consistently and identify the initial heading used for the local frame. A derivative spike near a stop deserves a check of the horizontal speed and knot data.

## 5. Inspect predictive look-ahead near a phase boundary

[Coupled NMPC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L252-L288) and the [hybrid outer loop](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L519-L587) query future times and then query the present again. During onboard hover the present-time query reads the stored position. If the horizon reached landing, that position can already include vertical motion. Returning to the original time does not restore the old memory.

The following isolated calculation used the position evaluator and supplied takeoff file. It compared a current-only sequence against repeated horizon calls from 10.01 through 30.00 s. It sampled the current target **before** each new preview. Each preview visited indices 0 through 30 and then revisited the present.

| Sample at 23.99 s | Preview spacing | Interval between previews | Current $z$ (m) | Difference from current-only |
|---|---:|---:|---:|---:|
| Current queries alone | — | — | −1.000000 | 0 |
| Coupled NMPC pattern | 30 ms | 10 ms | −0.953863 | +46.14 mm |
| Hybrid outer-loop pattern | 20 ms | 20 ms | −0.989941 | +10.06 mm |

Positive $z$ points down. All three sequences return to $`-1`$ m at 24.00 s. These are **reference differences** in a calculation with no plant, solver or measured flight response. The [single-preview example](Nonlinear-Model-Predictive-Control#two-boundary-cases-in-the-reference) isolates one horizon. Here earlier previews also affect the input. A useful regression test retains the current command and the next command with and without preview, before and after each phase boundary.

For SIL and HIL, check [current versus cached samples](SIL-and-HIL-Lockstep-Reference#three-times-to-keep-separate) instead. A coarse cache can repeat a target across several predictions. Check the final cached time and endpoint clamping before interpreting a constant tail.

## 6. Check heading when the maneuver starts

The same memory effect can appear **before the aircraft has appreciable horizontal speed**. During an onboard hold the [yaw routine](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L228-L270) reuses the previous angle. A future query above the speed threshold writes a new angle. A query back at the current time below the threshold then keeps it.

Use [the 7.2 s bean file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/user_defined_trajectory/bean_trajectory0p2.json) with the 10 s start and ideal 10 ms calls. At controller time 10.08 s the horizontal speed is approximately 0.000868 m/s, below the 0.001 m/s threshold. The current-only yaw still equals its [initial value](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L50-L60) of zero. The preceding preview at 10.07 s visited the following final points.

| Query history | Last preview time, measured from the start of the maneuver | Yaw at the 10.08 s request | Difference from current-only |
|---|---:|---:|---:|
| Coupled NMPC | 0.97 s | +0.482547 rad | +27.65° |
| Hybrid outer NMPC | 0.67 s | +0.445033 rad | +25.50° |

At 10.09 s horizontal speed exceeds the threshold and all three histories again give the same tangent heading. The [coupled horizon](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L252-L288) uses yaw to form a rotation. The [hybrid controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L364-L369) saves the current yaw and uses it in the [commanded body axes](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L972-L988). For these two QUADM logs compare **field 18**, `User Yaw [rad]`, with the expected command. Measured yaw occupies field 27 for standalone NMPC and field 36 for the hybrid.

An isolated replay of all 36 files with each preview schedule found current-position differences for every file and current-yaw differences above $`10^{-7}`$ rad for the five bean files. The sampled velocity, acceleration, yaw rate and yaw acceleration agreed in these cases. Evaluating each horizon on a separate copy preserved the current-only values in all 72 cases. The calculation used the onboard evaluator, with no plant or controller optimization. It cannot establish an aircraft response or explain a particular flight without the command and state records.

## Next steps

[Define the two QUADM bean trajectories](Defining-a-Reference-Trajectory), [identify the command in a log](Logging-and-Data-Reference) and [compare the measured motion](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight).

---

[← Previous · Sensors and state estimation](Sensor-and-State-Estimation-Reference) · [Next · Controller implementation →](Controller-Implementation-Reference)
