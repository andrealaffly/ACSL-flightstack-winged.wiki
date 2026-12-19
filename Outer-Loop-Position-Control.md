# Outer-loop position control

> [Control architecture](Flight-Stack-Architecture) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [Aircraft and controllers](Aircraft-and-Controller-Coverage) · [Inner loop](Inner-Loop-Attitude-Control)

Suppose a UAV is 20 cm ahead of its target and moving at the requested velocity. Which way should it tilt? A fixed-gain position controller will ask for a force that reduces the displacement. An adaptive controller may be tracking a different instantaneous target. To predict its command, first locate the state against which it forms the error.

The outer loop controls **translation**. In the cascaded implementations its output is an inertial force request $`\mu`$ in newtons. The [attitude generator](Translational-and-Rotational-Control) uses that vector and the requested heading to specify the thrust direction. Collective thrust travels to the mixer, while the desired attitude and its derivatives enter the [inner loop](Inner-Loop-Attitude-Control). [Standalone QUADM NMPC](Nonlinear-Model-Predictive-Control#two-predictive-architectures) instead chooses rotor forces jointly.

![Position and velocity errors drive baseline feedback. In geometric MRAC the adaptive correction joins the baseline before force direction and magnitude are computed.](images/architecture/outer.png)

## From a target to a force

Use the [working inertial frame](Coordinate-Frames-Units-and-Timing) $I$, with $`e_3=(0,0,1)^\top`$ pointing down. Denote the supplied position and velocity by $`p,v`$. Write the current tracking target as $`p_\star,v_\star,a_\star`$. For the QUADM PID and ordinary geometric MRAC examples, a common way to write the baseline **including gravity** is

```math
\begin{aligned}
e_p &= p-p_\star,\qquad e_v=v-v_\star,\qquad \dot z_e=e_p,\\
\mu_0 &= m\big(a_\star-K_pe_p-K_de_v-K_i z_e-g e_3\big).
\end{aligned}
```

The configured mass $m$ multiplies an acceleration. Thus $`K_p`$ has units of $`\mathrm{s}^{-2}`$, $`K_d`$ of $`\mathrm{s}^{-1}`$ and $`K_i`$ of $`\mathrm{s}^{-3}`$. At rest, with zero errors and a zero integral, $`\mu_0=-mg e_3`$. A positive vertical force in this calculation would point down.

| QUADM selection | Target used for feedback | Where the final force is formed |
|---|---|---|
| [`pid`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L233-L243) | User position, velocity and acceleration $`p_u,v_u,a_u`$. | The variable `mu_tran_baseline` excludes gravity. The next assignment subtracts weight to form `mu_tran_I`, which equals $`\mu_0`$ above. |
| [`mrac_geometric`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L378-L402) | Reference-model position, velocity and acceleration $`p_r,v_r,\dot v_r`$. | Here `mu_tran_baseline` already includes gravity. The [adaptive sum](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L477-L482) gives $`\mu=\mu_0+\mu_a`$. |

This distinction matters when porting a calculation. Subtracting weight again from the second baseline would add an extra upward force of $mg$.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.3–3.4, 3.8 and 3.11.4. Identify the baseline, the reference response and the adaptive correction. For a multirotor, the attitude dynamics determine how the force request is realized.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

In [ordinary geometric MRAC](Geometric-MRAC), the user trajectory drives the reference model through a command that includes the integral of $`p_r-p_u`$. The baseline uses a different integral, that of $`p-p_r`$. The [adaptive update](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L409-L438) uses the model-following error and the current regressors. The parameter estimates already in memory contribute to $`\mu_a`$ at this update. A small instantaneous error can coexist with a large learned correction.

## One position error, two controllers

Consider only the first horizontal coordinate. Take $`p_u=0`$, $`p=0.20`$ m, zero velocities and zero integral states. The user asks for zero acceleration and zero heading. These are **illustrative inputs to one calculation**, independent of any recorded flight.

**Fixed-gain example.** The [QUADM PID gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/PID/gains_PID.json) give $`K_{p,xx}=3.5`$ $`\mathrm{s}^{-2}`$. The requested acceleration is $`-0.70`$ m/s². With the [configured mass](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L60-L76) of 1.28941154 kg and $`g=9.81`$ m/s²,

```math
\mu=(-0.9026,0,-12.6491)^\top\ \mathrm{N},\qquad
T=\lVert\mu\rVert\simeq12.6813\ \mathrm{N}.
```

At the requested yaw, [the Euler construction](PID-and-PD-Feedback#2-from-force-to-tilt) gives zero roll and a **positive pitch of about $`4.08^\circ`$**. A nose-up tilt gives the negative horizontal component needed here. The collective slightly exceeds the hover value because the vertical component must still support the weight.

![Side view of the requested thrust vector for a positive position error. The desired nose-up attitude tilts thrust toward negative x while preserving its vertical component.](images/architecture/tilt.png)

**Model-following example.** Keep the same user and vehicle position but suppose $`p_r=0.15`$ m. The proportional term now sees $`0.05`$ m. The other $`0.15`$ m belongs to the model response. Use that controller's [own gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json), $`\dot v_r`$ and adaptive state to finish the calculation. The ratio of these two position errors does not determine the ratio of the force requests.

## From force to attitude

For a nonzero request, the ordinary geometric construction sets $`T=\lVert\mu\rVert`$ and $`b_{3d}=-\mu/T`$. The desired third body axis points **opposite** thrust. Combine it with the heading direction $`c_1=(\cos\psi_u,\sin\psi_u,0)^\top`$ to form the [desired rotation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L503-L527) $`R_{I\leftarrow B_d}`$. If $`b_{3d}`$ and $`c_1`$ are parallel, their cross product cannot define the second axis. Check both norms before interpreting a sudden angular-rate peak. The [Euler implementation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L249-L277) has its own fallback rules.

The actual thrust direction depends on $`R_{I\leftarrow B}`$. A difference between $`-T R_{I\leftarrow B}e_3`$ and $`\mu`$ can therefore persist even with the correct collective thrust. Inspect [command derivatives](Command-Filters-and-Reference-Derivatives) and [attitude tracking](Inner-Loop-Attitude-Control) before attributing the discrepancy to position gains.

## Inspect one controller update

Use the [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) and [row format](Logging-and-Data-Reference#2-decode-a-row). The table counts **payload fields from 1**, after the logger prefix. Field 1 is controller time. The positions apply to these two QUADM loggers on [`main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main).

| Signal | [PID logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD_logger.cpp) | [Geometric MRAC logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) |
|---|---|---|
| Supplied position, velocity | 3–5, 6–8 | 3–5, 6–8 |
| User position, velocity | 15–17, 18–20 | 18–20, 21–23 |
| Feedback position error | 27–29 against the user | 27–29 against the model |
| Model offset from user | No reference model | 36–38 |
| Inertial force in N | 45–47 | 45–47 baseline, 48–50 adaptive, 51–53 total |
| Collective in N | 51 | 90 |

**Check the same row twice.** For geometric MRAC, subtract user position from supplied position. Compare that result with fields 27–29 plus 36–38, component by component. Then add the two force vectors and compare their sum with 51–53 and its norm with field 90. Allow for printed precision. These checks use the errors and commands evaluated together. The [logger runs after integration](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L723-L755), but a [copied model state](Controller-Implementation-Reference#copied-state-and-cached-derivatives) can still hold the value used to compute the command. Check the source expression before shifting any series by a sample.

## How other selections change this calculation

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 4 and 7, §§4.3–4.6 and 7.4. Distinguish modifications to an update law from a change to the signal that drives adaptation.
>
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [dead-zone MRAC](https://adaptiveexamples.com/#ch04/deadzone) and [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac)  
> [Chapter 7 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch07)

- **QRBP.** Compare [`pid_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp) and [`mrac_omega`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp). Trace the wing-load terms actually used in the command. A computed aerodynamic signal can also serve only as a diagnostic.
- **QUADM.** The [two-layer law](Two-Layer-MRAC) changes the learning error. The [error-bounding law](Adaptive-Control-with-Error-Bounding-Control-Inputs) adds a correction to the command. In [hybrid NMPC](NMPC-with-Hybrid-MRAC), a predictive baseline replaces the PID baseline and the force used for direction is filtered.
- **X8.** [Geometric MRAC](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp) produces a force for an eight-motor airframe. Its mass, gains and [allocation](Actuator-Command-and-PX4-Interface-Reference) are specific to that aircraft.

For an experiment that changes only the outer loop, see [Implementing and testing a fixed outer loop](Implementing-and-Testing-a-Fixed-Outer-Loop). For the same control boundary in the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki), compare the [native position loop](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/MRAC-Outer-Loop). Match coordinate conventions, model state and input timing before comparing commands.

---

[← Previous · Translation and rotation](Translational-and-Rotational-Control) · [Next · Differentiators and command filters →](Command-Filters-and-Reference-Derivatives)
