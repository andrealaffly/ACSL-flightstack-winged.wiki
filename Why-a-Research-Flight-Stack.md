# Why a research flight stack?

> [Home](Home) · [Project milestones](Milestones-of-the-Flight-Stack) · [Control architecture](Flight-Stack-Architecture) · [The companion project](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Why-a-Control-Oriented-Simulator)

A quadcopter cuts a corner on a prescribed path. Should we increase the position gain? The answer depends on where the discrepancy first appears. The requested path may have been sampled late. The internal target may lag the path. One motor may already have reached its limit. A position plot alone cannot distinguish those explanations.

The [Advanced Control Systems Lab](https://lafflitto.com/) develops this flight stack to make such questions testable. A user can change a control law in C++, run it against a simulated aircraft, inspect the forces and individual motor requests, and carry the implementation to a companion computer. The [source](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) and the [records](Logging-and-Data-Reference) let another user reconstruct what the controller saw and what it asked the aircraft to do.

## Follow one turn

Suppose the selected law is [geometric model reference adaptive control](Geometric-MRAC) (MRAC). At one instant in the turn, the aircraft is 20 cm ahead of the commanded position along the inertial $x$ axis. Its internal reference model is already 15 cm ahead of the command. The position error that drives the baseline feedback is just **5 cm**.

```math
\underbrace{p_x-p_{u,x}}_{\text{path error}}
=\underbrace{p_x-p_{r,x}}_{\text{model tracking error}}
+\underbrace{p_{r,x}-p_{u,x}}_{\text{model offset}}
=0.05\ \mathrm{m}+0.15\ \mathrm{m}.
```

Here $p$ is the measured position, $`p_u`$ the user command and $`p_r`$ the reference-model position. These values illustrate a calculation. To repeat it from a QUADM geometric MRAC log, read $`p_x`$, $`p_{u,x}`$ and $`p_{r,x}`$ from fields **3**, **18** and **9** of the [numeric payload](Logging-and-Data-Reference) at the same instant, then compare $`p_x-p_{r,x}`$ with field **27** and $`p_{r,x}-p_{u,x}`$ with field **36**. Check the [logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD_logger.cpp) for your build before using the numbers.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 3, §§3.3 and 3.8. Separate the model response to a command from the response of the controlled plant to the model. This tells you which error a change of gain could affect directly.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

Now follow the [baseline and adaptive forces](Outer-Loop-Position-Control), the [desired attitude](Translational-and-Rotational-Control) and the [individual motor requests](Inner-Loop-Attitude-Control). If the commanded motion already differs between two trials, return to [trajectory generation](Trajectory-and-Reference-Generation). If only the delivered command differs, inspect the [actuator interface](Actuator-Command-and-PX4-Interface-Reference). Each observation narrows the next experiment.

## What changes between experiments?

The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) models the aircraft and its environment. Its [repository](https://github.com/andrealaffly/acsl-chrono-simulator) also contains native controller implementations. In software-in-the-loop (SIL) and hardware-in-the-loop (HIL), the [flight-stack executable](Flight-Stack-Architecture-and-Execution-Flow) computes the commands for that simulated plant.

| Question | Experiment | Evidence to inspect |
|---|---|---|
| How does the design behave with the modeled plant? | Model-in-the-loop (MIL) using a native implementation, where available | Native run settings, trajectory, state and motor forces |
| What does the flight-stack C++ code compute? | [SIL](Running-in-SIL-for-the-First-Time) on one workstation | Build selection, accepted request, controller record and returned motor commands |
| What changes on the target processor? | [HIL](Running-in-HIL-for-the-First-Time) with the same simulated mission | Differences between replies at equal simulation times and the elapsed computation times on each host |
| What did the aircraft experience? | [Analysis of an existing flight record](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) | Controller inputs, PX4 state estimates and commands, plus independent measurements when available |

A lockstep client waits for the reply. A path can therefore look identical on two computers even when one takes much longer to compute each command. Measure both [tracking and timing](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#when-can-two-runs-be-compared). Before comparing native and flight-stack results, identify which [parameters and update equations](Controller-Parameters-and-Gain-Tuning) they actually share.

## What can be carried to another aircraft?

Take the question *How much control effort did the turn require?* to [QRBP, QUADM or X8](Aircraft-and-Controller-Coverage). You can reuse the trajectory comparison and the method for finding the first discrepancy. The airframe model, available controllers, effective gains, motor allocation and log layout must be checked again. A four-motor sum and an eight-motor sum can both represent thrust in newtons. Summing normalized commands across different calibrations does not give that quantity.

Start with [one gain change](Your-First-Control-Experiment), then [compare two controllers](Comparing-Controllers-in-SIL-and-HIL) or [implement a new law](Adding-a-New-Controller). Keep the [experiment record](Preserving-a-Flight-Stack-Experiment) with the result so that a second user can reproduce the comparison.

---

[← Previous · How to use this wiki](How-To-Use-Wiki) · [Next · Milestones of the flight stack →](Milestones-of-the-Flight-Stack)
