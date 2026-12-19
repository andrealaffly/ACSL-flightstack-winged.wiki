# PID and PD feedback

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

A vehicle tracks altitude well until a steady payload error is introduced. A proportional term changes the force as the position departs from the reference. A derivative term responds to relative velocity. An integral term accumulates the persistent error and can supply the missing steady force. Understanding which error is integrated is the first step in comparing a fixed-gain controller with an adaptive one.

The flight stack provides two fixed-gain choices. [QUADM PID](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp) closes its rotational loop on Euler angles and Euler rates. [QRBP PID_OMEGA](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp) uses Euler attitude errors and body-rate errors. Both use proportional, integral and derivative gains. Setting a particular integral gain to zero gives a PD contribution on that axis. There is no separate `pd` selector. See [the PID and PD treatment](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/PID-and-PD-Control) for the simulation context.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 2, §§2.5–2.6 and 2.8.3. Locate the equilibrium after a constant disturbance and determine which error converges. Chapter 3, §3.8 explains how an adaptive term can augment such a baseline.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)  
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [pendulum regulation](https://adaptiveexamples.com/#ch03/pendulum)

## 1. Position tracking and a disturbance

Let $`p_u,v_u,a_u`$ be the requested position and its first two derivatives. Define $`e_p=p-p_u`$, $`e_v=v-v_u`$ and $`\dot z_p=e_p`$. With the down-positive convention and $`e_3=(0,0,1)^\top`$, the inertial propulsive force in both [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L230-L244) and [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp#L240-L254) is

```math
\mu=m_c\big(a_u-K_p e_p-K_d e_v-K_i z_p-g e_3\big).
```

Suppose that the mass is exactly $`m_c`$, the requested vector is realized immediately and the additive acceleration disturbance is $d$. Then

```math
\ddot e_p+K_d\dot e_p+K_p e_p+K_i z_p=d.
```

For one PD axis with constant $d$, a stable loop settles at $`e_p=d/k_p`$. With integral action, an equilibrium has $`e_p=0`$ and $`z_p=d/k_i`$. These statements assume compatible equilibria and sufficient control authority. For a constant disturbance in the PID case, the characteristic polynomial is $`s^3+k_ds^2+k_ps+k_i`$. The scalar Hurwitz conditions for positive gains include $`k_d k_p>k_i`$. When $`k_i=0`$, the position dynamics reduce to the second-order PD equation.

[The checks](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/control_law_helpers.hpp#L150-L203) require diagonal matrices, positive proportional and derivative entries, nonnegative integral entries and the strict product inequality. [QUADM](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L127-L143) and [QRBP](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp#L124-L140) apply them on both loops. They do not account for the full sampled attitude cascade or force clipping.

### A sign and units check

The [QUADM x gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/PID/gains_PID.json) are $`k_p=3.5`$, $`k_d=3.5`$ and $`k_i=0.25`$. A stationary reference, a 0.20 m positive x error, zero relative velocity and zero integral give a commanded x acceleration of $`-0.70`$ m/s². With [the nominal mass](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L65-L77) the x force is about $`-0.903`$ N. The vertical component still supports weight. If the error stays constant over one 10 ms step, the x integral increases by $`0.002`$ m·s. The next integral contribution to acceleration is $`-0.0005`$ m/s².

[Continue the numerical example through pitch and thrust](Outer-Loop-Position-Control#one-position-error-two-controllers) · [Follow the resulting moment to the mixer](Inner-Loop-Attitude-Control#follow-a-pitch-moment-to-four-motors)

## 2. From force to tilt

[`forceToEuler`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/control_law_helpers.hpp#L85-L118) uses the **desired** yaw $`\psi_d`$. For nonzero collective $`T=\lVert\mu\rVert`$ let $`h=R_z(-\psi_d)\mu/T`$ and $`r=\sqrt{h_x^2+h_z^2}`$. The regular case gives

```math
\phi_d=\mathrm{atan2}(h_y,r),\qquad
\theta_d=\mathrm{atan2}(-h_x,-h_z).
```

At $`T\le10^{-9}`$ the helper retains the previous finite roll and pitch, falling back to zero for a nonfinite previous value. If $`r\le10^{-12}`$ it retains pitch. These conventions are specific to the Euler construction. For example, at yaw zero a forward acceleration requires negative pitch. At yaw $`+\pi/2`$ the same inertial acceleration instead requires negative roll.

## 3. Which derivative belongs in the inner loop?

Use $`\eta=(\phi,\theta,\psi)^\top`$, $`e_\eta=\eta-\eta_d`$ with [wrapped yaw difference](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp#L168-L190) and $`\dot z_\eta=e_\eta`$. The [3–2–1 rate matrix](Coordinate-Frames-Units-and-Timing#body-rates-and-euler-rates) satisfies $`\omega=E(\eta)\dot\eta`$. Let $`J_c`$ be the configured inertia. Both implementations form $`\tau=J_c a_c+\omega\times(J_c\omega)`$, with different commands $`a_c`$.

### QUADM PID

[`update`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L180-L202) reads the user yaw, yaw rate and yaw acceleration and obtains $`\dot\eta=E(\eta)^{-1}\omega`$. [The command generator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L246-L276) first updates the roll and pitch filters, obtains desired rates, then drives the second pair **with those rate outputs**. The yaw components come directly from the reference. The [inner law](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L280-L303) uses

```math
a_c=-K_{p,\eta}e_\eta-K_{d,\eta}(\dot\eta-\dot\eta_d)-K_{i,\eta}z_\eta+\ddot\eta_d .
```

The code multiplies this Euler-coordinate expression directly by the inertia. An exact transformation of an Euler acceleration to a body angular acceleration would include $`E\ddot\eta+\dot E\dot\eta`$. The two expressions generally differ in coupled motion. The inverse rate map also becomes singular at $`\cos\theta=0`$.

### QRBP PID_OMEGA

[The QRBP path](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp#L257-L325) filters desired roll and pitch to obtain rates and uses the requested yaw rate. It constructs $`\omega_d=E(\eta)\dot\eta_d`$ at the **measured** attitude. Three filters differentiate the desired body-rate components to give $`\alpha_d`$. Here

```math
a_c=-K_{p,\eta}e_\eta-K_{d,\omega}(\omega-\omega_d)-K_{i,\eta}z_\eta+\alpha_d .
```

The [run function](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp#L350-L380) computes aerodynamic data. The two displayed control expressions do not subtract the nominal wing force and moment used in [QRBP rate MRAC](Classical-and-Robust-MRAC). A logged aerodynamic quantity by itself does not demonstrate compensation.

## 4. What to inspect in a comparison

| Question | QUADM | QRBP |
|---|---|---|
| Which build? | `__QUADM__` and `__PID__` | `__QRBP__` and `__PID_OMEGA__` |
| Where are gains loaded? | [Six unscaled arrays](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/PID/gains_PID.json) | [Scaled matrices under BASELINE](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/PID_OMEGA/gains_PID_OMEGA.json) |
| What persists? | [Four two-state filters and two three-vector integrals](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L205-L228) | [Five two-state filters and two three-vector integrals](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp#L212-L238) |
| Which records? | [PID logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD_logger.cpp) | [PID_OMEGA logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA_logger.cpp) |

For a coupled turn, compare the correct derivative signals before interpreting a large moment. Examine [filter initialization and scaling](Command-Filters-and-Reference-Derivatives) and [allocation limits](Actuator-Command-and-PX4-Interface-Reference). The integral derivatives in these two implementations use tracking errors. Do not assume a correction based on actual motor saturation. To isolate adaptive effects use a matched plant and baseline within one platform, since changing from QUADM to QRBP also changes the vehicle.

See also [the two physical loops](Translational-and-Rotational-Control), [robust MRAC](Classical-and-Robust-MRAC) or [the current registration table](Controller-Implementation-Reference).

---

[← Previous · Fundamentals and reading paths](Fundamentals-of-Feedback-Control-and-Observation) · [Next · Classical and robust MRAC →](Classical-and-Robust-MRAC)
