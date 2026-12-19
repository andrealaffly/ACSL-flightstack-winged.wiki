# State estimation and internal estimates

> [Control architecture](Translational-and-Rotational-Control) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [Sensor and state reference](Sensor-and-State-Estimation-Reference) · [Command filters](Command-Filters-and-Reference-Derivatives) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

The [ACSL](https://lafflitto.com/) Flight Stack receives a vehicle state and computes commands from it. In normal flight, that state arrives through PX4 odometry. In simulation lockstep, it arrives in the caller's `Step` request. The controller can also maintain reference states, adaptive coefficients, nominal predictions and an integral disturbance estimate. These quantities answer different questions. The [selector][selector] and [build mode][global] on `main` currently choose QUADM NMPC in normal flight mode.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 8, §§8.2–8.4. Write down the output available to the observer and the quantity it seeks to reconstruct. Then trace the source of the vehicle state used by the control law.
>
> [Chapter 8 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch08) including [adaptive observation of a pendulum](https://adaptiveexamples.com/#ch08/pendulum)

## 1. The estimation problem and the supplied vehicle state

Let $`p(t),v(t),\omega(t)\in\mathbb R^3`$ and $`R_{I\leftarrow B}(t)\in SO(3)`$ denote actual position, velocity, body angular velocity and the rotation from the body frame $B$ into the [working inertial frame](Coordinate-Frames-Units-and-Timing#1-state-coordinates-and-rotations) $I$. Position and velocity are expressed in the controller’s working inertial frame, which may be yaw-aligned relative to north–east–down (NED). Angular velocity uses body forward–right–down (FRD) coordinates. A navigation estimator seeks approximations to these physical quantities from sensor measurements. A general local-coordinate description is

```math
\dot x_p(t)=f(t,x_p(t),u(t),\theta)+d(t),\qquad
y_m(t)=h(t,x_p(t))+n(t),
```

where $`x_p(t)\in\mathcal X\subseteq\mathbb R^n`$ is a plant-state representation, $`u(t)\in\mathbb R^m`$ is its input, $`\theta\in\mathbb R^q`$ collects uncertain parameters, $`d(t)\in\mathbb R^n`$ is process/model error and $`n(t)\in\mathbb R^r`$ is measurement error. Here $`f:\mathbb R_{\ge0}\times\mathcal X\times\mathbb R^m\times\mathbb R^q\to\mathbb R^n`$ and $`h:\mathbb R_{\ge0}\times\mathcal X\to\mathbb R^r`$. This is a conceptual estimation model, not an additional estimator implemented by the companion code.

Write $`\bar p,\bar v,\bar R_{I\leftarrow B},\bar\omega`$ for the quantities actually supplied to a controller. The bar distinguishes interface values from physical truth. It does not prescribe how the upstream estimator was designed. A log field named “measured” records such a supplied quantity. In lockstep it may represent simulated truth, a simulated estimate or a deliberately perturbed state, depending on the caller. The service declaration alone does not establish which. [Controller input call][control] · [Step contract][step-interface]

| Execution path | Producer and processing | Meaning at the controller |
| --- | --- | --- |
| Normal flight | Optional MOCAP or T265 VIO publishes external odometry to PX4. The companion receives `/fmu/out/vehicle_odometry`, applies startup corrections and stores a coherent sample for the control node. | PX4-returned and locally corrected state. Publishing external odometry does not demonstrate that PX4 fused it. |
| Normal flight without either external-vision driver | PX4 odometry still feeds the same reader. | State quality and sensor availability depend on the actual PX4 installation and settings. The companion branch does not verify a GPS/RTK solution. |
| Simulation lockstep, including companion HIL | The `Step` service passes one request's state directly to `update(...)`. | Caller-supplied state. The normal PX4 reader and its origin corrections are bypassed. |

The [sensor reference](Sensor-and-State-Estimation-Reference) contains the packet layouts, transformations and metadata. The [execution reference](Flight-Stack-Architecture-and-Execution-Flow) identifies which nodes run. [Bridge][bridge] · [Reader][reader] · [Step handling][step]

The interface carries position, velocity, a scalar-first quaternion, Euler angles and body angular velocity. It does **not** carry measured linear/angular acceleration, sensor biases, covariance, estimator quality or a measurement-acquisition timestamp. Reference acceleration is supplied through a separate trajectory interface. An Euler-coordinate Jacobian relates Euler rates to body angular velocity. Quaternion-based controllers use a rotation and body rates directly. Supply mutually consistent Euler and quaternion representations when comparing those controllers. [Step declaration][step-interface] · [Frames, units and timing](Coordinate-Frames-Units-and-Timing)

## 2. State corrections and timing are part of the interpretation

During acquisition, the reader updates the origin on each accepted odometry message. The callback that first sees `control_time > start_time` still acquires offsets. The next accepted callback uses the saved correction. The reported position is zero during acquisition. Velocity and body rates can already be nonzero. [Reader behavior][reader]

With motion capture or visual-inertial odometry, the reader rotates both translated position and inertial velocity through the negative initial heading. The rotation from the original NED frame $N$ into $I$ acts on the left of the attitude quaternion, $`q_{I\leftarrow B}=q_{I\leftarrow N}\otimes q_{N\leftarrow B}`$, where $`q_{I\leftarrow N}`$ is the inverse initial-yaw quaternion. Body rates remain in body axes. Without either vision source, the reader translates position and retains the original heading. See [the worked example](Coordinate-Frames-Units-and-Timing#worked-check-with-a-90-degree-startup-heading).

A sequence counter protects a complete [state snapshot][state] during concurrent writes. The [timer][control] can read the same sample more than once, so sample consistency does not guarantee freshness. In lockstep, the [handshake][handshake] supplies the integration interval and each request carries a complete state.

Consequently, an experiment that studies estimation should record the measurement source, acquisition/publication timing and frame alignment in addition to the controller trajectory error. A noisy or delayed input can change control performance even when the controller's desired-command filters are unchanged.

## 3. What each internal quantity represents

| Quantity | What is being represented | Feedback used to update it | Valid interpretation |
| --- | --- | --- | --- |
| Supplied $`\bar p,\bar v,\bar R_{I\leftarrow B},\bar\omega`$ | Physical vehicle motion, as delivered by the selected input path | Upstream estimator or lockstep caller | Vehicle-state input. Independent truth is needed to measure estimation error. |
| Translational $`x_r=(p_r^\top,v_r^\top)^\top`$ and angular-rate $`\omega_r`$ | Desired model-following behavior | Reference commands, and the implemented reference feedback/initialization | Controller reference states. A hybrid jump changes $`x_r`$ without moving the aircraft. |
| $`\widehat K_x,\widehat K_r,\widehat\Theta`$ | Coefficients of an adaptive force or torque correction | Tracking/model-following error and regressors | Adaptive control parameters. Their values need not identify physical mass, inertia, drag or wind. |
| Filter states $`z_f`$ and their outputs | Smoothed desired signals or approximate command derivatives | Command angle, virtual force or desired body rate | Command generation. These do not estimate actual vehicle acceleration. |
| Predicted $`x(j\mid k)`$ | State at stage $j$ of the plan computed at controller update $k$ | Initialization from supplied current state, then nominal dynamics | Optimization prediction. Future stages are not future sensor observations. |
| `d_hat` in predictive controllers | An inertial acceleration offset inferred from integrated tracking error | Position error and configured integral gain | Model compensation, not a direct disturbance measurement. |
| Hybrid `wind_estimate` | A configured wind-velocity vector used in a drag regressor | Loaded from JSON, with no online update in this implementation | Assumed wind, not an estimate reconstructed from the weather stream. |

The underlying equations appear in [classical and robust MRAC](Classical-and-Robust-MRAC), [geometric MRAC](Geometric-MRAC), [standalone NMPC](Nonlinear-Model-Predictive-Control), and [NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC). [Hybrid reference/parameter updates][hybrid-source] · [Geometric updates][geo-source]

For example, reference-model error and commanded-path error are

```math
e_{\mathrm{model}}(t)=\bar p(t)-p_r(t),\qquad
e_{\mathrm{path}}(t)=\bar p(t)-p_u(t),
```

where $`p_u(t)\in\mathbb R^3`$ is the user trajectory. Estimation error would instead involve $`\bar p(t)-p(t)`$, with actual $`p(t)`$ established independently. Small model-following error can coexist with path error or biased state input. A [hybrid reference reset](Hybrid-Reference-Model-Resets) can instantaneously reduce the first error while leaving the other two unchanged.

## 4. Integral disturbance compensation

### Standalone QUADM NMPC

Let $`z_e(t)\in\mathbb R^3`$ have units m·s. The implementation integrates user-position error and clips each component of the resulting acceleration offset.

```math
\dot z_e(t)=\bar p(t)-p_u(t),\qquad
\widehat d(t)=\mathrm{sat}_{d_{\max}}\!\bigl(K_i z_e(t)\bigr),
```

where $`K_i\in\mathbb R^{3\times3}`$ has units $`\mathrm{s}^{-3}`$ and $`d_{\max}\in\mathbb R_{>0}^3`$ has units m/s². The checked-in values are $`K_i=\mathrm{diag}(1,1,2)`$ and $`d_{\max}=(3,3,3)^\top`$. At a controller tick, the estimate uses the stored integral. Integration advances that integral for the next tick. The prediction holds the current $`\widehat d`$ throughout the prediction horizon.

**Frame direction and prediction time.** In $`R_{I\leftarrow B}(j\mid k)`$, the arrow maps body components into the working frame. The argument $`(j\mid k)`$ identifies stage $j$ of the prediction made at update $k$. For example, $`R_{I\leftarrow B}(2\mid k)e_3`$ gives the predicted body down axis in working coordinates two prediction steps ahead. The predicted acceleration is

```math
a(j\mid k)=g e_3+\widehat d_k-
\frac{T(j\mid k)}{m_c}R_{I\leftarrow B}(j\mid k)e_3,
\qquad e_3=(0,0,1)^\top,
```

where $`m_c>0`$ is the configured mass and $`T(j\mid k)>0`$ is the predicted collective thrust. The same estimate enters the thrust direction used to construct the horizon reference. [Integral and estimate][nmpc-estimate] · [Prediction/reference generation][nmpc-prediction] · [Gains][nmpc-gains]

**Example.** Suppose a supplied down-position error remains $`+0.20`$ m for 2 s, starting with zero integral. Before saturation, the vertical estimate reaches $`2(0.20)(2)=+0.80`$ m/s². The nominal model interprets this as an extra downward acceleration. For level stationary hover its balancing thrust is $`m_c(g+0.80)`$. This arithmetic explains the compensation sign. It is not a prediction of a closed-loop experiment, since feedback would generally change the error during those 2 s.

The same error could arise from a force disturbance, incorrect mass, a position bias, reference mismatch or actuator limitations. This integral alone cannot distinguish those causes. In particular, clipping $`\widehat d`$ does not clamp $`z_e`$ or implement back-calculation anti-windup. The source continues integrating position error when the estimate is saturated. [Estimate and integration][nmpc-estimate]

### QUADM NMPC with hybrid MRAC

This class has an optional integral compensation path, disabled by `use_nmpc_disturbance_estimate=false` in the supplied gains. When enabled, its integrand is $`\bar p-p_r`$, where $`p_r`$ is the internal translational reference position, and its estimate is $`\mathrm{sat}_{d_{\max}}(K_i z_e)`$. The translational predictor uses $`g e_3+\widehat d+\mu/m_c`$, where $`\mu`$ is an inertial propulsive-force command. The separate adaptive force correction remains part of MRAC. [Hybrid estimate][hybrid-estimate] · [Outer predictor][hybrid-prediction] · [Hybrid gains][hybrid-gains]

When disabled, the function sets both `d_hat` and the integrand to zero. Gains are loaded at construction. This is not a documented live-switch service. A hybrid reference jump occurs before the estimate calculation, so an enabled integral subsequently uses the post-jump reference. The reset does not clear the integral, adaptive gains or command-filter states. [Runtime order][hybrid-run] · [Reference jump][hybrid-reset]

The hybrid `wind_estimate=(0,0,0)` m/s is a different field. It is loaded from the gains file and enters relative velocity in a drag regressor. There is no weather-to-wind-estimate update in that path. The weather stream is an ancillary record, not an additional controller measurement. [Hybrid parameter and regressor code][hybrid-source]

## 5. Observers and differentiators on QRBP

> **Theory.** [Chapter 8, §§8.5–8.6](https://link.springer.com/book/9783032503237). Identify the auxiliary estimation dynamics and the variable-structure terms separately when comparing the four variants.
>
> [Chapter 8 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch08) including [two-layer observation](https://adaptiveexamples.com/#ch08/two_layer_pendulum) and [a variable-structure observer in feedback](https://adaptiveexamples.com/#ch08/output_feedback_pendulum)

An observer updates an estimate of a plant state using measured output. A simple linear example makes the role of output injection explicit. For $`x_p\in\mathbb R^n`$, $`u\in\mathbb R^m`$, $`y_m\in\mathbb R^r`$ and constant compatible matrices, consider

```math
\begin{aligned}
\dot x_p&=Ax_p+Bu+d,&y_m&=Cx_p+n,\\
\dot{\widehat x}&=A\widehat x+Bu+L(y_m-C\widehat x).
\end{aligned}
```

With $`e_o=\widehat x-x_p`$, the error equation is

```math
\dot e_o=(A-LC)e_o+Ln-d.
```

If $`(A,C)`$ is detectable, $`L\in\mathbb R^{n\times r}`$ can be chosen so that $`A-LC`$ is Hurwitz. For $`d=n=0`$, this gives exponential error convergence. With bounded nonzero $`d,n`$, the stable error system instead has a forced response. Increasing correction gains can change noise sensitivity as well as convergence speed. These are statements about this illustrative observer, not a theorem verified for the flight stack or the upstream PX4 estimator.

A model-reference adaptive observer (MRAO) additionally needs a specified uncertain plant/output model, an implemented estimate equation, parameter-update laws and the assumptions supporting its error argument. A model-reference adaptive differentiator (MRAD) estimates derivatives with an adaptive mechanism. In contrast, the command filters in [Command filters and reference derivatives](Command-Filters-and-Reference-Derivatives) have fixed matrices and are driven by desired signals. Their presence inside an MRAC controller does not make them adaptive observers.

On QRBP, [`MRAC_OBSERVER`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) runs four translational adaptive observers and four angular differentiators alongside the control law. The [configuration](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json) provides a basic, variable-structure, two-layer and combined variant in each family.

| Signal | Where to trace it | Interpretation |
|---|---|---|
| Measured output | [Translational observer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L979-L1008) | The supplied $`C=[0_{3\times3}\ I_3]`$ selects velocity from position and velocity. |
| Angular measurements | [Initialization and yaw unwrapping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L395-L440) | A branch crossing in a wrapped angle can look like a large derivative. Use the same angular convention in the comparison. |
| Integrated estimates | [Estimator callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L564-L628) | A separate 267-state vector advances in RK4 substeps no longer than 2.5 ms. |
| Feedback and recorded estimates | [Controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp) and [logger](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp) | The estimates are recorded in parallel. Feedback still uses the supplied state. |

A small tracking error therefore gives no direct measurement of observer error. Compare each estimate with an independently established reference for the same quantity, coordinate frame and time. See [the signal path](Sensor-and-State-Estimation-Reference#6-controller-internal-estimates-and-filters).

### Compare like quantities at the same instant

Use [the eight estimator paths](Model-Reference-Adaptive-Observers-and-Differentiators) for the state definitions and the [QRBP gain file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json) for their output matrices. The translational innovation uses velocity. For the differentiators the input includes an integral of Euler angles and the unwrapped angle vector. Their rate estimates are Euler derivatives. Body gyroscope components coincide with Euler derivatives only in special orientations.

For a 10 ms step, separate the 148 main states from the 267 estimator states. The [main controller](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1318-L1358) computes its command once. The [estimator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L564-L628) can take four 2.5 ms RK4 substeps with intermediate states. These substeps reuse a supplied sample. They provide no new observations between sensor arrivals.

For a yaw wrap from $`179^\circ`$ to $`-179^\circ`$ over 10 ms, the raw finite difference is $`-35{,}800`$ degrees per second. A continuous choice of branch gives $`+200`$ degrees per second. This example illustrates the arithmetic of a branch crossing. Convert to consistent units and compare all four differentiators with the same independent Euler-rate reference before ranking them.

## 6. What an estimation comparison can establish

Use an independent state reference to assess estimation accuracy, and align its frame and acquisition time before computing error. Compare position with position, body rate with body rate, and attitude with attitude. For the supplied rotation $`\bar R_{I\leftarrow B}(t)`$ and an independent reference $`R_{I\leftarrow B}^{\mathrm{truth}}(t)`$ using the same axes, a coordinate-independent attitude discrepancy is

```math
\theta_e(t)=\cos^{-1}\!\left[
\mathrm{clip}_{[-1,1]}
\left(\frac{\mathrm{tr}(R_{I\leftarrow B}^{\mathrm{truth}}(t)^\top\bar R_{I\leftarrow B}(t))-1}{2}\right)
\right]\in[0,\pi].
```

The clip handles roundoff in the trace formula. It does not repair an invalid rotation or mismatched frames. Position RMSE against the user trajectory measures closed-loop tracking. It does not isolate navigation-estimator accuracy.

| Observation | Evidence to retain or check |
| --- | --- |
| A controller starts with zero state | Check startup acquisition and whether odometry has arrived. Distinguish generated zeros from measurements. |
| External odometry and controller position differ | Compare the actual published packet, PX4-returned odometry, origin corrections and sample times. MOCAP logs retain angular-speed values that its outgoing message replaces with zeros. |
| A VIO log shows angular acceleration | Trace the [camera callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vio/vio.cpp), its axis remapping and mount rotation. Check units separately for angular rates and angular accelerations. |
| `d_hat` becomes large | Compare user/reference-model error, integral accumulation, configured gain, saturation and actuator limits before attributing it to wind. |
| Desired angular acceleration oscillates | Follow the command-filter input, scaling and integration interval. It is a command signal, not an accelerometer measurement. |
| A simulated run has small tracking error | Identify whether its supplied state was truth or an estimated/noisy signal. This does not independently validate the physical sensing/PX4 path. |

[MOCAP publication][mocap] · [VIO assignments][vio] · [Logging and data](Logging-and-Data-Reference) · [Tracking-performance procedure](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight)

## Further reading and applicability

For adaptive-observer theory, see [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 2 and 8, §§2.7 and 2.9 for passivity, 8.2–8.6 for MRAO architectures, and 8.8–8.9 for cost/tuning. [Verified section map](Reading-Material#b1-robust-adaptive-systems). For upstream navigation estimation, use [PX4 v1.15 ECL EKF documentation](https://docs.px4.io/v1.15/en/advanced_config/tuning_the_ecl_ekf) and the actual deployment records. The [implemented estimator equations](Model-Reference-Adaptive-Observers-and-Differentiators) and [the treatment of differentiators](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Fixed-and-Adaptive-Differentiators) let you compare the signal choices directly. An integral compensation term alone cannot identify a unique physical source of disturbance.

> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)  
> [Chapter 8 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch08) including [adaptive observation of a pendulum](https://adaptiveexamples.com/#ch08/pendulum)

[selector]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp
[global]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/global_config.hpp
[bridge]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/flight_bridge/flight_bridge.cpp
[reader]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/read_pix/read_pix.cpp
[state]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/vehicle_class/vehicle_class.hpp
[control]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp
[step-interface]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_lockstep_interfaces/srv/Step.srv
[step]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp
[handshake]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L82-L123
[nmpc-estimate]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp
[nmpc-prediction]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L252-L335
[nmpc-gains]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC/gains_NMPC.json
[hybrid-source]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp
[hybrid-estimate]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L487-L508
[hybrid-prediction]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L567-L605
[hybrid-reset]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L447-L484
[hybrid-run]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1515-L1555
[hybrid-gains]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json
[geo-source]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp
[observer-declarations]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_members.hpp
[observer-mapping]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp
[observer-source]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp
[mocap]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/mocap/mocap.cpp
[vio]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/vio/vio.cpp

---

[← Previous · Hybrid resets](Hybrid-Reference-Model-Resets) · [Next · Adaptive observers →](Model-Reference-Adaptive-Observers-and-Differentiators)
