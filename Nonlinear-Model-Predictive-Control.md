# Nonlinear model predictive control

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

The QUADM `nmpc` controller predicts position and attitude together and chooses four motor thrusts over a finite horizon. At each call the solver starts from the supplied state, tries to improve the previous input plan and returns the first planned thrust vector. The [current selector](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp) registers this implementation only for QUADM. [Aircraft and controller coverage](Aircraft-and-Controller-Coverage) · [Controller selection][selection]

This page explains the coupled `nmpc` formulation. The separate [NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC) controller uses two optimizers, adaptive corrections and a translational reference-model reset. Its architecture should be read on its own. [Controller implementation reference](Controller-Implementation-Reference#8-quadm-nmpc-the-checked-in-controller)

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 2 and 3, §§2.2 and 3.11.4.1. Use the rigid-body example to identify states and inputs. The [constrained MPC paper](Publications#m2-constrained-model-predictive-control) treats the separate constrained prediction problem.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)  
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

## Two predictive architectures

![The coupled solver returns four rotor forces. The hybrid controller uses predictive force and moment baselines, adaptive corrections and a mixer.](images/architecture/predictive.png)

Both controllers use the requested trajectory and the supplied state. Identify **what the optimizer chooses** before interpreting a field called thrust or torque.

| QUADM key | First control action | Inspect in the controller log |
|---|---|---|
| [`nmpc`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp) | One solver chooses a vector of rotor forces. The equivalent collective and moments describe that choice. | [Fields 48–51](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_logger.cpp) give raw thrusts, 52–55 limited thrusts and 56–59 normalized commands. |
| [`nmpc_hybrid`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp) | The first outer and inner inputs give separate baselines. The controller corrects each and allocates the final collective and moment. | [Fields 73 and 78](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_logger.cpp) indicate whether the respective solvers ran. Fields 98–101, 102–105 and 106–109 carry the three motor stages. |

A repeated baseline can be a held command. Use the [solve schedule](NMPC-with-Hybrid-MRAC#from-the-equations-to-a-controller-tick) to interpret it. See [payload numbering](Logging-and-Data-Reference#2-decode-a-row) and the [corresponding native architectures](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/NMPC-Control-Architecture). Continue below for the coupled formulation or follow [the two predictive loops](NMPC-with-Hybrid-MRAC) for adaptive augmentation.

## From the rigid-body plant to a prediction

Let $`p(t),v(t)\in\mathbb R^3`$ be position and velocity in inertial north–east–down coordinates, $`R_{I\leftarrow B}(t)\in SO(3)`$ map components from the forward–right–down body frame $B$ to the inertial frame $I$, and $`\omega(t)\in\mathbb R^3`$ be body angular velocity. With mass $`m>0`$, symmetric positive-definite inertia $`J\in\mathbb R^{3\times3}`$ and $`e_3=(0,0,1)^\top`$, the rigid-body equations are

```math
\begin{aligned}
\dot p&=v,&
m\dot v&=mg e_3-T R_{I\leftarrow B} e_3+f_{\mathrm{ext}},\\
\dot R_{I\leftarrow B}&=R_{I\leftarrow B}[\omega]_\times,&
J\dot\omega&=\tau-\omega\times(J\omega)+\ell_{\mathrm{ext}}.
\end{aligned}
```

Here $`[a]_\times b=a\times b`$, $`T\in\mathbb R`$ is collective thrust, $`\tau\in\mathbb R^3`$ is body torque, and $`f_{\mathrm{ext}},\ell_{\mathrm{ext}}\in\mathbb R^3`$ represent external force and torque. Positive thrust acts along the negative body third axis. [PID and PD plant model](PID-and-PD-Feedback#1-position-tracking-and-a-disturbance) · [Coordinate frames, units and timing](Coordinate-Frames-Units-and-Timing)

The predictor uses configured mass $`m_c`$ and inertia $`J_c`$, an estimated inertial disturbance acceleration $`\widehat d\in\mathbb R^3`$, and four motor forces $`f\in\mathbb R^4`$. If $`M\in\mathbb R^{4\times4}`$ is the platform mixer, then $`f=M(T,\tau^\top)^\top`$. Thus the model obtains collective thrust and torque from $`M^{-1}f`$. For prediction spacing $`\Delta>0`$, its one-step map $`F_\Delta`$ is

```math
\begin{aligned}
p^+&=p+\Delta v,\\
v^+&=v+\Delta\left(g e_3+\widehat d-\frac{T}{m_c}R_{I\leftarrow B}e_3\right),\\
R_{I\leftarrow B}^{+}&=R_{I\leftarrow B}\mathrm{Exp}(\Delta\omega),\\
\omega^+&=\omega+\Delta J_c^{-1}\big[\tau-\omega\times(J_c\omega)\big].
\end{aligned}
```

In this notation $`\mathrm{Exp}(a)=\exp([a]_\times)`$. The position, velocity and rate updates are forward Euler. The rotation update uses the exponential map to retain a rotation matrix. The position formula contains no half-acceleration term. The prediction includes no external torque estimate, actuator dynamics or aerodynamic drag state. [Prediction and linearization][model] · [Platform parameters][vehicle]

The current implementation has $`N=30`$ intervals and $`\Delta=0.03\,\mathrm s`$, giving a $`0.9\,\mathrm s`$ horizon. The state $`x=(p,v,R_{I\leftarrow B},\omega)`$ belongs to $`\mathbb R^3\times\mathbb R^3\times SO(3)\times\mathbb R^3`$. It occupies 18 stored scalars, while local optimization uses 12 error coordinates. $N$ is a header constant. $`\Delta`$ is read from the gain file. [Dimensions][members] · [Prediction settings][gains]

## Constructing a state and motor-force reference

Let $`p_u(t),v_u(t),a_u(t)\in\mathbb R^3`$ and $`\psi_u(t)\in\mathbb R`$ denote the user position, velocity, acceleration and yaw commands. The controller stores an error integral $`z\in\mathbb R^3`$ and computes

```math
\dot z=p-p_u,\qquad
\widehat d=\mathrm{clip}(K_i z,-d_{\max},d_{\max}),
```

where clipping is componentwise. The supplied gains are $`K_i=\mathrm{diag}(1,1,2)`$ and $`d_{\max}=(3,3,3)^\top\,\mathrm{m/s^2}`$. This estimate enters both reference construction and prediction and is held fixed throughout the current horizon. Clipping $`\widehat d`$ leaves $z$ free to integrate the measured position error. The mechanism therefore supplies acceleration-bias compensation without an explicit integral-state anti-windup correction. [Integral and estimate][estimate] · [Gain file][gains]

At each $`t_k=t+k\Delta`$, $`k=0,\ldots,N`$, the controller queries the trajectory. Define

```math
q_k=m_c\big(g e_3+\widehat d-a_u(t_k)\big),\quad
T_{r,k}=\|q_k\|,\quad b_{3r,k}=q_k/T_{r,k}.
```

For $`T_{r,k}\le10^{-6}`$ the source uses $`b_{3r,k}=e_3`$. Otherwise, $`b_{3r,k}`$ is the desired thrust-axis direction. With heading vector $`c_{1,k}=(\cos\psi_u(t_k),\sin\psi_u(t_k),0)^\top`$, it forms

```math
b_{2r,k}=\frac{b_{3r,k}\times c_{1,k}}
{\|b_{3r,k}\times c_{1,k}\|},\quad
b_{1r,k}=b_{2r,k}\times b_{3r,k},\quad
R_{I\leftarrow B_r}(k)=[b_{1r,k}\ b_{2r,k}\ b_{3r,k}].
```

Here $`B_r`$ is the reference body frame and $k$ indexes a sample in this horizon. The columns are its axes expressed in $I$. The heading construction requires a nonzero cross product. The source does not explicitly handle its degeneracy. The reference position and velocity are $`p_u(t_k),v_u(t_k)`$. Its body rate is

```math
\omega_{r,k}=\mathrm{Log}(R_{I\leftarrow B_r}(k)^{\top}R_{I\leftarrow B_r}(k+1))/\Delta,
\qquad k=0,\ldots,N-1,
```

where $`\mathrm{Log}`$ returns a three-component rotation vector. The final rate repeats $`\omega_{r,N-1}`$. The source then computes

```math
\tau_{r,k}=J_c\frac{\omega_{r,k+1}-\omega_{r,k}}{\Delta}
+\omega_{r,k}\times(J_c\omega_{r,k}),\qquad
f_{r,k}=\mathrm{clip}\!\left(M
\begin{bmatrix}
T_{r,k}\\
\tau_{r,k}
\end{bmatrix},f_{\min},f_{\max}\right).
```

This motor-force target provides trajectory feedforward inside the objective. Clipping makes its motor values satisfy the box bounds, but does not prove that the whole reference state sequence satisfies the discrete dynamics. [Reference construction][preview]

**Read the disturbance gain.** If $`z=(0,0,0.5)^\top\,\mathrm{m\,s}`$, then $`\widehat d=(0,0,1)^\top\,\mathrm{m/s^2}`$ with the supplied gains. For a stationary level reference, the requested collective reference thrust rises from $`m_cg`$ to $`m_c(g+1)`$. With $`m_c=1.28941154\,\mathrm{kg}`$, this adds about $`0.32235\,\mathrm N`$ per motor before clipping. This is an arithmetic check of reference construction, not a measured or predicted closed-loop response. [Mass and motor limits][vehicle] · [Disturbance gains][gains]

## What the finite-horizon objective asks for

> **Theory.** [Chapter 2, §§2.6 and 2.8, and Appendix H](https://link.springer.com/book/9783032503237). Separate numerical descent in the optimization from closed-loop stability. Appendix H introduces unconstrained optimization. For constrained horizons and terminal conditions, use the [constrained MPC paper](Publications#m2-constrained-model-predictive-control).
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

Let $`B_a`$ and $`B_b`$ be the body frames of two states $`x_a`$ and $`x_b`$. Their relative attitude is $`R_{B_b\leftarrow B_a}=R_{I\leftarrow B_b}^{\top}R_{I\leftarrow B_a}`$. With the direction fixed by that product, define

```math
x_a\boxminus x_b=
\begin{bmatrix}
p_a-p_b\\
v_a-v_b\\
\mathrm{Log}(R_{B_b\leftarrow B_a})\\
\omega_a-\omega_b
\end{bmatrix}\in\mathbb R^{12}.
```

The attitude component expresses a relative rotation without subtracting Euler angles. The local perturbation convention is $`R_{I\leftarrow B}=\overline R_{I\leftarrow B}\mathrm{Exp}(\delta\theta)`$. The implemented angular-rate difference is the direct difference shown above. [Error definition][error]

At the current tick, let $`x_0`$ equal the measured state and $`e_k=x_k\boxminus x_{r,k}`$. The intended optimization is

```math
\begin{aligned}
\min_{f_0,\ldots,f_{N-1}}\quad
\mathcal J={}&\sum_{k=0}^{N-1}\left[
\frac12e_k^\top Qe_k+
\frac12(f_k-f_{r,k})^\top R_u(f_k-f_{r,k})\right]
+\frac12e_N^\top Q_f e_N,\\
\text{subject to}\quad &x_{k+1}=F_\Delta(x_k,f_k;\widehat d),\qquad
f_{\min}\le f_k\le f_{\max}.
\end{aligned}
```

The current bounds are $`0.3\le f_{k,i}\le18\,\mathrm N`$ for $`i=1,\ldots,4`$. There is no stage-duration multiplier. The input term penalizes departure from $`f_{r,k}`$, rather than changes between consecutive motor commands. No position, velocity, tilt, obstacle, input-slew or terminal-set constraint is imposed. [Costs and rollout][cost] · [Candidate clipping][solve] · [Motor bounds][vehicle]

| Matrix | Supplied value | Role |
| --- | --- | --- |
| $`Q\in\mathbb R^{12\times12}`$ | $`\mathrm{diag}(30,30,30,3,3,3,5,5,5,0.2,0.2,0.2)`$ | Weights position, velocity, relative attitude and rate error, in that order |
| $`Q_f\in\mathbb R^{12\times12}`$ | $10Q$ | Weights the final predicted error |
| $`R_u\in\mathbb R^{4\times4}`$ | $`0.5I_4`$ | Weights motor-force departure from the input target |

**Read one stage cost.** A north-position error of $`0.1\,\mathrm m`$, with all other error components zero, contributes $`\tfrac12(30)(0.1)^2=0.15`$. If each motor simultaneously differs from its target by $`0.2\,\mathrm N`$, the input contribution is $`\tfrac12(0.5)4(0.2)^2=0.04`$, giving stage cost $`0.19`$. The same position error at the terminal stage contributes $`1.5`$. These figures explain the configured numerical weights. Comparing errors in different physical units requires the chosen scaling. [Cost gains][gains]

## How the code improves and applies the plan

Initialization fills the plan with equal-share hover thrust $`m_cg/4`$. Each tick rolls the retained plan forward from the newly measured state. A backward pass linearizes the dynamics in local error coordinates and forms a quadratic approximation to the cost-to-go. It solves regularized $`4\times4`$ systems for feedforward steps $`k_k\in\mathbb R^4`$ and feedback matrices $`K_k\in\mathbb R^{4\times12}`$. This is an in-tree Gauss–Newton/iLQR-style computation. [Initialization][initial] · [Backward pass][backward]

A forward trial evaluates

```math
f_k^{\mathrm{trial}}=\mathrm{clip}
\big(f_k+\alpha k_k+K_k(x_k^{\mathrm{trial}}\boxminus x_k),
f_{\min},f_{\max}\big).
```

The nonlinear rollout supplies the candidate cost. The checked-in settings allow two optimizer iterations, with up to six trial step sizes $`\alpha=1,1/2,\ldots,1/32`$ per iteration and regularization $`10^{-6}`$. Only a strict cost reduction is accepted. If none is found, the code stops with its last accepted plan or initial warm start. The reported iteration count counts accepted improvements. It does not certify convergence to a local or global optimum. [Solver and line search][solve] · [Settings][gains]

The controller takes $`f_0`$, clips it and applies the platform thrust-calibration polynomial to obtain the first four normalized motor commands. It then shifts the retained plan using the fraction $`s=\min(h/\Delta,1)`$ of a prediction interval.

```math
f_k\leftarrow(1-s)f_k+s f_{k+1},\qquad k=0,\ldots,N-2,
```

holding the final entry. At $`h=0.01\,\mathrm s`$ and $`\Delta=0.03\,\mathrm s`$, the blend is one third. Only this first command is returned each tick. The remaining plan is numerical memory. The receiving execution path determines when the next command replaces it. [Run, allocation and shift][run] · [Actuator command and PX4 interface](Actuator-Command-and-PX4-Interface-Reference)

## Prediction time, execution time and reference availability

The normal controller timer uses the configured `controller_rate` as a period in milliseconds. Its checked-in value is 10 ms. The integration step passed to the controller is that configured period, not measured elapsed wall time. Lockstep execution instead passes the positive step size accepted during its handshake. Both differ conceptually from prediction spacing $`\Delta`$. [Normal timer and step][timer] · [Lockstep execution][lockstep] · [Configuration reference](Configuration-Reference)

After producing the output, RK4 advances only the three error-integral states. Its derivative is the cached current error throughout the stages, so here $`z^+=z+h(p-p_u)`$. The next tick uses that new integral. The rigid-body predictions above remain Euler/exponential-map rollouts. [Integral derivative][estimate] · [Run order][run]

For normal flight, horizon queries evaluate the configured trajectory. In lockstep, the current-time query uses the Step reference. Future queries select the nearest cached trajectory sample and hold the cache endpoints. Thus the controller needs preview data, not only a current setpoint. [Lockstep reference lookup][cache] · [Trajectory and reference generation](Trajectory-and-Reference-Generation)

### Two boundary cases in the reference

**A direction can be undefined.** [The horizon constructor](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L271-L284) substitutes $`e_3`$ when the reference thrust norm is at most $`10^{-6}`$. A separate condition applies after that test. When $`b_{3r}`$ and $`c_1`$ are parallel, their cross product is zero and cannot supply an orthonormal second axis. For a replay, record both norms and verify $`R_{I\leftarrow B_r}(k)^\top R_{I\leftarrow B_r}(k)=I_3`$ and $`\det R_{I\leftarrow B_r}(k)=1`$ at every horizon index.

**A future query can change the next reference.** The [horizon loop](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L252-L288) calls the same trajectory object at future times and then at the original time. The [local flight trajectory](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L149-L220) remembers a previous position, and [yaw](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp#L225-L269) also has history. Evaluating the current time again need not restore those values. For example, a hover query can retain the altitude of a future landing sample. A useful check runs two independent copies from the same history, advances just one through the horizon and compares the next current-time position, yaw and derivatives.

In lockstep, [the reference lookup](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep_trajectory/lockstep_trajectory.cpp) uses the uploaded data and current step. Match the time grid and cache endpoints before comparing with local evaluation. See [the NMPC architecture](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/NMPC-Control-Architecture), [prediction background](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Nonlinear-Model-Predictive-Control) and [lockstep services](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference).

The [repeated-preview calculation](Trajectory-and-Reference-Generation#5-inspect-predictive-look-ahead-near-a-phase-boundary) follows the same position evaluator across the complete supplied maneuver. It distinguishes the stored value after a horizon query from the target seen on the next call. For simulation inputs use [the current and cached references](SIL-and-HIL-Lockstep-Reference#three-times-to-keep-separate).

### Reading one 10 ms controller call

At $`t=0.10`$ s the 31 requested state instants span $`0.10`$ to $`1.00`$ s in steps of $`0.03`$ s. With equally spaced active callbacks the next plan starts at $`0.11`$ s. The [warm-start shift](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L498-L509) uses $`1/3`$ of an interval. If the current north error is $`0.20`$ m, the [integral increment](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L219-L248) is $`0.002`$ m·s. This increment affects the following estimate. The thirty nominal propagation intervals are internal to a single [controller call](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L524-L558).

Compare [cost, iterations, estimate and commands](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_logger.cpp) with the [gain file](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC/gains_NMPC.json). A motor at a bound and an unsuccessful line search answer different questions. Keep the timing record even when both initial and final costs look acceptable.

## What a successful numerical step establishes

A lower cost establishes improvement for the current finite-horizon model and objective. It does not establish asymptotic stability, recursive feasibility or a disturbance-rejection guarantee for the sampled aircraft. The terminal quadratic weight has no accompanying terminal invariant set or terminal-controller condition in these routines. Motor clipping, model error, reference singularities and incomplete optimization matter to those claims.

The solver does not check LDLT success, finite output values or a convergence residual, and has no explicit deadline or automatic fallback PID path. Retaining an unimproved plan describes the line search behavior. It is not comprehensive numerical-failure handling. Its logged duration ends before controller logging and excludes earlier state import and transport. An iteration cap therefore cannot establish completion within the controller period. [Backward solve][backward] · [Search termination][solve] · [Timing boundaries][run]

Use initial/final cost, accepted iterations, last line-search step, integral estimate and motor-limit activity together when interpreting a run. The [logging reference](Logging-and-Data-Reference) defines those signals. The tutorial [Comparing controllers in SIL and HIL](Comparing-Controllers-in-SIL-and-HIL) provides the experimental comparison workflow. This page reports source behavior and hand calculations. It adds no simulated or flight performance results.

## Further reading and applicability

Mayne, Rawlings, Rao, and Scokaert (2000) explains conditions linking constrained receding-horizon control to stability and optimality. [Full reference M2](Publications#m2-constrained-model-predictive-control). Use it to frame a comparison of prediction dynamics, terminal ingredients, feasibility, and optimization assumptions. It does not establish those conditions for this finite-iteration implementation. In particular, neither an LQR terminal weight nor a decreasing candidate cost alone supplies the missing closed-loop argument. [Reading path](Reading-Material).

[selection]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp
[model]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L315-L360
[vehicle]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L68-L234
[members]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD_members.hpp#L61-L99
[gains]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC/gains_NMPC.json#L1-L44
[estimate]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp
[preview]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L251-L312
[error]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.hpp#L70-L86
[cost]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L363-L391
[initial]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L120-L151
[backward]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L394-L430
[solve]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L434-L494
[run]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC/NMPC_TD.cpp#L497-L558
[timer]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/control.cpp
[lockstep]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L269-L288
[cache]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep_trajectory/lockstep_trajectory.cpp#L48-L72

---

[← Previous · Adaptive backstepping](Geometric-Adaptive-Backstepping) · [Next · NMPC with hybrid MRAC →](NMPC-with-Hybrid-MRAC)
