# NMPC with hybrid MRAC

> [Home](Home) · [Fundamentals](Fundamentals-of-Feedback-Control-and-Observation) · [UAV control system architecture](Flight-Stack-Architecture) · [Controller reference](Controller-Implementation-Reference) · [Flight stack on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

Nonlinear model predictive control (NMPC) can supply a baseline command for model reference adaptive control (MRAC). To trace a hybrid design, identify the optimizer outputs, the corrections added to them, the reference models and the states that change at an event.

**QUADM example.** The `nmpc_hybrid` controller combines two predictive controllers with two adaptive corrections. The outer optimizer supplies an inertial force baseline. The inner optimizer supplies a body-torque baseline. Reference models define the errors driving adaptation, and a sampled reset can move the outer reference model toward the measured state. The optimizers track the requested motion. Adaptation responds to model-following error. A reset reduces that error by changing the reference. [Controller selection][selection] · [Hybrid reference-model resets](Hybrid-Reference-Model-Resets)

This selection differs from the standalone `nmpc` controller explained in [Nonlinear model predictive control](Nonlinear-Model-Predictive-Control). Here each baseline is the held first optimizer input. No separate PID force or torque is added before optimization. The flight stack currently registers this combination only for QUADM. The checked-in build selects QUADM `nmpc`, so using this architecture requires selecting `__NMPC_HYBRID__` and rebuilding. [Configuration reference](Configuration-Reference) · [Aircraft and controller coverage](Aircraft-and-Controller-Coverage)

[State estimation and internal estimates](State-Estimation-and-Internal-Estimates) explains the optional integral compensation and configured wind field. [Command filters and reference derivatives](Command-Filters-and-Reference-Derivatives) derives the paired low-pass/derivative force outputs, first-input initialization and the difference between live integration and preview propagation.

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 3 and 9, §§3.8, 9.2 and 9.4. Separate the baseline, the adaptive correction and the reference state that can jump. For finite-horizon optimization, see the [constrained MPC paper](Publications#m2-constrained-model-predictive-control).
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03)  
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

## From two baselines to one motor command

![The total force determines collective thrust. A low-pass force sets the desired direction. A separate predictive moment and adaptive correction meet at the mixer with collective thrust.](images/architecture/hybrid.png)

Start with the [two-architecture comparison](Nonlinear-Model-Predictive-Control#two-predictive-architectures). In the [QUADM hybrid record](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_logger.cpp), add fields 52–54 and 55–57 to recover 58–60. Add 61–63 and 64–66 to recover 67–69. These sums test the force and moment paths independently. Compare the norm of the **raw total force** with field 94. To reconstruct the desired axes, follow the [low-pass branch](Command-Filters-and-Reference-Derivatives#4-geometric-mrac-and-hybrid-nmpc-use-different-force-signals). Check field 83 separately for an outer-model reset.

## The plant, the predictions, and the three tracking targets

For $`t\geq0`$, let $`p(t),v(t)\in\mathbb R^3`$ be inertial north–east–down position and velocity, $`R_{I\leftarrow B}(t)\in SO(3)`$ the rotation from the body frame $B$ to the inertial frame $I$, and $`\omega(t)\in\mathbb R^3`$ body angular velocity. With actual mass $`m>0`$, inertia $`J=J^\top\succ0`$, and external force and moment $`f,\ell\in\mathbb R^3`$, a rigid-body plant is

```math
\dot p=v,\quad m\dot v=mg e_3-T R_{I\leftarrow B} e_3+f,\qquad
\dot R_{I\leftarrow B}=R_{I\leftarrow B}[\omega]_\times,\quad J\dot\omega=\tau-\omega\times(J\omega)+\ell,
```

where $`e_3=(0,0,1)^\top`$ and $`[a]_\times b=a\times b`$. The optimizer instead uses configured mass $`m_c`$ and inertia $`J_c`$. Its virtual inertial force $`\mu\in\mathbb R^3`$ is realized only insofar as attitude tracking and rotor allocation produce $`-T R_{I\leftarrow B} e_3\approx\mu`$. [Plant and frames](PID-and-PD-Feedback#1-position-tracking-and-a-disturbance) · [Configured QUADM parameters][vehicle]

Write $`x=(p^\top,v^\top)^\top\in\mathbb R^6`$. Distinguish the user trajectory $`x_u=(p_u^\top,v_u^\top)^\top`$, the optimizer's nominal state sequence, and the adaptive reference state $`x_r=(p_r^\top,v_r^\top)^\top`$. The outer optimizer penalizes departure from $`x_u`$. The adaptive law uses $`e_o=x-x_r`$. Consequently small $`e_o`$ does not alone imply small $`p-p_u`$. [Outer reference sampling][outer-schedule] · [Outer adaptive error][outer-adapt]

On the first update, the controller sets $`x_r=x`$ and $`\omega_r=\omega`$ and starts with zero parameter estimates. [Initialization](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L268-L316) loads a hover plan. The [filters](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/utils/flightstack_helpers/command_filter.hpp#L111-L131) initialize at the first actual force passed to them, which can differ from hover. This removes an artificial model-following error caused by starting those reference states at an unrelated origin. It does not force the user trajectory to start at the measured state or guarantee zero trajectory error. [Initial state assignment][initial-state]

## Outer prediction and its reference-model command

At an outer solve, the initial predicted state is measured $x$. For horizon index $`j=0,\ldots,N_o-1`$ and interval $`\Delta_o>0`$, the force decision $`\mu_j\in\mathbb R^3`$ produces

```math
\begin{aligned}
a_j&=ge_3+\widehat d+\mu_j/m_c,\\
p_{j+1}&=p_j+\Delta_o v_j+\tfrac12\Delta_o^2a_j,
&v_{j+1}&=v_j+\Delta_o a_j.
\end{aligned}
```

This is the exact held-force discretization of a nominal double integrator. The optional acceleration estimate $`\widehat d\in\mathbb R^3`$ is constant during a solve and disabled in the supplied gains. When enabled, it clips $`K_i z`$, with $`\dot z=p-p_r`$. Clipping the estimate does not clamp the integral state. [Predictor][outer-model] · [Disturbance estimate][disturbance]

Let $`\epsilon_j=x_j-x_{u,j}`$ and $`\bar\mu_j=\Pi_o[m_c(a_{u,j}-ge_3-\widehat d)]`$. The implemented objective is

```math
J_o=\frac12\epsilon_{N_o}^\top Q_{f,o}\epsilon_{N_o}
+\frac12\sum_{j=0}^{N_o-1}
\left[\epsilon_j^\top Q_o\epsilon_j+
(\mu_j-\bar\mu_j)^\top R_o(\mu_j-\bar\mu_j)\right].
```

Here $`Q_o,Q_{f,o}\in\mathbb R^{6\times6}`$ and $`R_o\in\mathbb R^{3\times3}`$ are configured weights. There is no stage-duration multiplier. The map $`\Pi_o:\mathbb R^3\to\mathbb R^3`$ limits force magnitude, then adjusts its direction to the tilt cone. It acts on reference forces and forward-pass candidates. Defaults are $`1.2\leq\lVert\mu_j\rVert\leq60\,\mathrm N`$ and $`-\mu_{j,z}/\lVert\mu_j\rVert\geq\cos35^\circ`$. No position-state or obstacle constraint appears in this optimization problem. [Projection and cost][outer-model]

After the solve, $`\mu_{\mathrm{BL}}`$ is the first input, held until the next solve. Store measured $`p_s,v_s`$ and $`a_s=ge_3+\widehat d+\mu_{\mathrm{BL}}/m_c`$ at solve time $`t_s`$. For $`\delta t=t-t_s`$, define

```math
p_{\ast}=p_s+v_s\delta t+\tfrac12a_s\delta t^2,\quad
v_{\ast}=v_s+a_s\delta t,\quad
r_o=p_{\ast}+K_p^{-1}(K_vv_{\ast}+a_s).
```

The model command $`r_o\in\mathbb R^3`$ then drives

```math
\dot x_r=A_o x_r+B_{r,o}r_o,\qquad
A_o=\begin{bmatrix}
0&I_3\\
-K_p&-K_v
\end{bmatrix},\quad
B_{r,o}=\begin{bmatrix}
0\\
K_p
\end{bmatrix}.
```

Choose $`K_p,K_v\in\mathbb R^{3\times3}`$ with $`K_p`$ invertible and $`A_o`$ Hurwitz for the reference-model design. For the nominal trajectory, $`\ddot p_{\ast}+K_v\dot p_{\ast}+K_pp_{\ast}=K_pr_o`$. The command therefore makes the nominal plan consistent with the reference equation. The reference state still has its own dynamics, initial condition and resets. [Scheduling and command][outer-schedule] · [Reference matrices][reference-matrices]

## Adaptive force and the attitude command generator

With configured wind estimate $`\widehat v_w\in\mathbb R^3`$, set

```math
\phi_o=\begin{bmatrix}
1\\
\lVert v-\widehat v_w\rVert(v-\widehat v_w)
\end{bmatrix}\in\mathbb R^4,
\qquad \Phi_o=\begin{bmatrix}
\phi_o\\
\mu_{\mathrm{BL}}
\end{bmatrix}\in\mathbb R^7.
```

The code computes

```math
\mu_{\mathrm{AD}}=\widehat K_{x,o}^\top x+\widehat K_{r,o}^\top r_o-
\widehat\Theta_o^\top\Phi_o,\qquad \mu=\mu_{\mathrm{BL}}+\mu_{\mathrm{AD}},
```

where the estimate dimensions are $`6\times3`$, $`3\times3`$ and $`7\times3`$. The baseline occupies the **last three** regressor entries. Including this known input in $`\Phi_o`$ allows its estimated coefficient to alter the effective contribution of the nominal command. It does not make the optimizer estimate mass or drag. The optimizer continues to predict with $`m_c`$ and the configured disturbance term. The constant feature can represent an unknown constant matched force, while the velocity feature represents the particular quadratic-drag structure shown above. Different wind or drag models can leave a residual outside this span. The total force is not passed back through $`\Pi_o`$. [Outer adaptive law][outer-adapt]

For each force component $`i\in\{1,2,3\}`$ a fixed two-state filter computes

```math
\dot z_i=A_fz_i+B_f\mu_i,\qquad
\mu_{f,i}=C_{\mathrm{lp}}z_i,\qquad \dot\mu_{f,i}=C_dz_i,
```

with $`z_i\in\mathbb R^2`$. Collective thrust is $`T=\lVert\mu\rVert`$, while the filtered force determines $`b_{3d}=-\mu_f/\lVert\mu_f\rVert`$. Let $`B_d`$ denote the desired body frame. Combining $`b_{3d}`$ with heading $`c_1=(\cos\psi_u,\sin\psi_u,0)^\top`$ gives

```math
\begin{aligned}
b_{2d}&=\frac{b_{3d}\times c_1}{\lVert b_{3d}\times c_1\rVert},\qquad b_{1d}=b_{2d}\times b_{3d},\\
R_{I\leftarrow B_d}&=[b_{1d}\ b_{2d}\ b_{3d}],\\
\Omega_d&=\mathrm{vee}(R_{I\leftarrow B_d}^{\top}\dot R_{I\leftarrow B_d}).
\end{aligned}
```

The source analytically differentiates this construction using the filtered-force derivative and user yaw rate. It requires nonzero filtered force and a nondegenerate heading cross product. The current command calculation has no guards for those divisions. The filters generate a command and do not estimate vehicle state. [Force filters and attitude construction][command]

## Inner prediction and adaptive moment

At stage $j$ the inner model predicts $`(R_{I\leftarrow B}(j),\omega_j)\in SO(3)\times\mathbb R^3`$ under body-torque decisions $`\tau_j\in\mathbb R^3`$.

```math
\begin{aligned}
R_{I\leftarrow B}(j+1)&=R_{I\leftarrow B}(j)\mathrm{Exp}(\Delta_i\omega_j),\\
\omega_{j+1}&=\omega_j+\Delta_iJ_c^{-1}[\tau_j-\omega_j\times(J_c\omega_j)].
\end{aligned}
```

Here $`\mathrm{Exp}(a)=\exp([a]_\times)`$ and $`\mathrm{Log}`$ returns the corresponding local rotation vector. The attitude preview copies the current filter states and propagates them with the preserved outer plan plus the **current adaptive force held constant**. Heading advances with current yaw rate. Rotation differences provide preview $`\Omega_{d,j}`$ and angular acceleration. Future adaptive evolution is not predicted. [Preview][preview] · [Inner dynamics][inner-model]

The rotation from the predicted body axes to the desired axes at stage $j$ is

```math
R_{B_d\leftarrow B}(j)=R_{I\leftarrow B_d}(j)^{\top}R_{I\leftarrow B}(j).
```

Its transpose $`R_{B\leftarrow B_d}(j)`$ expresses the desired rate and nominal torque in the predicted body axes. The six-dimensional residual $`q_j`$ and nominal torque target are

```math
\begin{aligned}
q_j&=\begin{bmatrix}
\mathrm{Log}(R_{B_d\leftarrow B}(j))\\
\omega_j-R_{B\leftarrow B_d}(j)\Omega_{d,j}
\end{bmatrix},\\
\bar\tau_j&=R_{B\leftarrow B_d}(j)
[J_c\dot\Omega_{d,j}+\Omega_{d,j}\times(J_c\Omega_{d,j})].
\end{aligned}
```

The inner objective has the same quadratic form as $`J_o`$, replacing $`\epsilon,\mu,\bar\mu`$ by $`q,\tau,\bar\tau`$ and using $`Q_i,Q_{f,i}\in\mathbb R^{6\times6}`$, $`R_i\in\mathbb R^{3\times3}`$. Forward candidates scale torque along its direction to satisfy motor-force bounds at one held current $T$ when that thrust permits a feasible allocation. The scale does not adjust $T$ or forecast its future values. [Cost and torque scaling][inner-model]

Without a stage argument the rotations refer to the current controller call. The first nominal torque becomes held $`\tau_{\mathrm{BL}}`$. With scalar $`k_R>0`$ and $`K_\omega=K_\omega^\top\succ0`$ in $`\mathbb R^{3\times3}`$, the adaptive rate model uses

```math
\begin{aligned}
e_R&=\tfrac12\mathrm{vee}(R_{B_d\leftarrow B}-R_{B\leftarrow B_d}),\\
\omega_c&=R_{B\leftarrow B_d}\Omega_d-k_Re_R,&r_i&=K_\omega\omega_c,\\
\dot\omega_r&=-K_\omega\omega_r+r_i,&e_i&=\omega-\omega_r,\\
\phi_i&=(\omega_x\omega_y,\omega_x\omega_z,\omega_y\omega_z,
\omega_z^2-\omega_x^2)^\top,&\Phi_i&=(\phi_i^\top,\tau_{\mathrm{BL}}^\top)^\top,\\
\tau_{\mathrm{AD}}&=\widehat K_{x,i}^\top\omega+
\widehat K_{r,i}^\top r_i-\widehat\Theta_i^\top\Phi_i,&
\tau&=\tau_{\mathrm{BL}}+\tau_{\mathrm{AD}}.
\end{aligned}
```

Here $`\omega_r,r_i,e_i\in\mathbb R^3`$, $`\phi_i\in\mathbb R^4`$, $`\Phi_i\in\mathbb R^7`$. Estimate dimensions are $`3\times3`$, $`3\times3`$, $`7\times3`$. The angular reference has no hybrid reset. The four angular monomials are the source's chosen inertia-related features. They do not automatically represent every term produced by an arbitrary uncertain full inertia tensor. A claimed matching result must establish representation for the particular plant and coordinates. Adaptive torque is added after nominal torque scaling. The mixer subsequently clips each requested motor force to its physical interval, so nominal optimizer feasibility does not certify realization of the total adaptive wrench. [Inner adaptation][inner-adapt] · [Allocation][allocation]

## What the adaptation equations establish

> **Theory.** [Chapter 4, §§4.3–4.7](https://link.springer.com/book/9783032503237). Compare the exact sign, metric and measurement used in each update with the hypotheses of the corresponding robust modification.
>
> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac)

For either loop, let $`(\xi,r,\Phi,e)`$ denote $`(x,r_o,\Phi_o,e_o)`$ or $`(\omega,r_i,\Phi_i,e_i)`$. Let $`B_o=[0;I_3]`$, $`B_i=I_3`$, and solve $`A_\ell^\top P_\ell+P_\ell A_\ell=-Q_{a,\ell}`$ with $`A_i=-K_\omega`$ and positive-definite $`Q_{a,\ell}`$. These adaptation weights are separate from the optimizer weights. For the continuous-time adaptive design, choose symmetric positive-definite adaptation matrices $`\Gamma_x,\Gamma_r,\Gamma_\Theta`$ of the dimensions given below. With $`s=e^\top P_\ell B_\ell`$, the default candidate derivatives are

```math
D_x=-\Gamma_x\xi s,\qquad D_r=-\Gamma_r r s,\qquad
D_\Theta=\Gamma_\Theta\Phi s.
```

In translation, $`s\in\mathbb R^{1\times3}`$ and $`\Gamma_x\in\mathbb R^{6\times6}`$. In rotation, $`\Gamma_x\in\mathbb R^{3\times3}`$. In both loops $`\Gamma_r\in\mathbb R^{3\times3}`$ and $`\Gamma_\Theta\in\mathbb R^{7\times7}`$. Each derivative then passes through matrix-ball projection. Its threshold concerns the Frobenius norm of an estimate matrix, not the norm of aircraft position, attitude or velocity. The code projects a derivative before stepping. It does not clip the updated parameter matrix to a ball after every sample. The checked-in configuration disables dead-zone/e-modification and leaves projection active. Enabling that option invokes the [signed helper](Classical-and-Robust-MRAC). In all three blocks the leakage is $`-d_z\sigma\lVert s\rVert\Gamma W`$. The negative feature for the uncertainty block changes its gradient sign alone. [Outer updates][outer-adapt] · [Inner updates][inner-adapt] · [Gain flags][gains]

The classical cancellation argument assumes a matched error representation

```math
\dot e=A_\ell e+B_\ell\Lambda\widetilde W^\top\chi+d_\ell,
\qquad \chi=(\xi^\top,r^\top,-\Phi^\top)^\top,
```

where $`\widetilde W`$ is parameter error and $`\Lambda`$ is a positive diagonal input-effectiveness matrix. Ideal exact matching sets $`d_\ell=0`$. It requires constant ideal coefficients, appropriate input directions and realized commands. For this aircraft, attitude lag, omitted loads, finite optimization, filtering and actuator clipping require separate treatment when establishing such a model. The regressor formulas and a Lyapunov-matrix solve do not prove those hypotheses or stability of the interconnected sampled aircraft. [Classical derivation](Classical-and-Robust-MRAC#2-trace-the-sign-through-the-caller)

At an enabled reset the outer model changes to $`x_r^+=x-\rho(x-x_r)`$, while adaptive estimates persist. The trigger uses $`\lVert p-p_r\rVert`$ and elapsed dwell time. Read [Hybrid reference-model resets](Hybrid-Reference-Model-Resets) for the contraction calculation and its limits, and [Testing hybrid reference-model resets](Testing-Hybrid-Reference-Model-Resets) for a controlled comparison.

## Read the checked-in settings as one numerical example

| Quantity | Outer loop | Inner loop |
| --- | --- | --- |
| Horizon and nominal solve interval | $`30\times0.02=0.6`$ s | $`20\times0.005=0.1`$ s |
| Input weight | $`R_o=0.1I_3`$ | $`R_i=I_3`$ |
| Local solver budget | 2 iterations, 6 line-search attempts per iteration | 2 iterations, 6 line-search attempts per iteration |
| Reference gains | $`K_p=\mathrm{diag}(8,9,9)`$, $`K_v=\mathrm{diag}(1,2,2.5)`$ | $`K_\omega=\mathrm{diag}(35,30,30)`$, $`k_R=5`$ |

With $`m_c=1.28941154\,\mathrm{kg}`$, $`g=9.81\,\mathrm{m/s^2}`$ and zero disturbance estimate, the initialized hover plan is $`\mu_{\mathrm{BL}}\approx(0,0,-12.6491)^\top\,\mathrm N`$. Its magnitude lies inside the nominal force interval and its tilt is zero. Zero initial adaptive matrices give zero adaptive corrections at that initial evaluation. For the north-axis reference model, the homogeneous polynomial is $`s^2+s+8`$, with poles $`-0.5\pm2.784i`$. This describes the reference model between jumps, not measured aircraft response. The reset settings are threshold $`0.3\,\mathrm m`$, $`\rho=0.5`$, dwell $1$ s. [Gains][gains] · [Horizon constants][members] · [Initialization][initialization]

Both terminal weights default to hover discrete-LQR calculations, replacing the loaded terminal diagonals. These positive terminal weights approximate nominal continuation cost. Positivity alone is not a terminal-feasibility or closed-loop stability certificate. Neither optimizer enforces a terminal invariant set, checks a terminal decrease inequality, or tightens its nominal input set to reserve authority for the adaptive correction. Such additions would require their own implementation and analysis. The solvers use regularized local backward passes and accept forward candidates only for strict cost decreases. The inner pass uses first-order attitude derivatives and does not differentiate the attitude dependence of $`\bar\tau_j`$. A failed improvement retains the current plan. No solver-convergence certificate or automatic PID fallback is supplied. A retained warm start is not reprojected for changed thrust constraints. In particular, an inner torque sequence acceptable at the preceding collective thrust can become inadmissible at the current thrust. Candidate projection and strict cost acceptance do not repair that retained sequence when no improving candidate is accepted. The final motor clipping still executes, but it changes the realized wrench. Read solver statistics alongside actuator residuals when diagnosing a run. A lower nominal objective alone does not measure how accurately the aircraft executed that plan. [Outer solve][outer-solver] · [Inner solve][inner-solver]

### Which switches change the law?

| Supplied switch | Effect of the supplied value | Quantities that still evolve |
|---|---|---|
| [`use_hybrid=true`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L451-L486) | Permit a position-triggered jump of the outer reference after the dwell | Body-rate model and learned matrices retain their values across the jump |
| [`use_nmpc_disturbance_estimate=false`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L491-L507) | Use zero estimated acceleration and zero integrand in this branch | The translational model and adaptive correction still operate |
| [`use_dead_zone_emod=false`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L817-L852) | Use full modulation and zero leakage | Both gradients and [matrix projection](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L857-L887) remain active |

The [outer adaptive force](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L890-L895) and [inner adaptive torque](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1485-L1494) are added to the respective baselines on every call. Neither `use_hybrid` nor `use_dead_zone_emod` switches this class to standalone NMPC.

## From the equations to a controller tick

A tick performs reset, disturbance estimation, outer solve/hold and adaptation, command generation, inner solve/hold and adaptation, allocation, integration, then logging. Nominal solve intervals are checked during these calls. They do not create additional calls or catch up missed intervals. The `solved_this_tick` flags indicate a solve attempt. Use cost and iteration data to assess its outcome. [Scheduling][outer-schedule] · [Inner scheduling][inner-schedule] · [Run order][run]

The runtime integration callback copies previously computed derivatives without reevaluating its trial state. Consequently its RK4 call advances the cached right-hand side as $`y_{k+1}=y_k+h_kf_k`$. The separate filter-preview routine does evaluate four RK4 stages. A continuous-time adaptive proof cannot silently substitute either numerical operation for the other. [Runtime state callback][integration] · [Preview filter integrator][command]

Compare $`p-p_u`$, $`p-p_r`$, baseline/adaptive commands, reset diagnostics, and raw/saturated motor forces together. To isolate resetting, compare `nmpc_hybrid` with its reset flag off and on under otherwise identical settings. [Logging and data](Logging-and-Data-Reference) · [Controller implementation reference](Controller-Implementation-Reference#9-quadm-nmpc_hybrid-two-optimizers-with-adaptive-corrections)

### Predict the two solve flags

For an initial solve at 0 ms and a regular 10 ms sequence, the [outer](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L519-L554) and [inner](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1029-L1058) guards give the following schedule. This is a calculation from the guards. A run supplies its own timestamps.

| Call time (ms) | 0 | 10 | 20 | 30 | 40 |
|---|---:|---:|---:|---:|---:|
| Outer solve | 1 | 0 | 1 | 0 | 1 |
| Inner solve | 1 | 1 | 1 | 1 | 1 |

A 5 ms inner interval permits one inner solve per 10 ms call. There is no loop to replay the intervening solve. At a held outer baseline, the adaptive contribution can still change. Check [the two flags, costs and reset counter](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_logger.cpp#L148-L168) together.

The [outer horizon](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L564-L586) samples through $`t+0.60`$ s on a solve and queries $t$ again. Check for the [history dependence of local references](Nonlinear-Model-Predictive-Control#two-boundary-cases-in-the-reference) at phase boundaries. By contrast the [inner preview](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1068-L1119) advances private copies of filter states.

A [low-speed heading example](Trajectory-and-Reference-Generation#6-check-heading-when-the-maneuver-starts) shows how a future tangent can enter the current yaw hold. For standalone and hybrid QUADM NMPC, compare `User Yaw [rad]` in field 18 with the [current reference source](Logging-and-Data-Reference).

Use [the NMPC architecture](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/NMPC-Control-Architecture) and [hybrid formulation](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Hybrid-MRAC-Formulation-2) to compare the reference state, guard, retained quantities and input bounds explicitly before interpreting two similarly named experiments.

## Further reading and applicability

Use Mayne et al. (2000) for predictive-control background and Gramuglia et al. (2024) for related hybrid adaptive-control theory. [MPC reference M2](Publications#m2-constrained-model-predictive-control) · [Hybrid references P3–P4](Publications#p3-hybrid-mrac-for-multirotor-uavs). For robustness, resets, computational cost and tuning, see [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 4 and 9, §§4.3–4.10, 9.2–9.6 and 9.10–9.11. See the [book map](Reading-Material#b1-robust-adaptive-systems). Separate the nominal optimizer from subsequent adaptive corrections and the implemented jump map. These citations do not establish a theorem for their sampled interconnection.

> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac)  
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

[selection]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/config/control_config.hpp
[vehicle]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/quadm.hpp
[outer-schedule]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L519-L587
[outer-model]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L591-L663
[disturbance]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L491-L507
[reference-matrices]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L209-L247
[outer-adapt]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L796-L896
[command]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L905-L1020
[preview]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1068-L1123
[inner-model]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1126-L1230
[inner-adapt]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1386-L1496
[allocation]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1499-L1511
[gains]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json#L1-L252
[members]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/include/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD_members.hpp#L63-L77
[initialization]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L192-L319
[outer-solver]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L667-L789
[inner-solver]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1234-L1359
[inner-schedule]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1029-L1058
[integration]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L409-L430
[run]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L1515-L1555

[initial-state]: https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L432-L444

---

[← Previous · Predictive control](Nonlinear-Model-Predictive-Control) · [Next · Fundamentals and reading paths →](Fundamentals-of-Feedback-Control-and-Observation)
