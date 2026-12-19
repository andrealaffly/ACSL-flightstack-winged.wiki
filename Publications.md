# Publications and bibliography

> [Home](Home) · [Reading material](Reading-Material) · [How to cite this work](How-to-cite-this-work) · [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki)

Begin with [P1](#p1-framework-and-software-ecosystem) for the shared software framework. P2–P5 report specific methods or applications. M1–M3 give mathematical background. Use the [controller index](Technical-Reference-Index#controller-and-log-index) to determine which implementations are registered on each aircraft.

[Download all 15 BibTeX entries](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_References.bib) · [Citation examples](How-to-cite-this-work) · [Simulation publications](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Related-Publications)

The DOI identifies the publication of record. Author copies can differ from the final text. The software keys below distinguish the source reviewed on 18 December 2026 from the earlier snapshot. Website entries retain their own access dates.

## P1: Framework and software ecosystem

M. Gramuglia, G. M. Kumar, G. A. Orlando, and A. L'Afflitto, “An Open-Source Framework to Design, Tune, and Fly Nonlinear Control Systems for Autonomous UAVs,” _AIAA SCITECH 2025 Forum_, AIAA Paper 2025-2798, 2025. [DOI: 10.2514/6.2025-2798](https://doi.org/10.2514/6.2025-2798) · [Author copy](https://lafflitto.com/Documents/LAfflitto_Control_System_AIAA_Conference.pdf). BibTeX `Gramuglia2025Framework`.

Sections III–IV describe the companion computer, PX4 and the software architecture across the broader [ACSL](https://lafflitto.com/) framework. Identify the specific repository and revision alongside the paper. Follow the [execution-flow reference](Flight-Stack-Architecture-and-Execution-Flow) for the present flight and lockstep paths.

## P2: Two-layer funnel MRAC

> **Theory.** [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapters 6 and 7, §§6.4 and 7.4–7.6. Use the funnel design to identify the constrained signal and the two-layer design to identify the auxiliary trajectory.
>
> [Chapter 6 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch06) including [funnel control of a pendulum](https://adaptiveexamples.com/#ch06/pendulum2)  
> [Chapter 7 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch07) including [two-layer funnel MRAC](https://adaptiveexamples.com/#ch07/pendulum_funnel)

M. Gramuglia, G. M. Kumar, and A. L'Afflitto, “Two-Layer Adaptive Funnel MRAC with Applications to the Control of Multi-Rotor UAVs,” _2024 13th International Workshop on Robot Motion and Control (RoMoCo)_, pp. 31–36, 2024. [DOI: 10.1109/RoMoCo60539.2024.10604361](https://doi.org/10.1109/RoMoCo60539.2024.10604361) · [Author copy](https://lafflitto.com/Documents/LAfflitto_RoMoCo_2024.pdf). BibTeX `Gramuglia2024Funnel`.

Read this for two-layer adaptation with prescribed tracking-error funnels, alongside [classical/robust MRAC](Classical-and-Robust-MRAC) and the [book section map](Reading-Material#b1-robust-adaptive-systems). The [QUADM two-layer controller](Two-Layer-MRAC) adds an auxiliary error model. Its presence alone cannot establish this paper’s funnel guarantee. Compare the hypotheses with the [error-bounding input](Adaptive-Control-with-Error-Bounding-Control-Inputs) and the [backstepping rate constraint](Geometric-Adaptive-Backstepping) separately.

## P3: Hybrid MRAC for multirotor UAVs

> **Theory.** [Chapter 9, §§9.2–9.6](https://link.springer.com/book/9783032503237). Compare the jump conditions and the states retained across a reset in the papers below.
>
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

M. Gramuglia, G. M. Kumar, and A. L'Afflitto, “A Hybrid Model Reference Adaptive Control System for Multi-Rotor Unmanned Aerial Vehicles,” _AIAA SCITECH 2024 Forum_, AIAA Paper 2024-0755, 2024. [DOI: 10.2514/6.2024-0755](https://doi.org/10.2514/6.2024-0755) · [Author copy](https://lafflitto.com/Documents/LAfflitto_X8_Hybrid_MRAC_Control_AIAA_Conference.pdf). BibTeX `Gramuglia2024HybridUAV`.

This is an entry to hybrid adaptive-control ideas and UAV applications. Read it alongside [Hybrid reference-model resets](Hybrid-Reference-Model-Resets). QUADM `nmpc_hybrid` combines nominal optimization, adaptation, and an optional outer reference reset. Compare the implemented equations and event logic with the paper before attributing the complete design to this controller.

## P4: Hybrid systems and convergence-rate design

M. Gramuglia, G. M. Kumar, and A. L'Afflitto, “Adaptive control for hybrid dynamical systems with user-defined rate of convergence,” _Journal of the Franklin Institute_, vol. 361, no. 9, article 106854, 2024. [DOI: 10.1016/j.jfranklin.2024.106854](https://doi.org/10.1016/j.jfranklin.2024.106854) · [Author copy](https://lafflitto.com/Documents/LAfflitto_Two_Layer_Hybrid_MRAC.pdf). BibTeX `Gramuglia2024HybridRate`.

Use this for hybrid adaptive-system theory and prescribed convergence-rate behavior. Compare its plant and adaptive-architecture assumptions with the [implemented reference reset](Hybrid-Reference-Model-Resets). A one-jump contraction of model-following error does not establish the complete closed-loop result. **106854** is the article identifier.

## P5: Prescribed performance for a tail-sitter

> **Theory.** [Chapter 6, §§6.2–6.5](https://link.springer.com/book/9783032503237). Check whether a prescribed bound applies to a tracking error or to an intermediate variable in a recursive design.
>
> [Chapter 6 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch06) including [fixed pendulum error bounds](https://adaptiveexamples.com/#ch06/pendulum) and [fixed current-error bounds](https://adaptiveexamples.com/#ch06/dc_motor_backstepping)

J. A. Marshall, G. I. Carter, and A. L'Afflitto, “Model Reference Adaptive Control for Prescribed Performance and Longitudinal Control of a Tail-Sitter UAV,” _AIAA SCITECH 2022 Forum_, AIAA Paper 2022-1380, **2022**. [DOI: 10.2514/6.2022-1380](https://doi.org/10.2514/6.2022-1380) · [Author copy](https://lafflitto.com/Documents/LAfflitto_MRAC_PP_Quadbiplane.pdf). BibTeX `Marshall2022TailSitter`.

Use this paper for prescribed-performance adaptation and longitudinal tail-sitter control. The [project bibliography on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/README.md#L43) and the `Marshall2022TailSitter` record agree on **AIAA SCITECH 2022 Forum, 2022**. For a QRBP application, compare the aircraft model, flight regime and controlled variables with the [selected implementation](Controller-Implementation-Reference) before applying the result.

## M1: Geometric tracking

> **Theory.** [Chapter 3, §3.11.4](https://link.springer.com/book/9783032503237). For a rigid-body comparison, identify which forces the mathematical plant can realize independently and which require tilting the aircraft.
>
> [Chapter 3 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch03) including [rigid-body tracking](https://adaptiveexamples.com/#ch03/rigid_body)

T. Lee, M. Leok, and N. H. McClamroch, “Geometric tracking control of a quadrotor UAV on SE(3),” _49th IEEE Conference on Decision and Control (CDC)_, pp. 5420–5425, 2010. [DOI: 10.1109/CDC.2010.5717652](https://doi.org/10.1109/CDC.2010.5717652) · [Author copy](https://mathweb.ucsd.edu/~mleok/pdf/LeLeMc2010_quadrotor.pdf). BibTeX `Lee2010Geometric`.

This paper develops geometric tracking and its stated attraction domains. It helps interpret rotation errors and thrust direction in [Geometric MRAC](Geometric-MRAC). Its stability results concern the specified law and initial conditions. Adaptive terms, filtered derivatives, the actual feedforward expression, and motor limits need a separate implementation analysis.

## M2: Constrained model predictive control

> **Theory.** [Chapter 2, §2.8 and Appendix H](https://link.springer.com/book/9783032503237). Use the stability criteria and numerical optimization background to distinguish a property of a closed loop from a property of a numerical step.
>
> [Chapter 2 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch02/Lecture02_Slides.pdf)

D. Q. Mayne, J. B. Rawlings, C. V. Rao, and P. O. M. Scokaert, “Constrained model predictive control: Stability and optimality,” _Automatica_, vol. 36, no. 6, pp. 789–814, 2000. [DOI: 10.1016/S0005-1098(99)00214-9](https://doi.org/10.1016/S0005-1098%2899%2900214-9) · [Institutional record](https://experts.illinois.edu/en/publications/constrained-model-predictive-control-stability-and-optimality/). BibTeX `Mayne2000MPC`.

Read this for conditions connecting constrained receding-horizon optimization with stability and optimality. It supplies background for [standalone NMPC](Nonlinear-Model-Predictive-Control) and [NMPC with hybrid MRAC](NMPC-with-Hybrid-MRAC), not a certificate for either implementation. A completed finite solve, decreasing candidate cost, or LQR terminal weight alone does not verify every hypothesis.

## M3: Command filtering

> **Theory.** [Chapter 5, §5.3](https://link.springer.com/book/9783032503237). Start with the virtual command and its derivative in classical backstepping. Then check how the filtering method below changes that calculation.
>
> [Chapter 5 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch05) including [DC motor control](https://adaptiveexamples.com/#ch05/dc_motor)

J. A. Farrell, M. Polycarpou, M. Sharma, and W. Dong, “Command Filtered Backstepping,” _IEEE Transactions on Automatic Control_, vol. 54, no. 6, pp. 1391–1395, 2009. [DOI: 10.1109/TAC.2009.2015562](https://doi.org/10.1109/TAC.2009.2015562). BibTeX `Farrell2009CommandFilter`.

This is background for analyzing filter dynamics within a specified nonlinear control design. Read it after [Command filters and reference derivatives](Command-Filters-and-Reference-Derivatives). Its command-filtered backstepping design should not be identified with the flight stack's fixed differentiators. Compare compensation, filter dynamics, sampling, and the surrounding control law before transferring a result.

## Books and teaching material

| Key | Reference | Reading route |
| --- | --- | --- |
| `LAfflitto2027RobustAdaptiveSystems` | A. L'Afflitto, [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237) — *MRAC, Backstepping, Variable Structure, Passivity-Based and Observation Techniques*, Springer, Cham, 2027, forthcoming. | [Section map and edition note](Reading-Material#b1-robust-adaptive-systems) · [Companion site](https://adaptiveexamples.com/) |
| `LavretskyWise2013` | E. Lavretsky and K. A. Wise, _Robust and Adaptive Control: With Aerospace Applications_, 1st ed., Springer London, 2013. | [Chapter guidance](Reading-Material#b2-robust-and-adaptive-control) · [DOI](https://doi.org/10.1007/978-1-4471-4396-3) |
| `LAfflittoAdaptiveExamples` | A. L'Afflitto, _Robust Adaptive Systems: Lecture Slides and MATLAB Examples_, companion website, accessed 5 December 2026. | [Teaching material](https://adaptiveexamples.com/). Cite the book when using its material, as requested by the author. |

## Software and interface documentation

| BibTeX key | Source | Purpose |
|---|---|---|
| `ACSLFlightStack0ec7e6c` | [Reviewed software](How-to-cite-this-work#software-revision) | Identify the [`main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) snapshot reviewed on 18 December 2026. |
| `ACSLFlightStack6049317` | [Earlier software](How-to-cite-this-work#software-revision) | Preserve attribution for work using the 5 December snapshot. |
| `PX4v115ROS2` | [PX4 v1.15 ROS 2 User Guide](https://docs.px4.io/v1.15/en/ros2/user_guide) | Document the ROS 2 interface used in the [setup guide](Pixhawk-Setup). |
| `PX4v115EKF` | [PX4 v1.15 ECL EKF](https://docs.px4.io/v1.15/en/advanced_config/tuning_the_ecl_ekf) | Interpret the estimator configuration with the [sensor reference](Sensor-and-State-Estimation-Reference) and logs from the actual firmware. |

For experiments spanning both projects, [cite the simulation software](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Cite-this-Work) and [identify the two builds](How-to-cite-this-work#citing-a-joint-sil-or-hil-experiment). A paper can explain the method while a separate record establishes which code and configuration produced a result.

## Adding a reference

Supply the published author order, exact title, venue, year, DOI or stable primary URL, and relevant wiki page. State whether it describes the ecosystem, supplies theory, or reports an experiment. To claim implementation, identify the platform/controller, commit, functions, and departures from the paper. To claim performance, add the configuration and run evidence described in [How to cite this work](How-to-cite-this-work).

---

[← Previous · Logging and data](Logging-and-Data-Reference) · [Next · Citing this work →](How-to-cite-this-work)
