# Contributing to [ACSL](https://lafflitto.com/) Flight Stack

> [Home](Home) · [Extension checklist](Contribution-Review-Checklist)

You can **implement a control law on an aircraft that does not yet offer it, introduce a new control law, or add a new aircraft**. Improvements to estimation, command filtering, trajectories, actuator interfaces, numerical methods, documentation, and reproducible experiments are equally useful. A small correction with clear evidence is a valuable contribution.

Use [`andrealaffly/ACSL-flightstack-winged` on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) as the base. Record the revision and local changes. Compare proposed settings with [the configuration reference](Configuration-Reference) and registrations with [the aircraft and controller table](Aircraft-and-Controller-Coverage).

## Choose a contribution

| Contribution | Starting point | What makes it reviewable |
| --- | --- | --- |
| New controller on QRBP, QUADM or X8 | [Add a controller](Adding-a-New-Controller) | Equations, an independently selectable implementation, configuration, and evidence for the claimed modes. |
| Controller transferred from the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) | [Port a native controller](Porting-a-Controller-from-the-Chrono-Simulator) | Controller-independent donor/target mapping and comparison; ordinary QUADM geometric MRAC illustrates the existing interfaces. |
| Existing controller on another aircraft | [Port a controller](Porting-a-Controller-to-Another-Aircraft) | Source/destination contract comparison, new plant and actuator data, and a preserved source-platform baseline. |
| New UAV or actuator arrangement | [Add an aircraft](Adding-a-New-Aircraft) | Frames, state and reference contracts, plant parameters, allocation/calibration, and explicit interface changes. |
| Bug or numerical correction | [Reproduction and review checklist](Contribution-Review-Checklist) | A reproducer, the affected revision/configuration, a focused fix, and the finding's closure evidence. |
| Sensor, observer, filter, trajectory, or protocol extension | [Technical reference](Technical-Reference-Index) | Producer-to-consumer trace, initialization/timing rules, compatibility notes, and tests of the changed boundary. |
| Benchmark or experimental result | [Validation and benchmarking](Validation-and-Benchmarking) | Matched conditions, raw records, a run manifest, analysis instructions, and limits on the conclusion. |
| Documentation or citation correction | [Reader guide](How-To-Use-Wiki) and [citation guide](How-to-cite-this-work) | Exact page/source, corrected text, checked links, and navigation/handover updates where affected. |

An empty cell in [aircraft and controller coverage](Aircraft-and-Controller-Coverage) is an invitation to investigate a port. It does not establish that the method is applicable without changes. For QRBP `MRAC_OBSERVER`, distinguish computed estimates from the state actually used in feedback. See [state estimation and internal estimates](State-Estimation-and-Internal-Estimates).

## From idea to review

1. **State the problem and claim.** Identify the aircraft, controller, execution mode, and source revision. Describe the expected behavior and the evidence you intend to collect. Check existing [issues](https://github.com/andrealaffly/ACSL-flightstack-winged/issues), [pull requests](https://github.com/andrealaffly/ACSL-flightstack-winged/pulls) before creating another report. An early issue is useful for a large interface change; small, self-contained fixes can go directly to a pull request.
2. **Preserve a baseline.** Work on a branch in a fork or another checkout you can write to. Record the base commit, submodule revisions, local patch, build settings, and relevant configuration. Save a baseline run before changing equations or parameters. For an existing method copied into a new class, first demonstrate the copy's equivalence under the same conditions.
3. **Implement one coherent change.** Keep registration, parameters, logger, tests, and documentation together when they are necessary to use that change. Split unrelated repairs into separate changes. Explain intentional differences from the paper, prior implementation, or tutorial you used.
4. **Validate the claimed behavior.** Use the [validation workflow](Validation-and-Benchmarking). Report each build, test, SIL, HIL, and flight check as passed, failed, not run, or not applicable, with evidence or a reason. Do not require flight evidence for a spelling correction; do not describe a successful compilation as a flight result.
5. **Submit the review package.** A source pull request should contain the problem, resulting behavior, affected combinations, evidence, documentation changes, and remaining limitations. Link the related public issue when one exists. Supply raw data by a stable, accessible artifact link and retain checksums.
6. **Record the accepted outcome.** After source acceptance, record the accepted commit and update capability claims only as far as the evidence supports. After documentation publication, record the wiki revision separately.

Use the downloadable [extension proposal](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Extension-Proposal.md), [validation report](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Validation-Report.md), and [run manifest](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/batch-7/Run-Manifest.template.json). They are manual review aids; the flight stack does not load them. Keep internal review material outside public submissions.

### Choose evidence that answers the review question

Start from the [current combinations](Aircraft-and-Controller-Coverage) and the [implementation reference](Controller-Implementation-Reference). Record the exact selector, class, gains, logger, time base and supported modes. For a new class, follow [registration](Adding-a-New-Controller) and compare a previously supported build too. The [QUADM example](Registering-and-Testing-a-Controller-Copy) illustrates how to separate a registration change from a change in the law.

A code review can establish that a branch exists. A controlled replay can establish equal outputs for a stated input set. A complete [SIL exchange](Running-in-SIL-for-the-First-Time) and [companion run](Running-in-HIL-for-the-First-Time) answer additional questions. Keep [independent records](Preserving-a-Flight-Stack-Experiment) for each claim and mark any missing evidence. Report an unchanged test that failed alongside the new tests that passed.

## Source code and wiki submissions

| Destination | Contribution route |
| --- | --- |
| C++, JSON parameters, service definitions, build files, launchers, and repository documents | Submit a pull request to the source repository. Include the affected wiki text or its companion review artifact when the change alters documented behavior. |
| Wiki Markdown, images, downloads, sidebar, and portable handover | Supply the changed wiki-relative files or a patch against the latest integrated wiki. A maintainer with wiki write access can review and publish them in the separate `.wiki.git` repository. A source pull request does not itself update that repository. |
| Changes needed in another application | Describe the exact interface dependency and peer revision. Track the peer work separately and report which paired revisions were tested. This workflow does not add another repository to the scope of a flight-stack contribution. |

For local wiki editing, GitHub documents cloning `https://github.com/andrealaffly/ACSL-flightstack-winged.wiki.git`; its default branch supplies the visible wiki. A public wiki checkout may lag the latest completed documentation package. Reconcile that difference before applying a package, and retain other contributors' intervening edits. [GitHub wiki editing documentation](https://docs.github.com/en/communities/documenting-your-project-with-wikis/adding-or-editing-wiki-pages)

For a reproducible submission, include the source revision, configuration changes, supporting records and the [review checklist](Contribution-Review-Checklist).

## Documentation, attribution, and scope

Use [ACSL](https://lafflitto.com/) or [Advanced Control Systems Lab](https://lafflitto.com/) for the laboratory and [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) for the simulation software. Link [Project Chrono](https://projectchrono.org/) separately when discussing the underlying physics engine. Keep code identifiers and paths literal. Close each page with a recommended previous and next page, except in the sidebar.

For a theoretical claim, cite the relevant chapter of [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237) near the equation or explanation. For example, cite Chapter 5, §§5.3–5.4 for adaptive backstepping and Chapter 6, §6.5 for its constrained form. Check the [chapter guide](Reading-Material#b1-robust-adaptive-systems) and identify any additional paper needed for the particular design. Link the chapter’s lecture slides and MATLAB examples wherever they are available. For a particular calculation, include the relevant example page.

> [Chapter 5 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch05/Lecture05_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch05) including [DC motor control](https://adaptiveexamples.com/#ch05/dc_motor)  
> [Chapter 6 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch06) including [fixed current-error bounds](https://adaptiveexamples.com/#ch06/dc_motor_backstepping)

Retain the existing [license and notices](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/LICENSE), identify the origin and license of added code or data, and give method references through [Publications](Publications) and [How to cite this work](How-to-cite-this-work). Cite both the method and the software revision used in an experiment. Keep verified source behavior, mathematical assumptions, proposed behavior, and measured results distinguishable.

For a documentation batch, return the changed files, their inventory and dependencies. Preserve the sidebar sections **UAV Control System Architecture** and **Fundamentals of feedback control and observation**, and refresh the [AI handover](AI-Reader-and-Handover) after integrating changes. Keep source corrections and documentation changes separately traceable.

---

[← Previous · Register a controller copy](Registering-and-Testing-a-Controller-Copy) · [Next · Port a native controller →](Porting-a-Controller-from-the-Chrono-Simulator)
