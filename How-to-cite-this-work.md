# How to cite this work

> [Home](Home) · [Reading material](Reading-Material) · [Publications](Publications) · [Technical reference](Technical-Reference-Index)

For **[ACSL](https://lafflitto.com/) Flight Stack**, cite the framework paper and identify the software you ran. The paper covers several projects. Use the full repository name [`andrealaffly/ACSL-flightstack-winged`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) for this one, including work on QUADM and X8.

[Download the 15-entry BibTeX file](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_References.bib) · [Choose a software key](#software-revision) · [Report a joint SIL or HIL experiment](#citing-a-joint-sil-or-hil-experiment)

## Framework paper

M. Gramuglia, G. M. Kumar, G. A. Orlando, and A. L'Afflitto, “An Open-Source Framework to Design, Tune, and Fly Nonlinear Control Systems for Autonomous UAVs,” _AIAA SCITECH 2025 Forum_, AIAA Paper 2025-2798, 2025. [DOI: 10.2514/6.2025-2798](https://doi.org/10.2514/6.2025-2798).

```bibtex
@inproceedings{Gramuglia2025Framework,
  author    = {Gramuglia, Mattia and Kumar, Giri Mugundan and
               Orlando, Giorgio A. and L'Afflitto, Andrea},
  title     = {An Open-Source Framework to Design, Tune, and Fly
               Nonlinear Control Systems for Autonomous {UAVs}},
  booktitle = {AIAA SCITECH 2025 Forum},
  publisher = {American Institute of Aeronautics and Astronautics},
  year      = {2025},
  note      = {AIAA Paper 2025-2798},
  doi       = {10.2514/6.2025-2798},
  url       = {https://doi.org/10.2514/6.2025-2798}
}
```

The paper covers multiple repositories. Pair it with the software citation to identify this flight stack unambiguously.

## Software revision

Match the citation to the saved source revision. The links used for reading this wiki follow [`main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main). The software records in the bibliography point to fixed source snapshots so that a reader can recover the exact files.

| Software key | Revision | When to use it |
|---|---|---|
| `ACSLFlightStack0ec7e6c` | `0ec7e6c9a64be0d2299957de6ab78cf9c675a9b4` | Reviewed on 18 December 2026. The current implementation tables describe this source. |
| `ACSLFlightStack6049317` | `60493176743d11c6d3ac034a22b61492efa8699e` | Earlier snapshot accessed on 5 December 2026. Retained for existing manuscripts and runs made with this revision. |

For a different commit, create a separate key and change the URL, full revision, year and access date together. Preserve the original entries. For a modified build, cite its base and retain the local changes, selected macros and executable identity with the run.

G. M. Kumar, M. Gramuglia, and A. L'Afflitto, _[ACSL](https://lafflitto.com/) Flight Stack (`ACSL-flightstack-winged`)_, software, revision `0ec7e6c9a64be0d2299957de6ab78cf9c675a9b4`, 2026. Accessed 18 December 2026.

```bibtex
@misc{ACSLFlightStack0ec7e6c,
  author       = {Kumar, Giri Mugundan and Gramuglia, Mattia and
                  L'Afflitto, Andrea},
  title        = {{ACSL Flight Stack (ACSL-flightstack-winged)}},
  howpublished = {Software repository},
  year         = {2026},
  url          = {https://github.com/andrealaffly/ACSL-flightstack-winged/tree/0ec7e6c9a64be0d2299957de6ab78cf9c675a9b4},
  note         = {Revision 0ec7e6c9a64be0d2299957de6ab78cf9c675a9b4,
                  accessed 2026-12-18}
}
```

For a paper using the reviewed revision, the LaTeX command `\cite{Gramuglia2025Framework,ACSLFlightStack0ec7e6c}` identifies the framework and the source. The software entry follows the project's existing author order. Some bibliography styles omit the URL. Keep the revision in the note and in the methods section.

## Citing a joint SIL or HIL experiment

Cite the framework paper once. Identify the two software builds independently using the flight-stack entry above and the [citation guide for the simulation software](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Cite-this-Work). The flight-stack executable computes the motor commands. The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) supplies the plant, reference and simulation clock in [this lockstep setup](SIL-and-HIL-Lockstep-Reference).

A methods paragraph for the [first SIL exercise](Running-in-SIL-for-the-First-Time) can use the following form. Fill in the brackets from the [experiment record](Preserving-a-Flight-Stack-Experiment) and keep only settings confirmed by that record.

> We ran [ACSL](https://lafflitto.com/) Flight Stack [revision and changes] with QUADM geometric MRAC [gains identifier] on [workstation for SIL or companion for HIL]. The [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) [revision and changes] simulated [vehicle and initial conditions] using [mission and trajectory identifiers]. The agreed controller interval was [seconds]. We measured [quantity and units] over [time interval] using [records and analysis version].

For the tutorial preset, check the 0.001 s step in the handshake and the recorded simulation times. Using the 10 ms normal-flight setting in this paragraph would describe a different experiment. Identify any lab patches explicitly, since the teaching copy can share the ordinary controller key.

## Cite the evidence for the claim

| Claim | Appropriate evidence | Interpretation |
| --- | --- | --- |
| A research flight-stack ecosystem exists | Framework paper P1 | Identify this repository separately because the paper discusses several components. |
| A controller is selectable | Pinned selector, class, and [coverage table](Aircraft-and-Controller-Coverage) | Registration does not establish a successful build or completed flight. |
| A command/update follows a particular formula | Pinned source path and function, with [controller reference](Controller-Implementation-Reference) | Identify whether the value is before adaptation, allocation, clipping, or interface conversion. |
| A stability/tracking theorem applies | Original theorem and explicit hypothesis/model comparison | State the domain, uncertainty model, input realization, sampling treatment, and conclusion actually established. A related citation alone is insufficient. |
| Tracking or timing improves | Matched configurations, logs, interval, metric, and analysis code | Report the measured result for that experiment. Distinguish internal model error from user-path tracking. |
| An adaptive observer estimates vehicle state | Executed estimate dynamics/consumer and independent state-error validation | QRBP computes and logs estimates in parallel. Their accuracy and any use in feedback require distinct evidence. See [observer status](State-Estimation-and-Internal-Estimates#5-observers-and-differentiators-on-qrbp). |

Cite a source function with a `blob/<full-commit>/<path>` permalink and, if useful, a line range. The wiki has its own history. Identify a page and section along with the wiki commit or dated archive when citing an explanation.

## Information to retain with an experiment

| Record | Purpose |
| --- | --- |
| Flight-stack commit, local diff, platform/controller, build mode, dependencies | Identifies the executable path. A tutorial selection can differ from the checked-in default. |
| Gains, compiled aircraft constants, initial adaptive/filter states, reference/provider, step and timing settings | Defines the control problem. The logger's parameter subset does not retain everything. |
| SIL, companion HIL or flight setup, simulation build and plant when used, PX4 firmware and parameters when used | Identifies the components that produce state and receive commands. |
| Logs, schema, frame/time alignment, scoring interval, metrics, and analysis version | Distinguishes tracking, estimation, and timing evidence. |

See [logging and data](Logging-and-Data-Reference) and [measuring tracking performance](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight) for the corresponding fields. [Preserve the experiment](Preserving-a-Flight-Stack-Experiment) before changing the build or mission.

## Cite the method and teaching material used

Cite the chapter that supports the analytical result and the code revision that implements it. For example, cite A. L’Afflitto, [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237), Chapter 4, §4.6 for continuous convex projection. Identify the controller file, gain matrix and integration step separately when describing the discrete update. Link the chapter’s lecture slides and MATLAB examples wherever they are available. For a particular calculation, include the relevant example page.

> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac)

The [chapter guide](Reading-Material#b1-robust-adaptive-systems) uses the author’s manuscript dated 3 December 2026. The [bibliography](Publications#books-and-teaching-material) includes the book under `LAfflitto2027RobustAdaptiveSystems`. For slides or MATLAB material, also identify the example and access date.

For the tail-sitter paper use **AIAA SCITECH 2022 Forum, 2022**, DOI `10.2514/6.2022-1380`. Preserve published titles even when historical project terminology differs from the current wiki.

---

[← Previous · Publications](Publications) · [Next · AI reader and handover →](AI-Reader-and-Handover)
