# AI reader and handover

> [Home](Home) · [Reader guide](How-To-Use-Wiki) · [Technical reference](Technical-Reference-Index) · [Source on `main`](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main)

[Download the reader handover](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_FlightStack_AI_Handover.zip) or open `downloads/ACSL_FlightStack_AI_Handover.zip` in the wiki archive. The bundle contains the wiki, images, teaching material, reference files and record tools. Its source links follow `main`. For an experiment, supply the actual source revision, local edits and run files separately.

## Start with a specific question

For example, *Did a reduction in motor effectiveness change the output of the controller, the command that the [ACSL Chrono Simulator](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) received, or both?* Identify the aircraft, controller and execution mode. Choose one time and one motor. Compare the normalized value in the [controller record](Logging-and-Data-Reference), the [Step reply after emulation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/main/src/acsl_flight/src/lockstep/lockstep_node.cpp#L280-L305) and the [simulation record](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Simulation-Logs-Reference). If a reply is missing, state which part of the question remains unanswered. Use the [matched experiment](Testing-Robustness-to-Partial-Loss-of-Motor-Effectiveness) to study the response over time.

## Open the archive

| File or directory | How to use it |
|---|---|
| `README.md` | Choose an entry point and locate offline files. |
| `ACSL_FlightStack_Agent_Foundation.md` | Identify the build, state source, clock and path to the motor command. |
| `ACSL_FlightStack_Wiki_Reader_Reference.md` | Open a page by question or by the same subject headings as the wiki sidebar. |
| `START-HERE-PROMPT.txt` | Add your question and the evidence available for the run. |
| `wiki/` | Read the dated wiki copy. Open the corresponding `.md` file for a GitHub Wiki page name. |
| `wiki/downloads/` | Extract the [record tools](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_Record_Tools.zip) or optional [QUADM lab](https://raw.githubusercontent.com/wiki/andrealaffly/ACSL-flightstack-winged/downloads/ACSL_Flight_Stack_QUADM_Lab.zip). The handover omits its own ZIP. |

## Identify what ran

Use the [experiment guide](How-To-Use-Wiki#how-to-adapt-an-experiment) to separate the method from the QUADM example. Match the requested aircraft, controller and mode to both builds before giving commands. Check the actual frame, actuator count, logger, gains and timing. Identify procedures that require a local modification.

This copy follows [Home](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/main) as checked on 18 December 2026 at `0ec7e6c9a64be0d2299957de6ab78cf9c675a9b4`. The [controller index](Technical-Reference-Index#controller-and-log-index) lists four QRBP, seven QUADM and one X8 selection. Confirm the [configuration](Configuration-Reference), full build revision, local changes, executable and gain file. A shared name or [217-field header](How-To-Use-Wiki#which-controller-wrote-this-log) can describe more than one implementation.

- **Normal flight path.** The supplied QUADM NMPC selection uses a nominal 10 ms [timer](Flight-Stack-Architecture-and-Execution-Flow) and [PX4 odometry](Sensor-and-State-Estimation-Reference). Check actual sample times, mission state and [outgoing commands](Actuator-Command-and-PX4-Interface-Reference).
- **SIL and companion HIL.** The [first SIL run](Running-in-SIL-for-the-First-Time) and [first HIL run](Running-in-HIL-for-the-First-Time) use QUADM geometric MRAC and a 1 ms mission as an example. Check the [exchange](SIL-and-HIL-Lockstep-Reference) against [the client service reference](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/Libraries-and-Lockstep-Reference). Record both revisions, step size, time history, mission and actual reference.
- **Lab or transfer.** Identify the [optional patches](Registering-and-Testing-a-Controller-Copy) or the [native implementation transferred](Porting-a-Controller-from-the-Chrono-Simulator). A replay fixes the inputs. A closed-loop experiment feeds the response back into the next step. Keep these results distinct.

**Read and write rotations consistently.** Follow the [frame convention](Coordinate-Frames-Units-and-Timing#1-state-coordinates-and-rotations). Write $`R_{A\leftarrow B}`$ or $`q_{A\leftarrow B}`$ for a rotation from $B$ to $A$. Preserve the literal C++ identifiers and log labels when quoting them. In a prediction, write $`R_{I\leftarrow B}(j\mid k)`$ so the frames and the prediction indices are unambiguous.

## Reconstruct an experiment

For a question about tuning, recover the [effective matrix](Controller-Parameters-and-Gain-Tuning#read-the-effective-matrix) and identify the error it multiplies. For an apparent disagreement across MIL, SIL, HIL or flight, list the [inputs and clocks](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight#when-can-two-runs-be-compared) side by side and pair the [trial identifiers](Preserving-a-Flight-Stack-Experiment#one-record-per-trial). Distinguish a calculation at a fixed state, a replay using prescribed inputs and a closed-loop measurement. Trace [one signal](Technical-Reference-Index#from-a-question-to-a-measured-signal) before summarizing a whole run.

Use [the project rationale](Why-a-Research-Flight-Stack) and [the dated milestones](Milestones-of-the-Flight-Stack) for questions about scope or history. Check current behavior against `main` and the actual run against its saved build. A source change alone establishes neither measured performance nor the date of a flight.

## Follow the evidence

For a controller question, start from the [aircraft and loop table](Flight-Stack-Architecture#loops-by-aircraft) and the [common notation](Fundamentals-of-Feedback-Control-and-Observation#shared-notation). Follow the [force](Outer-Loop-Position-Control) and [moment](Inner-Loop-Attitude-Control) to the logger. For a predictive implementation, identify [the actual optimization variables](Nonlinear-Model-Predictive-Control#two-predictive-architectures) first.

When a question concerns theory, cite the relevant chapter of [*Robust Adaptive Systems*](https://link.springer.com/book/9783032503237) and state the assumptions behind the result. For example, use Chapter 4, §4.6 for projection and Chapter 9, §§9.2–9.6 for hybrid resets. Follow the [chapter guide](Reading-Material#b1-robust-adaptive-systems) and cite the source that implements the particular law separately. Link the chapter’s lecture slides and MATLAB examples wherever they are available. For a particular calculation, include the relevant example page.

> [Chapter 4 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch04) including [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac)  
> [Chapter 9 lecture slides (PDF)](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [MATLAB examples](https://adaptiveexamples.com/#ch09) including [a pendulum with hard stops](https://adaptiveexamples.com/#ch09/pendulum_hard_stops)

| Question | Where to look | What to establish |
|---|---|---|
| What changes adaptation? | [Controller reference](Controller-Implementation-Reference), [two-layer MRAC](Two-Layer-MRAC), [error-bounding inputs](Adaptive-Control-with-Error-Bounding-Control-Inputs), [backstepping](Geometric-Adaptive-Backstepping) | Trace the error, sign, gains, switches, update and limited output. |
| Which signal is feedback? | [State estimates](State-Estimation-and-Internal-Estimates), [QRBP observers](Model-Reference-Adaptive-Observers-and-Differentiators), [filters](Command-Filters-and-Reference-Derivatives) | Follow each estimate to the calculation that uses it. Some estimates appear only in the record. |
| What changed at an event? | [NMPC](Nonlinear-Model-Predictive-Control), [hybrid law](NMPC-with-Hybrid-MRAC), [resets](Hybrid-Reference-Model-Resets) | Compare user-path and model-following errors at the same time. |
| Can two trials be compared? | [Run preservation](Preserving-a-Flight-Stack-Experiment), [tracking metrics](Measuring-Tracking-Performance-in-SIL-HIL-and-Flight), [validation](Validation-and-Benchmarking) | Match the plant, configuration, frame, clock, interval and analysis. Identify any missing record. |
| How should the work be cited? | [Reading material](Reading-Material), [papers](Publications), [software citations](How-to-cite-this-work), [simulation software attribution](https://github.com/andrealaffly/acsl-chrono-simulator/wiki/How-to-Cite-this-Work) | Distinguish a theorem, a source snapshot and a measured result. |

For an implementation answer, include the selected class, function and source path. For a numerical answer, name the file, field, units, time basis and calculation. If required evidence is absent, identify the smallest additional record that would resolve the question.

---

[← Previous · Citing this work](How-to-cite-this-work) · [Next · Home →](Home)
