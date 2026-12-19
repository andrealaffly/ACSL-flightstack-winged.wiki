# [ACSL](https://lafflitto.com/) Flight Stack validation report

Manual report template. Blank cells are not passes. Use passed, failed, not run, or not applicable, with an artifact or explanation.

## Claim and resulting behavior

Problem, expected behavior, changed behavior, and scope of the conclusion:

## Identity

Full commit and local changes; platform/controller/class; mode; executable/hash; build/toolchain; host; exact configuration/trajectory/calibration; external peer or PX4 revisions where used; manifest path:

## Check design

Baseline, controlled variables, independent variable, tuning procedure, initial conditions, perturbations/seeds, repetitions, window, tolerance/criterion, and reason for the criterion:

## Results

| Check/configuration | Status | Result and criterion | Raw artifact / command / reason |
| --- | --- | --- | --- |
| Source/equation review | not run | | |
| Build: list actual platform/controller/mode | not run | | |
| Focused numerical or replay checks | not run | | |
| Baseline equivalence, if applicable | not run | | |
| SIL | not run | | |
| Companion-computer HIL | not run | | |
| PX4/actuator integration, if claimed | not run | | |
| Physical flight, if claimed | not run | | |

## Metrics and limitations

For a controller transfer, record source correspondence, identical-input execution, closed-loop integration and each hardware route separately. Supply the input-sample/internal-state artifact or explain why replay could not be performed. For each compared signal, give its physical point, frame, units, integration phase, absolute/relative tolerances, maximum discrepancy and first differing sample. Distinguish donor-to-native-baseline differences from donor-to-target differences, and identify intentional changes before retuning.

Define error/reference, units/frames, sampling and resampling, command stage, timing coverage, missing signals, and exclusions. Report all attempts and failures. Separate sample RMS/maximum, model-following error, user-trajectory error, constraint activity, and compute/transport latency as appropriate. State which claims the record cannot support.

## Reproduction

Raw records and hashes; exact inputs; analysis script/version/dependencies; commands; expected outputs; plots with axes/units; independently rerun checks:

## Documentation and compatibility

Updated wiki/source documents; parameter/message/log migrations; affected existing combinations; limitations and follow-up work:

If this change addresses a separately recorded project finding, provide its ID and closure evidence in the companion review record. The cumulative audit remains a separate deliverable.

---

[← Previous · Validation and benchmarking](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Validation-and-Benchmarking) · [Next · Review checklist →](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Contribution-Review-Checklist)
