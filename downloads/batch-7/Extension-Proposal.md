# [ACSL](https://lafflitto.com/) Flight Stack extension proposal

Replace each prompt with the proposed design and evidence. This is a review template.

## Problem and intended behavior

Describe the concrete limitation, proposed behavior, and intended users. Specify whether this is a new controller, port, new aircraft, interface change, or correction.

## Baseline and affected combinations

Repository: `andrealaffly/ACSL-flightstack-winged`

Full base commit, local changes, platform/controller, concrete class, execution mode, and related issue/PR:

## Mathematical contract

Plant, measured states, reference signals/derivatives, nominal parameters, uncertainty model, outputs, assumptions, method references, and departures from the cited method:

## Source and destination comparison

For a port, complete both columns. For a new aircraft, document the new plant in the destination column.

| Aspect | Existing implementation | Proposed implementation | Evidence/source |
| --- | --- | --- | --- |
| Mass, inertia, geometry, aerodynamics | | | |
| State/reference frames, physical points, units, timing | | | |
| Control/observer equations and state layout | | | |
| Allocation, calibration, actuator ordering | | | |
| Sampling, integration, preview, computation cost | | | |
| Initialization, resets, fallback | | | |

## Worked scope example

**Example only.** A QUADM geometric controller copy uses four active slots in the eight-slot reply, the same `quadm / mrac_geometric` peer key and a 1 ms negotiated step. The lab selector and binary distinguish it from the stock build. Compare the eight outputs on identical states before enabling any mass change. Capture post-wrapper replies and assert that motor loss is disabled. An onboard build, a 10 ms timer test and a new mission key would each require independent evidence.

Replace this example with your own platform, controller, wrapper, actuator map, clocks and exclusions.

## File and interface changes

For a transfer from native simulation, also identify the donor repository/commit/class, extraction manifest and hashes, native baseline and comparison diff, target base revision and patch, complete effective gains, and any inherited or deferred correction. Link the donor's implementation map and the target's adapter map. Explain separately which changes adapt the application, the aircraft, the law, the numerics or the tuning.

List exact headers, sources, gains, selectors, CMake entries, log schema, and message changes. Identify affected existing users. Distinguish proposed paths from existing files.

## Validation plan

Claim, independent check, baseline, matched conditions, tolerances/criteria and rationale, inputs/records to preserve, intended modes, and explicit untested stages:

## Dependencies and documentation

External peer revisions/interface changes; relevant wiki pages and bibliography; expected raw-data/report artifacts; compatibility and remaining limitations:

---

[← Previous · Contributing](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Contributing) · [Next · Review checklist →](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Contribution-Review-Checklist)
