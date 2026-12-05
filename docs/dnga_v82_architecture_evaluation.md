# DNGA V8.2 — offline architecture observability experiment

Base V8.1 2632866. V8.2 separates requested intent, physical evidence and actuation authority as design requirements. This revision evaluates the information available to a hypothetical observer; it does not implement a vehicle controller, modify the V8.0 research policy, or provide actuator commands. Retain the V7.2-R3 runtime and factory longitudinal ownership unchanged.

## Experiment and reproducibility

Standalone tests/v82_observability.py (blob fb1326cedeeb6a435d26a6ed7d33b9bef75f06fb) was executed locally; GitHub blob matches. Nine new unit tests passed. Input v80_r23_scenarios.json SHA256 dd653eda287555b56628b63ce220823e5b8b1b408a2c721764ec7d9fadc05ebc. Output v82_observability_results.json SHA256 f54c38f126296efbed674cf65f47add8fd33fb508d19984aa9d0b6012426f704.

For each of three observation architectures, execute the inherited R4 grid of 490 synthetic cases, eight dimensionless observations per case. Group full observed prefixes by exact observation history, and compare their independently specified oracle state. An ambiguous prefix is one associated with both physical states in the fixture. No physical duration, probability or vehicle calibration is implied. Single-proxy cases are duplicated across variations of the second, unobserved proxy to retain the same scenario weighting. The ideal reference includes the oracle itself by construction and is only an illustrative upper bound.

| Architecture | Prefix samples | Distinct histories | Ambiguous histories | All-clear samples | False-clear samples | Ambiguous all-clear histories | Ambiguous all-clear samples |
|---|---:|---:|---:|---:|---:|---:|---:|
| Single proxy | 3920 | 79 | 27 | 2324 | 322 | 18 | 714 |
| Dual proxy | 3920 | 507 | 103 | 1848 | 114 | 52 | 322 |
| Dual plus ideal reference fixture | 3920 | 1609 | 0 | 1734 | 0 | 0 | 0 |

Adding a second proxy reduces false-clear samples by 64.6% in the defined grid, but exact observed prefixes with opposite oracle truth remain. Even consecutive agreement cannot establish physical release in those cases. This is a property of the synthetic assumptions; it is not proof that the hypothesized faults occur on this vehicle, nor that any particular timer is unsafe or sufficient.

The saved R3 experiment contains 70 scenarios, 258 propulsion-intent label samples, 58 such labels with ambiguous observed histories, and 16 premature labels. This census checks saved outputs, not a rerun of the legacy controller.

## Architecture decision and validation boundary

Keep planner intent distinct from evidence quality and from actuation authority. In the absence of calibrated independent evidence, the existing raw proxies do not support a verified physical release claim. Do not use oracle-derived labels or probabilities as a deployable release policy. Preserve factory emergency behavior, driver authority, warnings, disengagement, and independent safety enforcement. The previous route inventory showed additional cruise and lead coverage but insufficient representative curve and stop/go evidence; its newly derived episode counts remain provisional. The observational models in V8.1-R2 were rejected for physical calibration. No additional generic scan of the same recordings will resolve these missing physical observations.

Next engineering milestone is establishing a qualified signal/plant specification and an independently validated safety boundary, followed by representative offline or isolated bench evaluation. Before live integration, validate physical feedback, fault response, braking performance, comfort, override and hold/resume with domain-qualified review. HIL can be deferred while working offline but remains outstanding. The existing model 28 has not been established as independently enforcing steering safety. No runtime, firmware, physical HIL or road authorization changes.
