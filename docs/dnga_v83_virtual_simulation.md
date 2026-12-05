# V8.3 — isolated closed-loop virtual tracking simulation

Base V8.2 00a266c. Added tests/v83_virtual_tracking.py, blob 6ebe531da0803b6b23a672b5d6a8a03d2dcff85b, verified identical to executed local source. Eight new unit tests passed. Results JSON SHA256 47931a23c15516a7e8aca2df37b963b01aa1b144068f11f77116a655bea8d54d.

## Scope

Actual closed-loop numerical experiment in a dimensionless toy plant, not a DNGA vehicle model. Five artificial speed-reference profiles: cruise, slowdown/recovery, abrupt zero-speed reference, zero-speed/restart and repeated slowdown. Three tracking variants: direct, filtered, and filtered with ideal hidden-brake-state reference. Three arbitrary braking response lags, two imposed release-interaction levels and with/without a temporary speed measurement bias. 180 cases, 160 steps per case, 28,800 observations. The simulation feeds resulting speed back into the toy tracking calculation. The artificial interaction term is deliberately imposed and does not establish the mechanism of the V6 revving event. No physical units or calibration; no CAN encoding, runtime controller imports or deployment path.

| Metric (dimensionless, mean across 60 cases per variant) | Direct | Filtered | Ideal reference fixture |
|---|---:|---:|---:|
| Mean absolute speed tracking error | 0.088577 | 0.101770 | 0.108423 |
| RMS jerk | 0.347408 | 0.224521 | 0.235787 |
| Peak positive acceleration | 0.354444 | 0.339573 | 0.351143 |
| Peak imposed release disturbance | 0.001652 | 0.001023 | 0.000648 |
| Overlap samples per case | 1.466667 | 2.400000 | 0.066667 |
| Mean speed during zero-reference interval (zero-reference cases only) | 0.125964 | 0.138059 | 0.138059 |

Filtering trades improved smoothness for worse tracking and increased overlap. The ideal-reference fixture reduces overlap under the assumed plant, but worsens average tracking, and assumes direct access to hidden braking state. Neither variant is established as suitable for vehicle control. In the repeated-slowdown profile, mean peak acceleration was higher in the two filtered variants than in direct tracking (0.420487 and 0.459022 versus 0.412567). No numerical parameter or metric is a physical acceptance limit. Overlap counted using arbitrary fixture cutoffs; does not measure real braking and propulsion conflict. Stop profiles are reference changes only; no lead distance, collision avoidance, road grade, curve geometry, actual hold/resume, driver override or independently validated emergency response modeled. Nonnegative speed clipping is a toy assumption; stopping at zero reference does not establish stopping distance or collision avoidance.

## Next

Improve representative plant and scenario definitions through qualified physical signal/response validation. Separate comfort, emergency performance, stop/hold/resume, driver authority and fault handling in the validation plan. No calibrated plant, safe functional DNGA longitudinal controller, independent safety verification or physical HIL has been completed. Existing V7.2-R3 runtime and Panda are not changed; no road authorization. 
