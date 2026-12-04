# V8.0 — V6 revving archive and stock trace comparison

## Scope

V8.0 native trace replay on user's OnePlus was reported successful, with active checkout V7.2-R3 bfbe2bc. Terminal totals (not full V8 JSON): 22795 planner samples, 22784 valid matched, 11 missing camera, 3 missing carState (categories can overlap), 1 unknown ACC signature, zero invalid acceleration, 19824 clear / 2961 active / 10 unknown raw brake feedback proxy, 323 lead disagreements, 4276 lead proxy samples, 5 turn source samples, 274 positive planned acceleration with active brake proxy, 2652 negative planned acceleration without lead proxy, 69 engagement disagreements. Labels: WAIT_NEW_ENGAGEMENT 18221, INHIBIT_INVALID_OR_OVERRIDE 3967, INACTIVE 581, REVIEW_UNSUPPORTED_DECELERATION 26. No other policy labels occurred. The segment-local engagement latch, invalid data and pedal override reset behavior restrict classification coverage. Do not loosen engagement protections for coverage. A separate stateless diagnostic census or explicitly separated offline counterfactual analysis is preferable. Positive planner demand is not transmitted longitudinal intent in stock-long mode.

## Historical comparison

The uploaded v6.0 revving(1).zip contains seven rlog segments from 2026-11-17--11-10-28, segments 27–33. A limited bounds-checked schema-offset decoder previously cross-checked on V7 extracted selected V6 records. V6 release edges refer to recorded host sendcan brake-state exits, not ECU acknowledgment; V7 edges refer to original factory camera brake-state exits. Both use the same segment-local 2-second post-release window and exclude observed pedals and discontinuous windows. V6 native verification is still pending. This is a descriptive comparison of different routes, not a controlled experiment.

| Metric | Historical V6 | Native V7 stock |
|---|---:|---:|
| Segments | 7 | 19 |
| carState samples | 41486 | 113018 |
| Release edges | 18 | 50 |
| Complete windows | 18 | 49 |
| Complete continuous no-pedal windows | 13 | 44 |
| Median peak acceleration m/s² | 0.177170 | 0.169693 |
| 90th percentile (linear interpolation) m/s² | 1.008423 | 0.530153 |
| Maximum peak acceleration m/s² | 1.897327 | 0.905231 |
| Maximum engine RPM | 3835 | 3318 |

The largest V6 observed release-associated surge occurred in segment 27 at about 42.18 seconds after the first selected record (monotonic timestamp 1728972380484 ns). In the preceding second the car was slowing at approximately 59 km/h while RPM was about 2816–2909. In the two following seconds the speed rose from approximately 59.15 to 70.20 km/h, maximum acceleration 1.897327 m/s² and maximum RPM 3835. No pedal input was recorded in this window. The camera brake state remained neutral while recorded host brake state exited braking; raw friction feedback declined after release. Raw hybrid brake-request proxy was zero in the sampled period. This is evidence of observed temporal association, not proof of the root cause, nor physical ECU acceptance of a host message. Two other complete no-pedal windows in segments 29 and 33 exceeded the maximum stock observation. Maximum observed values are not safety or tuning limits.

## Next research gates

Native cross-check of the V6 archive using its matching cereal schema; trace replay coverage analysis without changing runtime engagement conditions; compare lead behavior, grade, speed, feedback and braking contexts before drawing causal conclusions. Curve and stop/go coverage remain limited. No new actuator output, firmware change, HIL execution, or road authorization.
