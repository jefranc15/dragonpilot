# V10 R5 — archived real-recording reanalysis, 2026-12-15

Status: completed descriptive recorded-data reanalysis, not closed-loop controller replay. No actuation or runtime changes.

Inputs recovered from user's Library: V6.2-R5-offline.zip (R5/inputs.jsonl), R4_offline_investigation.zip (frames.csv, urgency.csv, pairs.csv), V6.2-R5C7-offline.zip (selected CAN frames, release anchors and audit). These are previously extracted/aligned recordings, not independently decoded full rlogs. The separate updated stock comparison archive could not be materialized. R5C8 excluded.

Executed archived R5C7 audit.py and unittest: 8 tests passed. Executed R4 verify.py: passed checksum/pair/urgency checks. Recomputed statistics with pandas from recovered files.

## Full recorded braking sample set
Source | n | median gap km/h | raw actual torque >0 | raw actual torque >0 & friction >0 | hybrid brake proxy <0
stock | 651 | 3.236 | 8 | 5 | 651
R4 | 1637 | 2.977 | 1196 | 1165 | 325

## Speed-restricted descriptive comparison
Filter frames.csv: state == 33, speed between 26 and 52 inclusive, lead == 1, mode == 1. No matching of histories, grade, battery state, vehicle trajectory or independent episodes.
Source | n | median gap km/h | raw actual torque >0 | raw actual torque >0 & friction >0 | hybrid brake proxy <0
stock | 499 | 3.222 | 6 | 5 | 499
R4 | 457 | 2.975 | 156 | 150 | 242

## Release
Recomputed windows.csv via archived audit.py. Front wheel speed delta in km/h from release to 0.8 s:
stock n=18, median -1.321, min -1.625, max -0.948, >1 km/h 0.
R4 n=8, median +0.8125, min -2.235, max +4.064, >1 km/h 4.
Three large R4 gains +4.064, +3.116, +3.929 km/h, UI +3.70, +2.92, +3.89. Not independent sensors. No claim of calibrated physical torque.

## Planner observations
R5/inputs.jsonl contains 9383 rows: BRAKE 1637, OFF 4343, READY 3275, RELEASE 128. Excluding override and cancel: BRAKE 1634, OFF 1232, READY 3210, RELEASE 128. 1493 of 1501 lead-present braking samples after exclusion carry urgent_v60_reference; this is a reference-reason label, not validated physical emergency evidence. Historical urgency reconstruction verified 11/11 lead entries and 45/1637 frames meeting alternative hard/emergency/critical diagnostic predicate; not a replacement authorization rule.

## Interpretation and limitations
Similar median target gaps coexist with different feedback. Neither the median gap nor raw torque sign establishes a cause. Samples are temporally correlated, feedback values uncalibrated, source drives unmatched. Cannot establish accepted receiver-side commands or independent physical braking/torque. No active V10 controller exists, hence no V10 command replay, improved driving result, or road-readiness conclusion. Preserve existing independent safety; use factory ACC/manual driving while surge remains unexplained. Next gate is independent isolated HIL with synchronized accepted commands, calibrated torque/brake pressure and verified firmware/harness identity.

Prior V10 README's claim of locally executed 12 synthetic tests was not independently substantiated by the available execution record; the 8 archive tests and R4 verifier above were actually executed in this session. The 12 V10 observer tests are distinct and should not be conflated.
