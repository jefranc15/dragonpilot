# DNGA V7.4/V7.5 offline validation

These branches are research-only descendants of V7.2-R3. No runtime code, CAN encoder, safety firmware, or model binary is changed.

## V7.4
Run `python3 selfdrive/car/dnga/tests/v74_shadow_audit.py /path/to/stock.zip`.
The December 4 stock archive contains 19 rlog segments. A preliminary text-record extraction counted 1255 shadow observations, 118 positive factory brake observations, 23 weaker hypothetical values, 16 reductions greater than 20%, zero changed curve targets and zero turn-source observations. Maximum relative weakening was approximately 91.7%. The observations are sampled diagnostics, not independent brake events. Do not interpret them as validated commands.

## V7.5
Run `python3 selfdrive/car/dnga/tests/test_v75_stock_replay.py`.
Run the native replay tool with the matching cereal schema and a local copy of the archive: `python3 selfdrive/car/dnga/tests/v75_stock_replay.py /path/to/stock.zip`.
The auditor counts valid/invalid relevant CAN frames, factory mode-bit overlap, host longitudinal/HUD sendcan records, raw feedback coverage, planner-source coverage and continuous post-brake windows. It never transmits CAN. It deliberately does not bridge gaps or infer physical torque from raw hybrid feedback. No native replay or HIL result is implied by this document.

## Remaining validation gates
- Native replay with the matching recorded schema; compare output with the preliminary text audit. Resolve missing/invalid observations and distinguish camera intent from ECU acknowledgment.
- Separate calibration and holdout routes; quantify lead disagreement and stopping/starting episodes. The existing archive has no active vision-turn observations.
- Disconnected simulator/HIL validation of missing/stale messages, overrides, independently enforced steering and longitudinal safety, brake release, low-speed stops, resume, and communication faults.
- Independent verification of brake and hybrid feedback semantics, actuator ownership and safe failover. Model 28 does not enforce independent steering torque or driver override limits.
- No live longitudinal change or road authorization is provided by these audit branches.
