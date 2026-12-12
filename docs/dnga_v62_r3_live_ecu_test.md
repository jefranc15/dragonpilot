# DNGA V6.2-R3 live ECU-feedback candidate

Historical/superseded on the `V6.2-R4-live-ecu-test` branch. R3's planner-gap
actuation was rejected by the expanded replay; see
`docs/dnga_v62_r4_evidence_candidate.md` for the revised controller.

Status: active source candidate for a controlled ECU-feedback test. It is not a validated road release, and it does not prove that Toyota accepts the commands or that a raw torque field represents calibrated motor/engine torque.

## Runtime integration

- `interface.py` enables openpilot longitudinal control again.
- `carcontroller.py` constructs the inherited single `LongitudinalController`; the deliberate offline-only exception is removed.
- `longitudinal_v50_legacy.py` retains the native 17-point `longitudinalPlan.speeds` trajectory.
- `longitudinal.py` interpolates that trajectory at 0.45 s, inside the configured 0.40–0.50 s HEV actuator-delay window.
- Only normal moving R2 BRAKING at or above 5.6 m/s uses the new reference. The planner reference is capped at current ego speed and by the prior V6.0 magnitude-derived gap, then passed through the existing 0.18/0.35 km/h per-update gap slew. It can soften normal 0x273 deceleration but cannot request positive propulsion on a BRAKING frame or exceed the prior gap envelope.
- The last normal-braking absolute 0x273 target is held during the 80-frame READY/pump release. A normal vehicle-speed rise therefore cannot pull the release target upward. If ego falls below the held target, the command is capped at ego; an abnormal speed jump is additionally bounded by the deployed V6.0 maximum 10.7 km/h gap.
- Invalid, non-finite, negative, non-17-point, future-dated, or more-than-100-ms-old plans use the exact V6.0 reference path. The 100 ms limit matches the backward alignment window in the supplied real-unit replay and is stricter than the inherited planner freshness used elsewhere.
- Urgent/emergency references, hydraulic entry/magnitude/ramp, curve authorization, low-speed SNG/CREEPING/HOLD, driver override, brake-to-propulsion handoff, final 0x275/0x08C veto, steering, CAN encoders and Panda safety are not retuned.
- READY planner references are recorded for analysis but do not replace the inherited propulsion command in this candidate. This keeps the first physical test scoped to normal brake/release coordination.

## Pre-run replay boundary

The 0.45 s reference envelope was checked against the 5,638 matched command/plan samples supplied with the real-unit offline review. Among 1,752 recorded BRAKING samples, the bounded planner gap was effectively neutral (at most 0.01 km/h) in 84.1%, with a 0.51 km/h 95th percentile and 2.00 km/h maximum; the recorded V6.0 command gap had a 2.96 km/h median. The bounded candidate never exceeded the same-sample recorded gap in this comparison.

This is intentionally a substantial softening of normal 0x273 while leaving 0x271 hydraulic authority unchanged. The figures compare the reference envelope before the controller's existing stateful slew and do not model ECU response. They are a reason to collect the connected feedback below, not validation of the change.

## Runtime evidence

`carcontroller.py` emits `V62_R3_ECU_FEEDBACK` as compact JSON at 5 Hz and at command-phase/mode transitions. The record contains:

- command before and after the final interlock;
- exact transmitted 0x271 and 0x273 payload hex;
- R2 and V6.2 phase/reason, 0.45 s planner reference, command/release reference and planner/legacy/applied gaps;
- normalized hydraulic request and downstream actuator acceleration request;
- ego speed/acceleration, cruise setpoint, driver pedal state and fresh raw pedal/RPM;
- checksum-validated camera request observations;
- decoded 0x275, 0x08C, 0x2C9, 0x12A and 0x125 observations with individual ages and plausibility metadata.

The rlog remains authoritative for full-rate raw CAN and `sendcan`. The summary log is for alignment and must not replace the rlog.

Export summaries after collecting the route:

```sh
cd /data/openpilot
python3 selfdrive/car/dnga/tests/export_v62_ecu_feedback.py \
  /data/media/0/realdata/<route-id>--* \
  --out /data/v62_r3_ecu_feedback.jsonl
```

The shell glob should select every segment directory from only the new test route. Keep and review both those `rlog.bz2` files and the exported JSONL. A useful comparison needs normal entry, sustained normal braking, release, a driver cancel/override, and at least one no-brake cruise interval. Do not deliberately create an urgent closing event to test software.

## Source checks

```sh
python3 -m py_compile \
  selfdrive/car/dnga/longitudinal_v50_legacy.py \
  selfdrive/car/dnga/longitudinal.py \
  selfdrive/car/dnga/carcontroller.py \
  selfdrive/car/dnga/interface.py \
  selfdrive/car/dnga/carstate.py
python3 selfdrive/car/dnga/tests/test_v60_integrated_r2.py -v
python3 selfdrive/car/dnga/tests/test_v62_ecu_feedback_export.py -v
```

These checks validate source behavior only. A first connected run should be limited to a controlled test environment with an immediate manual override and independent observation. Stop on delayed braking, unexpected acceleration, sustained high RPM, stale feedback, command/feedback disagreement, or any loss of normal cancel/brake behavior.
