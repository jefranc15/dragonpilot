# DNGA V6.3 feedback-gated release candidate

V6.3 is based on commit c31fbb37d55262b71b47b09d2fd2f57d91f99595.
It retains R4 braking entry, magnitude, authorization, stop-and-go and urgent
paths. It changes only the moving brake-release and propulsion-handoff path.

## Evidence used

- Seven of eight completed R4 releases had a positive 0x275 request-like field
  immediately before release. Stock had zero of 18 in a separate capture.
- The three largest R4 events gained approximately 3.1 to 4.1 km/h before
  READY. Positive acceleration began during the moving pump-release phase.
- In four Cancel events, 0x275 became nonpositive in 60 to 100 ms. 0x2C9
  remained positive until 420 to 450 ms. 0x125 and 0x12A had distinct timing.
- C4 showed that the final interlock replaced every simulated gradual recovery
  sample with current speed under the recorded pending state.

These associations do not identify physical wheel torque or ECU ownership.

On the frozen C7 observations, the four-field veto remained active through
at least 1.50 s after seven of eight R4 releases, including all three releases
with speed gains above 3 km/h. One non-surge release had a clear window at
0.80 s. This is a gate replay only because V6.3 changes the transmitted release
sequence and the resulting ECU fields may differ.

## V6.3 changes

1. A moving brake release keeps the existing 0x271 READY/1224/-0.4 pump tail.
2. Both 0x273 mode bits are neutral during that moving release.
3. The absolute 0x273 target recovers upward by no more than 0.35 km/h per
   50 ms update. The final interlock preserves this target instead of replacing
   it with current speed.
4. Recovery continues after the pump tail when needed.
5. Propulsion remains blocked until brake feedback is clear, measured
   acceleration is settled, positive planner/PID agreement exists, and all four
   torque-related raw fields are fresh and nonpositive for three updates.
6. Driver gas override and disengagement retain their existing priority.
7. The raw torque-related fields are veto-only. They never create braking,
   change brake magnitude or request propulsion.

## Limits

This is a possible mitigation, not a validated physical fix. A raw field at
zero does not prove zero wheel torque. The branch requires closed-course review
with independent stopping supervision and immediate Cancel access. First
testing should verify no loss of lead-following deceleration, no target jump at
release, and a neutral fallback if the four fields do not settle.

## Offline checks

```sh
python3 selfdrive/car/dnga/tests/test_v60_integrated_r2.py -q
(
  cd selfdrive/car/dnga/tests
  python3 test_v62_ecu_feedback_export.py -q
  python3 test_v63_feedback_guard.py -q
)
python3 -m py_compile \
  selfdrive/car/dnga/longitudinal.py \
  selfdrive/car/dnga/longitudinal_kinematic_guard.py \
  selfdrive/car/dnga/dnga_hybrid_feedback.py \
  selfdrive/car/dnga/carcontroller.py \
  selfdrive/car/dnga/carstate.py \
  selfdrive/car/dnga/interface.py
```
