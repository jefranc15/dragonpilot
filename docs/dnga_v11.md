# DNGA v11.0 · Yaris Cross HEV offline control evaluation

Base revision [v6.6](https://github.com/jefranc15/dragonpilot/tree/4b35b5938628e8181d31673711bd1e0550ee0aeb). This revision is for software tests and replay only. It does not resolve the reported surge or establish acceptable stopping performance.

**Output is disabled.** DNGA selects dashcamOnly and noOutput. The car controller and interface return empty CAN lists, including for steering. The controller retains candidate packets in memory when exercised directly. In a standard boot, read-only controls skip apply, so this branch will not run live shadow control. Keep it separate from the running installation. No Panda firmware, model binary, MPC solver or steering tuning changes are included. The previous permissive Panda hook is still in the repository. The installed firmware and independent torque, brake and override limits have not been validated.

## Decision flow

1. The existing model, radar, planner and LongControl produce a plan and signed acceleration. The controls integration passes the same controls tick to [dnga_motion.py](../selfdrive/controls/lib/dnga_motion.py). The adapter no longer opens planner and radar subscriptions. Check service validity, source, both model times, monotonic timestamps, vector shape, finite values and lead geometry. Select leadTwo for lead1. Do not silently substitute leadOne if the selected second lead is missing.
2. For ordinary moving entry the plan must justify slowing and LongControl must request deceleration. The smaller magnitude bounds ordinary entry. A mild disagreement can select coast. A lead's presence alone never establishes urgency. Strong planned demand, rapid closing, critical or emergency conditions and fast preview retain separate paths. Existing braking may continue on planned deceleration after the signed request turns positive. The local stop guard and SET recovery protection remain.
3. [longitudinal.py](../selfdrive/car/dnga/longitudinal.py) requires two distinct plan updates for ordinary entry. Protective requests bypass this wait. The prior moving preview voting, source bridge, extra PID blend and READY preparation are inactive on the new path. Brake authority remains independent of the urgent label. The 0.60 maximum is a normalized index subject to the existing speed, curve and stop-guard limits. It does not specify deceleration in physical units.
4. The HEV adapter coordinates 0x271 braking with the 0x273 speed target. It uses the last encoded candidate through re-entry and across continuous braking near 20.16 km/h. The upward step is limited to 0.35 km/h per ACC update subject to the 10.7 km/h maximum target gap. The low-speed HOLD and creep state machine remains. Small negative speed estimates at verified standstill are tolerated. Repeated cached observations cannot establish lead motion for HOLD release.
5. Retain the brake ramp-down, ten quiet updates, 0.8 s release pump phase, neutral recovery and the physical feedback gates. The SET correction requires distinct plan confirmations and retains hysteresis. Positive propulsion stays blocked by unresolved hybrid feedback. The raw torque fields are conservative vetoes with unverified physical meaning. Distance bars no longer select a second moving propulsion cap.
6. Reject inactive, disabled, stale, invalid, cancelled and driver-override requests. Primary speed, brake and gas frames have length, checksum and age checks. Steering candidate history follows scheduled frames. The shared ECO minimum-acceleration table now has seven values for seven breakpoints. This comma correction affects all users of that profile on this branch.

Diagnostics include plan and model timestamps, lead selection, LongControl terms if supplied, near-term planned acceleration, candidate request, protective reason, encoded target, phase and feedback. An encoded candidate is never evidence of a command received by the ECU.

## Recorded-input comparison

The offline comparison used 34,522 recorded updates from earlier v6.3 and v6.5 recordings. There were 14,339 eligible moving updates with active cruise, no driver override or cancellation, and speed of at least 20.16 km/h. Peak eligible speed was 68.87 km/h. Both columns represent software calculations. Vehicle speed, driver, planner, radar and HEV feedback stayed fixed. Timing was reconstructed from recorded messages. The v11 candidate used the plan associated with LongControl and emulated target quantization. This does not recompute the ECO plan, exercise native transport or model the ECU response.

| Measure | v6.6 | v11.0 |
| --- | ---: | ---: |
| Moving brake starts (transition into 0x21) | 60 | 42 |
| Starts during positive LongControl request | 33 | 14 |
| Starts attributable to SET correction | 7 | 7 |
| Moving braking samples | 5,770 | 4,340 |
| HOLD samples | 270 | 272 |
| Creep samples | 109 | 109 |
| Brake starts in the most recent recording | 17 | 16 |
| Positive-request starts in that recording | 5 | 5 |
| Target rise at the observed low-speed crossing | 3.75 km/h | 0.35 km/h |

**Unresolved timing differences.** For each v6.6 moving start, compare the first v11 braking sample within the same uninterrupted v6.6 braking interval. Twenty intervals had no overlap. Thirteen others started later, by as much as 3.2 s. In the 20 absent intervals the minimum signed LongControl request across all samples was about −0.011 m/s², even though near-term plans sometimes called for slowing. A reduction in starts could mean suppressed nuisance braking or missed deceleration. All 171 baseline emergency samples and all braking stop-guard samples retained a brake state. This comparison says nothing about whether the requested braking was strong or early enough.

No simultaneous moving braking and acceleration flag appeared. The most recent recording still had a positive hybrid veto on 285 of 298 moving HANDOFF samples. No evidence here establishes the cause of engine revving or any effect of darkness. A changed target cannot establish lower overshoot without vehicle response.

## Checks

Run each test module in its own Python process from the checkout root. The tests install dependency stubs. The v11 suite exercises the new policy, input validity, urgent interruption, release, target continuity, HOLD and no-output behavior. The earlier v6 tests use a historical decision fixture in tests/v66_policy.py for older assertions with shared conversion code. They are regression references.

```sh
python3 -B selfdrive/car/dnga/tests/test_v11_runtime.py -q
python3 -B selfdrive/car/dnga/tests/test_v66_runtime.py -q
python3 -B selfdrive/car/dnga/tests/test_v60_integrated_r2.py -q
```

Across all 10 test modules, 155 tests passed and one native CAN packer test was skipped in the development environment. The private recordings are excluded.

Before considering actuation, resolve the missed or delayed intervals against gap and stopping-distance requirements, evaluate curves, downhill recovery, rapid lead changes, cut-outs and faults in closed loop, and verify native encoding, driver override, independent Panda protections and ECU behavior on a bench.
