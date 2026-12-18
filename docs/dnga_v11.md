# DNGA v11.0 · Yaris Cross HEV offline control evaluation

Base revision [v6.6](https://github.com/jefranc15/dragonpilot/tree/4b35b5938628e8181d31673711bd1e0550ee0aeb). This revision is for software tests and replay only. It does not resolve the reported surge or establish acceptable stopping performance.

**Output is disabled.** DNGA selects dashcamOnly and noOutput. The car controller and interface return empty CAN lists, including for steering. The controller retains candidate packets in memory when exercised directly. In a standard boot, read-only controls skip apply, so this branch will not run live shadow control. Keep it separate from the running installation. No Panda firmware, model binary, MPC solver or steering tuning changes are included. The previous permissive Panda hook is still in the repository. The installed firmware and independent torque, brake and override limits have not been validated.

## R2 · Brake timing validation

R2 keeps the no-output gates and the R1 hybrid restart policy. It changes how the signed LongControl request is interpreted for moving brake entry. It leaves the model, planner, LongControl, brake caps, rate limits, release timers and Panda firmware unchanged.

### Earlier evidence from LongControl

The speed tracking term can be positive even after LongControl's delay-compensated acceleration (feedforward) has turned negative. R1 could keep requesting drive until the first points of the plan turned negative. R2 uses the same tick's feedforward with the current OP plan. A matched closing lead, negative planned acceleration across about 0.48 to 1.41 seconds, falling planned speeds and a 2.5-second speed below ego are required. The preview cannot act on a single negative acceleration point. If a lead is the limiting source and tracking is still positive, the new brake path also requires that measured deceleration is weaker than the feedforward request. Otherwise a corroborated falling trajectory can withhold drive.

When LongControl already requests braking, the extra evidence can bridge a brief loss of the time-to-collision condition around 20 seconds. When a preview contributes, confirmation uses the same selected lead and plan source. Plan and radar timestamps and their underlying model timestamps must advance relative to the previous accepted observation. This accommodates asynchronous arrivals without counting the same observation twice. Protective requests retain priority.

Preview alone is limited to the existing 0.08 first step. Ordinary demand, ongoing brake continuation, urgent conditions, the stop guard and SET correction retain their separate limits. Earlier entry changes the state of the existing ramp. Of the overlapping moving brake samples, 138 had a higher brake index, by at most 0.02. Peak index stayed at 0.60.

### Recorded inputs

Both revisions were evaluated on the same 34,522 updates, with 14,339 eligible moving samples. At all 66 moving updates using the new approach reasons, the recorded PID components reproduced the signed request within 0.0001 m/s² and the recorded controls message was within 1 ms of the paired CAN update. The plan timestamp was matched to the controls message. Replay uses fixed vehicle and lead observations and emulated target quantization.

| Measure | [R1](https://github.com/jefranc15/dragonpilot/commit/fec1f5703cbbb7578ac7111c59d5e68fdc5f8d78) | R2 |
| --- | ---: | ---: |
| Moving starts | 51 | 51 |
| Starts within one second of the preceding release | 5 | 5 |
| Starts within two seconds | 15 | 15 |
| v6.6 intervals without an overlapping brake | 11 | 10 |
| v6.6 intervals with a later first brake | 21 | 19 |
| Later by more than 0.5 seconds | 6 | 6 |
| Longest difference | 1.659 s | 1.659 s |
| v6.6 braking time absent from candidate | 38.92 s | 37.36 s |
| Candidate braking outside v6.6 intervals | 4.96 s | 5.42 s |
| v6.6 emergency samples retaining braking | 171 | 171 |

Pairing the chronological starts within each recording, eight R2 starts moved earlier by 49 to 400 ms (median 277 ms). Each remained continuously braking into its paired R1 start. No R1 moving brake sample was lost. All eight changes occurred in the earlier recordings. The most recent recording retained the same moving brake starts. The acceleration flags, HOLD and creep samples stayed unchanged. There were no simultaneous moving brake and acceleration flags.

**Remaining limits.** The longest difference is in the most recent recording. At its onset the measured acceleration was about −0.22 m/s² and OP's 2.5-second speed was 0.34 m/s above ego. The stop guard subsequently triggered. All ten unmatched intervals had positive signed LongControl requests throughout. In eight, the last planned speed stayed at or above ego throughout. Forcing a brake solely to reproduce the old start times would discard this evidence. These are differences from v6.6, not measured delays relative to a physical hazard.

### Reproducible timing tests

Run from the checkout root with Python 3 and NumPy. The test uses the repository's LongControl, PI controller, model time grid and Yaris Cross tuning, with substitute messaging and CAN dependencies.

```sh
python3 -B selfdrive/car/dnga/tests/test_v11_brake_timing.py -q
python3 -B selfdrive/car/dnga/tests/test_v11_runtime.py -q
```

The timing suite includes 72 controlled trajectory cases, asynchronous and repeated messages, a selected lead change, cancellation of transient evidence, ordinary release cooldown and 120 emergency cases across speeds, lead selections, prior phases and all five ACC scheduling offsets. With a valid emergency braking plan, all 120 cases produced a brake candidate at the first scheduled ACC update, 0 to 40 ms after the synthetic input. This measures software scheduling only. It excludes perception, planning, transport, ECU and hydraulic latency.

A separate test with critical closing geometry and a completely flat plan observed no positive acceleration and no hydraulic request until a negative plan arrived. This is an unresolved dependence on timely planner input. The tests cannot establish adequate stopping distance or comfort. Across eleven modules, 177 tests passed and one native CAN packer test was skipped.

## R1 · Brake timing and hybrid restart

The initial v11.0 comparison below describes [8182a46](https://github.com/jefranc15/dragonpilot/commit/8182a46dd36f9735bf2e380d3bd5047b842856b9). R1 is also a **no-output experiment**. These results do not establish hardware safety or eliminate the reported surge.

### Brake timing

A positive speed-error term can exceed negative feedforward while the plan is already slowing. The controls resolver now checks for a matched closing lead, a negative near-term plan, falling speeds at the start, about 0.48 s and 1.41 s, meaningful average deceleration and either closing-time evidence or a projected drop below ego speed. A separate measured-deceleration limit applies. This path uses ordinary entry with a 0.20 request ceiling, subject to subsequent conversion and protective overrides. It requires distinct observations and restarts confirmation on a change of lead selection or source. It does not classify the lead as urgent. The existing protective paths can still interrupt immediately. The 0.60 brake index ceiling remains.

Each of the 60 v6.6 moving brake intervals was checked for any simultaneous R1 braking and time to the first such sample. This is a timing comparison with an earlier controller, not a ground-truth measure of necessary braking.

| Recorded-input measure | Initial v11.0 | R1 |
| --- | ---: | ---: |
| v6.6 intervals with no overlap | 20 | 11 |
| Intervals starting later, excluding absences | 13 | 21 |
| Maximum delay among overlapping intervals | 3.200 s | 1.659 s |
| Time braking in v6.6 but absent from candidate | 77.09 s | 38.92 s |
| Moving starts | 42 | 51 |
| Starts against positive LongControl | 14 | 25 |
| Starts within one second of leaving moving braking | 5 | 5 |
| Starts within two seconds | 12 | 15 |
| SET correction starts | 7 | 7 |
| v6.6 emergency samples retaining braking | 171 | 171 |

All 40 previously overlapping intervals retained braking at least as early as before. Nine of the 20 absent intervals now start partway through the interval, and one previously late interval now overlaps at the beginning. The original 3.200 s delay fell to 0.049 s. The longest remaining case occurs on the most recent recording. At its onset, the car was already slowing at about 0.22 m/s² and the last planned speed was about 0.34 m/s above ego speed. Historical commands affected this trajectory. The timing comparison cannot establish what would have happened without them. All previous moving brake samples, HOLD and creep samples were retained. There were no simultaneous moving brake and acceleration flags.

### Hybrid handoff

Previously a single positive value on any of four uncalibrated raw channels could delay handoff indefinitely. Counting every positive reading as a blocked acceleration was misleading. In the most recent recording, 285 of 298 initial HANDOFF updates had positive feedback, but only 44 also had clear brake feedback, positive drive demand and settled acceleration.

R1 reports the reason for waiting. The ordinary restart path retains the all-clear rule and checks independent updates. A second **restricted replay candidate** tests a hypothesis about stable positive readings after completed neutral target recovery. It requires six independent sets of observations, all four channels positive and within the legacy telemetry range, bounded disagreement and drift, zero brake-specific readings, settled motion, speed headroom and a supported positive OP request. A fresh cached plan cannot advance the offset. Corrupt hybrid frames invalidate the associated observation immediately.

The restricted candidate caps the speed offset at 0.08 m/s and the rise at 0.004 m/s per command. It cannot retry after losing eligibility in the same release cycle. It yields to braking and driver override. The limits, coherence checks and raw signal interpretation are experimental. Freshness, low drift and agreement cannot prove that propulsion is safe. No timeout authorizes acceleration.

| Comparison on identical recorded inputs | Initial v11.0 | R1 using only all-clear restart | R1 with restricted candidate |
| --- | ---: | ---: | ---: |
| Moving HANDOFF samples | 1,781 | 2,084 | 2,060 |
| Positive raw readings in HANDOFF | 1,606 | 1,878 | 1,854 |
| Positive readings with positive demand, brake feedback clear and settled acceleration | 403 | 503 | 479 |
| Moving acceleration flags | 2,913 | 2,909 | 2,933 |

Changing brake entry creates additional handoffs. Isolating the restart change accounts for only 24 extra acceleration flags in two runs of 3 and 21 updates. The shorter run stopped when a closing lead appeared. The restricted path did not change braking in this comparison. It does not resolve most positive-feedback waits. The most recent recording has 305 R1 HANDOFF samples, classified as 131 unexplained acceleration, 70 insufficient drive demand, 46 physical braking, 23 unsettled motion, 23 positive veto and 12 limited qualification or transition samples. Classification order matters when multiple conditions are present.

R1 passed 165 tests across ten modules with one native packer skip, including all 32 v11 tests. The data limitations below still apply. Resolve the remaining timing, chatter and positive-feedback cases with closed-loop and bench evidence before considering any live control.

## Initial v11.0 reference

### Decision flow

1. The existing model, radar, planner and LongControl produce a plan and signed acceleration. The controls integration passes the same controls tick to [dnga_motion.py](../selfdrive/controls/lib/dnga_motion.py). The adapter no longer opens planner and radar subscriptions. Check service validity, source, both model times, monotonic timestamps, vector shape, finite values and lead geometry. Select leadTwo for lead1. Do not silently substitute leadOne if the selected second lead is missing.
2. For ordinary moving entry the plan must justify slowing and LongControl must request deceleration. The smaller magnitude bounds ordinary entry. A mild disagreement can select coast. A lead's presence alone never establishes urgency. Strong planned demand, rapid closing, critical or emergency conditions and fast preview retain separate paths. Existing braking may continue on planned deceleration after the signed request turns positive. The local stop guard and SET recovery protection remain.
3. [longitudinal.py](../selfdrive/car/dnga/longitudinal.py) requires two distinct plan updates for ordinary entry. Protective requests bypass this wait. The prior moving preview voting, source bridge, extra PID blend and READY preparation are inactive on the new path. Brake authority remains independent of the urgent label. The 0.60 maximum is a normalized index subject to the existing speed, curve and stop-guard limits. It does not specify deceleration in physical units.
4. The HEV adapter coordinates 0x271 braking with the 0x273 speed target. It uses the last encoded candidate through re-entry and across continuous braking near 20.16 km/h. The upward step is limited to 0.35 km/h per ACC update subject to the 10.7 km/h maximum target gap. The low-speed HOLD and creep state machine remains. Small negative speed estimates at verified standstill are tolerated. Repeated cached observations cannot establish lead motion for HOLD release.
5. Retain the brake ramp-down, ten quiet updates, 0.8 s release pump phase, neutral recovery and the physical feedback gates. The SET correction requires distinct plan confirmations and retains hysteresis. Positive propulsion stays blocked by unresolved hybrid feedback. The raw torque fields are conservative vetoes with unverified physical meaning. Distance bars no longer select a second moving propulsion cap.
6. Reject inactive, disabled, stale, invalid, cancelled and driver-override requests. Primary speed, brake and gas frames have length, checksum and age checks. Steering candidate history follows scheduled frames. The shared ECO minimum-acceleration table now has seven values for seven breakpoints. This comma correction affects all users of that profile on this branch.

Diagnostics include plan and model timestamps, lead selection, LongControl terms if supplied, near-term planned acceleration, candidate request, protective reason, encoded target, phase and feedback. An encoded candidate is never evidence of a command received by the ECU.

### Recorded-input comparison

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

For the initial commit across all 10 test modules, 155 tests passed and one native CAN packer test was skipped in the development environment. The private recordings are excluded.

Before considering actuation, resolve the missed or delayed intervals against gap and stopping-distance requirements, evaluate curves, downhill recovery, rapid lead changes, cut-outs and faults in closed loop, and verify native encoding, driver override, independent Panda protections and ECU behavior on a bench.
