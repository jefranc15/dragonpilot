# V9.0 — actual V6.0 source review and release-transition requirements

Runtime baseline remains V7.2-R3, inherited via V8.4 5de9649. Reference source v6.0 aa94bc407328dfa36c553145cd48fc7619fcfe03. This revision adds offline analysis only; it is not a physical actuator implementation.

## Source findings
The actual longitudinal.py (blob 1707f2d7dd3d35c87ac702dcf61b6f00e4768627) specializes moving hydraulic behavior and overrides the inherited longitudinal_kinematic_guard.py (blob e2fe3b498f60df414d8aa2d49fba8ce7fa8c5ab4) command builder. The inherited command builder uses a neutral speed target during moving hydraulic braking; V6 R2 replaces that target with a below-ego speed target during moving braking or READY release. R2 keeps the deceleration flag asserted during the release period (80 controller frames, nominal 0.8 s). The final CarController interlock suppresses explicit acceleration during hydraulic or release-pump operation but retains this moving-phase target. Therefore absence of the explicit acceleration flag alone cannot establish absence of drivetrain response. The source identifies a candidate interaction, not its physical mechanism. Do not infer ECU behavior from comments alone.

V6 already uses two brake-specific raw observations, a kinematic handoff gate and a final interlock. The hybrid_brake_feedback_state function in dnga_hybrid_feedback.py (blob a39207f3a7720c45fd77867b8ac09809c0c351e7) derives clear/active from freshness and the two observed fields; physical interpretation is not independently calibrated. V8.2 synthetic experiments showed agreement can be ambiguous. The V6 source clears R2 moving-phase bookkeeping when entering the inherited SNG domain; review cross-domain continuity, not a new timer. Earlier source notes document PID-only braking entries and moving-brake under-delivery; those historical observations do not establish their presence in every later build.

## Newly computed timeline
The user-provided v81_native_traces.json matches the earlier selected trace reference. Executed tests/v90_release_timeline.py (blob 1abba82ccf04a129c5649f8816566b652602165b, matches GitHub), seven tests passed. 44 stock and 13 V6 windows, zero peak-reference discrepancies. Output SHA256 1d29c05610bb11ac1d917492d3c6b5d2235f8e56182b4b9221091593fffd9030.

| V6 segment | Peak accel m/s² | Time after recorded exit s | Pre-exit RPM | Peak RPM | Planner accel near measured peak m/s² |
|---|---:|---:|---:|---:|---:|
| 27 | 1.897327 | 0.968653 | 2909 | 3835 | 0.443765 |
| 29 | 1.022043 | 0.678992 | 2931 | 2943 | 0.914100 |
| 33 | 0.953941 | 1.435112 | 440 | 2524 | 0.687146 |

The worst event is already at high RPM before the brake-state exit. Segment 29 has little additional RPM increase despite a large acceleration peak; segment 33 is a different RPM pattern. These observations suggest more than a single RPM or release-delay criterion is needed. The nominal 0.8 s source period is not a measured release duration. The exact installed historical source identity is not verified here. The selected trace file does not contain full ACC target/mode or release-pump information, only selected brake-state observations. Planner samples near the peak are retrospective matches, not guaranteed inputs to the actual command. No causal claim.

## V9.0 design differences to evaluate
Keep stock longitudinal ownership until a qualified physical implementation is validated. Evaluate command coherence across braking, release, and subsequent propulsion, including target, mode and release state together rather than adjusting an isolated field. Define distinct observations and acceptance criteria for normal tracking, required urgent braking, post-release acceleration, braking re-entry, and stop/hold/resume. Do not extend timers blindly, attenuate necessary braking, substitute unverified torque channels for validated physical evidence, or infer physical release from a matching raw proxy. Compare the full recorded host/factory ACC target and mode sequences against vehicle response in the three reference windows; use existing archives before seeking new data. Preserve driver authority, warnings and independent safety enforcement. Vehicle-qualified validation and an isolated bench are required before live integration. No control values or firmware changes in V9.0. Road authorization false.
