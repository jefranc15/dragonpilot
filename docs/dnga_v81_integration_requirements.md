# DNGA V8.1 — offline integration requirements and validation dossier

## Scope and runtime boundary
Base V8.0 e4905c0; retain V7.2-R3 bfbe2bc as the installed reference. V8.1 is an offline integration specification and evidence audit, not a functional longitudinal actuator controller. Factory ACC retains ownership; no changes to interface.py, carcontroller.py, CAN encoding, Panda, runtime imports or warnings. Model 28 currently lacks independent steering torque/rate, valid engagement and driver-override enforcement. It is not a road-qualified safety model.

## Consolidated design requirements
- Separate evidence quality, requested longitudinal intent, actual actuator authority and independent safety enforcement. Research labels, planner demand and raw feedback must not imply actuator authority.
- Preserve driver authority, factory warnings, emergency response and safe disengagement; independently validate fault response and no unintended re-engagement.
- Evaluate smooth normal braking separately from necessary urgent braking. Assess speed-setpoint tracking, lead following and curve planning independently; negative planned acceleration does not establish hydraulic brake demand.
- Evaluate brake-to-propulsion handoff with validated physical observations, not a fixed timer or unverified agreement. Disagreement can reflect legitimate regenerative/friction distribution; clear agreement can be erroneous under common-mode faults.
- Assess stop/hold/resume, override, missing or stale observations, contradictory lead evidence, sustained deceleration, re-entry to braking and loss of communication in representative closed-loop evaluation. Do not infer resume authority from recorded motion.
- Evaluate lateral and longitudinal safety independently. Do not change R3 engagement protections to obtain replay coverage.

## Regression reference and evidence
The new standalone tests/v81_evidence.py (blob d3a41c1ddd086985c79f16905b6ea94dff1aa021) reads five existing JSON reports, checks native release counts and top-three references, episode accounting, matching forecast reference peaks and coverage, feedback-window counts, and retention of the common-mode limitation and non-authorization metadata. It does not establish raw signal validity or verify physical behavior. All eight report-consistency checks and seven new synthetic tests passed locally. Previously reported 49 tests remain historical results; this step does not claim they were rerun.

Stock: 44 eligible release windows, median peak acceleration 0.1696925536 m/s², maximum 0.9052314758 m/s², maximum peak RPM 3318. V6: 13 eligible windows, median 0.1771697402, maximum 1.8973273039 m/s², maximum peak RPM 3835. The three V6 reference windows in segments 27, 29 and 33 exceed the observed stock maximum. These are descriptive references, not acceptance thresholds. R2 features cover 44 stock and 12 V6 windows. Matching recorded acceleration peaks does not verify the newly inferred planner fields. R4 common-mode synthetic errors remain unresolved.

## Validation sequence
1. Re-extract R2 traces using the native schema and compare all relevant fields and timestamps, validity, rejected windows and coverage; run the R4 audit again with native traces.
2. Establish physical signal semantics and calibrated independent evidence; identify limitations and common-mode failures. Establish a representative closed-loop model using qualified validation and holdout data rather than fitting to the surge archive.
3. Specify objective comfort and safety assessment criteria with vehicle-domain expertise, including timely braking, jerk, stopping behavior, propulsion transients and override. Compare independent holdout scenarios against factory and historical reference recordings; preserve emergency performance. No numerical thresholds are adopted from the recorded maxima.
4. Independently verify safety firmware enforcement, driver override, engagement/disengagement and fault handling. Validate with an isolated representative bench before considering vehicle integration. Physical HIL may be deferred during offline research but remains outstanding.
5. Retain an explicit non-authorization state until these gates have been satisfied and reviewed. No live installation or firmware change authorized.

The evidence audit has no hardware dependency. With the five files in one directory, run python3 v81_evidence.py --self-test and python3 v81_evidence.py /path/to/reports. A consistent report is not a safety pass. The existing archives are sufficient for native trace cross-check, not proof of a validated plant or representative curve/stop-and-go coverage.
