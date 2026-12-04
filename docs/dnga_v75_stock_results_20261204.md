# DNGA V7.4/V7.5 — December 4 stock archive results

## Scope

Offline analysis of 19 rlog segments across three recorded drives, from v7 stock.zip. R3 remains the runtime baseline; the archive predates R3. No vehicle commands, actuator modifications, safety firmware changes or hardware-in-the-loop tests were performed.

## V7.4: executed shadow audit

The GitHub blob eb7af22837fcfbb3c99d99b13aeb3d365fcc9621 was verified locally and executed against the archive.

- 1,255 shadow diagnostic observations; 118 positive factory brake observations.
- 95 unchanged, 23 weaker, zero stronger hypothetical brake values; 16 reductions exceed 20%; maximum 91.67%.
- No changed curve targets; no turn-source shadow diagnostic observations; no reported planner subscription errors.
- Shadow planner sources: cruise 873, lead0 373, lead1 9.
- Shadow modes: OEM_LEAD 855, DRIVER_OVERRIDE 231, OEM_CRUISE 72, OEM_INACTIVE 66, LEAD_SOURCE_DISAGREEMENT 27, OEM_DECEL 3, INVALID_CAMERA_PAIR 1.

These are sampled diagnostics, not independent braking events. The large reductions are counterfactual observations and do not establish safe brake authority.

## V7.5: tests and raw-record cross-check

The exact GitHub blobs 819bbcf00351ec218cc5d89ddb2113192fc5fe14 (auditor) and 35b2641d3ecdc34cf0cacc90f2cdcf42e2310577 (tests) were verified locally. All seven synthetic audit tests passed.

Native cereal/pycapnp was unavailable. A separate limited, bounds-checked, schema-offset reader extracted relevant CAN and carState/longitudinalPlan fields for the existing audit_events function. Schema offsets were inferred from the matching repository schema; the extraction is not independently native-decoder-verified. Selected records only, not a full event replay.

| Bus / address | Checksum-valid frames |
|---|---:|
| 2 / 0x271 | 22791 |
| 2 / 0x273 | 22791 |
| 2 / 0x274 | 22791 |
| 1 / 0x275 | 22791 |
| 1 / 0x08C | 113998 |
| 1 / 0x125 | 69562 |
| 1 / 0x12A | 71236 |
| 1 / 0x2C9 | 35902 |

Total 381862; no checksum-invalid selected frames. No host longitudinal/HUD sendcan records for the three OEM message IDs. No independent ECU acknowledgment or calibrated torque semantics implied.

Factory brake states: 0x01=16701, 0x00=3859, 0x21=2162, 0x31=48, 0x30=19, 0x20=2. Factory enabled ACC frames=18935, including 22 with both mode bits set.

There were 50 observed braking-exit edges (including 0x20). Of these, 44 had complete, continuous two-second observation windows without recorded pedal input. Median peak aEgo=0.1697 m/s2; maximum=0.9052 m/s2; maximum engineRPM=3318. These are factory observations, not acceptance limits or proof of causation. Segment boundaries are not bridged. Repeated or overlapping windows are not necessarily independent.

Raw longitudinalPlan source counts from the limited decoder: cruise=15963, lead0=6670, lead1=157, turn=5. This corrects the interpretation of the zero turn-source *shadow diagnostic* count: a few turn records may be present between logged shadow snapshots, but curve coverage remains insufficient. Confirm these counts natively before relying on them.

## Native replay confirmation — December 5, 2026

The user executed the native cereal replay on the OnePlus 3T while the active source checkout remained V7.2-R3 (bfbe2bc). The supplied terminal output reports seven passing synthetic audit tests. The two uploaded JSON outputs were independently aggregated and compared against the preliminary results above.

- native_results.json SHA256: d18be9fed0228e8e240ddb3df5132a700d4c196987182403f14e7737bffb4393
- shadow_results.json SHA256: 12b2f6a4a79e3c34a5e60e78558d4f49060ef077fcb84b968c90363bcfcd113b

Native replay confirms all eight selected CAN frame counts, zero recorded checksum failures, 50 release edges, 44 complete continuous no-pedal release windows, 18,935 enabled ACC frames, 22 simultaneous mode-bit observations, both 0x20 observations, and all four planner-source counts above. There are 113,018 carState samples and 390 near-standstill samples. Of 50 release edges, 49 windows completed (44 no-pedal, 5 with pedal input) and one was incomplete. The no-pedal window peak-acceleration median is 0.169693 m/s², 90th percentile (linear interpolation) 0.530153 m/s², maximum 0.905231 m/s²; peak RPM maximum is 3318. These are sample descriptors, not safety limits. The 1255 recorded shadow observations and weakening totals also match.

The five turn-source planner samples all occur in segment 2026-12-04--13-58-03--35; this is not five independent curve events. Both 0x20 release windows contain recorded pedal input within the following two seconds; this does not establish the initiating cause. No host longitudinal/HUD sendcan entries were counted for the three selected IDs. Native replay confirms the selected audit metrics, not simulated vehicle response or correctness of all possible schema fields. The native report explicitly states hil_executed=false and road_authorized=false.

## Remaining gates

Additional representative curve and stop/go coverage, comparison against historical V6 traces with compatible windows, independent safety verification, disconnected simulator/HIL testing, and qualified verification of physical ECU/actuator semantics remain outstanding. Successful checksums, audit tests and observed lateral performance do not establish independent steering or longitudinal safety. No live longitudinal controller is introduced or authorized by this report.
