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

## Remaining gates

Native cereal replay on the matching checkout, additional representative curve and stop/go coverage, comparison against historical V6 traces with compatible windows, independent safety verification, disconnected simulator/HIL testing, and qualified verification of physical ECU/actuator semantics remain outstanding. Successful checksums, audit tests and observed lateral performance do not establish independent steering or longitudinal safety. No live longitudinal controller is introduced or authorized by this report.
