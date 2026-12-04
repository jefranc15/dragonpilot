# V8.1-R4 — full-route scenario inventory

Base 70c224e. Added standalone tests/v81_route_inventory.py (blob e6a8f27168c966985d8828296c6e48cdc90562bb), locally tested and verified identical to GitHub. Five synthetic tests passed (episode separation on gap and false condition, segment isolation, invalid-plan transition break, pedal exclusion). Brake-reentry counting itself has not received a dedicated synthetic test.

## Local archive census

Both full available rlog archives were scanned using the existing limited schema-offset reader, not native cereal. R1 matched selected release-window fields but does not establish validity of all full-route events. Event.valid was unavailable for this extraction; counts are provisional. Stock and V6 planner and carState totals and brake-state exits match the prior native summary counts. The limited reader selects only certain CAN messages; the validity-unavailable event counts are not comparable to a native all-event count.

| Observation | Stock | Historical V6 |
|---|---:|---:|
| Segments | 19 | 7 |
| carState records | 113018 | 41486 |
| Planner records | 22795 | 8401 |
| Lead-source episodes | 639 | 334 |
| Lead-source entry/exit | 634/634 | 334/333 |
| Negative cruise episodes, no observed pedal | 382 | 190 |
| Negative cruise samples, no observed pedal | 2781 | 1065 |
| Longest such observed span (s) | 13.792047598 | 3.803464582 |
| Brake-state active episodes | 53 | 19 |
| Brake-state exits | 50 | 18 |
| Re-entry within 2 s | 16 | 1 |
| Turn-source samples | 5 | 0 |
| Nonnegative near-standstill episodes | 2 | 0 |
| Nonnegative near-standstill samples | 60 | 0 |

## Interpretation and limits

Episode spans are first-to-last observed timestamps, never bridged across segment boundaries or gaps greater than 150 ms. The 150 ms gap and 2 s re-entry window are diagnostic choices, not validated control timing limits. Stock brake observations come from factory camera, historical V6 from host sendcan, not physical ECU acknowledgment. Source changes do not establish lead identity or actual appearance/disappearance. Cruise-negative census is not restricted to engaged ACC, and is not evidence of unauthorized braking or hydraulic demand. Pedal status is a sampled observation only; absent recorded pedal input is not proof of driver absence. Re-entry may be legitimate, not necessarily chatter. Near-standstill is 0 <= vEgo < 0.3 m/s, excluding negative estimates; earlier audit used vEgo < 0.3 and counts are not directly comparable. Near-standstill speed is not verified hold/resume. Only two turn-source sampled episodes in stock; no evidence of representative curve behavior.

The full-route inventory extends coverage, not physical modeling or controller validation. For native follow-up use the same script in the matching cereal environment (stock archive argument; historical archive with --historical). Independent physical feedback calibration, representative response model, holdout curve/stop-go validation, independent safety enforcement and HIL are unresolved. No live controller, firmware or installed checkout changes. Road authorization false.
