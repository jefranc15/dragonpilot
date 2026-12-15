# V10 R5/R6 closeout: replay readiness and bench evidence
Date 2026-12-15. Offline only; no runtime, safety firmware or vehicle modifications.

## R5 verification actually executed
Fetched review.py and test_review.py from V10.0-clean-long, copied into isolated Python directory, verified git hash-object against GitHub blob SHA:
- review.py 56364d7919070627d4cb38c1db6a24d1eb2b6f94
- test_review.py d536699769dc21f93bcc736fa43d9614c1170f81
python -m unittest -v: 12/12 passed. These are observer tests, not actuator tests.
Re-ran R4 verify.py (all checks passed) and R5C7 test_c7.py (8/8 passed) on the recovered archives.

The compact R5 inputs.jsonl has 9383 records: OFF 4343, READY 3275, BRAKE 1637, RELEASE 128. Median dt 0.050020 s; 1 gap >0.5 s; no nonmonotonic intervals. Consecutive within-window transitions: OFF->READY 9, READY->BRAKE 14, BRAKE->RELEASE 8, RELEASE->READY 8, BRAKE->OFF 5, READY->OFF 3, BRAKE->READY 1.
The exact V10 observer rejected all 9383 records as unsupported schema, as expected. It requires schema-4 fields including source_log, log_mono_time_ns, observed phase, command tuple, separate driver override booleans and signal-specific feedback ages. The compact extract cannot be relabeled schema-4: no per-sample source log, full command tuple or independent feedback ages, and no explicit separate brake/gas booleans. Obtain original exported records using the archived R4 exporter and retain full native logs. No active V10 controller exists and there is no full V10 actuator replay. Do not count the observed phase sequence as predicted output.

## R6: existing evidence and open questions
R5C7 interruptions.csv, four recorded cancellations, first observed nonpositive times (ms):
- 0x275 word 1 q: 60.2–99.8
- 0x125: 70.4–109.9
- 0x12A: 390.0–429.7
- 0x2C9: 420.0–449.8
- 0x08C friction field: 240.2–639.9
Correction to previous summaries: q is the uncalibrated torque-looking field, NOT 0x275 word 0 brake-request proxy. None of these times prove physical release or calibrated torque. Host timing/batching may affect the estimates.

## Independent bench validation record (to be filled by qualified hardware team)
Use an isolated HIL/ECU simulator with no vehicle motion and existing safety enforcement intact. This is an acceptance/evidence checklist, not a command injection procedure.
| Gate | Evidence required | Result |
|---|---|---|
| Hardware identity | ECU, firmware, harness, safety configuration, software commit and measurement calibration records | NOT TESTED |
| Signal interpretation | Independent calibrated torque and hydraulic pressure reference; documented units, polarity and freshness | NOT TESTED |
| Command ownership | Synchronized sender and receiver observations, independently verified acceptance and routing | NOT TESTED |
| OEM baseline | Repeatable stock traces with documented speed/load/SOC/temperature and comparable conditions | NOT TESTED |
| Moving deceleration | Requested versus observed response; documented independent acceptance envelope | NOT TESTED |
| Release | Independent pressure and torque settling and speed response; investigate previously observed surge | NOT TESTED |
| Driver authority | Cancel, brake and accelerator overrides, independent evidence of safe behavior | NOT TESTED |
| Fault response | Missing/stale input, communication loss, reset, invalid data and independent safety enforcement | NOT TESTED |
| Standstill/re-entry | Hold, resume and renewed demand behavior under qualified evaluation | NOT TESTED |
| Final review | Signed results and independent hazard review; no unexplained unintended propulsion | NOT TESTED |

Define tolerances and repetitions with qualified engineers before bench execution; no inferred numeric limits from uncalibrated CAN fields. Keep raw time-aligned measurements and documented verdicts. Mark unknown as unknown. Hardware not accessible in this session; no physical tests or certification performed. No new actuator mapping or driving update. Factory ACC/manual driving remains the recommendation while the experimental system exhibits unexplained surge.
