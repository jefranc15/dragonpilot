# V8.0-R4 — offline brake-feedback evidence quality

Base adb274c. Standalone tests/v80_feedback_audit.py blob fe41eb920a7b565413e35b0efa5a5fb37b2cfa4e was executed locally and verified against GitHub. No changes to ResearchPolicy, runtime controller, Panda, or vehicle messages.

## Recorded trace audit

Input: previously extracted v80_r23_traces.json SHA256 f1ab2b40d3e3738db15036d3f3b0082b8add473d16d730a5b1fb92108af7caff. Results JSON SHA256 19b581f510dd6e9a9a8076c5f843cb026f07119075f411d9a752b592cdbe3a0b. The R2 limited decoder and newly inferred planner fields still need native cross-check. All 57 no-recorded-post-release-pedal reference windows were included in this descriptive audit, including the one V6 window excluded from R2's stricter forecast features.

| Metric | Stock | V6 |
|---|---:|---:|
| Windows | 44 | 13 |
| Windows with proxy disagreement | 22 | 13 |
| Planner samples, both active | 202 | 2 |
| Planner samples, disagreement | 131 | 122 |
| Planner samples, both clear unverified | 1429 | 397 |
| Positive planner samples, both active | 8 | 0 |
| Positive planner samples, disagreement | 10 | 73 |
| Positive planner samples, both clear unverified | 391 | 380 |

The audit retains the earlier raw proxy definitions and 150 ms matching convention; neither is a calibrated safety criterion. Hybrid and friction braking may legitimately differ. The observed disagreement is not a confirmed malfunction, and the sample counts do not measure physical braking or transmitted actuator intent.

## Synthetic faults

630 scenario executions, including overlapping subsets: one unbiased proxy 70 (0 false-clear agreements); shared timing bias 70 (29 cases, 46 false-clear samples); independently varied biases 490 (85 cases, 114 false-clear samples). The synthetic steps have no physical duration. The unbiased proxy is an idealized reference, not a demonstrated independent sensor on the vehicle. Common-mode error remains unobservable from agreement alone. Every clear agreement is labeled BOTH_CLEAR_UNVERIFIED. No evidence label authorizes actuation. These counts are not real-world failure probabilities.

## Verification

Re-ran all six suites locally: 11 original research + 6 trace + 5 context + 7 historical release + 9 scenario + 11 feedback-audit tests = 49 passing tests. Some tests explicitly reproduce known limitations. These are offline software tests only.

Next: native trace cross-check and requirements for independent feedback validation, driver override, disengagement, and representative plant evaluation. Do not interpret completion of this evidence audit as completion of a functional longitudinal controller. Physical HIL, physical signal calibration and independent safety enforcement remain outstanding.
