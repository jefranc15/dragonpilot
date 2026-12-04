# V8.1-R2/R3 — observational response evaluation and evidence coverage

Base 31d4c48. New standalone tests/v81_response_evaluation.py, blob fb11944e9acd4d6974971f6c10462c7f5161b0a3, matches locally tested source. Seven new tests passed. NumPy is required for this offline experiment; no runtime dependency or controller changes.

## R2: model adequacy

Input v81_native_traces.json SHA256 f1ab2b40d3e3738db15036d3f3b0082b8add473d16d730a5b1fb92108af7caff. The trace file is byte-identical to the R1 reference; independent generation is assumed from the user's workflow. Accepted 44 stock and 12 V6 windows under the inherited R2 feature checks and additional required pre-release features. The target is observed two-second peak acceleration, not an actuator command. Features are the last preceding planner acceleration, pre-release mean measured acceleration, and latest speed, RPM, raw hybrid and raw friction proxies at or before the reference. The last four require a preceding observation within 150 ms. Training-only standardization; fixed unit ridge penalty for the multivariable experiment, not selected on holdout error. Evaluate leave-one-stock-route-out and separately train on all stock and challenge on V6. The small dataset covers only three stock routes and one V6 route; no generalization claim.

| Predictor | Stock weighted holdout MAE | V6 challenge MAE | V6 worst underprediction |
|---|---:|---:|---:|
| Median | 0.248014 | 0.471014 | 1.727635 |
| Planner only | 0.262681 | 0.465218 | 1.569011 |
| Six-variable observational regression | 0.391085 | 0.361438 | 1.080943 |

Units m/s². The six-variable model performs worse than planner-only on each stock held-out route. V6 worst-event predicted peaks: segment 27 0.816384 vs observed 1.897327; segment 29 0.750639 vs 1.022043; segment 33 0.616413 vs 0.953941. Reject this model for physical controller calibration. It is observational, not a causal plant or a validated response model.

## R3: assessability of existing controller evidence

Post-release planner samples 1762 stock and 521 V6; positive demand 409 and 453. Positive demand classified as both proxies active 8 and 0, disagreement 10 and 73, both clear unverified 391 and 380. One stock window and zero V6 windows contain near-standstill speed samples. Neither contains a turn-source planner sample. These are selected release windows, not complete engagement, curve or resume scenarios. No window establishes controller counterfactual response. The prior 70-scenario synthetic label experiment was rerun: 12 cases and 16 premature labels reproduced; zero with unbiased proxy. These are synthetic cases, not real-world rates. No new policy tested or claimed to fix this.

## Remaining work

R2 model experiment and R3 evidence coverage audit are complete; representative plant and actual offline controller evaluation are not complete. Existing full recordings may support broader scenario inventory, but cannot independently establish the physical meaning of the raw feedback or the response to a new control action. Need independent physical evidence and qualified model/safety validation. No actuation, firmware, live controller or installed branch changes. No HIL or road authorization.
