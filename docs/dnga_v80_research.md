# DNGA V8.0 — offline longitudinal research

Base: V7.5-offline-validation 3cf73a6. Runtime baseline: V7.2-R3 bfbe2bc. The research branch retains factory longitudinal ownership. No runtime imports, CAN encoding, Panda firmware changes or new actuation.

## Prototype
The standalone tests/v80_research.py classifies synthetic longitudinal intent, including explicit engagement, conflicting lead evidence, unsupported deceleration, curve and lead intent, active/unknown brake feedback, release observation, stopped hold, fresh resume, override and discontinuous observations. Outputs are research labels only. Eleven synthetic tests passed locally under Python 3.13; the tested local source blob is 1da2d3cfb3b2606c535cbbdab249523ba470ee88. Run directly with python3. The two clear observations are a synthetic fixture, not a validated physical delay. Lead trust, curve confidence, freshness and feedback classification are inputs, not validated estimators. The hold scenario requires already-observed motion and a fresh resume edge; it is not a functional stop-and-go controller.

## Reference data
Reaggregated native_results.json (SHA256 d18be9fed0228e8e240ddb3df5132a700d4c196987182403f14e7737bffb4393): 19 segments, 381862 selected valid CAN records, 50 release edges, 44 complete no-pedal windows, median peak acceleration 0.16969255 m/s², maximum 0.90523148 m/s², maximum RPM 3318. Five turn-source samples. These are descriptive observations, not physical safety thresholds. The prior shadow audit found 23 weakened braking samples, 16 exceeding 20%; no live scaling is introduced.

## Next offline tasks
Build a timestamped input trace and validate the observation classifiers against native rlogs, including recorded OP planner demand, lead confidence, pedal input, and raw hybrid feedback. Compare historical V6 and factory release windows with identical definitions. Separate calibration from holdout data. Evaluate simulation only before considering qualified closed-loop bench validation. This revision does not implement calibrated acceleration/brake outputs or replay the prototype against synchronized real data. Physical HIL and independent safety enforcement remain outstanding. No live deployment authorization.
