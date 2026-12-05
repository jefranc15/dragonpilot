# V8.3-R1 through R4: combined offline virtual experiments

Base 450214e. Standalone tests/v83_r14_simulation.py (blob f333589466b74457d086cea7e15ce29a59fedf5f) matches locally executed source. Original 8 tests and 11 new tests all passed. Results SHA256 d859f5e578c1f0eb482985ad1ba4452186319e80609b0b525e2f6aaa0f852cd6. No runtime imports or CAN/actuator output.

## R1 plant sensitivity
360 cases, 57600 steps. Vary arbitrary virtual braking and propulsion lag, imposed interaction and load across five reference profiles. Direct/filtered/ideal-reference tracking errors 0.109122/0.124476/0.133104, RMS jerk 0.403714/0.286060/0.305207, mean peak acceleration 0.352377/0.344516/0.363569, overlap samples per case 3.175/4.05/1.4. All quantities dimensionless. Filtering reduces jerk 29.1% relative to direct but increases tracking error and overlap. No physical plant identification; ideal reference sees hidden virtual brake state.

## R2 lead separation
108 cases, 10882 executed steps. Integrate virtual lead displacement from speed reference and ego displacement by trapezoidal integration. Lead profiles are exogenous speed steps, not physically realistic trajectories. No gap feedback in tracking calculation. Each variant has 18 virtual contacts and 18 completed cases; every small-gap case contacts, every large-gap case completes. End numerical experiment on first sampled nonpositive gap. Completion is not proof of safe following, and contact-truncated metrics are not directly comparable to full-duration outcomes. No physical stopping-distance or collision-avoidance validation.

## R3 restart and fault fixtures
72 cases, 8640 steps. 18 each nominal, temporary speed bias, measurement dropout and operator interruption. 36 complete, 36 terminated at injected event (18 dropout and 18 interruption), before restart. Termination is a simulation boundary, not a modeled driver takeover, fallback, or safe re-engagement mechanism. Zero-speed reference and later positive reference are not a physical hold/resume implementation.

## R4 regression
540 cases, 77122 executed steps; 19/19 tests (8 original, 11 new). Parity test reproduces original virtual speed and acceleration series for all 15 profile/variant combinations under one shared configuration with measurement bias. Includes load sensitivity, separation bookkeeping, contact termination, interruption and restart fixtures. No controller variant qualifies for deployment. All three fail some virtual lead separation cases, and the plant is not representative of DNGA. Independent safety enforcement, actual physical feedback calibration, distance-aware controller validation, hold/resume, emergency response and takeover remain unresolved. HIL deferred, not completed. No runtime controller or firmware changes. 
