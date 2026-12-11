# V6.2 R3 recorded planner reference evaluation (offline evidence)

The replay itself is offline only. At commit `0f450f5d` there were no changes to active longitudinal command construction and the vehicle controller was disabled. A later worktree uses these results for the separately documented live ECU-feedback candidate; that does not retroactively make this replay a physical validation.

The new native module evaluates real logged planner speed points in m/s independently of hydraulic magnitude. It compares them with recorded targets, and models unresolved release as a separate test condition. No lookahead index is selected as a controller setting; the index is supplied by offline tests. Physical release completion and feedback validity are external test inputs, not ECU gates inferred from these logs.

Six local unit tests passed. Offline extraction from the supplied V6.0 logs matched 5,638 engaged command samples with recorded planner trajectories (3,684 READY, 1,752 BRAKING, 202 RELEASE). All 17 indices were evaluated separately. No physical ECU response is simulated or predicted. The live candidate therefore uses interpolation at the configured 0.40–0.50 s actuator-delay window rather than claiming that replay selected a discrete index.
