# V6.2 R3 recorded planner reference evaluation

OFFLINE ONLY. No changes to active longitudinal command construction. The existing disabled longitudinal flag and controller construction block remain in place. This branch cannot be used as a driving or stock ACC configuration.

The new native module evaluates real logged planner speed points in m/s independently of hydraulic magnitude. It compares them with recorded targets, and models unresolved release as a separate test condition. No lookahead index is selected as a controller setting; the index is supplied by offline tests. Physical release completion and feedback validity are external test inputs, not ECU gates inferred from these logs.

Six local unit tests passed. Offline extraction from the supplied V6.0 logs matched 5,638 engaged command samples with recorded planner trajectories (3,684 READY, 1,752 BRAKING, 202 RELEASE). All 17 indices were evaluated separately. No physical ECU response is simulated or predicted. No new actuator implementation or safety validation is claimed. Full replay script and CSV results are distributed separately to the owner; raw vehicle data are not committed.
