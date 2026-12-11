# V6.2 R3 offline design review — historical base

Commits `171826f3` and `0f450f5d` were deliberately non-operational: they set `openpilotLongitudinalControl` false and refused `CarController` construction. The review modules did not generate an actuator command or select a lookahead.

The follow-on `V6.2-R3-live-ecu-test` worktree integrates a bounded normal-braking reference and runtime feedback logging into the inherited V6.0 controller. See `docs/dnga_v62_r3_live_ecu_test.md`. The original review modules remain non-transmitting and are retained as offline evidence.

Neither the historical offline tests nor the new source regressions establish actual ECU acceptance, braking performance, regenerative allocation, or vehicle safety.
