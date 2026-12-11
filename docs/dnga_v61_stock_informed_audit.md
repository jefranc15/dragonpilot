# V6.1 stock-informed observation audit

Base: V6.0 aa94bc407328dfa36c553145cd48fc7619fcfe03. This branch does not change vehicle control or safety firmware, and is not a deployment recommendation. The proposed stock-informed longitudinal arbitration is NOT implemented.

The standalone audit compares already-decoded, time-aligned observations from the camera, OP command stream and brake feedback. It never transmits or produces actuator commands.

## Input

CSV columns:

- t: strictly increasing observation timestamp in seconds, common time base.
- camera_age_s, op_age_s, feedback_age_s: age of the corresponding observation in seconds; unknown/invalid observations must remain blank.
- camera_enabled, camera_is_accel, camera_is_decel: decoded camera request flags.
- op_enabled, op_is_accel, op_is_decel: decoded OP command flags.
- feedback_brake_active: brake-specific proxy classification, not measured brake torque.
- driver_override: independently observed driver intervention flag.
- rpm, a_ego: optional measured telemetry (blank if unavailable).

All flags must be 0/1 or true/false. The audit does not decode rlogs or verify input checksums itself. Input extraction must independently validate provenance and synchronization. Missing or stale inputs are classified as insufficient evidence; they never default to clear. The 0.15-second default freshness filter is descriptive only.

Run from the tests directory:

    python3 -m unittest -v test_v61_stock_informed_audit
    python3 v61_stock_informed_audit.py aligned_observations.csv

Ten synthetic unit tests passed locally. No real-drive result, actuator safety validation or engine-rev fix is claimed. Camera request agreement does not prove ECU acceptance or independent safety authorization.
