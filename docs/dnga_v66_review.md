# DNGA v6.6 moving brake candidate

This revision starts from v6.5 commit `2905cceee9c4f396cac81106e7f7db3cfca8c997`.
It changes moving brake classification, authority, re-entry, and the moving
ACC reference. It is intended for controlled ECU-feedback evaluation. Offline
replay does not validate braking force, ECU acceptance, Panda firmware, or the
vehicle's response to different commands.

## Moving lead and authority

- The moving controller uses lead visibility and trust for availability.
  It no longer treats the inherited three-sample `lead_state.urgent` flag as
  a measure of urgency. The inherited low-speed controller is unchanged.
- Fresh lead geometry can authorize an earlier moving brake when rapid
  closing, emergency geometry, critical geometry, or strong planner braking
  is present. An affirmative current or preview braking demand is still
  required. Stale radar cannot create that new early-lead authorization.
- A fast-closing trusted lead with affirmative preview bypasses the mild
  preview filter, even before the emergency time-to-collision threshold.
  The emergency and stop-guard paths also bypass it.
- Moving normal and urgent requests share the same speed-dependent absolute
  authority, capped at `URGENT_BRAKE_MAX = 0.60`, so a change in urgency alone
  cannot clip an existing request to the old normal highway cap. Normal moving
  authority is therefore greater than the previous 0.25–0.30 highway envelope.
  The existing curve, stop-guard and speed ceilings continue to apply.
  Demand, filtering and rate limits still determine the command.

## Entry, recovery and target

- Mild preview-only entry uses two qualifying indications in the last three
  20 Hz updates outside the release interval. During the existing release
  interval, the prior normal re-entry cooldown and confirmation remain.
  Rapid closing, stop guards, urgent and emergency requests bypass the mild
  filter. A single weak request during ramp-down pauses the release counter;
  a persistent weak request resets it.
- A qualified post-brake overspeed correction continues while speed remains
  above SET, provided the existing sensor, planner, session and source checks
  remain valid. The additional corrective demand remains limited to 0.20;
  independent planner or emergency demand may be higher. An invalid context,
  pedal override or setpoint change cancels this correction.
- Moving brake targets use one gap calculation regardless of urgency. The
  previous target is decoded from the finalized, packed 0x273 command. At
  re-entry the reference cannot rise above that previous value unless required
  by the existing 10.7 km/h vehicle/target gap limit. While braking continues,
  an upward reference change is limited to the existing 0.35 km/h per update,
  subject to that gap limit. A lower target may be requested immediately.
  The release-recovery state is synchronized with the packed target.
- The final encoded command is a proposed CAN transmission, not proof that
  Panda forwarded it or the ECU accepted it. The hybrid feedback gate and
  driver overrides have not been relaxed.

## Checks and limitations

Run from the project root:

```sh
python3 -B selfdrive/car/dnga/tests/test_v60_integrated_r2.py -q
python3 -B selfdrive/car/dnga/tests/test_v66_runtime.py -q
```

The runtime suite exercises the actual inherited controller, new lead urgency,
preview confirmation, stop guards, mode transitions, target memory, pedal
overrides and low-speed delegation. Its native CAN packer check is skipped if
the compiled `opendbc` packer is unavailable.

Recorded-input replays included one v6.5 drive and three prior V6.3 data sets.
In the v6.5 input replay, moving brake entries changed from 20 to 17 and
releases from 14 to 11. The two previously repeated overspeed episodes became
continuous brake applications on the same recorded inputs. All 92 samples
classified as emergency in that recorded drive had an 0x21 brake command in
the v6.6 replay. This does not establish how the car would move under v6.6.

The preview filter also delayed some continuing v6.5 brake episodes by about
0.46–0.50 s when the preview and lead geometry flickered. A fast-closing
preview bypass was added after an earlier replay exposed a 0.65 s delay.
The low-speed implementation was not edited, but its input state can differ
after changed moving-brake behavior; two low-speed brake-state samples and 28
magnitude samples changed in the v6.5 recorded-input replay. These differences
require vehicle and ECU evaluation.

The HEV torque-field meanings remain unvalidated. The cause of the observed
engine revving is unresolved. This revision does not change the Panda safety
model or confirm which Panda firmware is installed. Verify actual braking,
propulsion, release and override behavior using appropriate independent
instrumentation before any public-road use.
