# DNGA V6.2-R4 evidence-driven ECU-feedback candidate

Status: active source candidate for a controlled ECU-feedback test. It is not
a validated road release and does not prove that the ECU accepts the request,
that raw torque fields are calibrated powertrain torque, or that the change
prevents an RPM/acceleration event.

## Why R3 was revised

The combined stock/V6.0 replay does not support using the 0.45-second planner
speed as a smaller BRAKING gap:

- Stock engaged BRAKING had positive raw torque in 0% / 0.3% / 0% of the three
  recordings. V6.0 had it in 58.1% of samples; positive raw torque and the
  friction proxy overlapped in 55.5%.
- In matched 60–80 km/h lead cycles, the median active gap was 4.65 km/h for
  stock and 2.68 km/h for V6.0. These are observational medians, not universal
  tuning constants.
- The R3 0.45-second rule would produce an effectively neutral gap in 84.1%
  of the 1,752 recorded V6.0 BRAKING samples and in 73.3% of the recorded
  positive-torque/friction overlap samples.
- Stock READY immediately before BRAKING already carried a below-ego target,
  while V6.0 was approximately neutral. In the recorded RPM event, abnormal
  positive torque began during active BRAKING, before the release transition.

Confounders remain: the runs were not matched for grade, SOC, temperature,
lead trajectory or demand. Torque/friction fields are uncalibrated proxies and
alignment does not establish causality.

## R4 command behavior

1. The 17-point planner trajectory and interpolated 0.45-second speed remain
   logged, but the value has **no target authority**.
2. READY may pre-shape a below-ego target only for an already-authorized mild
   lead/set-speed demand or during the existing curve-confirmation window. The
   exact 17-point schema must be fresh. The existing +0.18 km/h/update bound is
   retained. READY uses the stock-observed ACCEL/!DECEL framing. This path does
   not create, delay or strengthen a hydraulic request.
3. Normal BRAKING uses the existing OEM command fit with the bounded requested
   brake strength, independent of the gentler filtered `apply_brake` value.
   The V6.0 magnitude-derived target is a hard floor, so R4 can no longer be
   softer than V6.0 because of the planner point. The stock fit remains clamped
   to its sampled speed/strength domain and the existing 10.7 km/h maximum.
4. On a normal entry, the fitted target is present on the first BRAKING frame
   instead of taking about one second to rise from neutral at 0.18 km/h per
   update. This mirrors the recorded phase relationship but is physically
   unvalidated.
5. Once a normal BRAKING cycle starts, its absolute target cannot recover
   upward while `0x271` is active. The same target is held through the existing
   80-frame/0.8-second release-pump phase. Falling ego speed and the 10.7 km/h
   gap ceiling remain one-sided bounds.
6. A completed release reference is not reused by a later independent cycle.
   A re-entry inside the release window remains one coordinated cycle.

## Explicitly unchanged

- `0x271` hydraulic authorization, first normal 1216 command, normal/urgent/
  emergency magnitude filters, caps, rise/fall rates and 0.8-second release
  timing;
- urgent-started `0x273` BRAKING/release behavior;
- low-speed SNG/CREEPING/HOLD, driver brake/gas/cancel behavior, the final
  `0x275`/`0x08C` propulsion veto, steering, CAN encoders and Panda safety.

## Runtime evidence

`carcontroller.py` emits `V62_R4_ECU_FEEDBACK` JSON at 5 Hz and at phase/mode
transitions. Schema 4 adds the stock-fit gap, bounded reference strength,
READY-preparation state, absolute cycle reference and monotonic/bound clamp.
Full-rate raw CAN and `sendcan` in the rlog remain authoritative.

Export the new route (the exporter also accepts R3 records for comparison):

```sh
cd /data/openpilot
python3 selfdrive/car/dnga/tests/export_v62_ecu_feedback.py \
  /data/media/0/realdata/<route-id>--* \
  --out /data/v62_r4_ecu_feedback.jsonl
```

Keep every `rlog.bz2` from that route and the JSONL. A useful controlled run
includes no-brake cruise, normal entry, sustained normal braking, release and
a normal driver cancel/override. Do not deliberately create an urgent closing
event.

## Source checks

```sh
python3 -m py_compile \
  selfdrive/car/dnga/longitudinal_v50_legacy.py \
  selfdrive/car/dnga/longitudinal.py \
  selfdrive/car/dnga/carcontroller.py \
  selfdrive/car/dnga/interface.py \
  selfdrive/car/dnga/carstate.py
python3 selfdrive/car/dnga/tests/test_v60_integrated_r2.py -v
python3 selfdrive/car/dnga/tests/test_v62_ecu_feedback_export.py -v
```

These checks validate source behavior only. Stop the connected test on delayed
braking, unexpected acceleration, an excessive first target step, sustained
high RPM, stale feedback, command/feedback disagreement, or any loss of normal
pedal/cancel behavior.
