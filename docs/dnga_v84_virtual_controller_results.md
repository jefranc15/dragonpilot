# V8.4 — consolidated virtual controller implementation and regression evaluation

Base V8.3 5036aa4. The standalone simulation contains an actual numerical VirtualFollower class, separate from its dimensionless plant. No vehicle interface, CAN encoding, runtime import, firmware change or deployment path. Source blob 6848212375dd4807c958725c868d6b7a4af3b10e matches the locally executed file. Results JSON SHA256 940f5ae18096a9981db0553c631fee01be0fefd1a6acb6dba68d75950df54268.

## Consolidated work
- Architecture: compare speed-only and a gap-dependent virtual reference. All gains, lags, cutoffs, loads and reference separation are arbitrary dimensionless fixtures, not real-vehicle tuning.
- Plant: bounded lead speed changes, virtual propulsion and braking lag, imposed release disturbance, external load, trapezoidal separation integration. No physical signal identification.
- Stress evaluation: fixed nominal and separate challenge grids; altered plant rates, gap, profiles, load and gap bias. No optimization on results. These grids are not physically classified as avoidable/unavoidable and not probability distributions.
- Interruption: invalid input or operator interruption permanently terminates the virtual controller instance and trial. No modeled takeover or physical fallback.
- Regression: nine new tests passed and all 19 V8.3 tests were rerun successfully.

## Results
460 cases, 57581 executed steps. Nominal 36 per variant; challenge 192 per variant; interruption 2 per variant.
| Grid | Speed only contacts | Gap tracking contacts | Both variants complete | Contact avoided by gap tracking | New contact with gap tracking |
|---|---:|---:|---:|---:|---:|
| Nominal | 18 | 6 | 18 | 12 | 0 |
| Challenge | 142 | 84 | 47 | 61 | 3 |

Net contact count reduced from 160 to 90 (43.75%), but 90 remaining contacts and three new failures preclude acceptance. No road-risk inference. Of nominal pairs completed by both, mean RMS jerk 0.239732 vs 0.250865 and mean overlap samples 3.111111 vs 3.888889. Of challenge pairs completed by both, mean RMS jerk 0.250797 vs 0.270322 and overlap 7.127660 vs 9.170213. Thus comparison restricted to common completed cases still shows worse jerk and overlap for this gap-dependent variant. Contact-truncated outcomes must not be compared as full trajectories. All four interruption fixtures terminated at step 80; not proof of takeover. No calibrated curve, urgent braking, hold/resume, driver authority, release response or real plant validation.

## Implementation boundary
This completes a simulation-only controller implementation and its evaluation, not DNGA longitudinal implementation. Do not port these fixture parameters or connect this controller to a vehicle. Both variants fail virtual separation. A physical controller requires a qualified vehicle response and independently calibrated feedback specification, validated safety envelope and independent enforcement, representative lead/curve/stop-go/fault scenarios, and isolated bench verification. The existing observational archives and arbitrary synthetic grids cannot close these gates. Further revision numbering or tuning the toy plant to zero contacts is not a substitute. Keep runtime and Panda unchanged; HIL remains deferred until needed for physical validation. No road authorization.
