# V7.2 factory CAN evidence audit — rlogs 127–130

Offline analysis of the four user-supplied bz2 logs. Cap'n Proto Event and CanData layout matched the V7.2 schema; direct segment parsing yielded 1,304,722 CAN frames over 239.24 seconds of recorded time with no sendcan events. Files are not continuous; never compare counters across boundaries.

## Integrity observations (one representative bus per signal)

| Address | Bus | DLC | Samples | Additive residual | Max batch gap ms |
|---|---:|---:|---:|---:|---:|
| 0x208 | 0 | 6 | 7301 | 8 | 40.82 |
| 0x1AB | 0 | 8 | 11965 | 9 | 31.28 |
| 0x273 | 2 | 8 | 4785 | 10 | 60.41 |
| 0x274 | 2 | 8 | 4785 | 10 | 60.10 |
| 0x1D0 | 2 | 8 | 9571 | 9 | 31.00 |
| 0xA1 | 0 | 8 | 19945 | 8 | 21.20 |
| 0xA4 | 0 | 8 | 23927 | 8 | 20.83 |
| 0x277 | 1 | 8 | 10160 | 10 | 31.93 |
| 0x271 | 2 | 8 | 4785 | 10 | 60.18 |
| 0x1A0 | 0 | 8 | 13297 | 9 | 21.94 |

Each observed checksum matched (address + sum of preceding bytes + residual) modulo 256. This is a sample correlation, not cryptographic authenticity. 0x208 low nibble of byte 3 advanced by one modulo 16 in 7297/7297 within-file pairs. OEM 0x1D0 counter advanced by one in 4186 pairs and two in 5381 pairs; do not assume the host encoder's sequence describes the factory stream.

SET release preceded camera 0x273 enable by approximately 100 ms (127) and 60 ms (129). CANCEL preceded disable by 50 ms (129) and 80 ms (130). Brake preceded disable by 20 ms (127) and 90 ms (129). RES in 128 occurred while 0x273 already indicated engagement. ACC_RDY on 0x208 was zero in every sample. LKC button on 0x1AB was never pressed. No AEB events observed. LKAS_HUD engagement changed repeatedly while ACC remained engaged; it cannot substitute for independent ECU acknowledgment. In 130 ACC request remained enabled for about 25 seconds while factory steering request and LKAS_ENGAGED were continuously false.

Every tested bus0/bus2 message stream had identical payload order and counts; bus2 was logged first for every matched pair. Bus source alone is therefore not proof of ECU origin or independent acknowledgment in these logs. CAN event timestamps are batch times, not exact on-wire timing.

The new exporter checks observed checksum formulas and native Python fixture tests exercise good and corrupt frames. No runtime or firmware logic changes, no authorization inferred. Additional evidence required: vehicle-side source isolation/topology, labeled physical LKC/main and SET/RES/CANCEL, independently verified EPS/ECU engagement or fault status, relay/heartbeat/AEB HIL, and calibrated steering limits. Do not use these recordings to infer a safe torque envelope.

## Native policy sequencing correction

Re-decoded the same four source logs. In 127, SET was pressed at 29.88 s, released at 30.11 s, and camera request enabled at 30.21 s. In 129, SET was pressed at 51.55 s, released at 51.65 s, and camera request enabled at 51.71 s. These timestamps are CAN batch times relative to each file. The old abstract policy required ECU engagement before physical request release, making a normal SET-then-ACK sequence impossible. The test-only policy now supports a pending independently verified ACK after release, with a synthetic 500 ms test window and explicit timeout/override cancellation. Tests use the 60 and 100 ms observed request delays as hypothetical ACK timing, but never equate camera request with a verified ECU ACK. There is no runtime integration or change to Panda forwarding/TX, model selection or longitudinal ownership. The window is not a calibrated production safety limit.
