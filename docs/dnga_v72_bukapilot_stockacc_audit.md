# BukaPilot staging reference — V7.2 stock longitudinal compatibility audit

Status: offline reference and regression coverage only. Not a road release. No host actuation or forwarding changes.

Upstream source: https://github.com/kommuai/bukapilot/blob/staging/opendbc_repo/opendbc/safety/modes/dnga.h
Inspected blob SHA: 90dc805a8aef38e268aa236327360894b13bbca0

Upstream tests: https://github.com/kommuai/bukapilot/blob/staging/opendbc_repo/opendbc/safety/tests/test_dnga.py
Upstream framework: https://github.com/kommuai/bukapilot/blob/staging/opendbc_repo/opendbc/safety/safety.h

## Findings

- Upstream sets controls_allowed true at init and on RX; the supplied test explicitly checks this behavior. It is not an independent steering engagement gate.
- The upstream TX allowlist includes steering, longitudinal commands, HUD, cruise buttons and diagnostic traffic. Its payload policy primarily validates ACC requests and braking magnitude/pump consistency; the provided DNGA test module does not verify steering torque limits, steering counter integrity, or driver override for steering.
- Newer opendbc automatically blocks forwarded frames matching relay-checked TX allowlist entries. Unmodified upstream ownership is incompatible with V7.2's factory ACC: the ACC brake and command/HUD entries are subject to this rule.
- The safety_config/RxCheck interface is not source-compatible with the old Panda addr_checks and explicit forwarding hook in Dragonpilot 0.8.13.
- Upstream observes the gas signal at decimal 399 on bus 0; the existing HEV port observes raw pedal at 0x277 on bus 1. They cannot be assumed equivalent without CAN evidence.

## V7.2 requirements

Keep factory longitudinal messages unchanged; never permit host brake, acceleration, HUD replacements or cruise button injection. Keep factory steering forwarded while host steering remains locked. Preserve relay-fault TX rejection. Any future steering-only implementation requires independent engagement, driver override, integrity and calibrated torque/time limits plus physical validation of relay, heartbeat and factory AEB.

The native test now checks every upstream TX allowlist address for host rejection and camera forwarding by the V7.2 hook. This is a synthetic regression, not a physical CAN/relay test. No permissive implementation is installed.
