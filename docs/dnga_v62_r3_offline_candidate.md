# V6.2 R3 offline design review — NOT FOR VEHICLE USE

Base: V6.2-D1 runtime diagnostics. This branch is deliberately non-operational on a vehicle. It sets openpilotLongitudinalControl false and refuses CarController construction. This is not a validated stock longitudinal mode. Do not boot this branch on a vehicle or flash Panda from it.

The native longitudinal_v62_review module is a dimensionless, non-transmitting reference model for READY preparation, independent BRAKING reference tracking and RELEASE recovery after abstract completion and valid feedback. It does not compute an actual ACC_CMD, brake magnitude, motor torque, CAN packet, or physical ECU release criterion. It is not imported by the runtime controller. The inherited controller logic is unchanged and blocked. No physical ECU validation has been performed.

Synthetic tests exercise reference selection, missing data, disengagement and release conditions. They do not establish actual braking performance or vehicle safety. Developer review must define and validate the real actuator semantics separately.
