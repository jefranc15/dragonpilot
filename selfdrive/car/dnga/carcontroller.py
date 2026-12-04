"""V6.1 read-only OEM longitudinal experiment.

No live CAN output. Historical V6.0 lateral limiter is retained for offline
comparison only. The inherited longitudinal controller is not instantiated.
Do not use this branch on a vehicle-connected harness.
"""
from common.numpy_fast import clip

def apply_dnga_steer_torque_limits(apply_torque, apply_torque_last, driver_torque, blinker_on, LIMITS):
  reduced_torque_mult = 10 if blinker_on else 1.5
  driver_max_torque = 255 + driver_torque * reduced_torque_mult
  driver_min_torque = -255 - driver_torque * reduced_torque_mult
  max_steer_allowed = clip(driver_max_torque, 0, 255)
  min_steer_allowed = clip(driver_min_torque, -255, 0)
  apply_torque = clip(apply_torque, min_steer_allowed, max_steer_allowed)
  if apply_torque_last > 0:
    apply_torque = clip(
      apply_torque,
      max(apply_torque_last - LIMITS.STEER_DELTA_DOWN, -LIMITS.STEER_DELTA_UP),
      apply_torque_last + LIMITS.STEER_DELTA_UP,
    )
  else:
    apply_torque = clip(
      apply_torque,
      apply_torque_last - LIMITS.STEER_DELTA_UP,
      min(apply_torque_last + LIMITS.STEER_DELTA_DOWN, LIMITS.STEER_DELTA_UP),
    )
  return int(round(float(apply_torque)))



def observed_stock_values(CS, tick):
  """Copy decoded camera observations for diagnostics, never for actuation."""
  def fresh(field):
    age = tick - getattr(CS, field, -1000000)
    return 0 <= age <= 15

  brake = None
  acc = None
  if fresh("stock_acc_brake_rx_frame"):
    brake = {
      "state": CS.stock_acc_brake_state,
      "pump": CS.stock_acc_brake_pump,
      "magnitude": CS.stock_brake_mag,
    }
  if fresh("stock_acc_request_rx_frame"):
    acc = {
      "enabled": CS.stock_acc_request_enabled,
      "lead": CS.stock_acc_request_lead,
      "is_accel": CS.stock_acc_request_is_accel,
      "is_decel": CS.stock_acc_request_is_decel,
      "target_kph": CS.stock_acc_cmd,
    }
  return {"brake": brake, "acc": acc, "transmitted": False}


class CarController:
  def __init__(self, dbc_name, CP, VM):
    if CP.openpilotLongitudinalControl or not CP.dashcamOnly:
      raise RuntimeError("V6.1 OEM observation requires read-only configuration")
    self.last_steer = 0
    self.steer_rate_limited = False
    self.last_oem_observation = {"brake": None, "acc": None, "transmitted": False}

  def observe_oem(self, CS, tick):
    self.last_oem_observation = observed_stock_values(CS, tick)
    return self.last_oem_observation

  def update(
    self, enabled, active, CS, frame, actuators, pcm_cancel_cmd,
    hud_alert, left_line, right_line, lead, left_lane_depart,
    right_lane_depart, dragonconf,
  ):
    # Even direct calls cannot generate or relay vehicle commands.
    self.observe_oem(CS, getattr(CS, "v61_rx_tick", 0))
    new_actuators = actuators.copy()
    for field in ("steer", "steeringAngleDeg", "accel", "gas", "brake", "speed"):
      setattr(new_actuators, field, 0.0)
    return new_actuators, []
