"""Read-only DNGA camera observations. Never constructs or transmits CAN."""
from selfdrive.car.dnga.stock_acc_decode import dnga_rx_checksum_valid


def observe_brake_transition(dat):
  """0x20 is observed during ACC deactivation; exact ECU meaning unknown."""
  if not dnga_rx_checksum_valid(0x271, dat):
    return None
  dat = bytes(dat)
  if dat[1] != 0x20:
    return None
  return {
    "state": 0x20,
    "classification": "observed_deactivation_transition_unconfirmed",
    "pump_raw_signed": int.from_bytes(dat[3:4], "big", signed=True),
    "magnitude_raw": int.from_bytes(dat[4:6], "big"),
    "payload_hex": dat.hex(),
  }


def observe_factory_hud(dat):
  """Decode recorded DBC fields for comparison only, not HUD reconstruction."""
  if not dnga_rx_checksum_valid(0x274, dat):
    return None
  dat = bytes(dat)
  return {
    "lkas_set": bool(dat[2] & 0x08),
    "lkas_engaged": bool(dat[3] & 0x40),
    "left_lane": bool(dat[4] & 0x10),
    "right_lane": bool(dat[4] & 0x04),
    "hold_warning": bool(dat[2] & 0x04),
    "aeb_alarm": bool(dat[1] & 0x01),
    "aeb_brake": bool(dat[2] & 0x80),
    "front_depart": bool(dat[1] & 0x02),
    "fcw_disable": bool(dat[3] & 0x10),
  }


def fresh_hud(hud, rx_frame, frame):
  if hud is None or not 0 <= frame - rx_frame <= 15:
    return None
  return dict(hud)


def lateral_observation(enabled, active, latch, request, limited_torque,
                        op_left, op_right, factory_hud):
  """Host intent and encoder input, not Panda/EPS acknowledgment."""
  return {
    "op_enabled": bool(enabled),
    "op_active": bool(active),
    "lkas_latch": bool(latch),
    "host_steer_request": None if request is None else bool(request),
    "host_encoded_torque": None if request is None else (
      -int(limited_torque) if request else 0),
    "op_left_lane": bool(op_left),
    "op_right_lane": bool(op_right),
    "factory_hud": factory_hud,
  }
