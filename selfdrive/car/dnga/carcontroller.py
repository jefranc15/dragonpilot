from common.numpy_fast import clip, interp
from opendbc.can.packer import CANPacker
from selfdrive.car import make_can_msg
from selfdrive.car.dnga.dngacan import (
  create_can_steer_command,
  dnga_create_accel_command,
  dnga_create_brake_command,
  dnga_create_hud,
)
from selfdrive.car.dnga.dnga_hybrid_feedback import hybrid_brake_feedback_state, hybrid_feedback_snapshot
from selfdrive.car.dnga.longitudinal import LongitudinalController, R2_MOVING_MIN_SPEED
from selfdrive.car.dnga.values import BrakeState, DBC, CarControllerParams
from selfdrive.car.dnga.stock_release_observer import compare as compare_stock_release
from selfdrive.swaglog import cloudlog

try:
  from common.features import Features
except ImportError:

  class Features:
    def has(self, feature_name):
      return False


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


class CarController:
  def __init__(self, dbc_name, CP, VM):
    raise RuntimeError('V6.2-R3 offline review only: vehicle controller disabled')
    self.last_steer = 0
    self.steer_rate_limited = False
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(DBC[CP.carFingerprint]["pt"])
    f = Features()
    self.need_clear_engine = f.has("ClearCode")
    self.stock_ldw = False
    self.longitudinal = LongitudinalController()

  def _apply_brake_propulsion_interlock(self, command, CS, frame):
    """Final physical-brake acceleration veto for the selected controller.

    0x275 brake request plus 0x08C friction remain a hard physical-braking
    acceleration veto. Raw torque request/actual channels have no authority.
    """
    feedback = hybrid_feedback_snapshot(CS, frame)
    fresh, physical_braking = hybrid_brake_feedback_state(feedback)

    if command.brake_state == BrakeState.HOLD:
      # Preserve the inherited confirmed-standstill HOLD mode bits and target.
      return command

    hydraulic = command.brake_state in (BrakeState.BRAKING, BrakeState.CREEPING)
    release_pump = command.pump < 0.0

    # One controller object retains the historical low-speed SNG logic.
    # Only its authorized moving-brake/release phase owns a below-vEgo
    # 0x273 target. All SNG/CREEPING/low-speed commands keep the original
    # neutral hydraulic target at current speed.
    moving_brake_phase = (
      CS.out.vEgo >= R2_MOVING_MIN_SPEED
      and not CS.out.standstill
      and not self.longitudinal.sng_armed
      and not self.longitudinal.stop_hold
      and self.longitudinal.sng_release_count == 0
      and (self.longitudinal.r2_moving or frame < self.longitudinal.r2_release_until_frame)
    )

    if physical_braking:
      # Brake-specific 0x275 / 0x08C feedback blocks renewed propulsion.
      self.longitudinal.handoff_pending = True
      self.longitudinal.handoff_ready_counter = 0
      self.longitudinal.kinematic_ready_counter = 0

    # Disabled commands already carry the base controller's explicit disabled
    # framing. Do not replace their target with vEgo in the release interlock.
    if not command.enabled:
      return command

    if hydraulic or release_pump:
      command.is_accel = False
      command.is_decel = True
      if not moving_brake_phase:
        # Preserve prior SNG and legacy hydraulic CAN behavior.
        command.speed = float(CS.out.vEgo)
        self.longitudinal.speed_offset = 0.0
    elif not fresh or physical_braking or self.longitudinal.handoff_pending:
      # After 0x271 releases, neutralize both 0x273 mode bits until the
      # inherited HEV handoff and brake-feedback gates allow propulsion.
      command.is_accel = False
      command.is_decel = False
      command.speed = float(CS.out.vEgo)
      self.longitudinal.speed_offset = 0.0

    return command

  def update(
    self,
    enabled,
    active,
    CS,
    frame,
    actuators,
    pcm_cancel_cmd,
    hud_alert,
    left_line,
    right_line,
    lead,
    left_lane_depart,
    right_lane_depart,
    dragonconf,
  ):
    can_sends = []
    steer_max_interp = interp(CS.out.vEgo, self.params.STEER_BP, self.params.STEER_LIM_TORQ)
    steer_max_interp = max(1.0, steer_max_interp)
    new_steer = int(round(actuators.steer * steer_max_interp))
    blinker_on = CS.out.leftBlinker != CS.out.rightBlinker
    apply_steer = apply_dnga_steer_torque_limits(
      new_steer, self.last_steer, CS.out.steeringTorqueEps, blinker_on, self.params
    )
    self.steer_rate_limited = new_steer != apply_steer and apply_steer != 0
    self.steer_rate_limited &= not CS.out.steeringPressed
    if self.need_clear_engine:
      can_sends.append(make_can_msg(2015, b"\x01\x04\x00\x00\x00\x00\x00\x00", 0))
    if frame % CarControllerParams.STEER_STEP == 0:
      steer_req = (enabled or self.stock_ldw) and CS.lkas_latch
      can_sends.append(
        create_can_steer_command(self.packer, apply_steer, steer_req, frame // CarControllerParams.STEER_STEP % 16)
      )
    command = self.longitudinal.update(enabled, CS, frame, actuators.accel, pcm_cancel_cmd, lead)
    if command is not None:
      # Diagnostic snapshot only; never feed these values back into control.
      before_interlock = None
      if frame % 20 == 0:
        try:
          before_interlock = (bool(command.enabled), bool(command.is_accel),
                              bool(command.is_decel), int(command.brake_state),
                              float(command.pump), int(command.magnitude),
                              float(command.speed))
        except Exception:
          pass
      command = self._apply_brake_propulsion_interlock(command, CS, frame)
      if frame % 20 == 0:
        # Diagnostic failures must not affect the existing command path.
        try:
          comparison = compare_stock_release(
            frame, getattr(CS, 'v61_camera_brake', None),
            getattr(CS, 'v61_camera_acc', None), command,
            hybrid_brake_feedback_state(hybrid_feedback_snapshot(CS, frame)),
            float(CS.out.vEgo), getattr(CS, 'engine_rpm_raw_037', None))
          comparison.update({
            'diagnostic_schema': 2,
            'before_interlock': before_interlock,
            'actuator_accel_request_mps2': float(actuators.accel),
            'a_ego_mps2': float(CS.out.aEgo),
            'r2_phase': getattr(self.longitudinal, 'r2_authority', None),
            'handoff_pending': bool(self.longitudinal.handoff_pending),
            'hybrid_feedback': hybrid_feedback_snapshot(CS, frame),
            'rpm_freshness_verified': False,
          })
          cloudlog.info('V61_STOCK_RELEASE_OBS %s', comparison)
        except Exception:
          pass
      can_sends.append(
        dnga_create_accel_command(
          self.packer,
          CS.cruise_speed,
          CS.out.cruiseState.available,
          command.enabled,
          command.lead,
          command.speed,
          command.is_accel,
          command.is_decel,
          CS.op_distance_val,
        )
      )
      can_sends.append(
        dnga_create_brake_command(
          self.packer, command.brake_state, command.pump, command.magnitude, frame // CarControllerParams.ACC_STEP % 8
        )
      )
      can_sends.append(
        dnga_create_hud(
          self.packer,
          CS.out.cruiseState.available and CS.lkas_latch,
          enabled,
          left_line,
          right_line,
          self.stock_ldw,
          CS.stock_fcw,
          CS.stock_aeb,
          CS.stock_adas_frontDepartureHUD,
          CS.stock_lkc_off,
          CS.stock_fcw_off,
        )
      )
    self.last_steer = apply_steer
    new_actuators = actuators.copy()
    new_actuators.steer = apply_steer / steer_max_interp
    return (new_actuators, can_sends)
