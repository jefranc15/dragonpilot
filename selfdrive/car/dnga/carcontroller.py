import json
from math import isfinite

from common.numpy_fast import clip, interp
from opendbc.can.packer import CANPacker
from selfdrive.car.dnga.dngacan import (
  create_can_steer_command,
  dnga_create_accel_command,
  dnga_create_brake_command,
  dnga_create_hud,
)
from selfdrive.car.dnga.dnga_hybrid_feedback import hybrid_brake_feedback_state, hybrid_feedback_snapshot
from selfdrive.car.dnga.longitudinal import (
  LongitudinalController,
  R2_MOVING_MIN_SPEED,
  R2_TARGET_GAP_MAX_KPH,
  V63_RECOVERY_EPS_KPH,
  V63_RECOVERY_STEP_KPH,
  V62_TARGET_HORIZON_S,
)
from selfdrive.car.dnga.values import BrakeState, DBC, CarControllerParams
from selfdrive.car.dnga.longitudinal_v50_legacy import LongitudinalCommand
from selfdrive.car.dnga.stock_release_observer import compare as compare_stock_release
from selfdrive.swaglog import cloudlog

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
    self.last_steer = 0
    self.steer_rate_limited = False
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(DBC[CP.carFingerprint]["pt"])
    self.stock_ldw = False
    self.longitudinal = LongitudinalController()
    self.v62_last_log_signature = None
    self.v62_log_error_reported = False

  @staticmethod
  def _neutral_longitudinal_fallback(enabled, active, CS, pcm_cancel_cmd):
    """Keep blocked camera replacement IDs alive without granting propulsion."""
    session_continuity = bool(
      enabled
      and (active or CS.out.gasPressed)
      and CS.out.cruiseState.enabled
      and CS.out.canValid
      and not pcm_cancel_cmd
      and not CS.out.brakePressed
    )
    if session_continuity:
      return LongitudinalCommand(
        True, False, float(CS.out.vEgo), False, False,
        BrakeState.READY, 0.0, 200,
      )
    return LongitudinalCommand(
      False, False, 0.0, False, False,
      BrakeState.DISABLED, 0.0, 200,
    )

  def _remember_sent_reference(self, command, CS, accel_data):
    """Remember the packed candidate target. This is not an ECU acknowledgement."""
    moving = bool(command.enabled and CS.out.canValid and
                  not CS.out.standstill and isfinite(CS.out.vEgo) and
                  CS.out.vEgo >= R2_MOVING_MIN_SPEED and
                  not getattr(CS.out, "gasPressed", False) and
                  not getattr(CS.out, "brakePressed", False) and
                  not self.longitudinal.sng_armed and
                  not self.longitudinal.stop_hold and
                  self.longitudinal.sng_release_count == 0)
    # Carry the encoded reference across a moving -> low speed transition
    # only for a continuous 0x21 cycle. HOLD and CREEPING stay independent.
    carry = (command.enabled and CS.out.canValid and not CS.out.standstill
             and command.brake_state == BrakeState.BRAKING
             and not (CS.out.gasPressed or CS.out.brakePressed)
             and (moving or self.longitudinal.boundary_target is not None))
    self.longitudinal.boundary_target = (int.from_bytes(bytes(accel_data)[2:4], 'big') / 360.
                                         if carry and len(accel_data) == 8 else None)
    if not moving or len(accel_data) != 8:
      self.longitudinal.v66_last_sent_reference_mps = None
      self.longitudinal.v66_last_sent_was_braking = False
      return
    # ACC_CMD is unsigned big-endian hundredths of a km/h at bytes 2-3.
    sent_speed = int.from_bytes(bytes(accel_data)[2:4], "big") / 360.0
    self.longitudinal.v66_last_sent_reference_mps = sent_speed
    self.longitudinal.v66_last_sent_was_braking = command.brake_state == BrakeState.BRAKING
    self.longitudinal.v62_command_reference_mps = sent_speed
    gap_kph = max(0.0, (float(CS.out.vEgo) - sent_speed) * 3.6)
    self.longitudinal.v62_applied_gap_kph = gap_kph
    if self.longitudinal.v63_recovery_active:
      self.longitudinal.v63_recovery_reference_mps = sent_speed
      self.longitudinal.v62_release_reference_mps = sent_speed
      self.longitudinal.v63_recovery_complete = gap_kph <= V63_RECOVERY_EPS_KPH
      self.longitudinal.r2_gap_kph = gap_kph
    elif command.brake_state == BrakeState.BRAKING and self.longitudinal.r2_moving:
      self.longitudinal.v62_cycle_reference_mps = sent_speed
      self.longitudinal.v62_release_reference_mps = sent_speed
      self.longitudinal.r2_gap_kph = gap_kph

  def _apply_brake_propulsion_interlock(self, command, CS, frame):
    """Final physical-brake acceleration veto for the selected controller.

    0x275 brake request plus 0x08C friction remain a hard physical-braking
    acceleration veto. The controller also checks four raw observations
    during handoff. The limited candidate is for offline evaluation only.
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
      and (self.longitudinal.r2_moving or self.longitudinal.v63_recovery_active or
           frame < self.longitudinal.r2_release_until_frame)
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

    if hydraulic:
      command.is_accel = False
      command.is_decel = True
      if not moving_brake_phase:
        # Preserve prior SNG and legacy hydraulic CAN behavior.
        command.speed = float(CS.out.vEgo)
        self.longitudinal.speed_offset = 0.0
    elif release_pump:
      if moving_brake_phase and self.longitudinal.v63_recovery_active:
        # Stock-like controlled non-neutral framing during the moving
        # release-pump tail: ACCEL mode with a target <= vEgo.  The
        # positive-propulsion veto lives in the longitudinal state
        # (speed_offset=0, ramp_ready=False), not in the 0x273 mode bits.
        command.is_accel = True
        command.is_decel = False
        command.speed = min(command.speed, float(CS.out.vEgo))
      else:
        # Preserve historical low-speed/SNG release behavior.
        command.is_accel = False
        command.is_decel = True
        command.speed = float(CS.out.vEgo)
        self.longitudinal.speed_offset = 0.0
    elif not fresh or physical_braking or self.longitudinal.handoff_pending:
      # After 0x271 releases, use stock-like controlled non-neutral framing
      # (ACCEL mode, target <= vEgo) instead of an open-ended neutral hold.
      # The positive-propulsion veto remains in the longitudinal state.
      command.is_accel = True
      command.is_decel = False
      if not (moving_brake_phase and self.longitudinal.v63_recovery_active):
        command.speed = float(CS.out.vEgo)
      self.longitudinal.speed_offset = 0.0

    # A post-brake reference must not chase an unexplained rise beyond SET.
    # Apply this after the mode interlock so READY preparation and the pump
    # tail share the same boundary.  Keep the existing 10.7 km/h maximum
    # reference gap if SET changes suddenly while a cycle is in progress.
    # Framing stays ACCEL (controlled non-neutral); only the target is bounded.
    if (moving_brake_phase and not hydraulic and
        self.longitudinal.v63_recovery_active and self.longitudinal.handoff_pending and
        CS.out.canValid and isfinite(CS.out.cruiseState.speed) and
        CS.out.cruiseState.speed > 0.0 and isfinite(CS.out.vEgo) and
        CS.out.vEgo > CS.out.cruiseState.speed):
      floor = max(0.0, CS.out.vEgo - R2_TARGET_GAP_MAX_KPH / 3.6)
      command.speed = min(command.speed, max(CS.out.cruiseState.speed, floor))

    previous = getattr(self.longitudinal, 'boundary_target', None)
    if (previous is not None and command.brake_state == BrakeState.BRAKING
        and not CS.out.standstill and not (CS.out.gasPressed or CS.out.brakePressed)):
      floor = max(0., CS.out.vEgo - R2_TARGET_GAP_MAX_KPH / 3.6)
      command.speed = max(floor, min(command.speed, previous + V63_RECOVERY_STEP_KPH / 3.6))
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
    motion=None,
  ):
    # Live test path: build candidate CAN and return it to the car interface.
    self.last_candidate = ()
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
    if frame % CarControllerParams.STEER_STEP == 0:
      steer_req = bool(enabled and active and CS.out.canValid and CS.lkas_latch
                       and not pcm_cancel_cmd and not CS.out.brakePressed)
      can_sends.append(
        create_can_steer_command(self.packer, apply_steer, steer_req, frame // CarControllerParams.STEER_STEP % 16)
      )
      self.last_steer = apply_steer if steer_req else 0
    command = self.longitudinal.update(enabled, CS, frame, actuators.accel, pcm_cancel_cmd, lead,
                                       active=active, motion=motion)
    # The panda blocks the factory copies of 0x273/0x271/0x274, so every
    # scheduled ACC slot must carry a replacement even if V11 rejects motion.
    # Keep session continuity separate from propulsion authorization.
    neutral_fallback = False
    if command is None and frame % CarControllerParams.ACC_STEP == 0:
      neutral_fallback = True
      command = self._neutral_longitudinal_fallback(
        enabled, active, CS, pcm_cancel_cmd,
      )
    if command is not None:
      # Diagnostic snapshot only; never feed these values back into control.
      before_interlock = None
      try:
        before_interlock = (bool(command.enabled), bool(command.is_accel),
                            bool(command.is_decel), int(command.brake_state),
                            float(command.pump), int(command.magnitude),
                            float(command.speed))
      except Exception:
        pass
      command = self._apply_brake_propulsion_interlock(command, CS, frame)

      accel_can = dnga_create_accel_command(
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
      brake_can = dnga_create_brake_command(
        self.packer, command.brake_state, command.pump, command.magnitude,
        frame // CarControllerParams.ACC_STEP % 8,
      )
      hud_can = dnga_create_hud(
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
      can_sends.extend((accel_can, brake_can, hud_can))
      if neutral_fallback:
        # A rejected slot cannot become the reference for a future accepted
        # brake/propulsion cycle. Preserve the independent bounded recovery
        # observation but break sent-target continuity.
        self.longitudinal.boundary_target = None
        self.longitudinal.v66_last_sent_reference_mps = None
        self.longitudinal.v66_last_sent_was_braking = False
      else:
        self._remember_sent_reference(command, CS, accel_can[2])

      log_signature = (
        getattr(self.longitudinal, 'v62_phase', None),
        int(command.brake_state),
        round(float(command.pump), 2),
        bool(command.is_accel),
        bool(command.is_decel),
      )
      # Raw CAN remains in the rlog at native frequency. Keep the joined
      # controller/feedback summary at 5 Hz plus state transitions. This gives
      # four periodic observations inside the 0.8 s release window without
      # overwhelming logMessage storage.
      log_due = frame % 20 == 0 or log_signature != self.v62_last_log_signature
      self.v62_last_log_signature = log_signature
      if log_due and motion is not None:
        # Diagnostic failures must not affect the existing command path.
        try:
          feedback_snapshot = hybrid_feedback_snapshot(CS, frame)
          feedback_state = hybrid_brake_feedback_state(feedback_snapshot)
          rpm_age = frame - int(getattr(CS, 'engine_rpm_rx_frame_037', -1000000))
          gas_age = frame - int(getattr(CS, 'gas_rx_frame_277', -1000000))
          rpm_fresh = 0 <= rpm_age <= 25
          gas_fresh = 0 <= gas_age <= 25
          rpm = getattr(CS, 'engine_rpm_raw_037', None) if rpm_fresh else None
          comparison = compare_stock_release(
            frame, getattr(CS, 'v61_camera_brake', None),
            getattr(CS, 'v61_camera_acc', None), command,
            feedback_state, float(CS.out.vEgo), rpm)
          comparison.update({
            'diagnostic_schema': 6,
            'candidate': 'v11.0',
            'before_interlock': before_interlock,
            'can_candidates_generated': bool(can_sends),
            'can_candidate_count': len(can_sends),
            'neutral_fallback': neutral_fallback,
            'motion_reason': motion.reason,
            'motion_mps2': motion.accel,
            'plan_stamp': motion.stamp,
            'radar_stamp': motion.radar_stamp,
            'plan_model_stamp': motion.model_stamp,
            'radar_model_stamp': motion.radar_model_stamp,
            'plan_near_mps2': motion.plan_accel,
            'pid_p_i_feedforward': motion.pid_terms,
            'observed_lead_index': motion.lead_index,
            'matched_lead': bool(motion.has_lead),
            'lead_distance_m': motion.distance,
            'lead_relative_mps': motion.relative,
            'set_speed_mps': float(CS.out.cruiseState.speed),
            'encoded_target_kph': int.from_bytes(bytes(accel_can[2])[2:4], 'big') / 100.,
            'restart_state': self.longitudinal.restart_state,
            'restart_independent_samples': self.longitudinal.restart_count,
            'restart_limited': self.longitudinal.restart_limited,
            'entry_confirmations': self.longitudinal.r2_normal_reentry_counter,
            'actuator_accel_request_mps2': float(actuators.accel),
            'a_ego_mps2': float(CS.out.aEgo),
            'r2_phase': getattr(self.longitudinal, 'r2_authority', None),
            'v62_phase': getattr(self.longitudinal, 'v62_phase', None),
            'v62_reference_reason': getattr(self.longitudinal, 'v62_reference_reason', None),
            'v62_target_horizon_s': V62_TARGET_HORIZON_S,
            'v62_plan_reference_mps': getattr(self.longitudinal, 'v62_plan_reference_mps', None),
            'v62_command_reference_mps': getattr(self.longitudinal, 'v62_command_reference_mps', None),
            'v62_release_reference_mps': getattr(self.longitudinal, 'v62_release_reference_mps', None),
            'v62_planner_gap_kph': getattr(self.longitudinal, 'v62_planner_gap_kph', None),
            'v62_legacy_gap_kph': getattr(self.longitudinal, 'v62_legacy_gap_kph', None),
            'v62_stock_gap_kph': getattr(self.longitudinal, 'v62_stock_gap_kph', None),
            'v62_applied_gap_kph': getattr(self.longitudinal, 'v62_applied_gap_kph', None),
            'v62_active_cycle': bool(getattr(self.longitudinal, 'v62_active_cycle', False)),
            'v62_ready_prepare_active': bool(getattr(
              self.longitudinal, 'v62_ready_prepare_active', False)),
            'v62_ready_prepare_fraction': getattr(
              self.longitudinal, 'v62_ready_prepare_fraction', None),
            'v62_reference_strength': getattr(
              self.longitudinal, 'v62_reference_strength', None),
            'v62_cycle_reference_mps': getattr(
              self.longitudinal, 'v62_cycle_reference_mps', None),
            'v62_reference_clamped': bool(getattr(
              self.longitudinal, 'v62_reference_clamped', False)),
            'plan_source': getattr(self.longitudinal, 'plan_source', None),
            'plan_age_frames': getattr(self.longitudinal, 'v62_plan_age_frames', None),
            'plan_speed_count': len(getattr(self.longitudinal, 'plan_speeds', ())),
            'apply_brake_normalized': float(getattr(self.longitudinal, 'apply_brake', 0.0)),
            'handoff_pending': bool(self.longitudinal.handoff_pending),
            'v63_recovery_active': bool(getattr(
              self.longitudinal, 'v63_recovery_active', False)),
            'v63_recovery_complete': bool(getattr(
              self.longitudinal, 'v63_recovery_complete', False)),
            'v63_recovery_reference_mps': getattr(
              self.longitudinal, 'v63_recovery_reference_mps', None),
            'v63_propulsion_feedback_fresh': bool(getattr(
              self.longitudinal, 'v63_propulsion_feedback_fresh', False)),
            'v63_propulsion_feedback_clear': bool(getattr(
              self.longitudinal, 'v63_propulsion_feedback_clear', False)),
            'v63_propulsion_feedback_positive': bool(getattr(
              self.longitudinal, 'v63_propulsion_feedback_positive', False)),
            'r2_overspeed_counter': int(getattr(self.longitudinal, 'r2_overspeed_counter', 0)),
            'r2_overspeed_brake_active': bool(getattr(
              self.longitudinal, 'r2_overspeed_brake_active', False)),
            'v66_urgent_reason': getattr(self.longitudinal, 'v66_urgent_reason', None),
            'v66_fast_preview': bool(getattr(self.longitudinal, 'v66_fast_preview', False)),
            'v66_last_sent_reference_mps': getattr(
              self.longitudinal, 'v66_last_sent_reference_mps', None),
            'v66_preview_entry_counter': int(getattr(
              self.longitudinal, 'r2_preview_entry_counter', 0)),
            'v66_weak_demand_counter': int(getattr(
              self.longitudinal, 'r2_weak_demand_counter', 0)),
            'hybrid_feedback': feedback_snapshot,
            'rpm_age_frames': rpm_age,
            'rpm_fresh': rpm_fresh,
            'gas_raw_277': int(getattr(CS, 'gas_raw_277', 0)) if gas_fresh else None,
            'gas_age_frames': gas_age,
            'gas_fresh': gas_fresh,
            'driver_brake_pressed': bool(CS.out.brakePressed),
            'driver_gas_pressed': bool(CS.out.gasPressed),
            'cruise_set_speed_mps': float(CS.cruise_speed),
            'candidate_0x273_hex': bytes(accel_can[2]).hex(),
            'candidate_0x271_hex': bytes(brake_can[2]).hex(),
          })
          cloudlog.info(
            'DNGA_V11_CANDIDATE %s',
            json.dumps(comparison, sort_keys=True, separators=(',', ':')),
          )
        except Exception as exc:
          if not self.v62_log_error_reported:
            self.v62_log_error_reported = True
            try:
              cloudlog.warning('V62_R4_ECU_FEEDBACK_ERROR %r', exc)
            except Exception:
              pass
    self.last_candidate = tuple(can_sends)
    new_actuators = actuators.copy()
    new_actuators.steer = (
      self.last_steer / steer_max_interp
      if enabled and active else 0.
    )
    new_actuators.accel = (
      float(actuators.accel)
      if command is not None and command.enabled and not neutral_fallback else 0.
    )
    return new_actuators, can_sends

