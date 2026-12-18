"""DNGA V6.6 handoff and brake re-entry candidate on the V6.0 R2 brake policy.

This is a single stateful controller. It inherits the existing DNGA
longitudinal session/lead/stop-and-go/handoff handling. V6.6 coordinates the
normal moving 0x273 reference across READY, BRAKING and RELEASE, and permits
bounded 0x271 re-entry after a confirmed post-brake overspeed. The V5.0
coast-first arbitration is not invoked while R2 owns moving braking.

This source is for a controlled ECU-feedback test. It is not proof of physical
braking, regenerative allocation, ECU acceptance, or road safety.
"""
from collections import deque
from copy import copy
from math import isfinite

from common.numpy_fast import clip, interp
from selfdrive.config import Conversions as CV
from selfdrive.car.dnga.longitudinal_v50_legacy import (
  BrakeRequest, curve_brake_cap,
  high_speed_brake_cap, low_speed_brake_cap,
  stop_guard_brake_cap,
)
from selfdrive.car.dnga.longitudinal_kinematic_guard import LongitudinalController as BaseLongitudinalController
from selfdrive.car.dnga.values import BrakeState, LongitudinalParams as P

R2_MOVING_MIN_SPEED = P.CURVE_HYDRAULIC_MIN_SPEED  # 5.6 m/s; below this use unmodified V5.0 SNG.
R2_FIRST_BRAKE = 0.08                        # Initial ordinary BRAKING = 0x04C0 (1216).
R2_SOURCE_BRIDGE_FRAMES = 50                # Maximum 0.50 s at 100 Hz.
R2_NORMAL_REENTRY_FRAMES = 20               # 0.20 s post-release normal reentry cooldown.
R2_NORMAL_REENTRY_CONFIRM_COUNT = 2         # Two positive 20 Hz samples after cooldown.
R2_NORMAL_REENTRY_MIN_DEMAND = 0.08         # Ignore tiny demand during moving release.
R2_HOLD_MOTION_SAMPLE_COUNT = 6             # Require an independent distance trend at standstill.
R2_HOLD_MIN_DISTANCE_INCREASE = 0.15        # Meters; confirmation, not lead identity proof.
R2_HOLD_MAX_DISTANCE_STEP = 0.50           # Reject abrupt radar track jumps.
R2_RELEASE_FRAMES = 80                      # 16 x 20 Hz READY frames (0.8 s; ECU response unvalidated).
R2_TARGET_GAP_MAX_KPH = 10.7
R2_GAP_STEP_UP_KPH = 0.18
R2_GAP_STEP_DOWN_KPH = 0.35
# C2/C3 evaluated this 0.35 km/h per 50 ms recovery rate.  V6.3 applies it
# only after a moving 0x271 brake cycle, with both 0x273 mode bits neutral.
V63_RECOVERY_STEP_KPH = R2_GAP_STEP_DOWN_KPH
V63_RECOVERY_EPS_KPH = 0.05
R2_OVERSPEED_CONFIRM_COUNT = 3           # 0.15 s at the 20 Hz ACC command rate.
R2_OVERSPEED_MIN_PID = -0.25              # Require downstream speed error as well as SET error.
R2_OVERSPEED_MIN_AEGO = 0.10              # Only enter while still accelerating.
R2_OVERSPEED_MAX_WHEEL_ERROR = 0.50       # Reject a filtered/raw speed disagreement.
R2_OVERSPEED_REQUEST_MAX = 0.20          # Bounded corrective request; speed/guard ceilings still apply.
R2_OVERSPEED_EXIT_MARGIN = 0.0           # Complete one correction at SET, then allow re-arming.
# Fitted to checksum-valid OEM bus-2 0x271/0x273 and CarState observations.
# 1,047 BRAKING frames (8 Nov + 4 older rlogs), 8-80 km/h, 0.08-0.87
# encoded strength. Mean absolute OEM ACC gap fit error: ~0.221 km/h.
R2_STOCK_GAP_INTERCEPT = -0.31592604
R2_STOCK_GAP_STRENGTH = 7.01016383
R2_STOCK_GAP_SPEED = 0.03393986
R2_STOCK_GAP_MIN_SPEED_KPH = 8.0
R2_STOCK_GAP_MAX_SPEED_KPH = 80.0
# Gentler normal mode: 85% of the OEM commanded speed offset.
# Preserve the full fitted offset for urgent/critical braking.
R2_COMFORT_GAP_FACTOR = 0.85
# On positive OEM 0x271 strength changes, median step was 0.02 per
# 50-ms message. Use 75% of that (+0.015) for R2 normal comfort ramps.
# Original V5.0 filter, governor, caps and urgent escalation remain in force.
R2_STOCK_NORMAL_STEP = 0.020
R2_COMFORT_NORMAL_STEP = 0.75 * R2_STOCK_NORMAL_STEP

# V6.2-R4 keeps the recorded 0.45 s planner reference for diagnostics only.
# The supplied replay showed that using it as a one-sided minimum gap would
# neutralize 84.1% of recorded V6.0 BRAKING samples. DP 0.8.13 publishes 17
# speed points over the first 2.5 s at these model time indices. Requiring the
# exact shape keeps READY preparation and diagnostics scoped to the schema
# evaluated in the supplied replay; the value itself has no actuator authority.
V62_TARGET_HORIZON_S = 0.45
V62_PLAN_TIMES = tuple(10.0 * ((index / 32.0) ** 2) for index in range(17))
V62_PLAN_MAX_AGE_FRAMES = 10  # Match the 100 ms backward alignment used by the supplied replay.
V62_READY_PREPARE_MIN_DEMAND = 0.01  # Half the inherited hydraulic deadband; reject smaller noise.


def v62_plan_reference_mps(speeds):
  """Return the diagnostic 0.45 s planner speed, or None when invalid."""
  try:
    values = tuple(float(value) for value in speeds)
  except Exception:
    return None
  if len(values) != len(V62_PLAN_TIMES):
    return None
  if any(not isfinite(value) or value < 0.0 for value in values):
    return None
  return float(interp(V62_TARGET_HORIZON_S, V62_PLAN_TIMES, values))


def r2_brake_cap(v_ego, *, curve, guard_active):
  """Keep brake authority independent of moving lead urgency.

  Demand and the rate limiter still determine the requested brake index.
  Curve and stop-guard envelopes, and the absolute speed ceilings, remain.
  """
  if curve:
    return curve_brake_cap(v_ego)
  if guard_active:
    return stop_guard_brake_cap(v_ego)
  return min(P.STOP_BRAKE_MAX, P.URGENT_BRAKE_MAX,
             low_speed_brake_cap(v_ego), high_speed_brake_cap(v_ego))


def r2_stock_acc_gap_kph(v_kph, brake_strength):
  """OEM command fit; not actual braking acceleration or regen torque.

  Use only the sampled speed/strength envelope; clamp rather than extrapolate.
  No new hydraulic authority or physical-response estimate is inferred.
  """
  v_kph = max(0.0, float(v_kph))
  if v_kph <= 0.0:
    return 0.0
  fit_speed = clip(v_kph, R2_STOCK_GAP_MIN_SPEED_KPH, R2_STOCK_GAP_MAX_SPEED_KPH)
  fit_strength = clip(float(brake_strength), 0.08, P.STOP_BRAKE_MAX)
  return max(0.0, min(v_kph, R2_TARGET_GAP_MAX_KPH,
                      R2_STOCK_GAP_INTERCEPT +
                      R2_STOCK_GAP_STRENGTH * fit_strength +
                      R2_STOCK_GAP_SPEED * fit_speed))


def r2_acc_gap_kph(v_kph, brake_strength, urgent=False):
  """Milder normal 0x273 target; never attenuate urgent/critical cases."""
  oem_gap = r2_stock_acc_gap_kph(v_kph, brake_strength)
  factor = 1.0 if urgent else R2_COMFORT_GAP_FACTOR
  return max(0.0, min(float(v_kph), R2_TARGET_GAP_MAX_KPH, factor * oem_gap))


class LongitudinalController(BaseLongitudinalController):
  """One DNGA longitudinal instance with inherited historical SNG state.

  Only authorized moving-brake decisions are specialized here; the original
  low-speed/HOLD/CREEPING methods operate on this same controller object.
  """

  def __init__(self):
    super().__init__()

  def _reset(self, frame, a_ego):
    super()._reset(frame, a_ego)
    self.r2_moving = False
    self.r2_release_until_frame = frame
    self.r2_gap_kph = 0.0
    self.r2_bridge_since_frame = -1000000
    self.r2_last_authorized_source = ""
    self.r2_last_turn_speed = 0.0
    self.r2_authority = "legacy"
    self.r2_normal_reentry_until_frame = frame
    self.r2_normal_reentry_counter = 0
    self.r2_curve_entry_counter = 0
    self.r2_hold_motion = deque(maxlen=12)
    self.r2_hold_source = ""
    self.v62_phase = "DISABLED"
    self.v62_reference_reason = "reset"
    self.v62_plan_reference_mps = None
    self.v62_command_reference_mps = None
    self.v62_release_reference_mps = None
    self.v62_plan_age_frames = 1000000
    self.v62_planner_gap_kph = 0.0
    self.v62_legacy_gap_kph = 0.0
    self.v62_stock_gap_kph = 0.0
    self.v62_applied_gap_kph = 0.0
    self.v62_active_cycle = False
    self.v62_ready_prepare_active = False
    self.v62_ready_prepare_fraction = 0.0
    self.v62_reference_strength = 0.0
    self.v62_cycle_reference_mps = None
    self.v62_prepare_reference_mps = None
    self.v62_reference_clamped = False
    self.v63_recovery_active = False
    self.v63_recovery_complete = False
    self.v63_recovery_reference_mps = None
    self.v63_propulsion_feedback_fresh = False
    self.v63_propulsion_feedback_clear = False
    self.v63_propulsion_feedback_positive = False
    self.r2_overspeed_counter = 0
    self.r2_overspeed_brake_active = False
    self.r2_overspeed_set_mps = None
    self.r2_preview_entry_counter = 0
    self.r2_preview_history = 0
    self.r2_weak_demand_counter = 0
    self.v66_last_sent_reference_mps = None
    self.v66_last_sent_was_braking = False
    self.v66_urgent_reason = "none"
    self.v66_fast_preview = False

  def _v62_observe_plan(self, frame, plan):
    """Validate and retain the replayed planner point without using it as a target."""
    self.v62_plan_age_frames = frame - int(getattr(self, "plan_frame", -1000000))
    fresh = bool(
      plan.fresh
      and 0 <= self.v62_plan_age_frames <= V62_PLAN_MAX_AGE_FRAMES
    )
    reference = (
      v62_plan_reference_mps(getattr(self, "plan_speeds", ()))
      if fresh else None
    )
    self.v62_plan_reference_mps = reference
    return reference

  @staticmethod
  def _v62_bound_reference(v_ego, candidate, previous=None):
    """Keep a moving-cycle target non-increasing inside the V6.0 gap bound."""
    v_ego = max(0.0, float(v_ego))
    candidate = max(0.0, min(v_ego, float(candidate)))
    if previous is not None:
      candidate = min(candidate, float(previous))
    minimum = max(0.0, v_ego - R2_TARGET_GAP_MAX_KPH / 3.6)
    return max(minimum, candidate)

  def _v63_recover_reference(self, v_ego):
    """Raise the neutral post-brake target at a bounded absolute rate."""
    v_ego = max(0.0, float(v_ego))
    previous = self.v63_recovery_reference_mps
    if previous is None:
      previous = self.v62_release_reference_mps
    if previous is None:
      previous = self.v62_cycle_reference_mps
    if previous is None:
      previous = v_ego
    candidate = min(v_ego, max(0.0, float(previous)) + V63_RECOVERY_STEP_KPH / 3.6)
    minimum = max(0.0, v_ego - R2_TARGET_GAP_MAX_KPH / 3.6)
    reference = max(minimum, candidate)
    self.v63_recovery_reference_mps = float(reference)
    self.v63_recovery_complete = (v_ego - reference) * 3.6 <= V63_RECOVERY_EPS_KPH
    return float(reference)

  def _update_stop_hold(self, CS, frame, session, apply_accel, plan, lead_state):
    """Retain the inherited HOLD state machine, gating *automatic* standstill
    resume on consistent radar distance movement as well as lead velocity.

    Driver pedal/cancel overrides still follow the original safety-exit path.
    A signed relative speed by itself is not adequate track-motion evidence.
    This is conservative motion plausibility, not radar object-ID validation.
    """
    gated_lead = lead_state
    if self.stop_hold and session.allowed and CS.out.standstill:
      # The car is stationary: a real departing lead should increase dRel.
      # Never use stale radar or a stale planner to auto-release HOLD.
      movement_candidate = (
        plan.fresh and plan.has_lead and lead_state.visible and lead_state.status
        and float(lead_state.speed) >= P.HOLD_RESUME_LEAD_SPEED
        and float(plan.accel) >= P.SNG_RELEASE_ACCEL
        and P.STOP_HOLD_MIN_DISTANCE <= float(lead_state.distance) <= P.STOP_HOLD_MAX_DISTANCE
        and 0 <= frame - getattr(self, "radar_frame", -1000000) <= P.RADAR_MAX_AGE_FRAMES
      )
      # _update_lead selects leadTwo only for planner source lead1.
      source = "lead1" if self.plan_source == "lead1" and self.lead1_status else "lead0"
      if not movement_candidate or (self.r2_hold_source and self.r2_hold_source != source):
        self.r2_hold_motion.clear()
      self.r2_hold_source = source if movement_candidate else ""
      if movement_candidate:
        if self.r2_hold_motion:
          prev_frame, prev_distance = self.r2_hold_motion[-1]
          if (frame - prev_frame > 10 or frame <= prev_frame or
              abs(float(lead_state.distance) - prev_distance) > R2_HOLD_MAX_DISTANCE_STEP):
            self.r2_hold_motion.clear()
        self.r2_hold_motion.append((frame, float(lead_state.distance)))
      confirmed = False
      if len(self.r2_hold_motion) >= R2_HOLD_MOTION_SAMPLE_COUNT:
        distances = [d for _, d in self.r2_hold_motion]
        positive_steps = sum(b >= a for a, b in zip(distances, distances[1:]))
        confirmed = (
          distances[-1] - distances[0] >= R2_HOLD_MIN_DISTANCE_INCREASE
          and positive_steps >= max(4, int(0.6 * (len(distances) - 1)))
        )
      if not confirmed:
        gated_lead = copy(lead_state)
        gated_lead.speed = 0.0  # Let the historical 6-update HOLD counter reset.
    else:
      self.r2_hold_motion.clear()
      self.r2_hold_source = ""

    original_hold = self.stop_hold
    result = super()._update_stop_hold(CS, frame, session, apply_accel, plan, gated_lead)
    if original_hold and not self.stop_hold:
      self.r2_hold_motion.clear()
      self.r2_hold_source = ""
    return result

  def _update_hydraulic(self, CS, frame, session, apply_accel, plan, lead_state):
    v = max(0.0, float(CS.out.vEgo))
    planner_reference = self._v62_observe_plan(frame, plan)
    self.v62_ready_prepare_active = False
    self.v62_ready_prepare_fraction = 0.0
    # All V5.0 SNG, CREEPING, HOLD, and low-speed actuator transitions use
    # the SAME inherited controller instance and its continuously maintained
    # lead, brake and hold state. No secondary low-speed controller.
    sng_domain = bool(v < R2_MOVING_MIN_SPEED or CS.out.standstill or
                      self.sng_armed or self.stop_hold or self.sng_release_count > 0)
    if sng_domain or not session.allowed:
      self.r2_overspeed_counter = 0
      self.r2_overspeed_brake_active = False
      self.r2_preview_entry_counter = 0
      self.r2_preview_history = 0
      self.r2_weak_demand_counter = 0
      self.v66_urgent_reason = "none"
      self.v66_fast_preview = False
      self.r2_moving = False
      self.r2_authority = "v50_sng_or_inactive"
      self.r2_bridge_since_frame = -1000000
      self.r2_release_until_frame = frame
      self.r2_gap_kph = 0.0
      self.r2_curve_entry_counter = 0
      self.r2_normal_reentry_counter = 0
      self.r2_normal_reentry_until_frame = frame
      self.v62_reference_strength = 0.0
      self.v62_prepare_reference_mps = None
      return super()._update_hydraulic(CS, frame, session, apply_accel, plan, lead_state)

    # R2 no longer consults V5.0's moving lead->coast->hydraulic gate, coast
    # handoff counter, normal reentry timer, or independent R2 shadow object.
    # The inherited lead_state.urgent means only that the lead has been seen
    # for three updates. It is not evidence of urgency. Keep inherited lead
    # classification unchanged for SNG, and classify moving urgency here.
    radar_age = frame - int(getattr(self, "radar_frame", -1000000))
    valid_lead_geometry = bool(
      plan.fresh and plan.has_lead and lead_state.status and
      (lead_state.visible or plan.source in ("lead0", "lead1")) and
      getattr(CS.out, "canValid", False) and
      0 <= radar_age <= P.RADAR_MAX_AGE_FRAMES and
      isfinite(lead_state.distance) and lead_state.distance > 0.0 and
      isfinite(lead_state.closing_speed) and isfinite(lead_state.ttc)
    )
    rapid_closing = bool(valid_lead_geometry and
                         lead_state.closing_speed >= P.URGENT_CLOSING_SPEED and
                         lead_state.ttc <= P.URGENT_TTC)
    emergency = bool(valid_lead_geometry and
                     lead_state.closing_speed >= P.EMERGENCY_CLOSING_SPEED and
                     lead_state.ttc <= P.EMERGENCY_TTC and
                     plan.brake >= P.EMERGENCY_PLANNER_BRAKE)
    critical = bool(valid_lead_geometry and
                    lead_state.closing_speed >= P.DECEL_GOVERNOR_CRITICAL_CLOSING and
                    lead_state.ttc <= P.DECEL_GOVERNOR_CRITICAL_TTC)
    early_strong_plan = bool(valid_lead_geometry and
                             plan.brake >= P.URGENT_PLANNER_DECEL)
    # A newly detected, fresh, rapidly closing lead may be acted on before the
    # ordinary ten-sample trust counter, with affirmative planner demand.
    lead_allowed = bool((lead_state.relevant and lead_state.status and plan.has_lead) or
                        rapid_closing or emergency or critical or early_strong_plan)
    # A tiny future acceleration dip or one-frame turn/cruise flicker must
    # not initiate hydraulic braking. Some older 0.8.13 logs expose an
    # invalid/zero visionTurnSpeed even when source=turn. In that case
    # require meaningful *near-term* OP deceleration, not just a future dip.
    curve_speed_margin = (P.CURVE_SPEED_ERROR_RELEASE
                          if self.r2_moving and self.curve_brake_active
                          else P.CURVE_SPEED_ERROR_ENTRY)
    valid_curve_target = (plan.turn_speed > 0.0
                          and v > plan.turn_speed + curve_speed_margin)
    near_term_curve_demand = (
      plan.turn_speed <= 0.0
      and getattr(self, "plan_accel", plan.accel) <= -P.CURVE_BRAKE_ENTRY
    )
    curve_candidate = bool(
      plan.curve_active and not lead_allowed
      and plan.brake >= P.CURVE_BRAKE_ENTRY
      and (valid_curve_target or near_term_curve_demand)
    )
    if curve_candidate:
      self.r2_curve_entry_counter = min(
        self.r2_curve_entry_counter + 1, P.CURVE_ENTRY_COUNT)
    else:
      self.r2_curve_entry_counter = 0
    curve_allowed = bool(
      curve_candidate and (self.r2_curve_entry_counter >= P.CURVE_ENTRY_COUNT
                           or (self.r2_moving and self.curve_brake_active))
    )
    set_speed_allowed = bool(plan.source == "cruise" and not plan.has_lead and
                             v > CS.out.cruiseState.speed + P.CRUISE_DECEL_MARGIN)
    authorized = bool(plan.fresh and (lead_allowed or curve_allowed or set_speed_allowed))

    bridge = False
    if authorized:
      self.r2_bridge_since_frame = -1000000
      self.r2_last_authorized_source = plan.source
      if curve_allowed:
        self.r2_last_turn_speed = plan.turn_speed
    elif (plan.fresh and self.r2_moving and
          self.r2_last_authorized_source in ("turn", "lead0", "lead1") and
          plan.source == "cruise" and
          plan.brake >= 0.14 and apply_accel <= -0.05 and
          float(CS.out.aEgo) >= plan.accel - 0.18 and
          (self.r2_last_authorized_source != "turn" or
           self.r2_last_turn_speed <= 0.0 or
           v > self.r2_last_turn_speed + P.CURVE_SPEED_ERROR_RELEASE)):
      if self.r2_bridge_since_frame < 0:
        self.r2_bridge_since_frame = frame
      bridge = frame - self.r2_bridge_since_frame <= R2_SOURCE_BRIDGE_FRAMES
    else:
      self.r2_bridge_since_frame = -1000000

    strong_plan = bool(plan.fresh and
                       ((apply_accel < -0.05 and plan.brake >= P.URGENT_HARD_DECEL) or
                        (lead_allowed and plan.brake >= P.URGENT_PLANNER_DECEL)))
    urgent = bool(rapid_closing or emergency or critical or strong_plan)
    self.v66_urgent_reason = ("emergency" if emergency else "critical" if critical else
                              "rapid_closing" if rapid_closing else
                              "strong_plan" if strong_plan else "none")

    raw_demand = plan.brake
    lead_lookahead_authorized = bool(
      lead_allowed
      and lead_state.closing_speed >= P.LEAD_LOOKAHEAD_MIN_CLOSING
      and lead_state.ttc <= P.LEAD_LOOKAHEAD_MAX_TTC
    )
    # A rapidly closing lead with affirmative preview must not wait for the
    # mild-preview filter, even when the emergency TTC boundary is not met.
    self.v66_fast_preview = bool(valid_lead_geometry and lead_lookahead_authorized and
                                 lead_state.closing_speed >= P.URGENT_CLOSING_SPEED and
                                 plan.lead_lookahead_brake > P.DECEL_DEADBAND)
    if lead_lookahead_authorized:
      # Legitimate early lead braking remains controlled by the forward OP
      # plan, not by a momentary downstream PID/planner disagreement.
      raw_demand = max(raw_demand,
                       min(P.LEAD_LOOKAHEAD_TARGET_CAP, plan.lead_lookahead_brake))
    if (lead_allowed and apply_accel < 0.0 and
        raw_demand > P.DECEL_DEADBAND):
      # PID may scale a REAL planned/lead-lookahead brake; it cannot create
      # hydraulic authority while the planner and its future points are positive.
      pid_extra = max(0.0, -apply_accel - plan.brake)
      raw_demand += min(P.PID_BRAKE_ALLOWANCE, P.PID_BRAKE_BLEND * pid_extra)
    demand = raw_demand if authorized or bridge else 0.0

    # A post-brake HEV surge can outrun the PID target while the short-term
    # planner trajectory still asks for positive acceleration. In that case
    # the normal lead lookahead cannot re-enter braking until it turns negative.
    # This narrowly scoped SET guard requires consistent wheel speed, a fresh
    # trusted plan/lead and sustained acceleration above an unchanged SET. It
    # never authorizes a generic e2e or unrelated no-lead braking request.
    set_speed = float(CS.out.cruiseState.speed)
    wheel_speed = float(getattr(CS.out, "vEgoRaw", float("nan")))
    speed_valid = bool(getattr(CS.out, "canValid", False) and
                       isfinite(wheel_speed) and abs(wheel_speed - v) <= R2_OVERSPEED_MAX_WHEEL_ERROR and
                       isfinite(set_speed) and set_speed > 0.0)
    set_changed = (self.r2_overspeed_set_mps is not None and
                   abs(self.r2_overspeed_set_mps - set_speed) > 0.05)
    if set_changed:
      self.r2_overspeed_counter = 0
      self.r2_overspeed_brake_active = False
    self.r2_overspeed_set_mps = set_speed
    overspeed_context = bool(session.allowed and plan.fresh and speed_valid and
                             plan.source in ("cruise", "lead0", "lead1") and
                             (lead_allowed if plan.has_lead else plan.source == "cruise") and
                             (self.v63_recovery_active or self.r2_overspeed_brake_active))
    if self.r2_overspeed_brake_active:
      self.r2_overspeed_brake_active = bool(
        overspeed_context and v > set_speed + R2_OVERSPEED_EXIT_MARGIN)
    elif (not set_changed and overspeed_context and self.handoff_pending and
          v > set_speed + P.CRUISE_DECEL_MARGIN and
          apply_accel <= R2_OVERSPEED_MIN_PID and
          float(CS.out.aEgo) >= R2_OVERSPEED_MIN_AEGO):
      self.r2_overspeed_counter = min(self.r2_overspeed_counter + 1, R2_OVERSPEED_CONFIRM_COUNT)
      self.r2_overspeed_brake_active = self.r2_overspeed_counter >= R2_OVERSPEED_CONFIRM_COUNT
    else:
      self.r2_overspeed_counter = 0
    if self.r2_overspeed_brake_active:
      overspeed_kph = max(0.0, (v - set_speed - P.CRUISE_DECEL_MARGIN) * CV.MS_TO_KPH)
      demand = max(demand, min(R2_OVERSPEED_REQUEST_MAX, R2_FIRST_BRAKE + 0.025 * overspeed_kph))
    need_brake = bool(demand > P.DECEL_DEADBAND)

    # Keep stop-guard and measured acceleration tracking current. Confirm a
    # single weak return of demand before it resets a release in progress.
    self.filtered_aego += P.AEGO_FILTER_ALPHA * (float(CS.out.aEgo) - self.filtered_aego)
    guard = self._update_stop_guard(CS, frame, plan.brake, True, lead_state)
    weak_return = bool(self.brake_active and self.release_counter > 0 and need_brake and
                       demand < P.PLANNER_RELEASE and
                       not (urgent or emergency or critical or guard.active or
                            self.r2_overspeed_brake_active or self.v66_fast_preview))
    if weak_return:
      self.r2_weak_demand_counter = min(self.r2_weak_demand_counter + 1,
                                        R2_NORMAL_REENTRY_CONFIRM_COUNT)
    else:
      self.r2_weak_demand_counter = 0
    weak_pending = bool(weak_return and
                        self.r2_weak_demand_counter < R2_NORMAL_REENTRY_CONFIRM_COUNT)

    preview_candidate = bool(not self.brake_active and need_brake and
                             not (urgent or emergency or critical or guard.active or
                                  self.r2_overspeed_brake_active or self.v66_fast_preview) and
                             lead_lookahead_authorized and plan.brake <= P.DECEL_DEADBAND)
    if not self.brake_active and not (urgent or emergency or critical or guard.active or
                                      self.r2_overspeed_brake_active or self.v66_fast_preview):
      # Two indications in the last three updates reject an isolated radar
      # spike while tolerating one missing sample. A genuine urgent request
      # bypasses this filter.
      self.r2_preview_history = ((self.r2_preview_history << 1) | int(preview_candidate)) & 7
    else:
      self.r2_preview_history = 0
    self.r2_preview_entry_counter = sum((self.r2_preview_history >> bit) & 1 for bit in range(3))

    # A completed brake releases into an 0.8 s READY/pump phase. Ignore
    # small normal reentry fluctuations, but never delay a trusted urgent or
    # emergency lead with affirmative OP braking demand.
    if not need_brake:
      self.r2_normal_reentry_counter = 0
    elif not self.brake_active and frame < self.r2_release_until_frame:
      urgent_reentry = bool(self.r2_overspeed_brake_active or urgent or emergency or
                            critical or guard.active or self.v66_fast_preview)
      if urgent_reentry:
        self.r2_normal_reentry_counter = 0
      elif (frame < self.r2_normal_reentry_until_frame or
            demand < R2_NORMAL_REENTRY_MIN_DEMAND):
        need_brake = False
        self.r2_normal_reentry_counter = 0
      else:
        self.r2_normal_reentry_counter = min(
          self.r2_normal_reentry_counter + 1, R2_NORMAL_REENTRY_CONFIRM_COUNT)
        need_brake = self.r2_normal_reentry_counter >= R2_NORMAL_REENTRY_CONFIRM_COUNT
    elif preview_candidate:
      need_brake = self.r2_preview_entry_counter >= R2_NORMAL_REENTRY_CONFIRM_COUNT
      self.r2_normal_reentry_counter = 0
    else:
      self.r2_normal_reentry_counter = 0

    # Keep the bounded demand for READY preparation and for diagnostics.
    reference_demand = demand
    curve_prepare_context = bool(
      curve_candidate
      and self.r2_curve_entry_counter >= max(1, P.CURVE_ENTRY_COUNT - 1)
    )
    ready_context = bool(lead_allowed or curve_prepare_context or set_speed_allowed)
    if curve_prepare_context and not authorized:
      reference_demand = raw_demand
    reference_curve = bool((curve_allowed or curve_candidate) and not lead_allowed)
    reference_cap = r2_brake_cap(v, curve=reference_curve, guard_active=guard.active)
    reference_scale = interp(v, [0.0, 140.0 * CV.KPH_TO_MS], [1.0, 1.0 / 1.5])
    if reference_demand > 0.0 or self.brake_active:
      reference_request = max(
        reference_demand,
        guard.request if guard.active else 0.0,
        self.apply_brake if self.brake_active else 0.0,
      )
      self.v62_reference_strength = float(clip(
        reference_request * reference_scale,
        R2_FIRST_BRAKE,
        max(R2_FIRST_BRAKE, reference_cap),
      ))
    else:
      self.v62_reference_strength = 0.0

    # Stock traces developed a below-vEgo target while still in READY. Scope a
    # bounded preparation to already-authorized mild demand (or the existing
    # curve confirmation window), and only when the exact replayed plan schema
    # is present. It does not delay or create a V6.0 0x271 request.
    self.v62_ready_prepare_active = bool(
      planner_reference is not None
      and session.allowed
      and not self.brake_active
      and not need_brake
      and frame >= self.r2_release_until_frame
      and ready_context
      and reference_demand >= V62_READY_PREPARE_MIN_DEMAND
    )
    if self.v62_ready_prepare_active:
      self.v62_ready_prepare_fraction = float(clip(
        reference_demand / max(P.DECEL_DEADBAND, 1e-6), 0.0, 1.0,
      ))

    if need_brake:
      # A single weak return pauses the release counter. A second consecutive
      # weak request or a strong/urgent request resets it immediately.
      if not weak_pending:
        self.release_counter = 0
      if not self.brake_active:
        # A demand arriving after the prior release window is a new cycle. Do
        # not let a previous absolute hold constrain its independently bounded
        # target. A re-entry inside the release window remains one continuous
        # coordinated cycle.
        if not self.r2_moving and frame >= self.r2_release_until_frame:
          self.v62_active_cycle = False
          self.v62_cycle_reference_mps = None
          self.v62_release_reference_mps = None
        # Ordinary moving entry stays gentle. A *trusted, planner-authorized*
        # urgent lead may start above 0.08 to avoid an under-request on the
        # first 50 ms CAN frame. Use historical DNGA entry ceilings rather
        # than an unbounded step; still obey existing speed/lead/curve caps.
        self.brake_active = True
        self.curve_brake_active = bool(curve_allowed and not lead_allowed)
        self.urgent_brake = urgent or emergency
        entry = R2_FIRST_BRAKE
        if lead_allowed and (emergency or (urgent and plan.brake >= P.URGENT_PLANNER_DECEL)):
          cap = r2_brake_cap(v, curve=self.curve_brake_active,
                             guard_active=guard.active)
          scale = interp(v, [0.0, 140.0 * CV.KPH_TO_MS], [1.0, 1.0 / 1.5])
          ceiling = P.PREDICTIVE_INITIAL_BRAKE if emergency else P.STOCK_SMOOTH_ENTRY_MAX
          entry = max(R2_FIRST_BRAKE, min(ceiling, cap, demand * scale))
        self.apply_brake = entry
        self.brake_target = entry
        self.release_counter = 0
        self.r2_release_until_frame = frame
        self.r2_normal_reentry_counter = 0
        self.r2_normal_reentry_until_frame = frame
      else:
        self.curve_brake_active = bool(curve_allowed and not lead_allowed)
        self.urgent_brake = urgent or emergency
        cap = r2_brake_cap(v, curve=self.curve_brake_active,
                           guard_active=guard.active)
        scale = interp(v, [0.0, 140.0 * CV.KPH_TO_MS], [1.0, 1.0 / 1.5])
        brake_floor = R2_FIRST_BRAKE
        requested = float(clip(max(demand, guard.request if guard.active else 0.0) *
                               scale, brake_floor, max(brake_floor, cap)))
        previous_brake = self.apply_brake
        self._apply_brake_target(
          requested, brake_floor, max(brake_floor, cap),
          emergency, critical, guard,
        )
        # The filtered target, demand and speed/guard caps decide HOW MUCH
        # braking is justified. The normal positive slew is reshaped:
        # OEM median positive delta 0.020/50ms, comfort delta 0.015/50ms.
        # Do not bypass the measured-deceleration governor, stop guard,
        # urgent/emergency ramps or the original downward slew.
        normal_comfort = (
          not (urgent or emergency or critical or guard.active)
          and self.filtered_aego > P.DECEL_GOVERNOR_START
          and self.brake_target > previous_brake
          and self.apply_brake > previous_brake
        )
        if normal_comfort:
          self.apply_brake = min(
            max(brake_floor, cap), self.brake_target,
            previous_brake + R2_COMFORT_NORMAL_STEP,
          )
      self.r2_moving = True
      self.v63_recovery_active = False
      self.v63_recovery_complete = False
      self.v63_recovery_reference_mps = None
      self.r2_authority = "r2_braking"
      self.handoff_pending = True
      self.handoff_ready_counter = 0
      self.kinematic_ready_counter = 0
      return BrakeRequest(True, False, False)

    if self.r2_moving and self.brake_active:
      # Use the V5.0 physical brake ramp-down instead of an instant 0x271 off.
      self.release_counter += 1
      self.apply_brake = max(R2_FIRST_BRAKE, self.apply_brake - P.BRAKE_STEP_DOWN)
      self.brake_target = R2_FIRST_BRAKE
      if self.release_counter >= P.RELEASE_CONFIRM_COUNT and self.apply_brake <= R2_FIRST_BRAKE:
        self._clear_hydraulic(frame, reentry=False)
        self.r2_moving = False
        self.r2_release_until_frame = frame + R2_RELEASE_FRAMES
        self.r2_normal_reentry_until_frame = frame + R2_NORMAL_REENTRY_FRAMES
        self.r2_normal_reentry_counter = 0
        self.handoff_pending = True
        self.handoff_ready_counter = 0
        self.kinematic_ready_counter = 0
        self.v63_recovery_active = True
        self.v63_recovery_complete = False
        self.v63_recovery_reference_mps = self.v62_release_reference_mps
      else:
        self.r2_authority = "r2_brake_ramp_down"
        return BrakeRequest(True, False, False)

    release = bool(frame < self.r2_release_until_frame)
    self.r2_authority = "r2_ready_release" if release else "r2_ready"
    return BrakeRequest(False, release, False)

  def _build_command(self, CS, frame, session, plan, lead_state, brake, propulsion):
    # The base computes V5.0 SNG, session and positive-accel gating. V6.6
    # coordinates the moving 0x273 reference with the final encoded target;
    # the final HEV interlock and pedal overrides remain in effect.
    command = super()._build_command(CS, frame, session, plan, lead_state, brake, propulsion)
    planner_reference = self._v62_observe_plan(frame, plan)
    v62_plan_fresh = bool(
      plan.fresh
      and 0 <= self.v62_plan_age_frames <= V62_PLAN_MAX_AGE_FRAMES
    )
    planner_fallback_reason = (
      "stale_plan_diagnostic_only"
      if not v62_plan_fresh
      else "invalid_plan_diagnostic_only"
    )
    self.v62_planner_gap_kph = (
      max(0.0, (float(CS.out.vEgo) - planner_reference) * 3.6)
      if planner_reference is not None else 0.0
    )
    self.v62_legacy_gap_kph = 0.0
    self.v62_stock_gap_kph = 0.0
    self.v62_applied_gap_kph = 0.0
    self.v62_reference_clamped = False

    if not session.enabled:
      self.v62_phase = "DISABLED"
      self.v62_reference_reason = "session_disabled"
      self.v63_recovery_active = False
      self.v63_recovery_complete = False
      self.v63_recovery_reference_mps = None
    elif session.gas_override:
      self.v62_phase = "OVERRIDE"
      self.v62_reference_reason = "driver_gas_override"
      self.v63_recovery_active = False
      self.v63_recovery_complete = False
      self.v63_recovery_reference_mps = None
    elif (CS.out.standstill or CS.out.vEgo < R2_MOVING_MIN_SPEED or
          self.sng_armed or self.stop_hold or self.sng_release_count > 0):
      self.v62_phase = "LEGACY_SNG"
      self.v62_reference_reason = "v50_low_speed_domain"
    else:
      self.v62_phase = "READY"
      self.v62_reference_reason = (
        "planner_observation_only" if planner_reference is not None
        else planner_fallback_reason
      )

    moving_r2 = bool(session.allowed and not CS.out.standstill and
                     CS.out.vEgo >= R2_MOVING_MIN_SPEED and
                     (self.r2_moving or self.v62_ready_prepare_active or self.v63_recovery_active or
                      (brake.release_pump and frame < self.r2_release_until_frame)))
    if moving_r2:
      v_kph = max(0.0, float(CS.out.vEgo) * 3.6)
      legacy_gap = (r2_acc_gap_kph(v_kph, self.apply_brake, urgent=True)
                    if brake.hydraulic else 0.0)
      self.v62_legacy_gap_kph = float(legacy_gap)

      if self.v62_ready_prepare_active and not brake.hydraulic and not brake.release_pump:
        self.v62_phase = "READY"
        stock_gap = r2_stock_acc_gap_kph(v_kph, self.v62_reference_strength)
        target_gap = stock_gap * self.v62_ready_prepare_fraction
        self.v62_stock_gap_kph = float(stock_gap)
        change = clip(target_gap - self.r2_gap_kph,
                      -R2_GAP_STEP_DOWN_KPH, R2_GAP_STEP_UP_KPH)
        self.r2_gap_kph = clip(self.r2_gap_kph + change, 0.0, v_kph)
        candidate = max(0.0, float(CS.out.vEgo) - self.r2_gap_kph / 3.6)
        bounded = self._v62_bound_reference(
          CS.out.vEgo, candidate, self.v62_prepare_reference_mps,
        )
        self.v62_reference_clamped = abs(bounded - candidate) > 1e-6
        command.speed = bounded
        # Factory entry traces used READY with ACCEL framing while their target
        # was already below ego. This preparation never creates 0x271 braking.
        command.is_accel = True
        command.is_decel = False
        self.v62_prepare_reference_mps = float(command.speed)
        self.v62_reference_reason = "stock_ready_prepare"

      elif brake.hydraulic:
        self.v62_phase = "BRAKING"
        # Use the same V6.0-derived gap on every moving brake cycle. A change
        # in urgency no longer selects a different target generator. Gap rise
        # and recovery retain their original per-update limits.
        target_gap = float(legacy_gap)
        change = clip(target_gap - self.r2_gap_kph,
                      -R2_GAP_STEP_DOWN_KPH, R2_GAP_STEP_UP_KPH)
        self.r2_gap_kph = clip(self.r2_gap_kph + change, 0.0, v_kph)
        candidate = max(0.0, float(CS.out.vEgo) - self.r2_gap_kph / 3.6)
        # The previous reference is decoded from the final encoded 0x273 CAN
        # frame. At re-entry, do not jump upward. During continued braking,
        # reuse the existing 0.35 km/h recovery step as the maximum target rise.
        # The existing maximum vehicle/target gap remains authoritative.
        previous_reference = (self.v66_last_sent_reference_mps
                              if self.v66_last_sent_reference_mps is not None
                              else self.v62_cycle_reference_mps)
        if previous_reference is not None and self.v66_last_sent_was_braking:
          previous_reference += V63_RECOVERY_STEP_KPH / 3.6
        bounded = self._v62_bound_reference(CS.out.vEgo, candidate, previous_reference)
        self.v62_reference_clamped = abs(bounded - candidate) > 1e-6
        command.speed = bounded
        self.v62_active_cycle = True
        self.v62_cycle_reference_mps = float(command.speed)
        self.v62_reference_reason = "v66_last_sent_reference"
        command.is_accel = False
        command.is_decel = True
        self.v62_release_reference_mps = float(command.speed)
        self.v62_prepare_reference_mps = None

      elif brake.release_pump:
        self.v62_phase = "RELEASE"
        self.v63_recovery_active = True
        command.speed = self._v63_recover_reference(CS.out.vEgo)
        self.v62_release_reference_mps = float(command.speed)
        self.r2_gap_kph = max(0.0, (float(CS.out.vEgo) - command.speed) * 3.6)
        self.v62_reference_reason = "v63_neutral_release_recovery"
        command.is_accel = False
        command.is_decel = False

      elif self.v63_recovery_active:
        self.v62_phase = "HANDOFF"
        command.speed = self._v63_recover_reference(CS.out.vEgo)
        self.v62_release_reference_mps = float(command.speed)
        self.r2_gap_kph = max(0.0, (float(CS.out.vEgo) - command.speed) * 3.6)
        self.v62_reference_reason = "v63_neutral_handoff_recovery"
        command.is_accel = False
        command.is_decel = False

      self.v62_applied_gap_kph = max(0.0, (float(CS.out.vEgo) - float(command.speed)) * 3.6)
    else:
      self.r2_gap_kph = 0.0
      self.v62_prepare_reference_mps = None
      if frame >= self.r2_release_until_frame:
        self.v62_active_cycle = False
        if not self.v63_recovery_active:
          self.v62_release_reference_mps = None
          self.v62_cycle_reference_mps = None
    if self.v63_recovery_active and self.v63_recovery_complete and not self.handoff_pending:
      self.v63_recovery_active = False
      self.v63_recovery_reference_mps = None
      self.v62_release_reference_mps = None
      self.v62_cycle_reference_mps = None
    self.v62_command_reference_mps = float(command.speed)
    return command

