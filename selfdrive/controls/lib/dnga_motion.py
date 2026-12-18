"""One immutable DNGA motion decision per controls tick. No sockets or CAN I/O.

Use the exact longitudinalPlan used by LongControl. The old planner has no
explicit emergency target, so keep a bounded protective path separate from
ordinary speed tracking. Development/replay only.
"""
from dataclasses import dataclass
from math import isfinite

from selfdrive.car.dnga.values import LongitudinalParams as P


@dataclass(frozen=True)
class Motion:
  stamp: int
  radar_stamp: int
  source: str
  speeds: tuple
  accels: tuple
  turn_speed: float
  has_lead: bool
  distance: float
  relative: float
  requested: float
  accel: float
  urgent: str
  fast: bool
  reason: str
  continuation: float
  model_stamp: int
  radar_model_stamp: int
  plan_accel: float
  pid_terms: tuple
  lead_index: int


def from_controls(sm, car, requested, now_ns, force_slow=False, pid_terms=()):
  """Return None on invalid, incomplete, stale or badly skewed evidence."""
  try:
    names = ('longitudinalPlan', 'radarState', 'modelV2')
    if not sm.all_alive_and_valid(service_list=names):
      return None
    plan, radar = sm['longitudinalPlan'], sm['radarState']
    stamp, radar_stamp, model = (int(sm.logMonoTime[k]) for k in names)
    if any(t <= 0 or not 0 <= now_ns - t <= 100000000 for t in (stamp, radar_stamp, model)):
      return None
    if abs(stamp - radar_stamp) > 100000000:
      return None
    if not 0 < plan.modelMonoTime <= stamp or now_ns - plan.modelMonoTime > 150000000:
      return None
    if not 0 < radar.mdMonoTime <= radar_stamp or now_ns - radar.mdMonoTime > 150000000:
      return None
    if abs(int(plan.modelMonoTime) - int(radar.mdMonoTime)) > 100000000:
      return None
    source = str(plan.longitudinalPlanSource).lower().split('.')[-1]
    if source not in ('cruise', 'turn', 'turnlimit', 'limit', 'lead0', 'lead1'):
      return None
    speeds, accels = tuple(plan.speeds), tuple(plan.accels)
    if len(speeds) != 17 or len(accels) != 17 or min(speeds) < -.001:
      return None
    # MPC solutions can undershoot zero by tiny amounts near a stop.
    # Clamp only this numerical noise before comparing planned speeds.
    turn = float(plan.visionTurnSpeed)
    v, target = car.vEgo, car.cruiseState.speed
    stationary_noise = car.standstill and 0 <= car.vEgoRaw < .01 and v >= -.1
    if not car.canValid or (v < 0 and not stationary_noise) or target <= 0 or not all(map(isfinite,
        speeds + accels + (v, target, turn, requested, car.aEgo, car.vEgoRaw))):
      return None
    speeds = tuple(max(0., speed) for speed in speeds)
    lead = radar.leadTwo if source == 'lead1' else radar.leadOne
    present = bool(lead.status)
    if present and not (isfinite(lead.dRel) and lead.dRel > 0 and isfinite(lead.vRel)):
      return None
    # No silent substitution of leadOne for a missing selected leadTwo.
    distance, relative = (float(lead.dRel), float(lead.vRel)) if present else (0., 0.)
    matched = present and (plan.hasLead or source in ('lead0', 'lead1'))
    closing = max(0., -relative)
    ttc = distance / closing if closing > .1 else 999.
    near = .7 * accels[0] + .3 * accels[1]
    brake = max(0., -near)
    preview = min(P.LEAD_LOOKAHEAD_TARGET_CAP, max(0., -min(accels[:P.LEAD_LOOKAHEAD_COUNT])
                                                     * P.LEAD_LOOKAHEAD_WEIGHT))
    rapid = closing >= P.URGENT_CLOSING_SPEED and ttc <= P.URGENT_TTC
    critical = closing >= P.DECEL_GOVERNOR_CRITICAL_CLOSING and ttc <= P.DECEL_GOVERNOR_CRITICAL_TTC
    emergency = (closing >= P.EMERGENCY_CLOSING_SPEED and ttc <= P.EMERGENCY_TTC
                 and brake >= P.EMERGENCY_PLANNER_BRAKE)
    fast = (closing >= P.URGENT_CLOSING_SPEED and ttc <= P.LEAD_LOOKAHEAD_MAX_TTC
            and preview > P.DECEL_DEADBAND)
    cause = 'none'
    if present and emergency:
      cause = 'emergency'
    elif present and critical:
      cause = 'critical'
    elif present and rapid:
      cause = 'rapid_closing'
    elif (matched and brake >= P.URGENT_PLANNER_DECEL) or (
        brake >= P.URGENT_HARD_DECEL and requested < -.05):
      cause = 'strong_plan'

    # A lead can constrain a later MPC point even with source=cruise.
    # Bound ordinary tracking by the plan. A confirmed approach can
    # require slowing before the signed tracking request turns negative.
    curve = source in ('turn', 'turnlimit')
    context = (matched or curve or source == 'limit' or force_slow or
               (source == 'cruise' and v > target + P.CRUISE_DECEL_MARGIN))
    planned = brake
    if matched and closing >= P.LEAD_LOOKAHEAD_MIN_CLOSING and ttc <= P.LEAD_LOOKAHEAD_MAX_TTC:
      planned = max(planned, preview)
    if curve:
      planned = max(planned, min(P.CURVE_MAX_DECEL, -min(accels[:P.CURVE_LOOKAHEAD_COUNT])
                                 * P.CURVE_LOOKAHEAD_WEIGHT))
    # LongControl's speed error may still be positive while the trajectory
    # bends down. Require an actual closing lead AND sustained slowing over
    # multiple OP horizons, never just one negative acceleration sample.
    # DP 0.8.13's 17 points use t = 10 * (index / 32) ** 2 seconds.
    trend = (speeds[0] - speeds[12]) / (10. * (12. / 32.) ** 2)
    closing_plan = (matched and source in ('cruise', 'lead0', 'lead1')
                    and closing >= P.STOP_LEAD_MIN_CLOSING
                    and brake > P.DECEL_DEADBAND and speeds[0] > speeds[7] > speeds[12]
                    and trend >= P.PLANNER_RELEASE and car.aEgo > P.DECEL_GOVERNOR_START
                    and (ttc <= P.LEAD_LOOKAHEAD_MAX_TTC or
                         (speeds[-1] < v and (source != 'cruise' or closing >= P.LEAD_LOOKAHEAD_MIN_CLOSING))))
    # LongControl already anticipates the actuator delay. Its feedforward
    # term can turn negative before the first two points of the plan do.
    # Require a sustained fall over the delay horizon and a real shortfall
    # against ego speed before using it. Never act on the PID term alone.
    # Index 7 is about 0.48 s, inside the DNGA 0.40-0.50 s delay.
    # Index 12 is 1.41 s and index 16 is 2.50 s. Use only the current
    # controls tick. Missing terms disable this extra evidence.
    feedforward = pid_terms[2] if len(pid_terms) == 3 else 0.
    falling = (matched and source in ('lead0', 'lead1', 'cruise')
               and closing >= P.LEAD_LOOKAHEAD_MIN_CLOSING
               and car.aEgo > P.DECEL_GOVERNOR_START
               and isfinite(feedforward) and feedforward < -P.DECEL_DEADBAND
               and max(accels[7:13]) < -P.DECEL_DEADBAND
               and speeds[7] > speeds[12] > speeds[-1] and speeds[-1] < v)
    anticipated = (falling and source in ('lead0', 'lead1') and
                   feedforward <= -P.PLANNER_RELEASE and car.aEgo > feedforward)
    accel, reason = 0., 'coast'
    if (cause != 'none' or fast) and (context or present):
      # Preserve early lead response even while speed-error feedback is positive.
      accel = -max(brake, preview if present and (fast or rapid or critical or emergency) else planned)
      reason = cause if cause != 'none' else 'fast_preview'
    elif context and requested < -P.DECEL_DEADBAND and planned > P.DECEL_DEADBAND:
      accel = max(requested, -planned)
      reason = 'tracking_brake'
    elif closing_plan:
      # Ordinary two-plan entry and the existing re-entry and slew limits
      # still apply. Speed error cannot increase this request.
      accel, reason = -min(P.LEAD_LOOKAHEAD_TARGET_CAP, max(brake, trend)), 'closing_plan'
    elif falling and requested < -P.DECEL_DEADBAND:
      accel, reason = -min(-requested, -feedforward, preview), 'tracking_approach'
    elif anticipated:
      accel, reason = -min(-feedforward, preview), 'planned_approach'
    elif (requested > 0. and near >= P.ACCEL_ENTRY and v < target and
          not falling and not force_slow and not (plan.hasLead and not present) and
          not (source in ('lead0', 'lead1') and not matched)):
      accel, reason = requested, 'tracking_drive'
    # Once braking, do not release and then start a new cycle merely
    # because speed feedback changed sign while the plan is still slowing.
    # This cannot initiate braking. Keep the existing quiet threshold.
    continuation = brake if context and brake >= P.PLANNER_RELEASE else 0.
    return Motion(stamp, radar_stamp, source, speeds, accels, turn, bool(matched), distance,
                  relative, float(requested), float(accel), cause, bool(fast), reason, continuation,
                  int(plan.modelMonoTime), int(radar.mdMonoTime), float(near), tuple(pid_terms),
                  (1 if source == 'lead1' else 0) if present else -1)
  except (ArithmeticError, AttributeError, IndexError, KeyError, TypeError, ValueError):
    return None
