"""Frozen v6.6 moving decision fixture. Never imported by the car or controls."""


def historical(base, config):
  CV = config.CV
  P = config.P
  R2_FIRST_BRAKE = config.R2_FIRST_BRAKE
  R2_NORMAL_REENTRY_CONFIRM_COUNT = config.R2_NORMAL_REENTRY_CONFIRM_COUNT
  R2_NORMAL_REENTRY_MIN_DEMAND = config.R2_NORMAL_REENTRY_MIN_DEMAND
  R2_OVERSPEED_CONFIRM_COUNT = config.R2_OVERSPEED_CONFIRM_COUNT
  R2_OVERSPEED_EXIT_MARGIN = config.R2_OVERSPEED_EXIT_MARGIN
  R2_OVERSPEED_MAX_WHEEL_ERROR = config.R2_OVERSPEED_MAX_WHEEL_ERROR
  R2_OVERSPEED_MIN_AEGO = config.R2_OVERSPEED_MIN_AEGO
  R2_OVERSPEED_MIN_PID = config.R2_OVERSPEED_MIN_PID
  R2_OVERSPEED_REQUEST_MAX = config.R2_OVERSPEED_REQUEST_MAX
  R2_SOURCE_BRIDGE_FRAMES = config.R2_SOURCE_BRIDGE_FRAMES
  V62_READY_PREPARE_MIN_DEMAND = config.V62_READY_PREPARE_MIN_DEMAND
  clip = config.clip
  interp = config.interp
  isfinite = config.isfinite
  r2_brake_cap = config.r2_brake_cap

  class Reference(base):
    def _moving_demand(self, CS, frame, session, apply_accel, plan, lead_state, planner_reference):
      v = max(0., float(CS.out.vEgo))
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

      return need_brake, weak_pending, demand, lead_allowed, curve_allowed, urgent, emergency, critical, guard

    def update(self, enabled, CS, frame, accel, pcm_cancel_cmd, lead):
      self.kinematic_last_a_ego = float(CS.out.aEgo)
      apply_accel = clip(accel, -3.0, 1.5)
      engagement_edge = enabled and not self.prev_enabled
      if engagement_edge:
        self._reset(frame, float(CS.out.aEgo))
        self.block_brake_until_frame = frame + 50
        self.low_speed_guard_until_frame = frame + P.LOW_SPEED_ENGAGEMENT_GUARD_FRAMES
        self.kinematic_ready_counter = 0
        self.coast_release_counter = 0
      self.prev_enabled = enabled

      if frame % 5:
        return None

      self._update_messages(frame)
      plan = self._get_plan(frame, apply_accel)
      lead_state = self._update_lead(CS, frame, lead, plan)
      session = self._update_session(enabled, CS, frame, pcm_cancel_cmd)
      brake = self._update_hydraulic(CS, frame, session, apply_accel, plan, lead_state)
      self._encode_brake(CS, session.enabled, brake)
      return self._update_propulsion(CS, frame, session, apply_accel, plan, lead_state, brake)


  return Reference
