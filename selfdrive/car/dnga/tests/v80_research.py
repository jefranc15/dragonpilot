#!/usr/bin/env python3
"""Offline intent arbitration experiment, not an automotive controller.

Abstract observations and classifications only. No CAN, ECU output, vehicle
calibration, timing guarantees, or live imports. Do not integrate into apply().
"""
from dataclasses import dataclass, replace
import math
import unittest


@dataclass(frozen=True)
class Observation:
  tick: int
  valid: bool = True
  engaged: bool = True
  override: bool = False
  lead_agreement: bool = True
  trusted_lead: bool = False
  confirmed_curve: bool = False
  brake_feedback: str = "clear"  # synthetic classification, not CAN decoding
  stopped: bool = False
  resume: bool = False
  planner_accel: float = 0.0


class ResearchPolicy:
  """Classify hypothetical intent; never produce actuator values."""
  def __init__(self):
    self.last_tick = None
    self.needs_reengagement = True
    self.saw_inactive = False
    self.release_pending = False
    self.clear_samples = 0
    self.hold = False
    self.last_resume = False

  def observe(self, o):
    contiguous = self.last_tick is None or o.tick == self.last_tick + 1
    self.last_tick = o.tick
    resume_edge = o.resume and not self.last_resume
    self.last_resume = o.resume
    if (not contiguous or not o.valid or not math.isfinite(o.planner_accel)
        or o.brake_feedback not in ("active", "clear", "unknown")
        or o.override):
      self.needs_reengagement = True
      self.saw_inactive = False
      self.release_pending = True
      self.clear_samples = 0
      return "INHIBIT_INVALID_OR_OVERRIDE"
    if not o.engaged:
      self.saw_inactive = True
      self.needs_reengagement = True
      self.clear_samples = 0
      return "INACTIVE"
    if self.needs_reengagement:
      if not self.saw_inactive:
        return "WAIT_NEW_ENGAGEMENT"
      self.needs_reengagement = False
      self.saw_inactive = False
    if o.stopped:
      self.hold = True
    if o.brake_feedback == "active":
      self.release_pending = True
      self.clear_samples = 0
    elif o.brake_feedback == "unknown":
      self.release_pending = True
      self.clear_samples = 0
    elif self.release_pending:
      self.clear_samples += 1
      # Two consecutive synthetic observations are a test fixture, not a
      # validated timing or threshold for the real hybrid system.
      if self.clear_samples >= 2:
        self.release_pending = False
    if not o.lead_agreement:
      return "REVIEW_LEAD_DISAGREEMENT"
    if o.planner_accel < 0:
      if o.trusted_lead or o.confirmed_curve:
        self.release_pending = True
        self.clear_samples = 0
        return "REVIEW_DECELERATION_INTENT"
      return "REVIEW_UNSUPPORTED_DECELERATION"
    if self.hold:
      if (resume_edge and not o.stopped and not self.release_pending
          and o.trusted_lead):
        self.hold = False
      else:
        return "REVIEW_HOLD"
    if self.release_pending:
      return "REVIEW_BRAKE_RELEASE"
    if o.planner_accel > 0:
      return "REVIEW_PROPULSION_INTENT"
    return "REVIEW_NEUTRAL"


class ResearchTests(unittest.TestCase):
  def setUp(self):
    self.p = ResearchPolicy()
    self.i = 0

  def sample(self, **kwargs):
    self.i += 1
    return self.p.observe(Observation(self.i, **kwargs))

  def arm(self):
    self.assertEqual(self.sample(engaged=False), "INACTIVE")
    self.assertEqual(self.sample(), "REVIEW_NEUTRAL")

  def test_startup_requires_engagement(self):
    self.assertEqual(self.sample(planner_accel=1), "WAIT_NEW_ENGAGEMENT")
    self.arm()

  def test_unexplained_decel(self):
    self.arm()
    self.assertEqual(self.sample(planner_accel=-1), "REVIEW_UNSUPPORTED_DECELERATION")

  def test_lead_decel(self):
    self.arm()
    self.assertEqual(self.sample(planner_accel=-1, trusted_lead=True), "REVIEW_DECELERATION_INTENT")

  def test_curve_decel(self):
    self.arm()
    self.assertEqual(self.sample(planner_accel=-1, confirmed_curve=True), "REVIEW_DECELERATION_INTENT")

  def test_lead_disagreement(self):
    self.arm()
    self.assertEqual(self.sample(planner_accel=-1, lead_agreement=False), "REVIEW_LEAD_DISAGREEMENT")

  def test_active_brake_precludes_propulsion_classification(self):
    self.arm()
    self.assertEqual(self.sample(planner_accel=1, brake_feedback="active"), "REVIEW_BRAKE_RELEASE")
    self.assertEqual(self.sample(planner_accel=1), "REVIEW_BRAKE_RELEASE")
    self.assertEqual(self.sample(planner_accel=1), "REVIEW_PROPULSION_INTENT")

  def test_unknown_feedback_precludes_propulsion_classification(self):
    self.arm()
    self.assertEqual(self.sample(planner_accel=1, brake_feedback="unknown"), "REVIEW_BRAKE_RELEASE")

  def test_hold_requires_new_resume(self):
    self.arm()
    self.assertEqual(self.sample(stopped=True, trusted_lead=True, resume=True), "REVIEW_HOLD")
    self.assertEqual(self.sample(trusted_lead=True, resume=True, planner_accel=1), "REVIEW_HOLD")
    self.assertEqual(self.sample(trusted_lead=True, planner_accel=1), "REVIEW_HOLD")
    self.assertEqual(self.sample(trusted_lead=True, resume=True, planner_accel=1), "REVIEW_PROPULSION_INTENT")

  def test_override_no_automatic_reengagement(self):
    self.arm()
    self.assertEqual(self.sample(override=True), "INHIBIT_INVALID_OR_OVERRIDE")
    self.assertEqual(self.sample(planner_accel=1), "WAIT_NEW_ENGAGEMENT")

  def test_missing_data_and_gap(self):
    self.arm()
    self.assertEqual(self.sample(valid=False), "INHIBIT_INVALID_OR_OVERRIDE")
    self.assertEqual(self.sample(planner_accel=1), "WAIT_NEW_ENGAGEMENT")
    self.i += 2
    self.assertEqual(self.sample(), "INHIBIT_INVALID_OR_OVERRIDE")

  def test_nonfinite(self):
    self.arm()
    self.assertEqual(self.sample(planner_accel=float("nan")), "INHIBIT_INVALID_OR_OVERRIDE")


if __name__ == "__main__":
  unittest.main(verbosity=2)
