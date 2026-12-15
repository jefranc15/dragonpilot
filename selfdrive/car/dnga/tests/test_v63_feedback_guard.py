"""Offline V6.3 transition checks. These tests do not validate ECU behavior."""
import ast
from importlib import util
from pathlib import Path
from types import SimpleNamespace
import unittest


ROOT = Path(__file__).resolve().parents[1]
FEEDBACK = ROOT / "dnga_hybrid_feedback.py"
GUARD = ROOT / "longitudinal_kinematic_guard.py"
LONGITUDINAL = ROOT / "longitudinal.py"


def load_feedback():
  spec = util.spec_from_file_location("v63_feedback", FEEDBACK)
  module = util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


def snapshot(module, values=(0, 0, 0, 0), age=0):
  q, actual, a12, a125 = values
  return {
    "ages": {key: age for key in ("275", "2c9", "12a", "125", "08c")},
    "propulsion_clear": q <= 0 and actual <= 0 and a12 <= 0 and a125 <= 0,
    "torque_request": q,
    "torque_actual": actual,
    "torque_12a": a12,
    "torque_125": a125,
    "brake_request": 0,
    "friction": 0,
  }


def handoff_method(module):
  tree = ast.parse(GUARD.read_text())
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef)
             and node.name == "LongitudinalController")
  method = next(node for node in cls.body if isinstance(node, ast.FunctionDef)
                and node.name == "_update_handoff_feedback")
  namespace = {
    "KINEMATIC_SURGE_AEGO": 0.25,
    "KINEMATIC_READY_AEGO_MIN": -0.20,
    "KINEMATIC_READY_AEGO_MAX": 0.15,
    "KINEMATIC_READY_COUNT": 3,
    "P": SimpleNamespace(SPEED_OFFSET_EPS=0.01),
    "hybrid_propulsion_feedback_state": module.hybrid_propulsion_feedback_state,
  }
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(GUARD), "exec"), namespace)
  return namespace["_update_handoff_feedback"]


class V63FeedbackGuardTests(unittest.TestCase):
  def setUp(self):
    self.feedback = load_feedback()

  def test_all_four_fields_must_be_nonpositive(self):
    fresh, clear, positive = self.feedback.hybrid_propulsion_feedback_state(
      snapshot(self.feedback, (-1, -1, -1, -1)))
    self.assertEqual((fresh, clear, positive), (True, True, False))
    for values in ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1)):
      self.assertEqual(
        self.feedback.hybrid_propulsion_feedback_state(snapshot(self.feedback, values)),
        (True, False, True),
      )

  def test_stale_feedback_cannot_clear_handoff(self):
    self.assertEqual(
      self.feedback.hybrid_propulsion_feedback_state(
        snapshot(self.feedback, (-1, -1, -1, -1), age=26)),
      (False, False, False),
    )

  def test_positive_delayed_field_keeps_handoff_blocked(self):
    method = handoff_method(self.feedback)
    controller = SimpleNamespace(
      _hybrid_brake_state=lambda session: (True, False),
      handoff_pending=True, handoff_ready_counter=0, kinematic_ready_counter=2,
      kinematic_last_a_ego=0.0, speed_offset=0.0,
    )
    propulsion = SimpleNamespace(positive_agreement=True, ramp_ready=True)
    brake = SimpleNamespace(hydraulic=False, sng_release=False, release_pump=False)
    session = SimpleNamespace(enabled=True, feedback=snapshot(self.feedback, (0, 1, 0, 0)))
    method(controller, session, propulsion, brake)
    self.assertTrue(controller.handoff_pending)
    self.assertEqual(controller.kinematic_ready_counter, 0)
    self.assertFalse(propulsion.ramp_ready)

  def test_three_clear_updates_release_handoff(self):
    method = handoff_method(self.feedback)
    controller = SimpleNamespace(
      _hybrid_brake_state=lambda session: (True, False),
      handoff_pending=True, handoff_ready_counter=0, kinematic_ready_counter=0,
      kinematic_last_a_ego=0.0, speed_offset=0.0,
    )
    propulsion = SimpleNamespace(positive_agreement=True, ramp_ready=False)
    brake = SimpleNamespace(hydraulic=False, sng_release=False, release_pump=False)
    session = SimpleNamespace(enabled=True, feedback=snapshot(self.feedback, (0, 0, 0, 0)))
    for _ in range(2):
      method(controller, session, propulsion, brake)
      self.assertTrue(controller.handoff_pending)
    method(controller, session, propulsion, brake)
    self.assertFalse(controller.handoff_pending)
    self.assertTrue(propulsion.ramp_ready)

  def test_feedback_is_veto_only(self):
    source = LONGITUDINAL.read_text()
    self.assertNotIn("torque_request", source)
    self.assertNotIn("torque_actual", source)
    self.assertIn("v63_neutral_release_recovery", source)
    self.assertIn("V63_RECOVERY_STEP_KPH", source)


if __name__ == "__main__":
  unittest.main()
