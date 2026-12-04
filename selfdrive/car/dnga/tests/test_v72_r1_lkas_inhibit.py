"""Offline source-level tests for the inhibit-only V7.2-R1 change."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest


ROOT = Path(__file__).resolve().parents[4]
SOURCE = ROOT / "selfdrive/car/dnga/interface.py"


def extract_inhibit():
  tree = ast.parse(SOURCE.read_text())
  candidates = [
    node for node in ast.walk(tree)
    if isinstance(node, ast.If)
    and isinstance(node.test, ast.UnaryOp)
    and isinstance(node.test.op, ast.Not)
    and isinstance(node.test.operand, ast.Attribute)
    and node.test.operand.attr == "lkas_latch"
  ]
  if len(candidates) != 1:
    raise AssertionError("expected one LKAS inhibit")
  return compile(ast.Module(body=candidates, type_ignores=[]), str(SOURCE), "exec")


def simulate(latch):
  event_names = SimpleNamespace(lkasDisabled="lkasDisabled", buttonCancel="buttonCancel")
  events = ["existingEvent"]
  scope = {
    "self": SimpleNamespace(CS=SimpleNamespace(lkas_latch=latch)),
    "car": SimpleNamespace(CarEvent=SimpleNamespace(EventName=event_names)),
    "events": SimpleNamespace(add=events.append),
  }
  exec(extract_inhibit(), scope)
  return events


class LkasInhibitTests(unittest.TestCase):
  def test_off_inhibits_engagement_and_cancels(self):
    self.assertEqual(simulate(False), ["existingEvent", "lkasDisabled", "buttonCancel"])

  def test_on_preserves_existing_events(self):
    self.assertEqual(simulate(True), ["existingEvent"])

  def test_no_synthetic_enable_when_latch_returns_on(self):
    self.assertNotIn("pcmEnable", simulate(True))

  def test_factory_longitudinal_config_unchanged(self):
    source = SOURCE.read_text()
    self.assertIn("ret.openpilotLongitudinalControl = False", source)
    self.assertIn("get_safety_config(car.CarParams.SafetyModel.dngaStock)", source)


if __name__ == "__main__":
  unittest.main(verbosity=2)
