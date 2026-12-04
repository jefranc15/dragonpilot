"""Read-only diagnostics regressions. Synthetic data; no Panda or ECU."""
import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

# Load the exact archived revision, not an installed selfdrive package.
DNGA = Path(__file__).resolve().parents[1]


def load_local(name, filename):
  spec = importlib.util.spec_from_file_location(name, DNGA / filename)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


decoder = load_local("r2_test_stock_acc_decode", "stock_acc_decode.py")
with patch.dict(sys.modules, {"selfdrive.car.dnga.stock_acc_decode": decoder}):
  diagnostics = load_local("r2_test_oem_diagnostics", "oem_diagnostics.py")

observe_brake_transition = diagnostics.observe_brake_transition
observe_factory_hud = diagnostics.observe_factory_hud
fresh_hud = diagnostics.fresh_hud
lateral_observation = diagnostics.lateral_observation


def fixture(addr, seven_bytes):
  data = bytes(seven_bytes)
  assert len(data) == 7
  return data + bytes([(addr + 10 + sum(data)) & 255])


class DiagnosticsTests(unittest.TestCase):
  def test_brake_transition_is_unconfirmed(self):
    payload = fixture(0x271, [0, 0x20, 0, 252, 4, 175, 0])
    result = observe_brake_transition(payload)
    self.assertEqual(result["state"], 0x20)
    self.assertEqual(result["pump_raw_signed"], -4)
    self.assertEqual(result["magnitude_raw"], 1199)
    self.assertIn("unconfirmed", result["classification"])

  def test_other_states_and_bad_checksum_not_classified(self):
    for state in (0, 1, 0x21, 0x30, 0x31):
      self.assertIsNone(observe_brake_transition(fixture(0x271, [0, state, 0, 0, 0, 0, 0])))
    payload = fixture(0x271, [0, 0x20, 0, 0, 0, 0, 0])
    self.assertIsNone(observe_brake_transition(payload[:-1]))
    self.assertIsNone(observe_brake_transition(payload[:-1] + bytes([payload[-1] ^ 1])))

  def test_hud_fields_are_observed(self):
    payload = fixture(0x274, [0, 3, 0x8c, 0x50, 0x14, 0, 0])
    self.assertTrue(all(observe_factory_hud(payload).values()))

  def test_hud_invalid_and_stale(self):
    payload = fixture(0x274, [0] * 7)
    self.assertFalse(any(observe_factory_hud(payload).values()))
    self.assertIsNone(observe_factory_hud(payload[:-1]))
    self.assertIsNone(fresh_hud({"left_lane": True}, 10, 26))
    self.assertIsNone(fresh_hud({"left_lane": True}, 10, 9))
    self.assertEqual(fresh_hud({"left_lane": True}, 10, 25), {"left_lane": True})

  def test_zero_request_is_zero_encoded_torque(self):
    result = lateral_observation(True, True, False, False, 255, True, True, None)
    self.assertFalse(result["host_steer_request"])
    self.assertEqual(result["host_encoded_torque"], 0)
    self.assertTrue(result["op_active"])

  def test_missing_request_and_signed_encoder_input(self):
    self.assertIsNone(lateral_observation(False, False, False, None, 255, False, False, None)["host_encoded_torque"])
    self.assertEqual(lateral_observation(True, True, True, True, 100, True, True, None)["host_encoded_torque"], -100)


if __name__ == "__main__":
  unittest.main(verbosity=2)
