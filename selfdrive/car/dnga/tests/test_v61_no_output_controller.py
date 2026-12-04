"""Disconnected-bench tests: V6.1 must never emit a CAN frame."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

DNGA = Path(__file__).resolve().parents[1]
ROOT = DNGA.parents[2]
sys.path.insert(0, str(ROOT))
spec = importlib.util.spec_from_file_location("v61_controller_test", DNGA / "carcontroller.py")
controller = importlib.util.module_from_spec(spec)
spec.loader.exec_module(controller)


class Actuators(SimpleNamespace):
  def copy(self):
    return Actuators(**vars(self))


class V61NoOutputTests(unittest.TestCase):
  def state(self):
    return SimpleNamespace(
      v61_rx_tick=20,
      stock_acc_brake_rx_frame=20,
      stock_acc_request_rx_frame=20,
      stock_acc_brake_state=33,
      stock_acc_brake_pump=.4,
      stock_brake_mag=190,
      stock_acc_request_enabled=True,
      stock_acc_request_lead=True,
      stock_acc_request_is_accel=False,
      stock_acc_request_is_decel=True,
      stock_acc_cmd=40.,
    )

  def create(self):
    return controller.CarController(None, SimpleNamespace(
      openpilotLongitudinalControl=False, dashcamOnly=True), None)

  def test_observe_values_without_output(self):
    result = self.create().observe_oem(self.state(), 20)
    self.assertEqual(result["brake"]["magnitude"], 190)
    self.assertEqual(result["acc"]["target_kph"], 40.)
    self.assertFalse(result["transmitted"])

  def test_stale_and_missing_not_observed(self):
    result = controller.observed_stock_values(self.state(), 36)
    self.assertIsNone(result["brake"])
    self.assertIsNone(result["acc"])
    result = controller.observed_stock_values(SimpleNamespace(), 0)
    self.assertIsNone(result["brake"])
    self.assertIsNone(result["acc"])

  def test_any_actuator_input_returns_empty_tx(self):
    ctrl = self.create()
    actuators = Actuators(steer=1., steeringAngleDeg=20., accel=-2.,
                         gas=.9, brake=.8, speed=30.)
    for enabled in (False, True):
      for active in (False, True):
        output, sends = ctrl.update(
          enabled, active, self.state(), 20, actuators, False,
          None, True, True, True, False, False, None)
        self.assertEqual(sends, [])
        self.assertTrue(all(x == 0. for x in vars(output).values()))
        self.assertEqual(actuators.steer, 1.)

  def test_rejects_non_readonly_config(self):
    for long_control, dashcam in ((True, True), (False, False), (True, False)):
      with self.assertRaises(RuntimeError):
        controller.CarController(None, SimpleNamespace(
          openpilotLongitudinalControl=long_control, dashcamOnly=dashcam), None)

  def test_interface_source_guard(self):
    source = (DNGA / "interface.py").read_text()
    self.assertIn("ret.dashcamOnly = True", source)
    self.assertIn("get_safety_config(car.CarParams.SafetyModel.noOutput)", source)
    self.assertIn("ret.openpilotLongitudinalControl = False", source)
    self.assertNotIn("ret.openpilotLongitudinalControl = True", source)


if __name__ == "__main__":
  unittest.main(verbosity=2)
