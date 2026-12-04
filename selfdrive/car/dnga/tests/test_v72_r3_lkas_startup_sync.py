"""Disconnected, synthetic LKAS startup/inhibit regressions."""
import importlib.util
from pathlib import Path
import unittest

DNGA = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("r3_lkas_sync", DNGA / "lkas_startup_sync.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
LkasStartupSync = module.LkasStartupSync


class StartupSyncTests(unittest.TestCase):
  def setUp(self):
    self.sync = LkasStartupSync()

  def step(self, tick, hud=True, acc=False, button=False, hud_tick=None, acc_tick=None):
    return self.sync.update(tick, tick if hud_tick is None else hud_tick, hud,
                            tick if acc_tick is None else acc_tick, acc, button)

  def startup(self, hud=True, start=1):
    self.assertFalse(self.step(start, hud=hud))
    self.assertFalse(self.step(start + 1, hud=hud))
    return self.step(start + 2, hud=hud)

  def test_startup_factory_on(self):
    self.assertTrue(self.startup())
    self.assertTrue(self.sync.initialized)
    self.assertTrue(self.sync.local_latch)
    self.assertTrue(self.step(4, acc=True))

  def test_startup_factory_off(self):
    self.assertFalse(self.startup(hud=False))
    self.assertTrue(self.sync.initialized)
    self.assertFalse(self.sync.local_latch)
    self.assertFalse(self.step(4, hud=True, acc=True))

  def test_already_active_acc_cannot_initialize(self):
    for t in range(1, 8):
      self.assertFalse(self.step(t, acc=True))
    self.assertFalse(self.sync.initialized)
    self.assertTrue(self.startup(start=8))

  def test_repeated_cached_hud_does_not_count(self):
    for t in range(1, 10):
      self.assertFalse(self.step(t, hud_tick=1))
    self.assertFalse(self.sync.initialized)
    self.assertFalse(self.step(10))
    self.assertTrue(self.step(11))

  def test_changing_hud_restarts_sample_count(self):
    self.assertFalse(self.step(1, hud=True))
    self.assertFalse(self.step(2, hud=False))
    self.assertFalse(self.step(3, hud=True))
    self.assertFalse(self.step(4, hud=True))
    self.assertTrue(self.step(5, hud=True))

  def test_missing_or_invalid_acc_never_seeds(self):
    for t in range(1, 5):
      self.assertFalse(self.step(t, acc=None))
    for t in range(5, 9):
      self.assertFalse(self.step(t, acc=False, acc_tick=-1000000))
    self.assertFalse(self.sync.initialized)

  def test_held_startup_button_never_seeds(self):
    for t in range(1, 5):
      self.assertFalse(self.step(t, button=True))
    self.assertTrue(self.startup(start=5))

  def test_factory_off_inhibits_and_active_recovery_does_not_rearm(self):
    self.assertTrue(self.startup())
    self.assertFalse(self.step(4, hud=False, acc=True))
    self.assertFalse(self.step(5, hud=True, acc=True))
    self.assertTrue(self.step(6, hud=True, acc=False))

  def test_stale_hud_inhibits(self):
    self.assertTrue(self.startup())
    self.assertFalse(self.step(19, hud_tick=3, acc=True))
    self.assertFalse(self.step(20, acc=True))
    self.assertTrue(self.step(21, acc=False))

  def test_stale_acc_inhibits(self):
    self.assertTrue(self.startup())
    self.assertFalse(self.step(19, acc_tick=3, acc=True))
    self.assertFalse(self.step(20, acc=True))
    self.assertTrue(self.step(21, acc=False))

  def test_button_release_disarms(self):
    self.assertTrue(self.startup())
    self.assertTrue(self.step(4, acc=True, button=True))
    self.assertFalse(self.step(5, acc=True, button=False))
    self.assertFalse(self.sync.local_latch)
    self.assertFalse(self.step(6, acc=True))

  def test_button_on_during_active_acc_cannot_rearm(self):
    self.assertFalse(self.startup(hud=False))
    self.assertFalse(self.step(4, button=True, acc=True))
    self.assertFalse(self.step(5, button=False, acc=True))
    self.assertTrue(self.sync.local_latch)
    self.assertFalse(self.step(6, acc=True))
    self.assertTrue(self.step(7, acc=False))

  def test_future_observations_are_rejected(self):
    self.assertFalse(self.step(1, hud_tick=2))
    self.assertFalse(self.step(2, acc_tick=3))
    self.assertFalse(self.sync.initialized)

  def test_existing_gate_and_events_preserved(self):
    interface = (DNGA / "interface.py").read_text()
    controller = (DNGA / "carcontroller.py").read_text()
    state = (DNGA / "carstate.py").read_text()
    self.assertIn("self.lkas_latch = False", state)
    self.assertIn("self.lkas_latch = self.r3_lkas_sync.update(", state)
    self.assertIn("if not self.CS.lkas_latch:", interface)
    self.assertIn("events.add(car.CarEvent.EventName.buttonCancel)", interface)
    self.assertNotIn("events.add(car.CarEvent.EventName.pcmEnable)", interface)
    self.assertIn("steer_req = (enabled or self.stock_ldw) and CS.lkas_latch", controller)
    self.assertIn("ret.openpilotLongitudinalControl = False", interface)
    self.assertIn("get_safety_config(car.CarParams.SafetyModel.dngaStock)", interface)


if __name__ == "__main__":
  unittest.main(verbosity=2)
