import unittest
from types import SimpleNamespace
from selfdrive.car.dnga.stock_release_observer import compare, recent


class ObserverTests(unittest.TestCase):
  def test_invalid(self):
    self.assertIsNone(recent((10, None), 10))

  def test_stale(self):
    self.assertIsNone(recent((10, (1,)), 26))

  def test_future(self):
    self.assertIsNone(recent((10, (1,)), 9))

  def test_boundary(self):
    self.assertEqual(recent((10, (1,)), 25), (1,))

  def test_no_mutation_and_unknown_feedback(self):
    command = SimpleNamespace(enabled=True, is_accel=True, is_decel=False,
                              brake_state=1, pump=0, magnitude=200, speed=10)
    before = vars(command).copy()
    result = compare(20, (20, None), (20, (True, True, False, True, 35)),
                     command, (False, False), 10, None)
    self.assertEqual(vars(command), before)
    self.assertIsNone(result['camera_brake'])
    self.assertIsNone(result['brake_proxy_active'])
    self.assertTrue(result['mode_diff'])

  def test_hold_bits_not_classified_as_fault(self):
    command = SimpleNamespace(enabled=True, is_accel=True, is_decel=True,
                              brake_state=49, pump=-0.4, magnitude=1200, speed=0)
    result = compare(20, None, (20, (True, True, True, True, 0)),
                     command, (True, True), 0, 0)
    self.assertFalse(result['mode_diff'])


if __name__ == '__main__':
  unittest.main()
