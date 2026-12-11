import unittest
from selfdrive.car.dnga.longitudinal_v62_replay import evaluate_reference


class ReplayTests(unittest.TestCase):
  def test_ready_real_units(self):
    r = evaluate_reference('READY', [20.0, 19.5, 19.0], 2, 20.0)
    self.assertEqual(r.reference_mps, 19.0)
    self.assertEqual(r.recorded_error_mps, 1.0)

  def test_braking_reference_independent(self):
    r = evaluate_reference('BRAKING', [19.0, 18.5], 1, 19.0)
    self.assertEqual(r.reference_mps, 18.5)
    self.assertEqual(r.recorded_error_mps, 0.5)

  def test_release_requires_both_fixture_flags(self):
    for complete, valid in ((False, False), (True, False), (False, True)):
      r = evaluate_reference('RELEASE', [18.0, 19.0], 1, 18.0, 17.0,
                             release_complete=complete, feedback_valid=valid)
      self.assertEqual(r.reference_mps, 17.0)
    r = evaluate_reference('RELEASE', [18.0, 19.0], 1, 18.0, 17.0,
                           release_complete=True, feedback_valid=True)
    self.assertEqual(r.reference_mps, 19.0)

  def test_missing_release_reference(self):
    self.assertIsNone(evaluate_reference('RELEASE', [18.0], 0, 18.0).reference_mps)

  def test_stale_and_disabled(self):
    for kwargs in ({'plan_fresh': False}, {'enabled': False}, {'override': True}):
      self.assertIsNone(evaluate_reference('READY', [18.0], 0, 18.0, **kwargs).reference_mps)

  def test_invalid_speed_and_index(self):
    for speeds, i in (([float('nan')], 0), ([-1.0], 0), ([18.0], 1)):
      with self.assertRaises(ValueError):
        evaluate_reference('READY', speeds, i, 18.0)


if __name__ == '__main__':
  unittest.main()
