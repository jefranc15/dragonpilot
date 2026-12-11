import unittest
from selfdrive.car.dnga.longitudinal_v62_review import review_reference


class ReferenceReviewTests(unittest.TestCase):
  def test_ready_tracks_synthetic_reference(self):
    self.assertEqual(review_reference('READY', 0.6).reference, 0.6)

  def test_braking_tracks_reference_without_brake_magnitude(self):
    self.assertEqual(review_reference('BRAKING', 0.4, 0.6).reference, 0.4)

  def test_release_waits_for_both_conditions(self):
    for complete, valid in ((False, False), (True, False), (False, True)):
      self.assertEqual(review_reference('RELEASE', 0.8, 0.4, complete, valid).reference, 0.4)
    self.assertEqual(review_reference('RELEASE', 0.8, 0.4, True, True).reference, 0.8)

  def test_disabled_and_override(self):
    self.assertIsNone(review_reference('BRAKING', 0.4, enabled=False).reference)
    self.assertIsNone(review_reference('RELEASE', 0.8, override=True).reference)

  def test_missing_and_invalid(self):
    self.assertIsNone(review_reference('READY', None).reference)
    self.assertIsNone(review_reference('RELEASE', 0.8).reference)
    for value in (-0.1, 1.1, float('nan')):
      with self.assertRaises(ValueError):
        review_reference('READY', value)


if __name__ == '__main__':
  unittest.main()
