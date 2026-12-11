import unittest
from v61_stock_informed_audit import audit


def row(**changes):
  r = dict(t=1, camera_age_s=0.02, op_age_s=0.02, feedback_age_s=0.02,
           camera_enabled=1, camera_is_accel=0, camera_is_decel=1,
           op_enabled=1, op_is_accel=1, op_is_decel=0,
           feedback_brake_active=0, driver_override=0, rpm=2800, a_ego=-0.2)
  r.update(changes)
  return r


class StockInformedAuditTests(unittest.TestCase):
  def check(self, label, **changes):
    self.assertEqual(audit([row(**changes)])['counts'], {label: 1})

  def test_disagreement(self):
    self.check('OP_CAMERA_MODE_DISAGREEMENT')

  def test_brake_proxy(self):
    self.check('OP_ACCEL_WITH_BRAKE_PROXY', feedback_brake_active=1)

  def test_stale_camera(self):
    self.check('INSUFFICIENT_EVIDENCE', camera_age_s=0.5)

  def test_missing_feedback(self):
    self.check('INSUFFICIENT_EVIDENCE', feedback_brake_active='')

  def test_negative_age(self):
    self.check('INSUFFICIENT_EVIDENCE', op_age_s=-0.01)

  def test_unknown_bit(self):
    self.check('INSUFFICIENT_EVIDENCE', camera_is_decel='unknown')

  def test_override(self):
    self.check('DRIVER_OVERRIDE', driver_override=1)

  def test_contradictory_bits(self):
    self.check('CONTRADICTORY_MODE_BITS', op_is_decel=1)

  def test_matching_not_authority(self):
    self.check('MATCHING_MODE_NOT_VALIDATED', op_is_accel=0, op_is_decel=1)

  def test_duplicate_timestamp(self):
    with self.assertRaises(ValueError):
      audit([row(), row()])


if __name__ == '__main__':
  unittest.main()
