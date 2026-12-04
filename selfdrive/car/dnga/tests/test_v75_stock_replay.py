"""Synthetic checks for the offline audit, not a controller or HIL test."""
from pathlib import Path
import importlib.util
import unittest

spec = importlib.util.spec_from_file_location(
  "v75_stock_replay", Path(__file__).with_name("v75_stock_replay.py"))
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


class OfflineAuditTests(unittest.TestCase):
  def test_checksum(self):
    addr = 0x271
    prefix = bytes([0, 0x21, 0, 0, 0, 0, 0])
    dat = prefix + bytes([(addr + 10 + sum(prefix)) & 255])
    self.assertTrue(mod.valid_frame(addr, dat))
    self.assertFalse(mod.valid_frame(addr, dat[:-1]))
    self.assertFalse(mod.valid_frame(addr, dat[:-1] + bytes([dat[-1] ^ 1])))

  def test_release_transition_count_once(self):
    a = mod.SegmentAudit()
    a.camera_brake(0, 0x21)
    a.camera_brake(50000000, 0x20)
    a.camera_brake(100000000, 0)
    self.assertEqual(a.counts["release_edges"], 1)
    self.assertEqual(len(a.pending), 1)
    self.assertEqual(a.pending[0]["exit_state"], "0x20")

  def test_gap_not_counted_as_release(self):
    a = mod.SegmentAudit()
    a.camera_brake(0, 0x21)
    a.camera_brake(mod.MAX_GAP_NS + 1, 0)
    self.assertEqual(a.counts["release_edges"], 0)

  def window(self, pedal=False, gap=False):
    a = mod.SegmentAudit()
    a.camera_brake(0, 0x21)
    a.car_state(0, -0.2, 1500, False, False, 10)
    a.camera_brake(50000000, 0)
    for t in range(50000000, 2200000000, 50000000):
      if gap and 500000000 <= t < 1000000000:
        continue
      a.car_state(t, 0.4, 1800, pedal and t == 500000000, False, 10)
    return a.report()

  def test_continuous_release_window(self):
    report = self.window()
    self.assertEqual(report["continuous_no_pedal_release_windows"], 1)
    self.assertAlmostEqual(report["peak_post_release_accel_mps2"], 0.4)

  def test_pedal_excluded(self):
    self.assertEqual(self.window(pedal=True)["continuous_no_pedal_release_windows"], 0)

  def test_missing_data_excluded(self):
    self.assertEqual(self.window(gap=True)["continuous_no_pedal_release_windows"], 0)

  def test_truncated_window_not_complete(self):
    a = mod.SegmentAudit()
    a.camera_brake(0, 0x21)
    a.camera_brake(50000000, 0)
    self.assertEqual(a.report()["incomplete_release_windows"], 1)


if __name__ == "__main__":
  unittest.main(verbosity=2)
