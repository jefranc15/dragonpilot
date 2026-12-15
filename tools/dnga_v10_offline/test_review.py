import unittest
from review import audit


def sample(phase='BRAKING', t=1, **kw):
    row = dict(diagnostic_schema=4, source_log='synthetic', log_mono_time_ns=t,
               v62_phase=phase, op=[True, False, True, 0, 0, 0, 10], v_ego=11,
               driver_gas_pressed=False, driver_brake_pressed=False,
               hybrid_feedback=dict(ages={'275':0,'08c':0,'2c9':0}, brake_request=-500,
                                    friction=30, torque_actual=120))
    row.update(kw)
    return row


class TestReview(unittest.TestCase):
    def test_overlap(self):
        r=audit([sample()]); self.assertEqual(r['counts']['BRAKING:raw_positive_torque_friction'],1)
        self.assertAlmostEqual(r['gaps']['BRAKING']['median_kph'],3.6)
    def test_transitions(self):
        r=audit([sample('READY'), sample(t=50_000_001), sample('RELEASE',100_000_001)])
        self.assertEqual(r['transitions'],{'READY -> BRAKING':1,'BRAKING -> RELEASE':1})
    def test_stale(self):
        s=sample(); s['hybrid_feedback']['ages']['2c9']=26
        self.assertEqual(audit([s])['counts']['BRAKING:missing_overlap_feedback'],1)
    def test_override(self):
        self.assertEqual(audit([sample(driver_gas_pressed=True)])['counts']['override_or_unknown'],1)
    def test_duplicate(self):
        self.assertEqual(audit([sample(),sample()])['counts']['nonmonotonic'],1)
    def test_missing(self):
        self.assertEqual(audit([sample(hybrid_feedback=None)])['counts']['BRAKING:missing_feedback'],1)
    def test_gap(self):
        self.assertEqual(audit([sample('READY'),sample(t=600_000_001)])['counts']['sampling_gap'],1)
    def test_standstill(self):
        self.assertNotIn('LEGACY_SNG:eligible',audit([sample('LEGACY_SNG')])['counts'])
    def test_flag(self):
        self.assertEqual(audit([sample(op=[True,True,True,0,0,0,10])])['counts']['BRAKING:accel_flag_with_brake_proxy'],1)
    def test_unknown_override(self):
        self.assertEqual(audit([sample(driver_gas_pressed=None)])['counts']['override_or_unknown'],1)
    def test_disabled(self):
        self.assertEqual(audit([sample(op=[False,False,False,0,0,0,0])])['counts']['disabled_or_missing_command'],1)
    def test_schema(self):
        self.assertEqual(audit([sample(diagnostic_schema=3)])['counts']['unsupported'],1)

if __name__=='__main__': unittest.main()
