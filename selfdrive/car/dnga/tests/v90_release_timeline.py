#!/usr/bin/env python3
"""Read-only recorded release timeline; no CAN output or controller policy."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import unittest


def window(w):
  t = w['reference']['start_ns']
  rows = sorted(w['rows'], key=lambda r: r['ns'])
  pre = [r for r in rows if r['kind'] == 'carState' and r['ns'] < t]
  post = [r for r in rows if r['kind'] == 'carState' and t <= r['ns'] <= t+2000000000]
  if not pre or not post:
    raise ValueError('missing vehicle state')
  peak = max(post, key=lambda r:r['accel'])
  rpm = max(post, key=lambda r:r['rpm'])
  plans = [r for r in rows if r['kind']=='longitudinalPlan' and 0 <= peak['ns']-r['ns'] <= 150000000]
  # Descriptive match, not a verified controller input or physical state.
  plan = plans[-1] if plans else None
  return dict(segment=w['segment'],release_ns=t,pre_rpm=pre[-1]['rpm'],pre_speed_kph=pre[-1]['speed']*3.6,
    peak_accel=peak['accel'],peak_accel_s=(peak['ns']-t)/1e9,
    peak_rpm=rpm['rpm'],peak_rpm_s=(rpm['ns']-t)/1e9,rpm_change=rpm['rpm']-pre[-1]['rpm'],
    peak_plan=plan['plan_accel'] if plan else None,peak_plan_source=plan['source'] if plan else None,
    pedal_observed=any(r['pedal'] for r in pre+post),
    peak_matches_reference=abs(peak['accel']-w['reference']['peak_accel'])<=1e-6)


def analyze(traces):
  out={k:[window(w) for w in traces[k]] for k in ('stock','v6')}
  maximum=max(r['peak_accel'] for r in out['stock'])
  top=sorted([r for r in out['v6'] if r['peak_accel']>maximum],key=lambda r:r['peak_accel'],reverse=True)
  return dict(windows=out,counts={k:len(v) for k,v in out.items()},stock_observed_max=maximum,
    v6_above_stock_max=top,reference_mismatches=sum(not r['peak_matches_reference'] for v in out.values() for r in v),
    actual_acc_target_and_mode_recorded=False,physical_cause_verified=False,road_authorized=False)


class Tests(unittest.TestCase):
  def fixture(self):
    return dict(segment='test',reference=dict(start_ns=1000000000,peak_accel=1.),rows=[
      dict(ns=900000000,kind='carState',accel=-.1,speed=10.,rpm=1000.,pedal=False),
      dict(ns=1100000000,kind='longitudinalPlan',plan_accel=.2,source='cruise'),
      dict(ns=1200000000,kind='carState',accel=1.,speed=10.1,rpm=1500.,pedal=False)])
  def test_timing(self): self.assertEqual(window(self.fixture())['peak_accel_s'],.2)
  def test_match(self): self.assertTrue(window(self.fixture())['peak_matches_reference'])
  def test_plan(self): self.assertEqual(window(self.fixture())['peak_plan'],.2)
  def test_no_future_plan(self):
    w=self.fixture();w['rows'][1]['ns']=1300000000;self.assertIsNone(window(w)['peak_plan'])
  def test_stale_plan(self):
    w=self.fixture();w['rows'][1]['ns']=900000000;self.assertIsNone(window(w)['peak_plan'])
  def test_missing(self):
    w=self.fixture();w['rows'].pop(0)
    with self.assertRaises(ValueError):window(w)
  def test_no_physical_claim(self):
    w=self.fixture();self.assertFalse(analyze({'stock':[w],'v6':[w]})['road_authorized'])


if __name__=='__main__':
  p=argparse.ArgumentParser(description=__doc__);p.add_argument('traces',nargs='?');p.add_argument('--self-test',action='store_true');a=p.parse_args()
  if a.self_test: unittest.main(argv=['v90_release_timeline'],verbosity=2)
  elif a.traces:
    raw=Path(a.traces).read_bytes();r=analyze(json.loads(raw));r['input_sha256']=hashlib.sha256(raw).hexdigest();print(json.dumps(r,indent=2))
  else:p.error('traces required')
