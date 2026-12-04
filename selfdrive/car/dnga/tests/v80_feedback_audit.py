#!/usr/bin/env python3
"""Offline evidence-quality audit. No actuation, runtime imports or CAN writes.

Agreement of two raw proxies is not proof of physical brake release. The
150 ms matching interval and raw proxy definitions are inherited diagnostic
conventions, not calibrated timing or physical limits.
"""
import argparse
from collections import Counter
import itertools
import json
import math
import statistics
import unittest

MAX_AGE_NS = 150000000


def evidence(now, first, second, max_age=MAX_AGE_NS):
  """Classify observation quality; pairs are (timestamp, proxy label)."""
  def usable(pair):
    return (pair is not None and pair[1] in ('active', 'clear') and
            0 <= now - pair[0] <= max_age)
  if not usable(first) or not usable(second):
    return 'MISSING_OR_STALE'
  if first[1] != second[1]:
    return 'PROXY_DISAGREEMENT'
  return 'BOTH_ACTIVE' if first[1] == 'active' else 'BOTH_CLEAR_UNVERIFIED'


def window_audit(w):
  start = w['reference']['start_ns']
  cache = {}
  counts = Counter()
  positive = Counter()
  last_ts = None
  repeated_pairs = 0
  last_pair = None
  for row in w['rows']:
    t = row['ns']
    if last_ts is not None and t < last_ts:
      raise ValueError('unordered trace')
    last_ts = t
    for key in ('hybrid_raw', 'friction_raw'):
      if key in row:
        raw = row[key]
        label = 'unknown'
        if isinstance(raw, (float, int)) and math.isfinite(raw):
          label = 'active' if (raw < -100 if key == 'hybrid_raw' else raw > 0) else 'clear'
        cache[key] = (t, label)
    if row['kind'] != 'longitudinalPlan' or not start <= t <= start + 2000000000:
      continue
    pair = (cache.get('hybrid_raw'), cache.get('friction_raw'))
    classification = evidence(t, *pair)
    counts[classification] += 1
    if pair == last_pair:
      repeated_pairs += 1
    last_pair = pair
    demand = row.get('plan_accel', float('nan'))
    if math.isfinite(demand) and demand > 0:
      positive[classification] += 1
  return dict(segment=w['segment'], start_ns=start, counts=dict(counts),
              positive_plan_counts=dict(positive), repeated_pairs=repeated_pairs,
              physical_release_verified=False)


def audit(traces):
  out = {}
  for name in ('stock', 'v6'):
    windows = [window_audit(w) for w in traces[name]]
    counts, positive = Counter(), Counter()
    for w in windows:
      counts.update(w['counts']); positive.update(w['positive_plan_counts'])
    out[name] = dict(windows=len(windows), counts=dict(counts),
      positive_plan_counts=dict(positive),
      windows_with_disagreement=sum(w['counts'].get('PROXY_DISAGREEMENT',0)>0 for w in windows),
      windows_with_missing=sum(w['counts'].get('MISSING_OR_STALE',0)>0 for w in windows),
      repeated_pairs=sum(w['repeated_pairs'] for w in windows), details=windows)
  return out


def fault_case(lag, bias_a, bias_b, outage):
  # Dimensionless synthetic steps. No real vehicle timing assumptions.
  counts = Counter()
  for step in range(8):
    oracle_active = step < lag
    a = 'active' if step < max(0,lag+bias_a) else 'clear'
    b = 'active' if step < max(0,lag+bias_b) else 'clear'
    if outage and step == 1: a = 'unknown'
    label = evidence(step,(step,a),(step,b),0)
    counts[label] += 1
    if oracle_active and label == 'BOTH_CLEAR_UNVERIFIED':
      counts['false_clear_agreement'] += 1
  return dict(counts)


def fault_grid():
  out = {}
  for name, biases in [('one_unbiased_proxy', [(a,0) for a in range(-3,4)]),
                       ('shared_bias', [(a,a) for a in range(-3,4)]),
                       ('independent_bias_grid', list(itertools.product(range(-3,4),repeat=2)))]:
    cases = [fault_case(lag,a,b,outage) for lag in range(1,6) for a,b in biases for outage in (False,True)]
    out[name] = dict(cases=len(cases),
      cases_with_false_clear_agreement=sum(c.get('false_clear_agreement',0)>0 for c in cases),
      false_clear_samples=sum(c.get('false_clear_agreement',0) for c in cases),
      cases_with_disagreement=sum(c.get('PROXY_DISAGREEMENT',0)>0 for c in cases))
  return out


class Tests(unittest.TestCase):
  def test_missing(self): self.assertEqual(evidence(1,None,(1,'clear')), 'MISSING_OR_STALE')
  def test_stale(self): self.assertEqual(evidence(2,(0,'clear'),(2,'clear'),1), 'MISSING_OR_STALE')
  def test_future(self): self.assertEqual(evidence(1,(2,'clear'),(1,'clear')), 'MISSING_OR_STALE')
  def test_unknown(self): self.assertEqual(evidence(1,(1,'unknown'),(1,'clear')), 'MISSING_OR_STALE')
  def test_disagreement(self): self.assertEqual(evidence(1,(1,'active'),(1,'clear')), 'PROXY_DISAGREEMENT')
  def test_active(self): self.assertEqual(evidence(1,(1,'active'),(1,'active')), 'BOTH_ACTIVE')
  def test_clear_not_verified(self): self.assertEqual(evidence(1,(1,'clear'),(1,'clear')), 'BOTH_CLEAR_UNVERIFIED')
  def test_one_unbiased_proxy(self): self.assertEqual(fault_grid()['one_unbiased_proxy']['cases_with_false_clear_agreement'],0)
  def test_common_mode_limitation(self): self.assertGreater(fault_grid()['shared_bias']['cases_with_false_clear_agreement'],0)
  def test_cached_pair_count(self):
    w=dict(segment='fixture',reference={'start_ns':0},rows=[dict(ns=0,kind='can',hybrid_raw=0,friction_raw=0),dict(ns=1,kind='longitudinalPlan',plan_accel=1),dict(ns=2,kind='longitudinalPlan',plan_accel=1)])
    r=window_audit(w);self.assertEqual(r['repeated_pairs'],1);self.assertFalse(r['physical_release_verified'])
  def test_unsorted(self):
    w=dict(segment='fixture',reference={'start_ns':0},rows=[dict(ns=2,kind='can'),dict(ns=1,kind='can')])
    with self.assertRaises(ValueError): window_audit(w)


if __name__ == '__main__':
  p=argparse.ArgumentParser(description=__doc__)
  p.add_argument('traces',nargs='?');p.add_argument('--self-test',action='store_true')
  a=p.parse_args()
  if a.self_test:
    unittest.main(argv=['v80_feedback_audit'],verbosity=2)
  else:
    result=dict(fault_grid=fault_grid(),hil_executed=False,road_authorized=False,
      physical_release_verified=False,method='offline proxy agreement and synthetic fault census; not vehicle dynamics')
    if a.traces:
      with open(a.traces) as f: result['trace_audit']=audit(json.load(f))
    print(json.dumps(result,indent=2))
