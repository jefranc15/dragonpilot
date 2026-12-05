#!/usr/bin/env python3
"""Offline architecture experiment: observability of synthetic brake release.
No CAN, actuator output, runtime decisions, timing calibration or road approval.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import itertools
import json
from pathlib import Path
import unittest


def cases(mode):
  """Reproduce the R4 dimensionless fault grid; no real-world probabilities."""
  biases = [(a,b) for a,b in itertools.product(range(-3,4),repeat=2)]
  for lag, (a,b), outage in itertools.product(range(1,6), biases, (False,True)):
    history = []
    for step in range(8):
      active = step < lag
      x = 'active' if step < max(0,lag+a) else 'clear'
      y = 'active' if step < max(0,lag+b) else 'clear'
      if outage and step == 1:
        x = 'unknown'
      if mode == 'single_proxy':
        observed = (x,)
      elif mode == 'dual_proxy':
        observed = (x,y)
      elif mode == 'ideal_reference_fixture':
        # Oracle supplied as a hypothetical extra observation, not a sensor
        # demonstrated on DNGA. Illustrative upper bound only.
        observed = (x,y,'active' if active else 'clear')
      else:
        raise ValueError('unknown mode')
      history.append(observed)
      yield tuple(history), active, (lag,a,b,outage), step


def analyze(mode):
  groups = defaultdict(lambda: {False:[],True:[]})
  for history, active, scenario, step in cases(mode):
    groups[history][active].append((scenario,step))
  counts = Counter()
  examples = []
  for history, outcomes in groups.items():
    clear, active = outcomes[False], outcomes[True]
    n = len(clear)+len(active)
    ambiguous = bool(clear and active)
    all_clear = all(x == 'clear' for x in history[-1])
    counts['prefix_samples'] += n
    counts['distinct_histories'] += 1
    if ambiguous:
      counts['ambiguous_histories'] += 1
      counts['ambiguous_samples'] += n
    if all_clear:
      counts['all_clear_samples'] += n
      counts['false_clear_samples'] += len(active)
      if ambiguous:
        counts['ambiguous_all_clear_histories'] += 1
        counts['ambiguous_all_clear_samples'] += n
        if len(examples) < 3:
          examples.append(dict(history=history,still_active_fixture=active[0],released_fixture=clear[0]))
  return dict(counts,examples=examples)


def legacy_census(report):
  """Check R3's saved label results, without changing its research policy."""
  groups=defaultdict(set)
  rows=[]
  for c in report['scenarios']:
    history=[]
    for row in c['rows']:
      history.append(row['feedback'])
      key=tuple(history)
      groups[key].add(row['oracle_active'])
      rows.append((key,row['label'],row['oracle_active']))
  positive=[r for r in rows if r[1]=='REVIEW_PROPULSION_INTENT']
  return dict(scenarios=len(report['scenarios']),label_samples=len(positive),
              premature_labels=sum(r[2] for r in positive),
              labels_with_ambiguous_observation_history=sum(len(groups[r[0]])>1 for r in positive))


def evaluate(report):
  return dict(method='synthetic observation history equivalence; no physical plant or command evaluation',
              modes={m:analyze(m) for m in ('single_proxy','dual_proxy','ideal_reference_fixture')},
              legacy=legacy_census(report), physical_release_verified=False,
              controller_validated=False,hil_executed=False,road_authorized=False)


class Tests(unittest.TestCase):
  def test_grid_size(self):
    self.assertEqual(len(list(cases('dual_proxy'))),490*8)
  def test_single_ambiguous(self):
    self.assertGreater(analyze('single_proxy')['ambiguous_all_clear_samples'],0)
  def test_dual_ambiguous(self):
    self.assertGreater(analyze('dual_proxy')['ambiguous_all_clear_samples'],0)
  def test_dual_false_clear(self):
    self.assertEqual(analyze('dual_proxy')['false_clear_samples'],114)
  def test_ideal_is_fixture_only(self):
    self.assertEqual(analyze('ideal_reference_fixture').get('ambiguous_histories',0),0)
  def test_examples_opposite_truth(self):
    rows=list(cases('dual_proxy'))
    for ex in analyze('dual_proxy')['examples']:
      for truth,name in [(True,'still_active_fixture'),(False,'released_fixture')]:
        scenario,step=ex[name]
        self.assertIn((ex['history'],truth,scenario,step),rows)
  def test_history_partition(self):
    for mode in ('single_proxy','dual_proxy','ideal_reference_fixture'):
      r=analyze(mode)
      self.assertLessEqual(r.get('ambiguous_all_clear_samples',0),r['all_clear_samples'])
      self.assertEqual(r['prefix_samples'],3920)
  def test_legacy_ambiguity(self):
    r={'scenarios':[{'rows':[{'feedback':'clear','oracle_active':active,'label':'REVIEW_PROPULSION_INTENT'}]} for active in (True,False)]}
    self.assertEqual(legacy_census(r)['labels_with_ambiguous_observation_history'],2)
  def test_no_authorization(self):
    self.assertFalse(evaluate({'scenarios':[]})['road_authorized'])


if __name__=='__main__':
  p=argparse.ArgumentParser(description=__doc__)
  p.add_argument('legacy_report',nargs='?');p.add_argument('--self-test',action='store_true')
  a=p.parse_args()
  if a.self_test: unittest.main(argv=['v82_observability'],verbosity=2)
  elif a.legacy_report:
    raw=Path(a.legacy_report).read_bytes()
    r=evaluate(json.loads(raw));r['legacy_sha256']=hashlib.sha256(raw).hexdigest()
    print(json.dumps(r,indent=2))
  else: p.error('legacy report required')
