#!/usr/bin/env python3
"""Compare offline selected trace rows, not vehicle actuation or safety."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import unittest

KINDS = ('carState', 'longitudinalPlan', 'can', 'sendcan')


def index(windows):
  result = {}
  for window in windows:
    key = (window['segment'], window['reference']['start_ns'])
    if key in result:
      raise ValueError('duplicate window: %r' % (key,))
    result[key] = window
  return result


def row_groups(window):
  groups = defaultdict(Counter)
  for row in window['rows']:
    key = (row['ns'], row['kind'])
    if row['kind'] not in KINDS:
      raise ValueError('unexpected row kind')
    # Exact comparison, including multiplicity. Order within equal timestamps
    # is immaterial to this census; it is not an event-order proof.
    groups[key][json.dumps(row, sort_keys=True, allow_nan=False)] += 1
  return groups


def compare(limited, native):
  output = {}
  for dataset in ('stock', 'v6'):
    old, new = index(limited[dataset]), index(native[dataset])
    missing_windows, extra_windows = sorted(old.keys()-new.keys()), sorted(new.keys()-old.keys())
    totals = {k: Counter() for k in KINDS}
    fields = Counter()
    examples = []
    reference_mismatches = []
    for key in sorted(old.keys() | new.keys()):
      a, b = old.get(key), new.get(key)
      if a is not None and b is not None and a['reference'] != b['reference']:
        reference_mismatches.append(key)
      ga = row_groups(a) if a is not None else {}
      gb = row_groups(b) if b is not None else {}
      for t in sorted(ga.keys() | gb.keys()):
        left, right = ga.get(t, Counter()), gb.get(t, Counter())
        shared = left & right
        only_a, only_b = left-right, right-left
        c = totals[t[1]]
        c['limited_rows'] += sum(left.values())
        c['native_rows'] += sum(right.values())
        c['exact_rows'] += sum(shared.values())
        c['limited_only_rows'] += sum(only_a.values())
        c['native_only_rows'] += sum(only_b.values())
        if not only_a and not only_b:
          continue
        # Attribute field differences only for unambiguous unmatched pairs.
        changed = []
        if sum(only_a.values()) == sum(only_b.values()) == 1:
          la, rb = json.loads(next(iter(only_a))), json.loads(next(iter(only_b)))
          changed = sorted(f for f in la.keys() | rb.keys() if f not in la or f not in rb or la[f] != rb[f])
          for f in changed:
            fields[t[1]+'.'+f] += 1
        if len(examples) < 12:
          examples.append(dict(segment=key[0], release_ns=key[1], event_ns=t[0], kind=t[1],
                               limited_only=sum(only_a.values()), native_only=sum(only_b.values()), changed_fields=changed))
    exact = not (missing_windows or extra_windows or reference_mismatches or any(c['limited_only_rows'] or c['native_only_rows'] for c in totals.values()))
    output[dataset] = dict(limited_windows=len(old), native_windows=len(new), missing_windows=missing_windows,
                           extra_windows=extra_windows, reference_mismatches=reference_mismatches,
                           by_kind={k:dict(c) for k,c in totals.items()}, field_mismatches=dict(fields),
                           examples=examples, selected_rows_exact=exact)
  return dict(datasets=output, selected_rows_exact=all(d['selected_rows_exact'] for d in output.values()),
              method='exact selected-row multiset comparison; input provenance not independently attested',
              physical_release_verified=False, hil_executed=False, road_authorized=False)


class Tests(unittest.TestCase):
  def fixture(self):
    return {'stock':[{'segment':'s', 'reference':{'start_ns':1}, 'rows':[
      {'ns':1,'kind':'longitudinalPlan','plan_accel':.25,'source':'cruise'},
      {'ns':2,'kind':'carState','rpm':900.}]}], 'v6':[]}

  def test_match(self):
    self.assertTrue(compare(self.fixture(), self.fixture())['selected_rows_exact'])

  def test_field_change(self):
    a,b=self.fixture(),self.fixture()
    b['stock'][0]['rows'][0]['plan_accel']=.5
    r=compare(a,b)
    self.assertFalse(r['selected_rows_exact'])
    self.assertEqual(r['datasets']['stock']['field_mismatches'],{'longitudinalPlan.plan_accel':1})

  def test_missing_row(self):
    a,b=self.fixture(),self.fixture(); b['stock'][0]['rows'].pop()
    self.assertEqual(compare(a,b)['datasets']['stock']['by_kind']['carState']['limited_only_rows'],1)

  def test_extra_row(self):
    a,b=self.fixture(),self.fixture(); b['stock'][0]['rows'].append({'ns':3,'kind':'can','friction_raw':5})
    self.assertEqual(compare(a,b)['datasets']['stock']['by_kind']['can']['native_only_rows'],1)

  def test_duplicate_row_multiplicity(self):
    a,b=self.fixture(),self.fixture(); b['stock'][0]['rows']*=2
    self.assertFalse(compare(a,b)['selected_rows_exact'])

  def test_order_within_timestamp(self):
    a,b=self.fixture(),self.fixture()
    for x in (a,b): x['stock'][0]['rows'].append({'ns':1,'kind':'longitudinalPlan','plan_accel':.5})
    b['stock'][0]['rows'].reverse()
    self.assertTrue(compare(a,b)['selected_rows_exact'])

  def test_missing_window(self):
    a,b=self.fixture(),self.fixture(); b['stock']=[]
    self.assertEqual(compare(a,b)['datasets']['stock']['missing_windows'],[('s',1)])

  def test_duplicate_window(self):
    a,b=self.fixture(),self.fixture(); b['stock']*=2
    with self.assertRaises(ValueError): compare(a,b)

  def test_reference_mismatch(self):
    a,b=self.fixture(),self.fixture(); b['stock'][0]['reference']['peak_accel']=1
    self.assertFalse(compare(a,b)['selected_rows_exact'])

  def test_nonfinite_rejected(self):
    a,b=self.fixture(),self.fixture(); b['stock'][0]['rows'][0]['plan_accel']=float('nan')
    with self.assertRaises(ValueError): compare(a,b)

  def test_no_authorization(self):
    self.assertFalse(compare(self.fixture(),self.fixture())['road_authorized'])


if __name__ == '__main__':
  p=argparse.ArgumentParser(description=__doc__)
  p.add_argument('limited',nargs='?');p.add_argument('native',nargs='?');p.add_argument('--self-test',action='store_true')
  a=p.parse_args()
  if a.self_test:
    unittest.main(argv=['v81_trace_crosscheck'],verbosity=2)
  elif a.limited and a.native:
    x,y=(Path(f).read_bytes() for f in (a.limited,a.native))
    r=compare(json.loads(x),json.loads(y))
    r['limited_sha256']=hashlib.sha256(x).hexdigest();r['native_sha256']=hashlib.sha256(y).hexdigest()
    print(json.dumps(r,indent=2))
  else:
    p.error('both trace files required')
