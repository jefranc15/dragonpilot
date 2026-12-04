#!/usr/bin/env python3
"""Offline validation dossier. Never returns commands or authorizes deployment."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import statistics
import unittest

FILES = ('native_results.json', 'v80_v6_native.json', 'v80_stock_context.json',
         'v80_r23_results.json', 'v80_r4_results.json')


def release_windows(report):
  result = {}
  for segment in report['segments']:
    for w in segment['completed_release_windows']:
      if not w['continuous'] or w['pedal_seen'] or not w['samples']:
        continue
      key = (segment['segment'], w['start_ns'])
      if key in result or not all(math.isfinite(w[k]) for k in ('peak_accel', 'peak_rpm')):
        raise ValueError('duplicate or nonfinite release reference')
      result[key] = w
  return result


def metrics(windows):
  peaks = [w['peak_accel'] for w in windows.values()]
  return dict(windows=len(peaks), median=statistics.median(peaks), maximum=max(peaks),
              maximum_rpm=max(w['peak_rpm'] for w in windows.values()))


def check_features(rows, refs):
  seen = set()
  for r in rows:
    key = (r['segment'], r['start_ns'])
    if key in seen or key not in refs or not math.isclose(r['peak'], refs[key]['peak_accel'], abs_tol=1e-6):
      return False
    seen.add(key)
  return bool(seen)


def context_matches(report):
  counts = Counter()
  for s in report['segments']:
    counts.update(s['counts'])
  if counts != Counter(report['summary']['counts']):
    return False
  for flag in ('positive_plan_with_active_feedback', 'negative_plan_without_lead_proxy'):
    episodes = [e for s in report['segments'] for e in s['episodes'][flag]]
    summary = report['summary'][flag]
    if any(e['samples'] < 1 or e['last_ns'] < e['first_ns'] for e in episodes):
      return False
    if not (len(episodes) == summary['episodes'] and
            sum(e['samples'] for e in episodes) == summary['samples'] == counts[flag]):
      return False
  return True


def evaluate(stock, v6, context, forecast, feedback):
  s, v = release_windows(stock), release_windows(v6)
  sm, vm = metrics(s), metrics(v)
  top = sorted(v, key=lambda k: v[k]['peak_accel'], reverse=True)[:3]
  checks = {
    'native_reference_counts': len(s) == 44 and len(v) == 13,
    'historical_top_three_match': top == [(w['segment'], w['start_ns']) for w in v6['summary']['top']],
    'context_episode_accounting': context_matches(context),
    'forecast_reference_consistency': check_features(forecast['stock_features'], s) and check_features(forecast['v6_features'], v),
    'forecast_coverage_accounting': forecast['stock_windows'] == len(s) and forecast['v6_windows'] == len(v) and forecast['stock_usable'] == len(forecast['stock_features']) and forecast['v6_usable'] == len(forecast['v6_features']),
    'feedback_window_accounting': feedback['trace_audit']['stock']['windows'] == len(s) and feedback['trace_audit']['v6']['windows'] == len(v),
    'common_mode_limitation_retained': feedback['fault_grid']['shared_bias']['cases_with_false_clear_agreement'] > 0,
    'no_source_claims_road_or_hil': all(d.get('road_authorized') is False and d.get('hil_executed') is False for d in (stock,v6,context,forecast,feedback)),
  }
  return dict(checks=checks, consistent=all(checks.values()), stock=sm, v6=vm,
              historical_windows_above_observed_stock_max=sum(w['peak_accel']>sm['maximum'] for w in v.values()),
              blocked_validation=['native_R2_planner_trace_crosscheck','calibrated_independent_feedback',
                'representative_closed_loop_vehicle_model','curve_and_stop_go_holdout',
                'independent_safety_enforcement','physical_HIL'],
              runtime_integration_verified=False, hil_executed=False, road_authorized=False)


def load(root):
  docs, hashes = [], {}
  for name in FILES:
    raw = (Path(root)/name).read_bytes()
    docs.append(json.loads(raw))
    hashes[name] = hashlib.sha256(raw).hexdigest()
  result = evaluate(*docs)
  result['input_sha256'] = hashes
  return result


class Tests(unittest.TestCase):
  def fixture(self):
    w = dict(start_ns=1, continuous=True, pedal_seen=False, samples=2, peak_accel=.5, peak_rpm=1000.)
    return dict(segments=[dict(segment='x', completed_release_windows=[w])])

  def test_release_window(self):
    self.assertEqual(metrics(release_windows(self.fixture()))['maximum'], .5)

  def test_pedal_excluded(self):
    r=self.fixture(); r['segments'][0]['completed_release_windows'][0]['pedal_seen']=True
    self.assertEqual(release_windows(r), {})

  def test_incomplete_excluded(self):
    r=self.fixture(); r['segments'][0]['completed_release_windows'][0]['continuous']=False
    self.assertEqual(release_windows(r), {})

  def test_duplicate_rejected(self):
    r=self.fixture(); r['segments']*=2
    with self.assertRaises(ValueError): release_windows(r)

  def test_nonfinite_rejected(self):
    r=self.fixture(); r['segments'][0]['completed_release_windows'][0]['peak_accel']=float('nan')
    with self.assertRaises(ValueError): release_windows(r)

  def test_feature_mismatch(self):
    self.assertFalse(check_features([dict(segment='x', start_ns=1, peak=2.)], release_windows(self.fixture())))

  def test_feature_match(self):
    self.assertTrue(check_features([dict(segment='x', start_ns=1, peak=.5)], release_windows(self.fixture())))


if __name__ == '__main__':
  p=argparse.ArgumentParser(description=__doc__)
  p.add_argument('directory', nargs='?'); p.add_argument('--self-test',action='store_true')
  a=p.parse_args()
  if a.self_test: unittest.main(argv=['v81_evidence'],verbosity=2)
  elif a.directory:
    r=load(a.directory); print(json.dumps(r,indent=2)); raise SystemExit(0 if r['consistent'] else 1)
  else: p.error('directory required')
