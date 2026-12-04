#!/usr/bin/env python3
"""Offline evidence census. No control policy changes, CAN output or HIL."""
import argparse
import bz2
from collections import Counter
import json
import math
import statistics
import unittest
import zipfile

from v80_trace_replay import TraceAudit, TraceTests, MAX_AGE
from v75_stock_replay import SegmentAudit, valid_frame

FLAGS = ('positive_plan_with_active_feedback', 'negative_plan_without_lead_proxy')


class ContextAudit(TraceAudit):
  def __init__(self):
    super().__init__()
    self.contexts = {f: Counter() for f in FLAGS}
    self.runs = {f: [] for f in FLAGS}
    self.current = {f: None for f in FLAGS}
    self.last_ts = None

  def ingest(self, event):
    if event.which() != 'longitudinalPlan':
      return super().ingest(event)
    ts = int(event.logMonoTime)
    state = self.fresh('state', ts)
    camera = self.fresh((2, 0x273), ts)
    brake = self.fresh((1, 0x275), ts)
    friction = self.fresh((1, 0x08c), ts)
    pedal = self.pedal_since_plan or (state is not None and state[2])
    before = {f: self.counts[f] for f in FLAGS}
    super().ingest(event)
    source = str(event.longitudinalPlan.longitudinalPlanSource)
    gap = self.last_ts is None or not 0 < ts - self.last_ts <= MAX_AGE
    self.last_ts = ts
    for flag in FLAGS:
      hit = self.counts[flag] > before[flag]
      if gap or not hit:
        self.current[flag] = None
      if not hit:
        continue
      # Use the exact same census predicate as the original adapter.
      self.contexts[flag]['source:' + source] += 1
      self.contexts[flag]['pedal:' + ('observed' if pedal else 'not_observed')] += 1
      self.contexts[flag]['standstill:' + str(state[1])] += 1
      self.contexts[flag]['engagement_agrees:' + str(camera[0] == state[0])] += 1
      if brake is None or friction is None:
        feedback = 'unknown'
      elif brake < -100 and friction > 0:
        feedback = 'both_proxies'
      elif brake < -100:
        feedback = 'hybrid_proxy_only'
      elif friction > 0:
        feedback = 'friction_proxy_only'
      else:
        feedback = 'clear_proxy'
      self.contexts[flag]['feedback:' + feedback] += 1
      run = self.current[flag]
      if run is None:
        run = {'first_ns': ts, 'last_ns': ts, 'samples': 0, 'pedal_observed': False}
        self.runs[flag].append(run)
        self.current[flag] = run
      run['last_ns'] = ts
      run['samples'] += 1
      run['pedal_observed'] |= bool(pedal)

  def report(self):
    r = super().report()
    r['contexts'] = {f: dict(c) for f, c in self.contexts.items()}
    r['episodes'] = self.runs
    return r


def historical(events):
  a = SegmentAudit()
  for e in events:
    ts, kind = int(e.logMonoTime), e.which()
    if kind == 'sendcan':
      for m in e.sendcan:
        if int(m.address) == 0x271 and int(m.src) == 0:
          if e.valid and valid_frame(0x271, bytes(m.dat)):
            a.camera_brake(ts, m.dat[1])
          else:
            a.last_brake = None
            a.counts['invalid_host_brake'] += 1
    elif kind == 'carState':
      s = e.carState
      if not e.valid:
        for w in a.pending:
          w['continuous'] = False
        continue
      a.car_state(ts, float(s.aEgo), float(s.engineRPM), s.gasPressed,
                  s.brakePressed, float(s.vEgo))
    elif kind == 'longitudinalPlan':
      a.sources[str(e.longitudinalPlan.longitudinalPlanSource)] += 1
  r = a.report()
  r['host_brake_states'] = r.pop('camera_brake_states')
  return r


def replay(path, mode):
  from cereal import log
  reports = []
  with zipfile.ZipFile(path) as z:
    for name in sorted(z.namelist()):
      if not name.endswith('/rlog.bz2'):
        continue
      raw = bz2.decompress(z.read(name))
      events = sorted(log.Event.read_multiple_bytes(raw), key=lambda e: e.logMonoTime)
      if mode == 'stock':
        audit = ContextAudit()
        for event in events:
          audit.ingest(event)
        r = audit.report()
      else:
        r = historical(events)
      reports.append(dict(segment=name, **r))
      del events, raw
  if not reports:
    raise ValueError('no rlog segments')
  counts = Counter()
  for r in reports:
    counts.update(r['counts'])
  summary = {'counts': dict(counts)}
  if mode == 'stock':
    for f in FLAGS:
      context, episodes = Counter(), []
      for r in reports:
        context.update(r['contexts'][f])
        episodes.extend(dict(x, segment=r['segment']) for x in r['episodes'][f])
      summary[f] = {'context': dict(context), 'episodes': len(episodes),
                    'samples': sum(x['samples'] for x in episodes),
                    'longest_observed_span_s': max(((x['last_ns']-x['first_ns'])/1e9 for x in episodes), default=0),
                    'episodes_with_observed_pedal': sum(x['pedal_observed'] for x in episodes)}
  else:
    windows = [dict(w, segment=r['segment']) for r in reports for w in r['completed_release_windows']
               if w['continuous'] and w['samples'] and not w['pedal_seen'] and w['peak_accel'] is not None]
    peaks = sorted(w['peak_accel'] for w in windows)
    summary.update(usable_windows=len(windows), median=statistics.median(peaks) if peaks else None,
                   maximum=max(peaks, default=None), maximum_rpm=max((w['peak_rpm'] for w in windows), default=None),
                   top=sorted(windows, key=lambda w:w['peak_accel'], reverse=True)[:3])
  return {'mode': mode, 'summary': summary, 'segments': reports,
          'method': 'native offline observation audit; episodes are sampled spans, not physical events',
          'hil_executed': False, 'road_authorized': False}


class ContextTests(unittest.TestCase):
  def setUp(self):
    self.fixture = TraceTests()
    self.fixture.a = ContextAudit()
    self.a = self.fixture.a

  def test_counts_even_waiting_engagement(self):
    self.fixture.snapshot(0, enabled=True, brake=-500, accel=1)
    self.assertEqual(self.a.labels['WAIT_NEW_ENGAGEMENT'], 1)
    self.assertEqual(self.a.contexts[FLAGS[0]]['feedback:hybrid_proxy_only'], 1)

  def test_runs_split_by_non_hit_and_gap(self):
    for ts, brake in [(0,-500),(50000000,-500),(100000000,0),(150000000,-500),(400000000,-500)]:
      self.fixture.snapshot(ts, enabled=True, brake=brake, accel=1)
    self.assertEqual([r['samples'] for r in self.a.runs[FLAGS[0]]], [2,1,1])

  def test_pedal_context(self):
    self.fixture.snapshot(0, enabled=True, brake=-500, accel=1, pedal=True)
    self.assertTrue(self.a.runs[FLAGS[0]][0]['pedal_observed'])

  def test_invalid_does_not_count(self):
    self.fixture.snapshot(0, enabled=True, brake=-500, accel=1, valid=False)
    self.assertEqual(self.a.runs[FLAGS[0]], [])

  def test_negative_no_lead(self):
    self.fixture.snapshot(0, enabled=True, accel=-1)
    self.assertEqual(self.a.contexts[FLAGS[1]]['source:cruise'], 1)


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('--self-test', action='store_true')
  p.add_argument('--mode', choices=('stock', 'v6'), default='stock')
  p.add_argument('archive', nargs='?')
  args = p.parse_args()
  if args.self_test:
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(ContextTests))
    raise SystemExit(0 if result.wasSuccessful() else 1)
  elif args.archive:
    print(json.dumps(replay(args.archive, args.mode), indent=2))
  else:
    p.error('archive required')
