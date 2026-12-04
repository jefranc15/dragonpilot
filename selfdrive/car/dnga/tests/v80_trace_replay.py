#!/usr/bin/env python3
"""Offline stock-rlog observation adapter for V8.0 research labels only.

No live messaging, CAN output, or vehicle actuation. Freshness and raw brake
heuristics are research assumptions, not validated vehicle safety limits.
"""
import argparse
import bz2
from collections import Counter
import json
import math
from types import SimpleNamespace as NS
import unittest
import zipfile

from v80_research import Observation, ResearchPolicy

MAX_AGE = 150000000  # ns, research sample matching only
LEAD_SOURCES = ('lead0', 'lead1', 'lead2')


def checksum(addr, data):
  return len(data) == 8 and data[-1] == ((addr & 255) + (addr >> 8) + 8 + sum(data[:-1])) & 255


class TraceAudit:
  def __init__(self):
    self.cache = {}
    self.counts = Counter()
    self.labels = Counter()
    self.sources = Counter()
    self.policy = ResearchPolicy()
    self.last_plan = None
    self.tick = 0
    self.pedal_since_plan = False

  def fresh(self, key, ts):
    t, value = self.cache.get(key, (-1, None))
    return value if 0 <= ts - t <= MAX_AGE else None

  def ingest(self, event):
    ts, kind = int(event.logMonoTime), event.which()
    if kind == 'can':
      for m in event.can:
        key = (int(m.src), int(m.address))
        if key not in ((2, 0x273), (1, 0x275), (1, 0x08c)):
          continue
        d = bytes(m.dat)
        if not event.valid or not checksum(key[1], d):
          self.cache[key] = (ts, None)
          self.counts['invalid_can'] += 1
        elif key == (2, 0x273):
          enabled = bool(d[1] & 0x20)
          known = not enabled or bool(d[1] & 2 and d[6] & 0x40)
          self.cache[key] = (ts, (enabled, bool(d[1] & 8)) if known else None)
          self.counts['unknown_acc_signature'] += int(not known)
        elif key == (1, 0x275):
          self.cache[key] = (ts, int.from_bytes(d[:2], 'big', signed=True))
        else:
          self.cache[key] = (ts, d[2])
    elif kind == 'carState':
      s = event.carState
      self.pedal_since_plan |= bool(s.gasPressed or s.brakePressed)
      self.cache['state'] = (ts, (bool(s.cruiseState.enabled), bool(s.standstill), bool(s.gasPressed or s.brakePressed))
                             if event.valid and s.canValid else None)
    elif kind == 'longitudinalPlan':
      p = event.longitudinalPlan
      source = str(p.longitudinalPlanSource)
      self.sources[source] += 1
      if self.last_plan is not None and not 0 < ts - self.last_plan <= MAX_AGE:
        self.tick += 1
        self.counts['plan_gaps'] += 1
      self.tick += 1
      self.last_plan = ts
      camera = self.fresh((2, 0x273), ts)
      state = self.fresh('state', ts)
      brake = self.fresh((1, 0x275), ts)
      friction = self.fresh((1, 0x08c), ts)
      accel = float(p.accels[0]) if len(p.accels) else float('nan')
      valid = bool(event.valid and camera is not None and state is not None and math.isfinite(accel))
      self.counts['planner_samples'] += 1
      self.counts['valid_matched_samples'] += int(valid)
      self.counts['missing_camera'] += int(camera is None)
      self.counts['missing_carstate'] += int(state is None)
      self.counts['missing_or_invalid_accel'] += int(not math.isfinite(accel))
      feedback = 'unknown' if brake is None or friction is None else ('active' if brake < -100 or friction > 0 else 'clear')
      self.counts['feedback_' + feedback] += 1
      camera_on, camera_lead = camera if camera is not None else (False, False)
      state_on, stopped, pedal_held = state if state is not None else (False, False, False)
      plan_lead = bool(p.hasLead)
      # Agreement is only a proxy; no independent lead or curve trust validation.
      agreement = camera_lead == plan_lead
      lead_proxy = camera_lead and plan_lead and source in LEAD_SOURCES
      self.counts['lead_disagreement'] += int(valid and camera_on and not agreement)
      self.counts['lead_proxy_samples'] += int(valid and camera_on and lead_proxy)
      self.counts['turn_source_samples'] += int(source == 'turn')
      self.counts['positive_plan_with_active_feedback'] += int(valid and camera_on and accel > 0 and feedback == 'active')
      self.counts['negative_plan_without_lead_proxy'] += int(valid and camera_on and accel < 0 and not lead_proxy)
      self.counts['engagement_disagreement'] += int(valid and camera_on != state_on)
      label = self.policy.observe(Observation(
        tick=self.tick, valid=valid and camera_on == state_on,
        engaged=camera_on and state_on, override=self.pedal_since_plan or pedal_held,
        lead_agreement=agreement, trusted_lead=lead_proxy,
        confirmed_curve=False, brake_feedback=feedback, stopped=stopped,
        resume=False, planner_accel=accel))
      self.labels[label] += 1
      self.pedal_since_plan = False

  def report(self):
    return {'counts': dict(self.counts), 'sources': dict(self.sources), 'labels': dict(self.labels)}


def replay(path):
  from cereal import log
  reports = []
  with zipfile.ZipFile(path) as z:
    for name in sorted(z.namelist()):
      if not name.endswith('/rlog.bz2'):
        continue
      audit = TraceAudit()  # segment isolation; no inferred engagement across gaps
      raw = bz2.decompress(z.read(name))
      events = sorted(log.Event.read_multiple_bytes(raw), key=lambda e: e.logMonoTime)
      for event in events:
        audit.ingest(event)
      reports.append(dict(segment=name, **audit.report()))
      del events, raw
  if not reports:
    raise ValueError('no rlog segments')
  totals = {key: Counter() for key in ('counts', 'sources', 'labels')}
  for report in reports:
    for key in totals:
      totals[key].update(report[key])
  return {'method': 'offline native stock trace; planner-event sampling', 'segments': reports,
          **{key: dict(value) for key, value in totals.items()},
          'curve_confidence_validated': False, 'resume_observed': False,
          'lead_confidence_validated': False, 'hil_executed': False, 'road_authorized': False}


class TraceTests(unittest.TestCase):
  def setUp(self):
    self.a = TraceAudit()

  def emit(self, kind, t, value, valid=True):
    self.a.ingest(NS(logMonoTime=t, valid=valid, which=lambda: kind, **{kind: value}))

  def snapshot(self, t, enabled=False, lead=False, brake=0, accel=0., valid=True, pedal=False):
    def msg(bus, addr, prefix):
      return NS(src=bus, address=addr, dat=bytes(prefix + [((addr & 255) + (addr >> 8) + 8 + sum(prefix)) & 255]))
    self.emit('can', t, [msg(2, 0x273, [0, (0x22 if enabled else 0) | (8 if lead else 0), 0, 0, 0, 0, 0x40]),
                         msg(1, 0x275, list(int(brake).to_bytes(2, 'big', signed=True)) + [0]*5),
                         msg(1, 0x08c, [0]*7)], valid)
    self.emit('carState', t, NS(gasPressed=pedal, brakePressed=False, canValid=True, standstill=False, cruiseState=NS(enabled=enabled)), valid)
    self.emit('longitudinalPlan', t, NS(longitudinalPlanSource='lead0' if lead else 'cruise', hasLead=lead, accels=[accel]), valid)

  def test_matched_and_engagement(self):
    self.snapshot(0)
    self.snapshot(50000000, enabled=True, lead=True, accel=-1)
    self.assertEqual(self.a.labels['REVIEW_DECELERATION_INTENT'], 1)
    self.assertEqual(self.a.counts['valid_matched_samples'], 2)

  def test_brake_overlap(self):
    self.snapshot(0)
    self.snapshot(50000000, enabled=True, brake=-500, accel=1)
    self.assertEqual(self.a.counts['positive_plan_with_active_feedback'], 1)
    self.assertEqual(self.a.labels['REVIEW_BRAKE_RELEASE'], 1)

  def test_cached_pedal_stays_override(self):
    self.snapshot(0)
    self.snapshot(50000000, enabled=True, pedal=True)
    self.emit('longitudinalPlan', 100000000, NS(longitudinalPlanSource='cruise', hasLead=False, accels=[1]))
    self.assertEqual(self.a.labels['INHIBIT_INVALID_OR_OVERRIDE'], 2)

  def test_stale(self):
    self.snapshot(0)
    self.emit('longitudinalPlan', MAX_AGE+1, NS(longitudinalPlanSource='cruise', hasLead=False, accels=[1]))
    self.assertEqual(self.a.counts['missing_camera'], 1)
    self.assertEqual(self.a.labels['INHIBIT_INVALID_OR_OVERRIDE'], 1)

  def test_invalid_can(self):
    self.snapshot(0, valid=False)
    self.assertEqual(self.a.counts['invalid_can'], 3)
    self.assertEqual(self.a.counts['valid_matched_samples'], 0)

  def test_pedal(self):
    self.snapshot(0)
    self.snapshot(50000000, enabled=True, pedal=True, accel=1)
    self.assertEqual(self.a.labels['INHIBIT_INVALID_OR_OVERRIDE'], 1)


if __name__ == '__main__':
  import sys
  if sys.argv[1:] == ['--self-test']:
    unittest.main(argv=[sys.argv[0]], verbosity=2)
  else:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('archive')
    print(json.dumps(replay(p.parse_args().archive), indent=2))
