#!/usr/bin/env python3
"""Dimensionless closed-loop tracking experiment. Not an automotive controller.

Artificial reference profiles, plant and filters; no physical units, CAN,
vehicle interfaces, calibrated parameters, or deployable safety logic.
"""
import argparse
import itertools
import json
import math
import statistics
import unittest
from pathlib import Path

# All numerical values below are arbitrary virtual-fixture quantities.
DT = .1
STEPS = 160
PROFILES = ('cruise', 'slowdown_recovery', 'abrupt_stop', 'stop_restart', 'repeated_slowdown')
MODES = ('direct', 'filtered', 'ideal_reference_fixture')


def reference(profile, k):
  if profile == 'cruise': return .8 if k < 40 else 1.
  if profile == 'slowdown_recovery': return 1. if k < 35 or k >= 90 else .45
  if profile == 'abrupt_stop': return 1. if k < 40 else 0.
  if profile == 'stop_restart': return 1. if k < 35 or k >= 100 else 0.
  if profile == 'repeated_slowdown': return .45 if 30 <= k < 60 or 90 <= k < 120 else 1.
  raise ValueError(profile)


def run(profile, mode, lag, interaction, sensor_fault=False):
  if mode not in MODES: raise ValueError(mode)
  speed = reference(profile, 0)
  push = pull = filtered = previous_accel = 0.
  rows = []
  for k in range(STEPS):
    target = reference(profile, k)
    # Toy error feedback, evaluated only inside the virtual plant.
    measured = speed + (.15 if sensor_fault and 70 <= k < 90 else 0.)
    raw = max(-1., min(1., target - measured))
    if mode == 'direct':
      request = raw
    else:
      filtered += .25 * (raw - filtered)
      request = filtered
    if mode == 'ideal_reference_fixture' and request > 0. and pull > .03:
      # Direct access to hidden plant state is an oracle experiment, not an
      # available DNGA measurement or proposed vehicle release threshold.
      request = 0.
    old_pull = pull
    push += .35 * (max(request, 0.) - push)
    pull += lag * (max(-request, 0.) - pull)
    # Artificial release disturbance: intentionally constructed to exercise
    # sensitivity to overlap, NOT a fitted hybrid response mechanism.
    disturbance = interaction * push * max(0., old_pull-pull)
    accel = push - pull + disturbance
    next_speed = max(0., speed + DT * accel)
    rows.append(dict(step=k, reference=target, speed=speed, next_speed=next_speed,
      accel=accel, jerk=(accel-previous_accel)/DT, push=push, pull=pull,
      disturbance=disturbance))
    speed, previous_accel = next_speed, accel
  error=[abs(r['reference']-r['speed']) for r in rows]
  zero=[r['speed'] for r in rows if r['reference']==0.]
  result=dict(mean_tracking_error=statistics.mean(error),
    rms_jerk=math.sqrt(statistics.mean(r['jerk']**2 for r in rows)),
    peak_positive_accel=max(r['accel'] for r in rows),
    max_release_disturbance=max(r['disturbance'] for r in rows),
    mean_zero_reference_speed=statistics.mean(zero) if zero else None,
    final_speed=rows[-1]['next_speed'],
    overlap_samples=sum(r['push']>.03 and r['pull']>.03 for r in rows))
  return dict(profile=profile,mode=mode,lag=lag,interaction=interaction,
              sensor_fault=sensor_fault,metrics=result,rows=rows)


def evaluate():
  cases = [run(p,m,l,i,f) for p,m,l,i,f in itertools.product(
      PROFILES,MODES,(.12,.35,.65),(0.,4.),(False,True))]
  summary={}
  for mode in MODES:
    group=[r for r in cases if r['mode']==mode]
    summary[mode]=dict(cases=len(group),**{key:statistics.mean(r['metrics'][key] for r in group if r['metrics'][key] is not None)
      for key in ('mean_tracking_error','rms_jerk','peak_positive_accel','max_release_disturbance','mean_zero_reference_speed','overlap_samples')})
  profiles={p:{m:{key:statistics.mean(r['metrics'][key] for r in cases if r['profile']==p and r['mode']==m and r['metrics'][key] is not None)
    for key in ('mean_tracking_error','rms_jerk','peak_positive_accel')} for m in MODES} for p in PROFILES}
  return dict(method='dimensionless virtual plant; illustrative closed-loop speed tracking only',
    cases=len(cases),steps_per_case=STEPS,summary=summary,profiles=profiles,
    cases_metrics=[{k:v for k,v in r.items() if k!='rows'} for r in cases],
    example_traces=[run('slowdown_recovery',m,.12,4.,False) for m in MODES],
    calibrated_plant=False,controller_validated=False,hil_executed=False,road_authorized=False)


class Tests(unittest.TestCase):
  def test_deterministic(self): self.assertEqual(run('cruise','direct',.35,0.),run('cruise','direct',.35,0.))
  def test_grid(self): self.assertEqual(evaluate()['cases'],180)
  def test_zero_disturbance(self): self.assertEqual(run('slowdown_recovery','direct',.12,0.)['metrics']['max_release_disturbance'],0.)
  def test_disturbance_fixture(self): self.assertGreater(run('slowdown_recovery','direct',.12,4.)['metrics']['max_release_disturbance'],0.)
  def test_speed_nonnegative(self): self.assertTrue(all(r['next_speed']>=0 for r in run('abrupt_stop','direct',.65,4.)['rows']))
  def test_fault_changes_result(self): self.assertNotEqual(run('cruise','direct',.35,0.,True)['metrics'],run('cruise','direct',.35,0.,False)['metrics'])
  def test_tracking(self): self.assertGreater(run('cruise','direct',.35,0.)['metrics']['final_speed'],.8)
  def test_no_authorization(self): self.assertFalse(evaluate()['road_authorized'])


if __name__=='__main__':
  p=argparse.ArgumentParser(description=__doc__);p.add_argument('--self-test',action='store_true');p.add_argument('--output');a=p.parse_args()
  if a.self_test: unittest.main(argv=['v83_virtual_tracking'],verbosity=2)
  else:
    result=json.dumps(evaluate(),indent=2)
    if a.output: Path(a.output).write_text(result+'\n')
    else: print(result)
