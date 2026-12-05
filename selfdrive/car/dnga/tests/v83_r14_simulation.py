#!/usr/bin/env python3
"""Offline dimensionless virtual experiment extending V8.3.
No physical calibration, vehicle interfaces, actuator commands or deployment path.
Lead speed is a reference, not a distance-aware ACC algorithm.
"""
import argparse
import itertools
import json
import math
import statistics as st
import unittest
from pathlib import Path
import v83_virtual_tracking as base


def trial(profile, mode, lag, interaction, push_lag=.35, load=0., gap=None, fault='none'):
  if fault not in ('none','bias','dropout','override'):
    raise ValueError(fault)
  speed=base.reference(profile,0)
  push=pull=filtered=previous=0.
  rows=[]; end='complete'; stop_distance=0.
  for k in range(base.STEPS):
    # Terminate the numerical experiment when external authority is interrupted.
    # This deliberately does not simulate safe vehicle takeover or fallback.
    if k==80 and fault in ('dropout','override'):
      end=fault; break
    target=base.reference(profile,k)
    measured=speed+(.15 if fault=='bias' and 70<=k<90 else 0.)
    raw=max(-1.,min(1.,target-measured))
    if mode=='direct': request=raw
    else:
      filtered+=.25*(raw-filtered);request=filtered
    if mode=='ideal_reference_fixture' and request>0 and pull>.03:
      request=0.
    old_pull=pull
    push+=push_lag*(max(request,0.)-push)
    pull+=lag*(max(-request,0.)-pull)
    accel=push-pull+interaction*push*max(0.,old_pull-pull)
    # Artificial load step, unrelated to road grade calibration.
    accel+=load if 50<=k<100 else 0.
    next_speed=max(0.,speed+base.DT*accel)
    distance=.5*(speed+next_speed)*base.DT
    if target==0: stop_distance+=distance
    next_gap=None if gap is None else gap+base.DT*target-distance
    rows.append(dict(step=k,reference=target,speed=speed,next_speed=next_speed,
      accel=accel,jerk=(accel-previous)/base.DT,push=push,pull=pull,gap=gap,next_gap=next_gap))
    speed,previous,gap=next_speed,accel,next_gap
    if gap is not None and gap<=0:
      end='virtual_contact';break
  zero=[r['speed'] for r in rows if r['reference']==0]
  restart=[r for r in rows if r['step']>=100 and profile=='stop_restart']
  metrics=dict(tracking_error=st.mean(abs(r['reference']-r['speed']) for r in rows),
    rms_jerk=math.sqrt(st.mean(r['jerk']**2 for r in rows)),peak_accel=max(r['accel'] for r in rows),
    overlap=sum(r['push']>.03 and r['pull']>.03 for r in rows),
    zero_reference_distance=stop_distance if zero else None,
    min_gap=min((min(r['gap'],r['next_gap']) for r in rows if r['gap'] is not None),default=None),
    final_speed=rows[-1]['next_speed'],restart_observed=bool(restart))
  return dict(profile=profile,mode=mode,lag=lag,interaction=interaction,push_lag=push_lag,load=load,
    initial_gap=rows[0]['gap'],fault=fault,end=end,steps=len(rows),metrics=metrics,rows=rows)


def summarize(cases):
  result={}
  for mode in base.MODES:
    group=[c for c in cases if c['mode']==mode]
    result[mode]=dict(cases=len(group),steps=sum(c['steps'] for c in group),
      complete=sum(c['end']=='complete' for c in group),contacts=sum(c['end']=='virtual_contact' for c in group),
      interruptions=sum(c['end'] in ('dropout','override') for c in group),
      metrics={k:st.mean(c['metrics'][k] for c in group if c['metrics'][k] is not None)
        for k in ('tracking_error','rms_jerk','peak_accel','overlap','zero_reference_distance')
        if any(c['metrics'][k] is not None for c in group)})
  return result


def evaluate():
  r1=[trial(p,m,l,i,push_lag=u,load=d) for p,m,l,i,u,d in itertools.product(
    base.PROFILES,base.MODES,(.12,.35,.65),(0.,4.),(.2,.6),(-.15,.15))]
  r2=[trial(p,m,l,i,gap=g) for p,m,l,i,g in itertools.product(
    ('slowdown_recovery','abrupt_stop','stop_restart'),base.MODES,(.12,.35,.65),(0.,4.),(.3,1.5))]
  r3=[trial(p,m,l,4.,fault=f) for p,m,l,f in itertools.product(
    ('abrupt_stop','stop_restart'),base.MODES,(.12,.35,.65),('none','bias','dropout','override'))]
  groups={'R1_plant_sensitivity':r1,'R2_virtual_lead':r2,'R3_restart_faults':r3}
  return dict(method='dimensionless closed-loop tracking sensitivity and virtual separation experiment',
    cases=sum(map(len,groups.values())),steps=sum(c['steps'] for g in groups.values() for c in g),
    summaries={name:summarize(g) for name,g in groups.items()},
    cases_metrics={name:[{k:v for k,v in c.items() if k!='rows'} for c in g] for name,g in groups.items()},
    example_traces=[trial('stop_restart',m,.12,4.,gap=1.5) for m in base.MODES],
    calibrated_plant=False,controller_validated=False,physical_hold_resume_verified=False,
    takeover_validated=False,hil_executed=False,road_authorized=False)


class Tests(unittest.TestCase):
  def test_base_parity(self):
    for p,m in itertools.product(base.PROFILES,base.MODES):
      a=base.run(p,m,.12,4.,True)['rows'];b=trial(p,m,.12,4.,fault='bias')['rows']
      self.assertEqual([(r['speed'],r['accel']) for r in a],[(r['speed'],r['accel']) for r in b])
  def test_no_contact_baseline(self):
    self.assertEqual(trial('cruise','direct',.35,0.,gap=1.5)['end'],'complete')
  def test_contact_terminates(self):
    r=trial('abrupt_stop','direct',.12,4.,gap=.001)
    self.assertEqual(r['end'],'virtual_contact');self.assertLess(r['steps'],base.STEPS)
  def test_gap_integration(self):
    r=trial('slowdown_recovery','direct',.35,0.,gap=1.5)['rows']
    for a,b in zip(r,r[1:]):self.assertEqual(a['next_gap'],b['gap'])
  def test_load_sensitivity(self):
    self.assertNotEqual(trial('cruise','direct',.35,0.,load=.15)['metrics'],trial('cruise','direct',.35,0.,load=-.15)['metrics'])
  def test_dropout_terminates(self):
    r=trial('stop_restart','direct',.35,0.,fault='dropout');self.assertEqual((r['end'],r['steps']),('dropout',80));self.assertFalse(r['metrics']['restart_observed'])
  def test_override_terminates(self):
    r=trial('stop_restart','direct',.35,0.,fault='override');self.assertEqual((r['end'],r['steps']),('override',80))
  def test_restart_fixture(self):
    self.assertTrue(trial('stop_restart','direct',.35,0.)['metrics']['restart_observed'])
  def test_nonnegative_speed(self):
    self.assertTrue(all(r['next_speed']>=0 for r in trial('abrupt_stop','direct',.35,0.,load=-.15)['rows']))
  def test_grid_counts(self):
    d=evaluate();self.assertEqual(d['cases'],540);self.assertFalse(d['road_authorized'])
  def test_contact_not_success(self):
    r=trial('abrupt_stop','direct',.12,4.,gap=.001);self.assertEqual(summarize([r])['direct']['complete'],0)


if __name__=='__main__':
  p=argparse.ArgumentParser(description=__doc__);p.add_argument('--self-test',action='store_true');p.add_argument('--output');a=p.parse_args()
  if a.self_test:unittest.main(argv=['v83_r14_simulation'],verbosity=2)
  else:
    result=json.dumps(evaluate(),indent=2)
    if a.output:Path(a.output).write_text(result+'\n')
    else:print(result)
