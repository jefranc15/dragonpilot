#!/usr/bin/env python3
"""Dimensionless simulation-only follower experiment. No vehicle I/O or calibration.
A toy numerical controller, not a DNGA controller or safety implementation.
"""
import argparse
from dataclasses import dataclass
import itertools
import json
import math
from pathlib import Path
import statistics as st
import unittest

DT = .1
STEPS = 200
MODES = ('speed_only', 'gap_tracking')
PROFILES = ('slowdown', 'stop_restart', 'repeated_slowdown', 'late_slowdown')


@dataclass(frozen=True)
class VirtualObservation:
  speed: float
  lead_speed: float
  gap: float
  valid: bool = True
  interrupted: bool = False


class VirtualFollower:
  """Only consumes dimensionless virtual observations; terminal faults end trial."""
  def __init__(self, mode):
    if mode not in MODES:
      raise ValueError(mode)
    self.mode = mode
    self.terminated = False

  def step(self, o):
    if (self.terminated or not o.valid or o.interrupted or
        not all(math.isfinite(x) and x >= 0 for x in (o.speed, o.lead_speed, o.gap))):
      self.terminated = True
      return None  # ends numerical experiment, not a vehicle fallback
    target = o.lead_speed
    if self.mode == 'gap_tracking':
      # Arbitrary toy reference separation, not a road headway or safety bound.
      target = max(0., min(1., target + .5*(o.gap-.8)))
    return max(-1., min(1., target-o.speed))


def lead_target(profile, k):
  if profile == 'slowdown': return .35 if 35 <= k < 100 else 1.
  if profile == 'stop_restart': return 0. if 35 <= k < 115 else 1.
  if profile == 'repeated_slowdown': return .25 if 30 <= k < 65 or 100 <= k < 140 else 1.
  if profile == 'late_slowdown': return 0. if 85 <= k < 145 else 1.
  raise ValueError(profile)


def trial(profile, mode, initial_gap, brake_lag, push_lag, interaction, load, fault='none'):
  if fault not in ('none','gap_bias','dropout','interrupt'):
    raise ValueError(fault)
  c = VirtualFollower(mode)
  speed = lead = 1.
  gap = initial_gap
  push = pull = previous = 0.
  rows = []
  end = 'complete'
  for k in range(STEPS):
    measured_gap = gap + (.3 if fault == 'gap_bias' and 70 <= k < 100 else 0.)
    request = c.step(VirtualObservation(speed, lead, measured_gap,
        valid=not(fault == 'dropout' and k >= 80), interrupted=fault == 'interrupt' and k >= 80))
    if request is None:
      end = 'interrupted'; break
    old_pull = pull
    push += push_lag*(max(request,0.)-push)
    pull += brake_lag*(max(-request,0.)-pull)
    accel = push-pull+interaction*push*max(0.,old_pull-pull)+(load if 50 <= k < 100 else 0.)
    next_speed = max(0.,speed+DT*accel)
    # Bounded lead reference change avoids the earlier discontinuous speed step.
    next_lead = max(0.,lead+max(-.12,min(.08,lead_target(profile,k)-lead)))
    next_gap = gap + .5*DT*(lead+next_lead-speed-next_speed)
    rows.append(dict(step=k,speed=speed,lead=lead,gap=gap,next_gap=next_gap,
        next_speed=next_speed,next_lead=next_lead,accel=accel,jerk=(accel-previous)/DT,push=push,pull=pull))
    speed,lead,gap,previous = next_speed,next_lead,next_gap,accel
    if gap <= 0:
      end = 'virtual_contact'; break
  return dict(profile=profile,mode=mode,initial_gap=initial_gap,brake_lag=brake_lag,push_lag=push_lag,
      interaction=interaction,load=load,fault=fault,end=end,steps=len(rows),
      min_gap=min(min(r['gap'],r['next_gap']) for r in rows),
      rms_jerk=math.sqrt(st.mean(r['jerk']**2 for r in rows)),
      mean_abs_gap_error=st.mean(abs(r['gap']-.8) for r in rows),
      overlap=sum(r['push']>.03 and r['pull']>.03 for r in rows),rows=rows)


def summarize(cases):
  out={}
  for mode in MODES:
    group=[c for c in cases if c['mode']==mode]
    complete=[c for c in group if c['end']=='complete']
    out[mode]=dict(cases=len(group),complete=len(complete),contacts=sum(c['end']=='virtual_contact' for c in group),
      interrupted=sum(c['end']=='interrupted' for c in group),steps=sum(c['steps'] for c in group),
      worst_gap=min(c['min_gap'] for c in group),
      complete_mean_rms_jerk=st.mean(c['rms_jerk'] for c in complete) if complete else None,
      complete_mean_gap_error=st.mean(c['mean_abs_gap_error'] for c in complete) if complete else None,
      complete_mean_overlap=st.mean(c['overlap'] for c in complete) if complete else None)
  return out


def evaluate():
  # Fixed development and challenge grids, no fitting or selection on results.
  nominal=[trial(p,m,g,b,u,i,l) for p,m,g,b,u,i,l in itertools.product(
      PROFILES[:3],MODES,(.3,1.5),(.12,.35,.65),(.35,),(0.,4.),(0.,))]
  challenge=[trial(p,m,g,b,u,i,l,f) for p,m,g,b,u,i,l,f in itertools.product(
      PROFILES,MODES,(.2,.8,1.2),(.08,.5),(.2,.6),(2.,),(-.1,.1),('none','gap_bias'))]
  faults=[trial('stop_restart',m,1.5,.35,.35,4.,0.,f) for m,f in itertools.product(MODES,('dropout','interrupt'))]
  groups={'nominal':nominal,'challenge':challenge,'interruption':faults}
  return dict(method='dimensionless virtual follower; fixed stress grid, not a physical vehicle model',
      cases=sum(map(len,groups.values())),steps=sum(c['steps'] for g in groups.values() for c in g),
      summaries={k:summarize(g) for k,g in groups.items()},
      case_metrics={k:[{a:b for a,b in c.items() if a!='rows'} for c in g] for k,g in groups.items()},
      calibrated_plant=False,controller_validated=False,physical_takeover_verified=False,hil_executed=False,road_authorized=False)


class Tests(unittest.TestCase):
  def test_gap_changes_virtual_response(self):
    c=VirtualFollower('gap_tracking');self.assertLess(c.step(VirtualObservation(.8,.8,.3)),c.step(VirtualObservation(.8,.8,1.5)))
  def test_speed_baseline_ignores_gap(self):
    c=VirtualFollower('speed_only');self.assertEqual(c.step(VirtualObservation(.8,.8,.3)),c.step(VirtualObservation(.8,.8,1.5)))
  def test_terminal_invalid(self):
    c=VirtualFollower('gap_tracking');self.assertIsNone(c.step(VirtualObservation(1.,1.,1.,valid=False)));self.assertIsNone(c.step(VirtualObservation(1.,1.,1.)))
  def test_terminal_interruption(self):
    c=VirtualFollower('gap_tracking');self.assertIsNone(c.step(VirtualObservation(1.,1.,1.,interrupted=True)));self.assertIsNone(c.step(VirtualObservation(1.,1.,1.)))
  def test_nonfinite(self):
    self.assertIsNone(VirtualFollower('gap_tracking').step(VirtualObservation(1.,1.,float('nan'))))
  def test_gap_integration(self):
    r=trial('slowdown','gap_tracking',1.5,.35,.35,0.,0.)['rows']
    for a,b in zip(r,r[1:]):self.assertEqual(a['next_gap'],b['gap'])
  def test_contact_counted(self):
    r=trial('stop_restart','speed_only',.001,.08,.35,4.,.1);self.assertEqual(r['end'],'virtual_contact')
  def test_fault_stops(self):
    for f in ('dropout','interrupt'):
      r=trial('stop_restart','gap_tracking',1.5,.35,.35,4.,0.,f);self.assertEqual((r['end'],r['steps']),('interrupted',80))
  def test_grid_and_authority(self):
    r=evaluate();self.assertEqual(r['cases'],460);self.assertFalse(r['road_authorized'])


if __name__=='__main__':
  p=argparse.ArgumentParser(description=__doc__);p.add_argument('--self-test',action='store_true');p.add_argument('--output');a=p.parse_args()
  if a.self_test:unittest.main(argv=['v84_virtual_controller'],verbosity=2)
  else:
    result=json.dumps(evaluate(),indent=2)
    if a.output:Path(a.output).write_text(result+'\n')
    else:print(result)
