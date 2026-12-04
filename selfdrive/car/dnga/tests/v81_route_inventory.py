#!/usr/bin/env python3
"""Offline scenario inventory; does not command actuators."""
import argparse
import bz2
from collections import Counter
import json
import math
import unittest
import zipfile

GAP=150000000  # diagnostic matching convention
LEAD=('lead0','lead1','lead2')
BRAKE=(0x21,0x30,0x31)

class Inventory:
  def __init__(self,historical=False):
    self.historical=historical;self.counts=Counter();self.runs={};self.current={}
    self.state=self.plan=self.brake=self.release=None;self.pedal=False

  def episode(self,name,t,hit):
    if not hit:
      self.current.pop(name,None);return
    r=self.current.get(name)
    if r is None or not 0<t-r['last_ns']<=GAP:
      r=dict(first_ns=t,last_ns=t,samples=0)
      self.runs.setdefault(name,[]).append(r);self.current[name]=r
    r['last_ns']=t;r['samples']+=1

  def ingest(self,e):
    t,k=int(e.logMonoTime),e.which();valid=getattr(e,'valid',None)
    if k not in ('carState','longitudinalPlan','can','sendcan'):return
    self.counts['validity_unavailable']+=int(valid is None)
    if k=='carState':
      s=e.carState;pedal=bool(s.gasPressed or s.brakePressed);self.pedal|=pedal
      ok=valid is not False and math.isfinite(s.vEgo) and math.isfinite(s.aEgo)
      self.counts['state_samples']+=1;self.counts['invalid_state']+=int(not ok)
      self.state=(t,s.vEgo,pedal) if ok else None
      self.episode('near_standstill',t,ok and 0<=s.vEgo<.3)
    elif k=='longitudinalPlan':
      p=e.longitudinalPlan;src=str(p.longitudinalPlanSource)
      a=float(p.accels[0]) if len(p.accels) else float('nan')
      ok=valid is not False and math.isfinite(a)
      fresh=self.state is not None and 0<=t-self.state[0]<=GAP
      self.counts['planner_samples']+=1;self.counts['source:'+src]+=1
      self.counts['invalid_plan']+=int(not ok);self.counts['missing_state_match']+=int(not fresh)
      self.episode('cruise_negative_no_pedal',t,ok and fresh and not self.state[2] and not self.pedal and src=='cruise' and a<0)
      self.episode('turn_source',t,ok and src in ('turn','turnlimit'))
      self.episode('lead_source',t,ok and src in LEAD)
      if ok and self.plan and 0<t-self.plan[0]<=GAP:
        old=self.plan[1];self.counts['lead_source_entry']+=int(old not in LEAD and src in LEAD);self.counts['lead_source_exit']+=int(old in LEAD and src not in LEAD)
      self.plan=(t,src) if ok else None;self.pedal=False
    elif k==('sendcan' if self.historical else 'can'):
      for m in getattr(e,k):
        if int(m.address)!=0x271 or int(m.src)!=(0 if self.historical else 2):continue
        d=bytes(m.dat)
        if valid is False or len(d)!=8 or d[-1]!=((0x271&255)+(0x271>>8)+8+sum(d[:-1]))&255:
          self.counts['invalid_brake']+=1;self.brake=self.release=None;self.episode('brake_active',t,False);continue
        state=d[1];self.counts['brake_state:'+hex(state)]+=1
        contiguous=self.brake is not None and 0<t-self.brake[0]<=GAP
        if not contiguous:self.release=None
        if contiguous:
          old=self.brake[1]
          if old in BRAKE and state in (0,1,0x20):self.counts['brake_exit']+=1;self.release=t
          if old in (0,1) and state in BRAKE:
            self.counts['brake_entry']+=1
            if self.release is not None and 0<t-self.release<=2000000000:self.counts['reentry_within_2s']+=1
            self.release=None
        self.brake=(t,state);self.episode('brake_active',t,state in BRAKE)

  def report(self):return dict(counts=dict(self.counts),episodes=self.runs)

def summarize(reports):
  counts=Counter();runs={}
  for r in reports:
    counts.update(r['counts'])
    for k,v in r['episodes'].items():runs.setdefault(k,[]).extend(v)
  return dict(segments=len(reports),counts=dict(counts),episodes={k:dict(count=len(v),samples=sum(x['samples'] for x in v),longest_span_s=max((x['last_ns']-x['first_ns'])/1e9 for x in v)) for k,v in runs.items()})

def replay(path,historical=False,reader=None):
  native=reader is None
  if native:
    from cereal import log
    reader=log.Event.read_multiple_bytes
  reports=[]
  with zipfile.ZipFile(path) as z:
    for name in sorted(z.namelist()):
      if not name.endswith('/rlog.bz2'):continue
      a=Inventory(historical);raw=bz2.decompress(z.read(name))
      events=sorted(reader(raw),key=lambda e:e.logMonoTime)
      for e in events:a.ingest(e)
      reports.append(dict(segment=name,**a.report()));del events,raw
  if not reports:raise ValueError('no rlog segments')
  return dict(method='native cereal' if native else 'limited reader; validity unavailable',summary=summarize(reports),segments=reports,physical_model_validated=False,hil_executed=False,road_authorized=False)

class Tests(unittest.TestCase):
  def test_gap(self):
    a=Inventory();a.episode('x',0,True);a.episode('x',GAP+1,True);self.assertEqual(len(a.runs['x']),2)
  def test_false_splits(self):
    a=Inventory();a.episode('x',0,True);a.episode('x',1,False);a.episode('x',2,True);self.assertEqual(len(a.runs['x']),2)
  def test_segment_boundary(self):
    a=Inventory();a.episode('x',0,True);b=Inventory();b.episode('x',1,True);self.assertEqual(summarize([a.report(),b.report()])['episodes']['x']['count'],2)
  def test_invalid_plan(self):
    from types import SimpleNamespace as N
    a=Inventory()
    for t,src,valid in [(0,'cruise',True),(1,'lead0',False),(2,'lead0',True)]:a.ingest(N(logMonoTime=t,which=lambda:'longitudinalPlan',valid=valid,longitudinalPlan=N(longitudinalPlanSource=src,accels=[0.])))
    self.assertEqual(a.counts['lead_source_entry'],0)
  def test_pedal(self):
    from types import SimpleNamespace as N
    a=Inventory();a.ingest(N(logMonoTime=0,which=lambda:'carState',valid=True,carState=N(vEgo=10.,aEgo=0.,gasPressed=True,brakePressed=False)))
    a.ingest(N(logMonoTime=1,which=lambda:'longitudinalPlan',valid=True,longitudinalPlan=N(longitudinalPlanSource='cruise',accels=[-1.])))
    self.assertNotIn('cruise_negative_no_pedal',a.runs)

if __name__=='__main__':
  p=argparse.ArgumentParser(description=__doc__);p.add_argument('archive',nargs='?');p.add_argument('--historical',action='store_true');p.add_argument('--self-test',action='store_true');a=p.parse_args()
  if a.self_test:unittest.main(argv=['v81_route_inventory'],verbosity=2)
  elif a.archive:print(json.dumps(replay(a.archive,a.historical),indent=2))
  else:p.error('archive required')
