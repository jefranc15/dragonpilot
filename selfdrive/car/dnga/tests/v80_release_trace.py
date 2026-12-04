#!/usr/bin/env python3
"""Offline release trace extraction and observational forecast experiment.
No live messaging, CAN output, actuator commands or road authorization.
"""
import argparse
import bz2
import json
import math
import statistics as st
import zipfile


def refs(report):
  return {s['segment']: [w for w in s['completed_release_windows']
          if w['continuous'] and not w['pedal_seen'] and w['samples'] and
          w['peak_accel'] is not None] for s in report['segments']}


def extract(events, windows, historical=False):
  result = []
  for w in windows:
    t = w['start_ns']
    rows = []
    for e in events:
      ts = int(e.logMonoTime)
      if not t-1000000000 <= ts <= t+2000000000 or not getattr(e,'valid',True):
        continue
      k = e.which()
      row = {'ns':ts,'kind':k}
      if k == 'carState':
        s = e.carState
        row.update(speed=float(s.vEgo), accel=float(s.aEgo), rpm=float(s.engineRPM),
                   pedal=bool(s.gasPressed or s.brakePressed))
        if not all(math.isfinite(row[x]) for x in ('speed','accel','rpm')):
          continue
      elif k == 'longitudinalPlan':
        p = e.longitudinalPlan
        if not len(p.accels) or not math.isfinite(float(p.accels[0])):
          continue
        row.update(source=str(p.longitudinalPlanSource), plan_accel=float(p.accels[0]))
      elif k in ('can','sendcan'):
        signals = {}
        for m in getattr(e,k):
          addr,bus,d = int(m.address),int(m.src),bytes(m.dat)
          if addr not in (0x271,0x275,0x08c) or len(d)!=8 or d[-1]!=((addr&255)+(addr>>8)+8+sum(d[:-1]))&255:
            continue
          if k=='can' and bus==2 and addr==0x271:
            signals['camera_brake_state']=d[1]
          elif k=='sendcan' and bus==0 and addr==0x271 and historical:
            signals['host_brake_state']=d[1]
          elif k=='can' and bus==1 and addr==0x275:
            signals['hybrid_raw']=int.from_bytes(d[:2],'big',signed=True)
          elif k=='can' and bus==1 and addr==0x08c:
            signals['friction_raw']=d[2]
        if not signals:
          continue
        row.update(signals)
      else:
        continue
      rows.append(row)
    result.append({'reference':w,'rows':rows})
  return result


def replay(archive, reference, historical=False):
  from cereal import log
  result=[]
  with zipfile.ZipFile(archive) as z:
    for name,windows in refs(reference).items():
      if not windows: continue
      raw=bz2.decompress(z.read(name))
      events=sorted(log.Event.read_multiple_bytes(raw),key=lambda e:e.logMonoTime)
      result.extend(dict(x,segment=name) for x in extract(events,windows,historical))
      del events,raw
  return result


def features(w):
  t=w['reference']['start_ns']; rows=w['rows']
  pre=[r for r in rows if r['kind']=='carState' and t-1000000000<=r['ns']<t]
  post=[r for r in rows if r['kind']=='carState' and t<=r['ns']<=t+2000000000]
  plans=[r for r in rows if r['kind']=='longitudinalPlan' and t-150000000<=r['ns']<=t]
  if not pre or not post or not plans or any(r['pedal'] for r in pre+post): return None
  if pre[0]['ns']-(t-1000000000)>150000000 or t+2000000000-post[-1]['ns']>150000000: return None
  series=pre+post
  if any(not 0<b['ns']-a['ns']<=150000000 for a,b in zip(series,series[1:])): return None
  peak=max(r['accel'] for r in post)
  if not math.isclose(peak,w['reference']['peak_accel'],abs_tol=1e-6): return None
  return {'route':w['segment'].rsplit('/',1)[0].rsplit('--',1)[0], 'segment':w['segment'], 'start_ns':t,
          'pre_accel':st.mean(r['accel'] for r in pre),'plan':plans[-1]['plan_accel'],
          'peak':peak,'rpm':max(r['rpm'] for r in post)}


def forecast(train,test):
  """Descriptive predictor of observed peak, never a controller or plant model."""
  if not train or not test: return None
  avg=st.mean(r['peak'] for r in train); x=st.mean(r['plan'] for r in train)
  var=sum((r['plan']-x)**2 for r in train)
  slope=sum((r['plan']-x)*(r['peak']-avg) for r in train)/var if var>1e-12 else 0.
  pred=[avg+slope*(r['plan']-x) for r in test]
  med=st.median(r['peak'] for r in train)
  return {'n_train':len(train),'n_test':len(test),
          'median_baseline_mae':st.mean(abs(r['peak']-med) for r in test),
          'plan_regression_mae':st.mean(abs(r['peak']-p) for r,p in zip(test,pred)),
          'max_underprediction':max(r['peak']-p for r,p in zip(test,pred)),
          'predictions':[dict(segment=r['segment'],start_ns=r['start_ns'],observed=r['peak'],predicted=p) for r,p in zip(test,pred)]}


def analyze(stock,v6):
  s=[f for f in map(features,stock) if f is not None]
  v=[f for f in map(features,v6) if f is not None]
  routes=sorted(set(r['route'] for r in s))
  return {'stock_windows':len(stock),'stock_usable':len(s),'v6_windows':len(v6),'v6_usable':len(v),
          'stock_route_holdouts':[dict(route=route,result=forecast([r for r in s if r['route']!=route],[r for r in s if r['route']==route])) for route in routes],
          'v6_external_challenge':forecast(s,v),'stock_features':s,'v6_features':v,
          'hil_executed':False,'road_authorized':False,
          'method':'observational pre-release planner regression; not hybrid physics or control calibration'}


if __name__=='__main__':
  p=argparse.ArgumentParser(description=__doc__)
  p.add_argument('stock_archive');p.add_argument('stock_reference');p.add_argument('v6_archive');p.add_argument('v6_reference');p.add_argument('--traces')
  a=p.parse_args()
  s=replay(a.stock_archive,json.load(open(a.stock_reference)))
  v=replay(a.v6_archive,json.load(open(a.v6_reference)),True)
  if a.traces:
    with open(a.traces,'w') as f:json.dump({'stock':s,'v6':v},f)
  print(json.dumps(analyze(s,v),indent=2))
