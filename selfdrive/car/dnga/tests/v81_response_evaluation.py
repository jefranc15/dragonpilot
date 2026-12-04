#!/usr/bin/env python3
"""Offline observational forecasting and controller evidence coverage only.
No actuation, commands, runtime integration or validated vehicle plant.
Requires numpy for the descriptive regression experiment.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import statistics
import unittest
import numpy as np
from v80_release_trace import features
from v80_feedback_audit import evidence
from v80_scenario_sim import simulate

FIELDS = ('plan', 'pre_accel', 'speed', 'rpm', 'hybrid_raw', 'friction_raw')


def feature_row(w):
  f = features(w)
  if f is None:
    return None
  t = f['start_ns']
  # Only observations at or before the release reference. No future inputs.
  pre = [r for r in w['rows'] if t-150000000 <= r['ns'] <= t]
  for field, kind in [('speed','carState'),('rpm','carState'),('hybrid_raw','can'),('friction_raw','can')]:
    vals = [r[field] for r in pre if r['kind']==kind and field in r]
    if not vals or not math.isfinite(vals[-1]):
      return None
    f[field] = vals[-1]
  return f


def predict(train, test, fields, penalty):
  y = np.array([r['peak'] for r in train], dtype=float)
  if not fields:
    return np.full(len(test), np.median(y))
  x = np.array([[r[k] for k in fields] for r in train], dtype=float)
  z = np.array([[r[k] for k in fields] for r in test], dtype=float)
  center, scale = x.mean(0), x.std(0)
  scale[scale < 1e-12] = 1.
  x, z = (x-center)/scale, (z-center)/scale
  # Intercept is unpenalized. Fixed regularization, not tuned on holdouts.
  if penalty:
    beta = np.linalg.solve(x.T @ x + penalty*np.eye(len(fields)), x.T @ (y-y.mean()))
  else:
    beta = np.linalg.lstsq(x, y-y.mean(), rcond=None)[0]
  return y.mean() + z @ beta


def score(train, test):
  if not train or not test:
    raise ValueError('empty train/test partition')
  models = {'median':((),0.), 'planner_only':(('plan',),0.),
            'pre_release_multivariable':(FIELDS,1.)}
  observed=np.array([r['peak'] for r in test])
  result={}
  for name,(fields,penalty) in models.items():
    pred=predict(train,test,fields,penalty)
    error=observed-pred
    result[name]=dict(mae=float(np.abs(error).mean()), max_underprediction=float(error.max()),
      predictions=[dict(segment=r['segment'],start_ns=r['start_ns'],observed=r['peak'],predicted=float(p)) for r,p in zip(test,pred)])
  return dict(train=len(train),test=len(test),models=result)


def coverage(w):
  # No engagement, verified lead identity, resume authority, independent
  # physical brake evidence or actuator-response counterfactual in these rows.
  t=w['reference']['start_ns']; cache={}; counts=Counter()
  for r in w['rows']:
    ts=r['ns']
    for k in ('hybrid_raw','friction_raw'):
      if k in r:
        v=r[k]
        label='unknown' if not math.isfinite(v) else ('active' if (v < -100 if k=='hybrid_raw' else v>0) else 'clear')
        cache[k]=(ts,label)
    if not t<=ts<=t+2000000000: continue
    if r['kind']=='carState':
      counts['state_samples']+=1
      counts['near_standstill_speed_samples']+=int(r['speed']<.3)
      counts['pedal_samples']+=int(r['pedal'])
    if r['kind']=='longitudinalPlan':
      counts['planner_samples']+=1
      counts['source:'+r['source']]+=1
      counts['positive_plan']+=int(r['plan_accel']>0)
      if r['plan_accel']>0:
        counts['positive:'+evidence(ts,cache.get('hybrid_raw'),cache.get('friction_raw'))]+=1
  return dict(segment=w['segment'],start_ns=t,counts=dict(counts),
              controller_behavior_assessable=False)


def evaluate(traces):
  s=[x for w in traces['stock'] if (x:=feature_row(w)) is not None]
  v=[x for w in traces['v6'] if (x:=feature_row(w)) is not None]
  routes=sorted({r['route'] for r in s})
  if len(routes)<2: raise ValueError('need multiple stock routes')
  holdouts=[dict(route=route,**score([r for r in s if r['route']!=route],[r for r in s if r['route']==route])) for route in routes]
  overall={k:sum(h['test']*h['models'][k]['mae'] for h in holdouts)/len(s) for k in holdouts[0]['models']}
  census={}
  for name in ('stock','v6'):
    rows=[coverage(w) for w in traces[name]]; counts=Counter()
    for row in rows: counts.update(row['counts'])
    census[name]=dict(windows=len(rows),counts=dict(counts),
      windows_with_near_standstill=sum(r['counts']['near_standstill_speed_samples']>0 for r in rows),
      windows_with_turn_source=sum(r['counts'].get('source:turn',0)>0 for r in rows),
      controller_assessable_windows=0,details=rows)
  sim=simulate()
  return dict(method='observational peak forecast with route holdouts; evidence coverage and existing synthetic label test only',
    stock_usable=len(s),v6_usable=len(v),stock_holdouts=holdouts,stock_weighted_mae=overall,
    v6_challenge=score(s,v),coverage=census,
    synthetic_label_experiment={k:sim[k] for k in ('cases','cases_with_premature_labels','premature_labels','accurate_proxy_cases_with_premature_labels')},
    missing_evidence=['engagement sequence','independent lead identity','validated curve confidence','resume authority','independent physical braking','counterfactual vehicle response'],
    controller_evaluation_complete=False,physical_model_validated=False,hil_executed=False,road_authorized=False)


class Tests(unittest.TestCase):
  def fixture(self):
    rows=[dict(ns=i*100000000,kind='carState',accel=.2,speed=10.,rpm=1000.,pedal=False) for i in range(31)]
    rows += [dict(ns=900000000,kind='can',hybrid_raw=-200,friction_raw=2),dict(ns=1000000000,kind='longitudinalPlan',plan_accel=.1,source='cruise'),dict(ns=1100000000,kind='can',hybrid_raw=99,friction_raw=99)]
    return dict(segment='route--1/rlog.bz2',reference=dict(start_ns=1000000000,peak_accel=.2),rows=sorted(rows,key=lambda r:r['ns']))
  def test_no_future_feature(self):
    self.assertEqual(feature_row(self.fixture())['hybrid_raw'],-200)
  def test_missing_feature(self):
    w=self.fixture(); w['rows']=[r for r in w['rows'] if r['kind']!='can']; self.assertIsNone(feature_row(w))
  def test_pedal_exclusion(self):
    w=self.fixture();w['rows'][0]['pedal']=True;self.assertIsNone(feature_row(w))
  def test_constant_predictor(self):
    a=dict.fromkeys(FIELDS,1.);a['peak']=.25
    self.assertAlmostEqual(predict([a,a],[a],FIELDS,1.)[0],.25)
  def test_train_only(self):
    a=dict.fromkeys(FIELDS,0.);a['peak']=0.;b=dict.fromkeys(FIELDS,1.);b['peak']=1.
    c=dict.fromkeys(FIELDS,2.);c['peak']=999.
    self.assertAlmostEqual(predict([a,b],[c],('plan',),0.)[0],2.)
  def test_no_controller_claim(self):
    self.assertFalse(coverage(self.fixture())['controller_behavior_assessable'])
  def test_feedback_census(self):
    self.assertEqual(coverage(self.fixture())['counts']['positive:BOTH_ACTIVE'],1)


if __name__=='__main__':
  p=argparse.ArgumentParser(description=__doc__);p.add_argument('traces',nargs='?');p.add_argument('--self-test',action='store_true');a=p.parse_args()
  if a.self_test: unittest.main(argv=['v81_response_evaluation'],verbosity=2)
  elif a.traces:
    raw=Path(a.traces).read_bytes();r=evaluate(json.loads(raw));r['input_sha256']=hashlib.sha256(raw).hexdigest();print(json.dumps(r,indent=2))
  else:p.error('traces required')
