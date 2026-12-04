#!/usr/bin/env python3
"""Abstract sensor/intent simulation and release-trace tests. Not a vehicle plant.
No actuator commands, CAN, runtime integration, or physical timing calibration.
"""
import itertools
import json
import unittest
from v80_research import Observation, ResearchPolicy
from v80_release_trace import features, forecast


def scenario(lag, bias, outage):
  """Dimensionless synthetic steps, not frames or physical times.
  Oracle state is specified independently; the prototype only sees reported feedback.
  """
  p=ResearchPolicy()
  p.observe(Observation(0,engaged=False))
  p.observe(Observation(1,trusted_lead=True,planner_accel=-1.,brake_feedback='active'))
  rows=[]
  for step in range(8):
    physical_active=step<lag
    # A hypothetical sensor reports early/late compared with the oracle.
    proxy='active' if step<max(0,lag+bias) else 'clear'
    if outage and step==1: proxy='unknown'
    label=p.observe(Observation(step+2, trusted_lead=True, planner_accel=1.,brake_feedback=proxy))
    rows.append(dict(step=step,oracle_active=physical_active,feedback=proxy,label=label))
  return {'lag_steps':lag,'proxy_bias_steps':bias,'outage':outage,
          'premature_propulsion_labels':sum(r['oracle_active'] and r['label']=='REVIEW_PROPULSION_INTENT' for r in rows),
          'rows':rows}


def simulate():
  cases=[scenario(*x) for x in itertools.product(range(1,6),range(-3,4),(False,True))]
  return {'cases':len(cases),'cases_with_premature_labels':sum(c['premature_propulsion_labels']>0 for c in cases),
          'premature_labels':sum(c['premature_propulsion_labels'] for c in cases),
          'accurate_proxy_cases_with_premature_labels':sum(c['premature_propulsion_labels']>0 for c in cases if c['proxy_bias_steps']==0),
          'scenarios':cases,'method':'synthetic oracle versus observation labels; not vehicle dynamics or rates of real failures',
          'hil_executed':False,'road_authorized':False}


class SimulationTests(unittest.TestCase):
  def test_accurate_feedback(self):
    self.assertEqual(scenario(4,0,False)['premature_propulsion_labels'],0)

  def test_early_proxy_is_known_limitation(self):
    self.assertGreater(scenario(5,-3,False)['premature_propulsion_labels'],0)

  def test_unknown_feedback_not_propulsion(self):
    self.assertEqual(scenario(1,-1,True)['rows'][1]['label'],'REVIEW_BRAKE_RELEASE')

  def test_full_grid(self):
    r=simulate(); self.assertEqual(r['cases'],70)
    self.assertEqual(r['accurate_proxy_cases_with_premature_labels'],0)
    self.assertFalse(r['road_authorized'])

  def test_forecast_baseline(self):
    tr=[{'peak':1.,'plan':0.},{'peak':3.,'plan':1.}]
    te=[{'peak':2.,'plan':.5,'segment':'test','start_ns':0}]
    self.assertEqual(forecast(tr,te)['plan_regression_mae'],0.)

  def fixture(self):
    rows=[dict(ns=i*100000000,kind='carState',accel=.2,speed=10.,rpm=1000.,pedal=False) for i in range(31)]
    rows.append(dict(ns=1000000000,kind='longitudinalPlan',plan_accel=.1,source='cruise'))
    rows.append(dict(ns=1100000000,kind='longitudinalPlan',plan_accel=99.,source='cruise'))
    return {'reference':{'start_ns':1000000000,'peak_accel':.2},'segment':'route--1/rlog.bz2','rows':sorted(rows,key=lambda r:r['ns'])}

  def test_features_no_future_plan_leak(self):
    self.assertEqual(features(self.fixture())['plan'],.1)

  def test_features_reject_pedal(self):
    w=self.fixture(); w['rows'][0]['pedal']=True
    self.assertIsNone(features(w))

  def test_features_reject_gap(self):
    w=self.fixture(); w['rows'].pop(2)
    self.assertIsNone(features(w))

  def test_features_reject_peak_mismatch(self):
    w=self.fixture();w['reference']['peak_accel']=2.
    self.assertIsNone(features(w))


if __name__=='__main__':
  import sys
  if sys.argv[1:]==['--self-test']:
    unittest.main(argv=[sys.argv[0]],verbosity=2)
  else:
    print(json.dumps(simulate(),indent=2))
