"""Replay-only timing checks. No CAN transport, plant or physical brake model."""
from itertools import product
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

# Reuse the same dependency stubs and car observations as the v11 runtime
# checks. Exercise the repository's LongControl and PIController directly.
fixture = runpy.run_path(str(Path(__file__).with_name('test_v11_runtime.py')))
from selfdrive.car.dnga.values import BrakeState
from selfdrive.controls.lib.dnga_motion import from_controls
from selfdrive.modeld.constants import T_IDXS

states = NS(off=0, pid=1, stopping=2)
with patch.dict(sys.modules, {'common.realtime': NS(DT_CTRL=.01),
                              'selfdrive.controls.lib.drive_helpers': NS(CONTROL_N=17)}), \
     patch.object(sys.modules['cereal'].car, 'CarControl', NS(Actuators=NS(LongControlState=states)), create=True):
  from selfdrive.controls.lib.longcontrol import LongControl


def scenario(speed=12., secondary=False, slope=.5):
  f = fixture['V11Runtime']()
  f.setUp()
  f.out.vEgo = f.out.vEgoRaw = speed
  f.out.cruiseState.speed = f.cs.cruise_speed = speed + 3.
  f.out.cruiseState.standstill = False
  f.first.status, f.second.status = not secondary, secondary
  f.plan.longitudinalPlanSource = 'lead1' if secondary else 'lead0'
  lead = f.second if secondary else f.first
  lead.dRel, lead.vRel = 27., -1.5
  # Smooth trajectory starting above ego. Speed error is positive while
  # delay-compensated feedforward and later planned accelerations are negative.
  f.plan.accels = [.10 - slope*t for t in T_IDXS[:17]]
  f.plan.speeds = [speed + .35 + .10*t - .5*slope*t*t for t in T_IDXS[:17]]
  ci, candidate = f.interface()
  cp = ci.get_params(candidate)
  cp.vEgoStopping, cp.vEgoStarting, cp.stoppingControl = .5, .5, False
  cp.longitudinalTuning.deadzoneBP, cp.longitudinalTuning.deadzoneV = [0.], [0.]
  controller = LongControl(cp)
  f.terms = ()
  f.resolve = lambda pid: from_controls(f.sm, f.out, pid, f.now, pid_terms=f.terms)

  def request(age=0.):
    pid = controller.update(True, f.out, cp, f.plan, (-3.5, 2.), age)
    f.terms = (controller.pid.p, controller.pid.i, controller.pid.f)
    return pid

  f.request, f.lead = request, lead
  return f


class BrakeTiming(unittest.TestCase):
  def test_real_longcontrol_crossing_sweep(self):
    for speed, second, slope, age in product((9., 12., 18., 25.), (False, True), (.4, .5, .8), (0., .02, .04)):
      with self.subTest(speed=speed, second=second, slope=slope, age=age):
        f = scenario(speed, second, slope)
        pid = f.request(age)
        self.assertGreater(pid, 0.)
        self.assertLess(f.terms[2], -.05)
        self.assertEqual(f.resolve(pid).reason, 'planned_approach')
        first = f.tick(pid)
        self.assertFalse(first.is_accel)
        self.assertEqual(first.brake_state, BrakeState.READY)
        cmd = f.tick(f.request(age))
        self.assertEqual(cmd.brake_state, BrakeState.BRAKING)
        self.assertEqual(f.ctrl.v66_urgent_reason, 'none')
        self.assertAlmostEqual(f.ctrl.apply_brake, .08)
        self.assertFalse(cmd.is_accel)

  def test_alternating_plan_and_radar_delivery(self):
    f = scenario()
    self.assertEqual(f.tick(f.request()).brake_state, BrakeState.READY)
    f.sm.logMonoTime['longitudinalPlan'] += 50000000
    f.plan.modelMonoTime += 50000000
    self.assertEqual(f.tick(f.request(), fresh=False).brake_state, BrakeState.READY)
    f.sm.logMonoTime['radarState'] += 100000000
    f.sm.logMonoTime['modelV2'] += 100000000
    f.radar.mdMonoTime += 100000000
    self.assertEqual(f.tick(f.request(), fresh=False).brake_state, BrakeState.BRAKING)

  def test_same_underlying_model_does_not_count_twice(self):
    for held in ('plan', 'radar'):
      f = scenario()
      self.assertEqual(f.tick(f.request()).brake_state, BrakeState.READY)
      for key in f.sm.logMonoTime:
        f.sm.logMonoTime[key] += 50000000
      if held == 'plan':
        f.radar.mdMonoTime += 50000000
      else:
        f.plan.modelMonoTime += 50000000
      self.assertEqual(f.tick(f.request(), fresh=False).brake_state, BrakeState.READY)
      self.assertEqual(f.tick(f.request()).brake_state, BrakeState.BRAKING)

  def test_negative_controls_do_not_start_preview_braking(self):
    for case in ('opening', 'absent', 'already_slowing', 'single_dip', 'no_crossing',
                 'no_terms', 'bad_terms', 'cruise', 'one_plan'):
      with self.subTest(case=case):
        f = scenario()
        pid = f.request()
        if case == 'opening':
          f.lead.vRel = .1
        elif case == 'absent':
          f.lead.status = False
        elif case == 'already_slowing':
          f.out.aEgo = -.45
        elif case == 'single_dip':
          f.plan.accels = [.1]*17
          f.plan.accels[10] = -.8
        elif case == 'no_crossing':
          f.plan.speeds = [v+2. for v in f.plan.speeds]
        elif case == 'no_terms':
          f.terms = ()
        elif case == 'bad_terms':
          f.terms = (.8, 0., float('nan'))
        elif case == 'cruise':
          f.plan.longitudinalPlanSource = 'cruise'
        for n in range(8):
          if case == 'one_plan' and n == 1:
            f.lead.vRel = .1
          cmd = f.tick(pid)
          self.assertEqual(cmd.brake_state, BrakeState.READY)
          if case == 'already_slowing':
            self.assertFalse(cmd.is_accel)

  def test_stale_plan_or_radar_cannot_confirm(self):
    for key in ('longitudinalPlan', 'radarState'):
      f = scenario()
      pid = f.request()
      f.tick(pid)
      f.sm.logMonoTime[key] -= 60000000
      self.assertIsNone(f.tick(pid, fresh=False))
      self.assertEqual(f.tick(pid).brake_state, BrakeState.READY)

  def test_op_braking_survives_crossing_twenty_second_ttc(self):
    f = scenario()
    f.plan.accels = [-.01 - .12*t for t in T_IDXS[:17]]
    f.plan.speeds = [12. - .2 - .01*t - .06*t*t for t in T_IDXS[:17]]
    f.lead.dRel = 29.
    self.assertEqual(f.tick(f.request()).brake_state, BrakeState.READY)
    f.lead.dRel = 31.
    self.assertEqual(f.tick(f.request()).brake_state, BrakeState.BRAKING)

  def test_preview_does_not_increase_magnitude_or_use_urgent(self):
    f = scenario(slope=.8)
    for _ in range(16):
      cmd = f.tick(f.request())
      if cmd.brake_state == BrakeState.BRAKING:
        self.assertAlmostEqual(f.ctrl.apply_brake, .08)
        self.assertEqual(f.ctrl.v66_urgent_reason, 'none')
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)

  def test_same_lead_across_pid_sign_change_still_confirms(self):
    f = scenario()
    self.assertEqual(f.tick(f.request()).brake_state, BrakeState.READY)
    # Falling speeds now begin below ego, changing only the tracking error.
    f.plan.speeds = [v-.45 for v in f.plan.speeds]
    pid = f.request()
    self.assertLess(pid, 0.)
    self.assertEqual(f.tick(pid).brake_state, BrakeState.BRAKING)

  def test_change_of_selected_lead_does_not_inherit_confirmation(self):
    f = scenario()
    f.tick(f.request())
    f.second.status, f.second.vRel, f.second.dRel = True, -1.5, 27.
    f.plan.longitudinalPlanSource = 'lead1'
    self.assertEqual(f.tick(f.request()).brake_state, BrakeState.READY)
    self.assertEqual(f.tick(f.request()).brake_state, BrakeState.BRAKING)

  def test_flat_plan_does_not_fabricate_hydraulic_authority(self):
    f = scenario()
    f.lead.vRel, f.lead.dRel = -6., 12.
    f.plan.accels, f.plan.speeds = [0.]*17, [12.]*17
    for _ in range(4):
      cmd = f.tick(f.request())
      self.assertFalse(cmd.is_accel)
      self.assertEqual(cmd.brake_state, BrakeState.READY)
    # First supported request interrupts without a second confirmation.
    f.plan.accels = [-1.]*17
    self.assertEqual(f.tick(-1.).brake_state, BrakeState.BRAKING)

  def test_ordinary_preview_respects_release_cooldown(self):
    f = scenario()
    f.plan.accels = [-.65]*17
    f.tick(-.65)
    f.plan.accels = [0.]*17
    for _ in range(50):
      release = f.tick(0.)
      if release.brake_state == BrakeState.READY and release.pump < 0.:
        break
    self.assertEqual(f.ctrl.v62_phase, 'RELEASE')
    f.plan.accels = [.10 - .5*t for t in T_IDXS[:17]]
    for _ in range(4):
      self.assertEqual(f.tick(f.request()).brake_state, BrakeState.READY)
    self.assertEqual(f.tick(f.request()).brake_state, BrakeState.BRAKING)

  def test_sudden_demand_on_every_command_phase(self):
    # The unit under test sees the hazard on the first tick. Include every
    # offset of the 100 Hz controls clock relative to the 20 Hz ACC schedule.
    for speed, second, offset, prior in product((9., 12., 18., 25.), (False, True), range(5),
                                                 ('ready', 'confirming', 'release')):
      with self.subTest(speed=speed, second=second, offset=offset, prior=prior):
        f = scenario(speed, second)
        if prior == 'confirming':
          f.tick(f.request())
        if prior == 'release':
          f.plan.accels = [-.65]*17
          f.tick(-.65)
          f.plan.accels = [0.]*17
          for _ in range(50):
            release = f.tick(0.)
            if release.brake_state == BrakeState.READY and release.pump < 0.:
              break
          self.assertGreater(f.ctrl.r2_release_until_frame, f.frame)
        f.lead.dRel, f.lead.vRel = 12., -5.
        f.plan.accels = [-1.]*17
        f.plan.speeds = [speed - t for t in T_IDXS[:17]]
        pid = f.request()
        expected = (-offset) % 5
        for elapsed in range(expected + 1):
          f.frame += (offset or 5) if elapsed == 0 else 1
          f.now += 10000000
          if not elapsed:
            f.stamp()
          for suffix in ('275', '2c9', '12a', '125', '08c'):
            setattr(f.cs, 'hybrid_feedback_rx_frame_' + suffix, f.frame)
          cmd = f.ctrl.update(True, f.cs, f.frame, pid, False, True, active=True, motion=f.resolve(pid))
          if elapsed < expected:
            self.assertIsNone(cmd)
          else:
            self.assertEqual(cmd.brake_state, BrakeState.BRAKING)
            self.assertFalse(cmd.is_accel)
            self.assertEqual(f.ctrl.v66_urgent_reason, 'emergency')


if __name__ == '__main__':
  unittest.main()
