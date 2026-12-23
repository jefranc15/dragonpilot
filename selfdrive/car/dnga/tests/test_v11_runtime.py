"""v11 control-path tests without any vehicle or native CAN dependencies."""
import ast
import inspect
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

# Reuse the prior dependency stubs, not the historical decision fixture.
DIR = Path(__file__).resolve().parent
ROOT = DIR.parents[3]
runpy.run_path(str(DIR / 'test_v66_runtime.py'))
from selfdrive.controls.lib.dnga_motion import from_controls
from selfdrive.car.dnga.carcontroller import CarController
from selfdrive.car.dnga.longitudinal import LongitudinalController
from selfdrive.car.dnga import longitudinal as v11_longitudinal
from selfdrive.car.dnga.values import BrakeState
from selfdrive.car.dnga import carcontroller as adapter


class Observations(dict):
  def all_alive_and_valid(self, service_list):
    return all(self.valid[k] for k in service_list)


class V11Runtime(unittest.TestCase):
  def setUp(self):
    self.ctrl = LongitudinalController()
    self.car = NS(longitudinal=self.ctrl)
    self.out = NS(vEgo=12., vEgoRaw=12., aEgo=0., canValid=True, standstill=False,
                  brakePressed=False, gasPressed=False, cruiseState=NS(speed=14., enabled=True, available=True))
    self.cs = NS(out=self.out, op_distance_val=1, cruise_speed=14.,
                 hybrid_brake_request_raw_275=0, hybrid_torque_request_raw_275=0,
                 hybrid_torque_actual_raw_2c9=0, hybrid_torque_raw_12a=0,
                 hybrid_torque_raw_125=0, hybrid_friction_raw_08c=0)
    self.plan = NS(longitudinalPlanSource='lead0', hasLead=True, accels=[-.12]*17,
                   speeds=[12.]*17, visionTurnSpeed=0.)
    self.first = NS(status=True, dRel=40., vRel=-.4)
    self.second = NS(status=False, dRel=0., vRel=0.)
    self.radar = NS(leadOne=self.first, leadTwo=self.second)
    self.sm = Observations(longitudinalPlan=self.plan, radarState=self.radar)
    self.sm.valid = dict(longitudinalPlan=True, radarState=True, modelV2=True)
    self.frame = 0
    self.now = 1000000000
    self.stamp()

  def tearDown(self):
    # Restore the shipped default so an enabled mechanism test cannot leak
    # into a later test that expects the anti-surge to be disabled.
    v11_longitudinal.R2_SURGE_ENABLED = False

  def stamp(self):
    self.sm.logMonoTime = dict.fromkeys(self.sm.valid, self.now)
    self.plan.modelMonoTime = self.radar.mdMonoTime = self.now - 10000000

  def resolve(self, pid=-.2):
    return from_controls(self.sm, self.out, pid, self.now)

  def tick(self, pid=-.2, fresh=True, active=True, enabled=True, cancel=False, stale=None):
    self.frame += 5
    self.now += 50000000
    if fresh:
      self.stamp()
    for suffix in ('275', '2c9', '12a', '125', '08c'):
      setattr(self.cs, 'hybrid_feedback_rx_frame_' + suffix, self.frame if suffix != stale else -1000)
    cmd = self.ctrl.update(enabled, self.cs, self.frame, pid, cancel, True,
                           active=active, motion=self.resolve(pid))
    if cmd is not None:
      cmd = CarController._apply_brake_propulsion_interlock(self.car, cmd, self.cs, self.frame)
      raw = int(round(max(0., cmd.speed) * 360))
      CarController._remember_sent_reference(self.car, cmd, self.cs,
                                              bytes(2) + raw.to_bytes(2, 'big') + bytes(4))
    return cmd

  def test_mild_following_and_hud_cannot_start_a_brake_against_op(self):
    self.first.vRel = .23
    self.plan.accels = [-.021, -.021] + [-.211]*15
    for _ in range(16):
      cmd = self.tick(.503)
      self.assertEqual(cmd.brake_state, BrakeState.READY)
      self.assertFalse(cmd.is_accel)
      self.assertEqual(self.ctrl.v66_urgent_reason, 'none')

  def test_preview_only_does_not_reverse_drive(self):
    self.first.dRel, self.first.vRel = 26., -1.56
    self.plan.accels = [.055, .055] + [-.159]*15
    for _ in range(15):
      self.assertEqual(self.tick(.367).brake_state, BrakeState.READY)
    self.first.vRel = -2.51
    self.assertEqual(self.tick(.2).brake_state, BrakeState.BRAKING)
    self.assertTrue(self.ctrl.v66_fast_preview)

  def test_diagnostics_preserve_conflicting_plan_and_feedback(self):
    motion = from_controls(self.sm, self.out, .2, self.now, pid_terms=(.32, 0., -.12))
    self.assertAlmostEqual(motion.plan_accel, -.12)
    self.assertEqual(motion.requested, .2)
    self.assertEqual(motion.accel, 0.)
    self.assertEqual(motion.lead_index, 0)
    self.assertEqual(motion.pid_terms, (.32, 0., -.12))
    self.assertEqual(motion.model_stamp, self.plan.modelMonoTime)
    self.assertEqual(motion.radar_model_stamp, self.radar.mdMonoTime)

  def test_two_distinct_plans_for_normal_entry(self):
    self.assertEqual(self.tick().brake_state, BrakeState.READY)
    self.assertEqual(self.tick(fresh=False).brake_state, BrakeState.READY)
    self.assertEqual(self.ctrl.lead_counter, 1)
    self.assertEqual(self.tick().brake_state, BrakeState.BRAKING)
    self.assertAlmostEqual(self.ctrl.apply_brake, .08)
    self.assertFalse(hasattr(self.ctrl, 'plan_sm'))
    self.assertFalse(hasattr(self.ctrl, 'radar_sm'))

  def test_positive_speed_error_does_not_split_active_decel(self):
    self.tick()
    self.tick()
    for _ in range(15):
      self.assertEqual(self.tick(.5).brake_state, BrakeState.BRAKING)
    self.plan.accels = [.1]*17
    for _ in range(25):
      cmd = self.tick(.3)
    self.assertEqual(cmd.brake_state, BrakeState.READY)

  def test_new_secondary_lead_emergency_interrupts_immediately(self):
    self.plan.longitudinalPlanSource, self.plan.hasLead = 'lead1', False
    self.first.status = False
    self.second.status, self.second.dRel, self.second.vRel = True, 12., -5.
    self.plan.accels = [-.7]*17
    cmd = self.tick(.4)
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'emergency')
    self.assertFalse(cmd.is_accel)

  def test_stopped_lead_and_rapid_closing_preview(self):
    self.first.dRel, self.first.vRel = 14., -12.
    self.plan.accels = [.02, .02] + [-.9]*15
    self.assertEqual(self.tick(.1).brake_state, BrakeState.BRAKING)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'critical')

  def test_strong_plan_reaches_existing_ceiling(self):
    self.plan.accels = [-1.]*17
    for _ in range(120):
      self.assertEqual(self.tick(-1.).brake_state, BrakeState.BRAKING)
      self.assertLessEqual(self.ctrl.apply_brake, .60)
    self.assertGreater(self.ctrl.apply_brake, .599)
    self.plan.accels = [-.12]*17
    self.tick()
    self.assertGreaterEqual(self.ctrl.apply_brake, .584)

  def test_no_lead_pid_only_does_not_create_braking(self):
    self.plan.hasLead = self.first.status = False
    self.plan.longitudinalPlanSource = 'cruise'
    for _ in range(6):
      self.assertEqual(self.tick(-.8).brake_state, BrakeState.READY)
    self.plan.longitudinalPlanSource = 'limit'
    self.tick(-.8)
    self.assertEqual(self.tick(-.8).brake_state, BrakeState.BRAKING)

  def test_pid_boost_no_longer_sizes_ordinary_demand(self):
    self.assertAlmostEqual(self.resolve(-2.).accel, -.12)
    self.assertAlmostEqual(self.resolve(-.09).accel, -.09)
    self.plan.accels = [.1]*17
    self.assertAlmostEqual(self.resolve(.16).accel, .16)

  def test_return_to_set_has_coordinated_entry_and_exit(self):
    self.out.vEgo = self.out.vEgoRaw = 13.
    self.out.cruiseState.speed, self.out.aEgo = 12.5, .5
    self.plan.accels = [.2]*17
    self.ctrl.prev_enabled = self.ctrl.v63_recovery_active = self.ctrl.handoff_pending = True
    self.assertEqual(self.tick(-.8).brake_state, BrakeState.READY)
    self.assertEqual(self.tick(-.8).brake_state, BrakeState.READY)
    self.assertEqual(self.tick(-.8).brake_state, BrakeState.BRAKING)
    self.out.aEgo = -.4
    self.out.vEgo = self.out.vEgoRaw = 12.7
    self.tick(.1)
    self.assertTrue(self.ctrl.r2_overspeed_brake_active)
    self.out.vEgo = self.out.vEgoRaw = 12.5
    self.tick(.1)
    self.assertFalse(self.ctrl.r2_overspeed_brake_active)

  def test_below_set_surge_enters_bounded_brake_after_confirmation(self):
    v11_longitudinal.R2_SURGE_ENABLED = True
    self.out.vEgo = self.out.vEgoRaw = 12.
    self.out.cruiseState.speed = 14.
    self.out.aEgo = .4
    self.plan.accels = [.2]*17
    self.ctrl.prev_enabled = self.ctrl.v63_recovery_active = self.ctrl.handoff_pending = True
    first = self.tick(0.)
    self.assertEqual(self.ctrl.r2_surge_counter, 1)
    self.assertFalse(self.ctrl.r2_surge_brake_active)
    self.assertEqual(first.brake_state, BrakeState.READY)
    self.assertTrue(first.is_accel)
    self.assertFalse(first.is_decel)
    self.assertLessEqual(first.speed, self.out.vEgo + 1e-8)
    second = self.tick(0.)
    self.assertTrue(self.ctrl.r2_surge_brake_active)
    self.assertGreaterEqual(self.ctrl.v62_reference_strength,
                            v11_longitudinal.R2_FIRST_BRAKE)
    self.assertLessEqual(self.ctrl.v62_reference_strength,
                         v11_longitudinal.R2_SURGE_REQUEST_MAX)
    self.assertEqual(second.brake_state, BrakeState.BRAKING)
    self.assertFalse(second.is_accel)
    self.assertTrue(second.is_decel)
    self.assertFalse(self.ctrl.v63_recovery_active)
    self.assertTrue(self.ctrl.r2_moving)
    self.assertAlmostEqual(self.ctrl.apply_brake, .08)

  def test_surge_demand_is_bounded_for_large_aego(self):
    v11_longitudinal.R2_SURGE_ENABLED = True
    self.out.vEgo = self.out.vEgoRaw = 12.
    self.out.cruiseState.speed = 14.
    self.out.aEgo = 5.
    self.plan.accels = [.2]*17
    self.ctrl.prev_enabled = self.ctrl.v63_recovery_active = self.ctrl.handoff_pending = True
    self.tick(0.)
    self.tick(0.)
    self.assertGreaterEqual(self.ctrl.v62_reference_strength,
                            v11_longitudinal.R2_FIRST_BRAKE)
    self.assertLessEqual(self.ctrl.v62_reference_strength,
                         v11_longitudinal.R2_SURGE_REQUEST_MAX)

  def test_surge_requires_threshold_gas_free_new_plans_and_recovery(self):
    v11_longitudinal.R2_SURGE_ENABLED = True
    self.out.vEgo = self.out.vEgoRaw = 12.
    self.out.cruiseState.speed = 14.
    self.plan.accels = [.2]*17
    self.ctrl.prev_enabled = self.ctrl.handoff_pending = self.ctrl.v63_recovery_active = True
    self.out.aEgo = .24
    self.tick(0.)
    self.tick(0.)
    self.assertEqual(self.ctrl.r2_surge_counter, 0)
    self.assertFalse(self.ctrl.r2_surge_brake_active)
    self.out.aEgo = .4
    self.ctrl.v63_recovery_active = False
    self.tick(0.)
    self.assertEqual(self.ctrl.r2_surge_counter, 0)
    self.ctrl.v63_recovery_active = True
    self.out.gasPressed = True
    self.assertIsNone(self.tick(0.))
    self.assertEqual(self.ctrl.r2_surge_counter, 0)
    self.out.gasPressed = False
    self.ctrl.v63_recovery_active = True
    self.tick(0.)
    self.assertEqual(self.ctrl.r2_surge_counter, 1)
    self.tick(0., fresh=False)
    self.assertEqual(self.ctrl.r2_surge_counter, 1)
    self.assertFalse(self.ctrl.r2_surge_brake_active)
    self.tick(0.)
    self.assertTrue(self.ctrl.r2_surge_brake_active)
    code = "\n".join(line.split("#", 1)[0] for line in
                     inspect.getsource(LongitudinalController._moving_demand).splitlines())
    self.assertNotIn("positive_agreement", code)

  def test_surge_stays_below_set_and_resets_outside_recovery_domain(self):
    v11_longitudinal.R2_SURGE_ENABLED = True
    self.out.vEgo = self.out.vEgoRaw = 13.
    self.out.cruiseState.speed = 12.5
    self.out.aEgo = .4
    self.plan.accels = [.2]*17
    self.ctrl.prev_enabled = self.ctrl.v63_recovery_active = self.ctrl.handoff_pending = True
    self.assertEqual(self.tick(-.8).brake_state, BrakeState.READY)
    self.assertEqual(self.tick(-.8).brake_state, BrakeState.READY)
    self.assertEqual(self.ctrl.r2_surge_counter, 0)
    self.assertFalse(self.ctrl.r2_surge_brake_active)
    self.assertEqual(self.tick(-.8).brake_state, BrakeState.BRAKING)
    self.assertTrue(self.ctrl.r2_overspeed_brake_active)
    self.assertFalse(self.ctrl.r2_surge_brake_active)
    self.ctrl.r2_surge_counter = 1
    self.ctrl.r2_surge_brake_active = True
    self.out.vEgo = self.out.vEgoRaw = 4.
    self.tick(0.)
    self.assertEqual(self.ctrl.r2_surge_counter, 0)
    self.assertFalse(self.ctrl.r2_surge_brake_active)
    self.ctrl.r2_surge_counter = 1
    self.ctrl.r2_surge_brake_active = True
    self.ctrl._reset(0, 0.)
    self.assertEqual(self.ctrl.r2_surge_counter, 0)
    self.assertFalse(self.ctrl.r2_surge_brake_active)

  def test_surge_disabled_by_default(self):
    # V11.1: the brake-side anti-surge is disabled pending validation that the
    # kinematic guard's propulsion gating alone is sufficient. With the shipped
    # default flag off, no surge evidence may accumulate and no brake may fire
    # from the surge path, even under otherwise triggering below-SET conditions.
    self.assertFalse(v11_longitudinal.R2_SURGE_ENABLED)
    self.out.vEgo = self.out.vEgoRaw = 12.
    self.out.cruiseState.speed = 14.
    self.out.aEgo = .4
    self.plan.accels = [.2]*17
    self.ctrl.prev_enabled = self.ctrl.v63_recovery_active = self.ctrl.handoff_pending = True
    for _ in range(20):
      cmd = self.tick(0.)
      self.assertEqual(cmd.brake_state, BrakeState.READY)
      self.assertFalse(cmd.is_decel)
    self.assertEqual(self.ctrl.r2_surge_counter, 0)
    self.assertFalse(self.ctrl.r2_surge_brake_active)
    self.assertFalse(self.ctrl.r2_surge_response_used)

  def test_planned_recovery_demand_suppresses_surge(self):
    v11_longitudinal.R2_SURGE_ENABLED = True
    # V11.1 contract: when the planner itself is asking for positive
    # acceleration (a post-brake recovery toward SET), the vehicle's
    # acceleration is authorized demand, not unexplained surge. The
    # demand-aware qualification must suppress the bounded brake here,
    # while the same aEgo with a weaker plan still triggers (see
    # test_below_set_surge_enters_bounded_brake_after_confirmation).
    self.out.vEgo = self.out.vEgoRaw = 12.
    self.out.cruiseState.speed = 14.
    self.out.aEgo = .4
    self.plan.accels = [.5]*17
    self.ctrl.prev_enabled = self.ctrl.v63_recovery_active = self.ctrl.handoff_pending = True
    for _ in range(20):
      cmd = self.tick(0.)
      self.assertEqual(cmd.brake_state, BrakeState.READY)
      self.assertFalse(cmd.is_decel)
    self.assertEqual(self.ctrl.r2_surge_counter, 0)
    self.assertFalse(self.ctrl.r2_surge_brake_active)
    self.assertFalse(self.ctrl.r2_surge_response_used)

  def test_surge_latch_prevents_chatter_across_own_release(self):
    v11_longitudinal.R2_SURGE_ENABLED = True
    # V11.1 contract: the bounded anti-surge responds at most once per
    # genuine recovery episode. Its own brake release must keep the latch
    # set, so the short 0x21 brake cannot chatter while the vehicle
    # recovers toward SET. This is the exact V11 live complaint.
    self.out.vEgo = self.out.vEgoRaw = 12.
    self.out.cruiseState.speed = 14.
    self.out.aEgo = .4
    self.plan.accels = [.2]*17
    self.ctrl.prev_enabled = self.ctrl.v63_recovery_active = self.ctrl.handoff_pending = True
    self.tick(0.)
    self.assertEqual(self.ctrl.r2_surge_counter, 1)
    second = self.tick(0.)
    self.assertTrue(self.ctrl.r2_surge_brake_active)
    self.assertTrue(self.ctrl.r2_surge_response_used)
    self.assertTrue(self.ctrl.r2_surge_own_brake)
    self.assertEqual(second.brake_state, BrakeState.BRAKING)
    # The surge brake ramps down and releases naturally. The latch stays set
    # across its own release, so the release cannot re-trigger the same brake.
    for _ in range(20):
      cmd = self.tick(0.)
    self.assertFalse(self.ctrl.brake_active)
    self.assertTrue(self.ctrl.v63_recovery_active)
    self.assertTrue(self.ctrl.r2_surge_response_used)
    self.assertFalse(self.ctrl.r2_surge_own_brake)
    # Surge evidence is still present (aEgo=.4, plan=[.2]) but the latched
    # response must not re-trigger: no further BRAKING, no chatter.
    for _ in range(20):
      cmd = self.tick(0.)
      self.assertEqual(cmd.brake_state, BrakeState.READY)
    self.assertFalse(self.ctrl.r2_surge_brake_active)

  def test_genuine_brake_cycle_rearms_surge_latch(self):
    v11_longitudinal.R2_SURGE_ENABLED = True
    # V11.1 contract: after the anti-surge's own bounded brake releases, a
    # later genuine (planner-driven) brake cycle must re-arm the latch, so a
    # genuinely new recovery episode can still receive one bounded response.
    self.out.vEgo = self.out.vEgoRaw = 12.
    self.out.cruiseState.speed = 14.
    self.out.aEgo = .4
    self.plan.accels = [.2]*17
    self.ctrl.prev_enabled = self.ctrl.v63_recovery_active = self.ctrl.handoff_pending = True
    self.tick(0.)
    self.tick(0.)
    self.assertTrue(self.ctrl.r2_surge_brake_active)
    for _ in range(12):
      self.tick(0.)
    self.assertFalse(self.ctrl.brake_active)
    self.assertTrue(self.ctrl.r2_surge_response_used)
    # A genuine planner-driven brake cycle now runs and releases.
    self.plan.accels = [-.6]*17
    for _ in range(6):
      cmd = self.tick(-.6)
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)
    self.plan.accels = [.2]*17
    for _ in range(10):
      cmd = self.tick(0.)
    # The genuine release re-armed the latch for the next recovery episode.
    self.assertFalse(self.ctrl.brake_active)
    self.assertFalse(self.ctrl.r2_surge_response_used)
    self.tick(0.)
    self.tick(0.)
    self.assertTrue(self.ctrl.r2_surge_brake_active)

  def test_invalid_plan_does_not_inherit_brake(self):
    self.plan.accels = [-.7]*17
    self.assertEqual(self.tick().brake_state, BrakeState.BRAKING)
    self.plan.accels = []
    self.assertIsNone(self.tick())
    self.assertFalse(self.ctrl.brake_active)
    self.assertIsNone(self.ctrl.boundary_target)

  def test_source_validity_and_timestamps(self):
    for name in self.sm.valid:
      self.sm.valid[name] = False
      self.assertIsNone(self.resolve())
      self.sm.valid[name] = True
      for delta in (1, -100000001):
        self.sm.logMonoTime[name] = self.now + delta
        self.assertIsNone(self.resolve())
      self.stamp()
    self.radar.mdMonoTime = 0
    self.assertIsNone(self.resolve())

  def test_bad_vectors_nonfinite_or_invalid_geometry(self):
    for seq in ([], [0.]*16, [float('nan')]*17, [float('inf')]*17):
      self.plan.accels = seq
      self.assertIsNone(self.resolve())
    self.plan.accels = [-.3]*17
    self.plan.speeds = [-.4]*17
    self.assertIsNone(self.resolve())
    self.plan.speeds = [10.]*17
    self.first.dRel = float('nan')
    self.assertIsNone(self.resolve())

  def test_inactive_cancel_disable_and_pedals(self):
    self.plan.accels = [-.8]*17
    for args in (dict(active=False), dict(cancel=True), dict(enabled=False)):
      self.assertEqual(self.tick().brake_state, BrakeState.BRAKING)
      self.assertIsNone(self.tick(**args))
    for name, value in (('brakePressed', True), ('gasPressed', True), ('canValid', False)):
      self.tick()
      setattr(self.out, name, value)
      self.assertIsNone(self.tick())
      setattr(self.out, name, not value)

  def test_stop_numerics_and_cached_lead_do_not_release_hold(self):
    self.out.vEgo, self.out.vEgoRaw, self.out.standstill = -.04, 0., True
    self.first.dRel, self.first.vRel = 5., 0.
    self.plan.speeds = [-.0002]*17
    for _ in range(10):
      cmd = self.tick(-.7)
    self.assertEqual(cmd.brake_state, BrakeState.HOLD)
    self.assertEqual(self.tick(-.7, fresh=False).brake_state, BrakeState.HOLD)
    self.assertEqual(self.ctrl.hold_resume_counter, 0)

  def test_encoded_reference_across_low_speed_transition(self):
    self.first.vRel = -1.
    self.plan.accels = [-.8]*17
    self.out.vEgo = self.out.vEgoRaw = 20.315 / 3.6
    for _ in range(45):
      self.tick(-.8)
    previous = 16.37
    CarController._remember_sent_reference(self.car,
        NS(enabled=True, brake_state=BrakeState.BRAKING), self.cs,
        bytes(2)+(1637).to_bytes(2, 'big')+bytes(4))
    for kph in (20.119, 20.222, 20.158, 20.30, 19.96):
      self.out.vEgo = self.out.vEgoRaw = kph / 3.6
      cmd = self.tick(-.8)
      self.assertEqual(cmd.brake_state, BrakeState.BRAKING)
      current = round(cmd.speed * 3.6, 2)
      self.assertLessEqual(current - previous, .350001)
      self.assertFalse(cmd.is_accel)
      previous = current

  def test_torque_and_brake_veto_remain(self):
    self.plan.accels = [-.6]*17
    self.tick(-.6)
    self.cs.hybrid_torque_request_raw_275 = 101
    self.plan.accels = [.1]*17
    for _ in range(40):
      cmd = self.tick(.15)
      # V11.0 contract: handoff-pending framing is the stock-like controlled
      # non-neutral ACCEL mode; the positive-propulsion veto lives in the
      # target bound (<= vEgo), not in the 0x273 mode bits.
      if cmd.brake_state == BrakeState.BRAKING:
        self.assertFalse(cmd.is_accel)
      else:
        self.assertTrue(cmd.is_accel)
        self.assertLessEqual(cmd.speed, self.out.vEgo + 1e-8)
    self.assertTrue(self.ctrl.handoff_pending)
    self.cs.hybrid_torque_request_raw_275 = 0
    self.cs.hybrid_friction_raw_08c = 1
    for _ in range(4):
      cmd = self.tick(.15)
      if cmd.brake_state == BrakeState.BRAKING:
        self.assertFalse(cmd.is_accel)
      else:
        self.assertTrue(cmd.is_accel)
        self.assertLessEqual(cmd.speed, self.out.vEgo + 1e-8)
    self.cs.hybrid_friction_raw_08c = 0
    for _ in range(5):
      cmd = self.tick(.15)
    self.assertFalse(self.ctrl.handoff_pending)
    self.assertTrue(cmd.is_accel)

  def test_actual_carcontroller_returns_live_candidates(self):
    class A(NS):
      def copy(self):
        return A(**vars(self))
    self.out.leftBlinker = self.out.rightBlinker = self.out.steeringPressed = False
    self.out.steeringTorqueEps = 0
    self.cs.lkas_latch = True
    for k in ('stock_fcw','stock_aeb','stock_adas_frontDepartureHUD','stock_lkc_off','stock_fcw_off'):
      setattr(self.cs, k, False)
    cc = object.__new__(CarController)
    cc.longitudinal = self.ctrl
    cc.last_steer, cc.packer = 0, None
    cc.params = NS(STEER_BP=[0.,35.], STEER_LIM_TORQ=[255,255], STEER_DELTA_UP=22, STEER_DELTA_DOWN=35)
    cc.stock_ldw = cc.v62_log_error_reported = False
    cc.v62_last_log_signature = None
    self.plan.accels = [-.65]*17
    def inert(*args):
      return (0, 0, bytes(8), 0)
    with patch.multiple(adapter, create_can_steer_command=inert, dnga_create_brake_command=inert,
                        dnga_create_accel_command=inert, dnga_create_hud=inert):
      for frame, active in ((10, True), (15, False)):
        feedback, tx = cc.update(True, active, self.cs, frame, A(accel=-.2, steer=.2),
                                 False, False, False, False, True, False, False, None, motion=self.resolve())
        expected = 4 if active else 3
        self.assertEqual(len(tx), expected)
        self.assertEqual(tuple(tx), cc.last_candidate)
        if active:
          self.assertAlmostEqual(feedback.accel, -.2)
          self.assertGreater(feedback.steer, 0.)
        else:
          self.assertEqual(feedback.accel, 0.)
          self.assertEqual(feedback.steer, 0.)
        self.assertEqual(len(cc.last_candidate), expected)

  def test_controller_neutral_fallback_policy(self):
    self.out.vEgo = 12.
    self.out.cruiseState.enabled = True
    self.out.canValid = True
    self.out.brakePressed = False
    self.out.gasPressed = False

    cmd = CarController._neutral_longitudinal_fallback(True, True, self.cs, False)
    self.assertTrue(cmd.enabled)
    self.assertEqual(cmd.brake_state, BrakeState.READY)
    self.assertEqual(cmd.speed, 12.)
    self.assertFalse(cmd.lead)
    self.assertFalse(cmd.is_accel)
    self.assertFalse(cmd.is_decel)

    self.out.gasPressed = True
    cmd = CarController._neutral_longitudinal_fallback(True, False, self.cs, False)
    self.assertTrue(cmd.enabled)
    self.assertFalse(cmd.is_accel)
    self.assertFalse(cmd.is_decel)
    self.out.gasPressed = False

    for name in ('cancel', 'brake', 'invalid', 'inactive', 'disabled'):
      self.out.brakePressed = name == 'brake'
      self.out.canValid = name != 'invalid'
      cmd = CarController._neutral_longitudinal_fallback(
        name != 'disabled', name != 'inactive', self.cs, name == 'cancel',
      )
      self.assertFalse(cmd.enabled, name)
      self.assertEqual(cmd.brake_state, BrakeState.DISABLED, name)
      self.assertFalse(cmd.is_accel, name)
      self.assertFalse(cmd.is_decel, name)

    self.out.brakePressed = False
    self.out.canValid = True

  def interface(self):
    class Base:
      @staticmethod
      def get_std_params(candidate, fingerprint):
        return NS(lateralTuning=NS(init=lambda _: None, pid=NS()), lateralParams=NS(), longitudinalTuning=NS())
    params = NS(SafetyModel=NS(noOutput=19, toyota=1), TransmissionType=NS(automatic=1), SteerControlType=NS(torque=1))
    car = dict(STD_CARGO_KG=136, scale_rot_inertia=lambda *a: 1,
               scale_tire_stiffness=lambda *a, **kw: (1, 1), gen_empty_fingerprint=dict,
               get_safety_config=lambda model: NS(safetyModel=model))
    with patch.dict(sys.modules, {'selfdrive.car.interfaces': NS(CarInterfaceBase=Base)}), \
         patch.multiple(sys.modules['selfdrive.car'], create=True, **car), \
         patch.multiple(sys.modules['cereal'], create=True, car=NS(CarParams=params),
                        log=NS(Event=NS(from_bytes=lambda x: x))):
      env = runpy.run_path(str(DIR.parent / 'interface.py'))
    return env['CarInterface'](), env['CAR'].YARISCROSSHEV

  def test_interface_forwards_output(self):
    ci, candidate = self.interface()
    params = ci.get_params(candidate)
    self.assertFalse(params.dashcamOnly)
    self.assertEqual([conf.safetyModel for conf in params.safetyConfigs], [1])
    ci.frame, ci.CS, ci.dragonconf = 1, self.cs, None
    ci.CC = NS(update=lambda *a, **kw: (0, ['unexpected']))
    hud = NS(visualAlert=0, leftLaneVisible=False, rightLaneVisible=False, leadVisible=True,
             leftLaneDepart=False, rightLaneDepart=False)
    c = NS(enabled=True, active=True, actuators=NS(), cruiseControl=NS(cancel=False), hudControl=hud)
    self.assertEqual(ci.apply(c, self.resolve()), (0, ['unexpected']))

  def test_raw_speed_brake_and_gas_expire_and_reject_damage(self):
    ci, _ = self.interface()
    ci.frame, ci.CC = 0, None
    ci.CS = NS(update=lambda cp: self.out, lkas_rdy=False)
    ci.cp = NS(update_strings=lambda data: None, can_valid=True)
    ci.create_common_events = lambda ret: NS(to_msg=lambda: [])
    self.out.as_reader = lambda: self.out
    def read(bad=None, empty=False):
      messages = []
      for src, addr in ((0, 0x1a0), (0, 0x0a1), (1, 0x277)):
        check = ((addr & 255) + (addr >> 8) + 8) & 255
        data = bytes(7) + bytes([check ^ int(addr == bad)])
        messages.append(NS(src=src, address=addr, dat=data))
      events = [] if empty else [NS(which=lambda: 'can', can=messages)]
      return ci.update(None, events, None).canValid
    self.assertFalse(read(empty=True))
    for address in (0x1a0, 0x0a1, 0x277):
      self.assertTrue(read())
      self.assertFalse(read(address))
    self.assertTrue(read())
    self.assertEqual(ci.frame, ci.CS.speed_rx_frame)
    for _ in range(10):
      self.assertTrue(read(empty=True))
    self.assertFalse(read(empty=True))

  def falling_trajectory(self):
    self.plan.speeds = [12.15 - .125 * 10 * (k/32.)**2 for k in range(17)]
    self.plan.accels = [-.125] * 17
    self.first.dRel, self.first.vRel = 25., -.5

  def test_speed_error_cannot_hide_sustained_closing_plan(self):
    self.falling_trajectory()
    self.assertEqual(self.tick(.23).brake_state, BrakeState.READY)
    self.assertEqual(self.tick(.23, fresh=False).brake_state, BrakeState.READY)
    cmd = self.tick(.23)
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)
    self.assertFalse(cmd.is_accel)
    self.assertEqual(self.ctrl.motion.reason, 'closing_plan')
    self.assertEqual(self.ctrl.motion.urgent, 'none')
    self.assertAlmostEqual(self.ctrl.apply_brake, .08)

  def test_closing_plan_rejects_one_dip_opening_and_no_lead(self):
    self.falling_trajectory()
    self.plan.speeds[7] = 12.5
    for _ in range(4):
      self.assertEqual(self.tick(.23).brake_state, BrakeState.READY)
    self.falling_trajectory()
    self.first.vRel = .1
    for _ in range(4):
      self.assertEqual(self.tick(.23).brake_state, BrakeState.READY)
    self.first.status = False
    for _ in range(4):
      self.assertEqual(self.tick(.23).brake_state, BrakeState.READY)

  def test_lead_selection_change_needs_new_confirmation(self):
    self.falling_trajectory()
    self.tick(.15)
    self.plan.longitudinalPlanSource = 'lead1'
    self.second.status, self.second.dRel, self.second.vRel = True, 28., -1.
    self.assertEqual(self.tick(.15).brake_state, BrakeState.READY)
    self.assertEqual(self.tick(.15).brake_state, BrakeState.BRAKING)

  def test_closing_plan_cannot_set_urgent_or_bypass_new_emergency(self):
    self.falling_trajectory()
    self.tick(.23)
    self.first.vRel, self.first.dRel = -6., 8.
    self.plan.accels = [-1.2] * 17
    self.assertEqual(self.tick(.2).brake_state, BrakeState.BRAKING)
    self.assertEqual(self.ctrl.motion.urgent, 'emergency')

  def prepare_restart(self):
    self.plan.accels = [-.65] * 17
    self.tick(-.65)
    self.cs.hybrid_torque_request_raw_275 = 120
    self.cs.hybrid_torque_actual_raw_2c9 = 120
    self.cs.hybrid_torque_raw_12a = self.cs.hybrid_torque_raw_125 = 10
    self.first.vRel = .5
    self.plan.accels = [.12] * 17
    self.plan.speeds = [12. + .12 * 10 * (k/32.)**2 for k in range(17)]
    for _ in range(55):
      cmd = self.tick(.2)
      # V11.0 contract: genuine hydraulic BRAKING keeps DECEL framing; once
      # 0x271 releases into the handoff/recovery phase the framing becomes the
      # stock-like controlled non-neutral ACCEL mode with a target <= vEgo.
      # The positive-propulsion veto lives in speed_offset=0 / the target bound,
      # not in the 0x273 mode bits.
      if cmd.brake_state == BrakeState.BRAKING:
        self.assertFalse(cmd.is_accel)
      else:
        self.assertTrue(cmd.is_accel)
        self.assertLessEqual(cmd.speed, self.out.vEgo + 1e-8)
      if self.ctrl.restart_count == 1:
        break
    self.assertEqual(self.ctrl.restart_state, 'limited')
    self.assertEqual(self.ctrl.restart_count, 1)

  def test_restricted_restart_needs_independent_evidence_and_caps_offset(self):
    self.prepare_restart()
    # V11.0 contract: handoff-pending framing is the stock-like controlled
    # non-neutral ACCEL mode; the positive-propulsion veto lives in the target
    # bound (<= vEgo), not in the 0x273 mode bits.
    cmd = self.tick(.2, fresh=False)
    if cmd.brake_state == BrakeState.BRAKING:
      self.assertFalse(cmd.is_accel)
    else:
      self.assertTrue(cmd.is_accel)
      self.assertLessEqual(cmd.speed, self.out.vEgo + 1e-8)
    self.assertEqual(self.ctrl.restart_count, 1)
    for _ in range(5):
      cmd = self.tick(.2)
      if cmd.brake_state == BrakeState.BRAKING:
        self.assertFalse(cmd.is_accel)
      else:
        self.assertTrue(cmd.is_accel)
        self.assertLessEqual(cmd.speed, self.out.vEgo + 1e-8)
    for i in range(40):
      cmd = self.tick(.2)
      self.assertTrue(cmd.is_accel)
      self.assertFalse(cmd.is_decel)
      self.assertEqual(cmd.brake_state, BrakeState.READY)
      self.assertEqual(self.ctrl.v62_phase, 'LIMITED_RESTART')
      self.assertGreater(cmd.speed, self.out.vEgo)
      self.assertLessEqual(cmd.speed, self.out.vEgo + min(.08, .004*(i+1)) + 1e-8)

  def test_held_plan_does_not_advance_a_limited_ramp(self):
    self.prepare_restart()
    for _ in range(8):
      previous = self.tick(.2)
    self.assertTrue(previous.is_accel)
    same = self.tick(.2, fresh=False)
    self.assertTrue(same.is_accel)
    self.assertAlmostEqual(previous.speed, same.speed)
    # V11.0 contract: the held-plan tick keeps the stock-like controlled
    # non-neutral ACCEL framing; the positive-propulsion veto lives in the
    # target bound (<= vEgo), not in the 0x273 mode bits.
    cmd = self.tick(.2, fresh=False)
    if cmd.brake_state == BrakeState.BRAKING:
      self.assertFalse(cmd.is_accel)
    else:
      self.assertTrue(cmd.is_accel)
      self.assertLessEqual(cmd.speed, self.out.vEgo + 1e-8)

  def test_restricted_restart_aborts_and_never_pulses_on_a_retry(self):
    self.prepare_restart()
    for _ in range(8):
      self.tick(.2)
    self.assertTrue(self.ctrl.restart_limited)
    self.out.aEgo = .3
    cmd = self.tick(.2)
    if cmd.brake_state == BrakeState.BRAKING:
      self.assertFalse(cmd.is_accel)
    else:
      self.assertTrue(cmd.is_accel)
      self.assertLessEqual(cmd.speed, self.out.vEgo + 1e-8)
    self.out.aEgo = 0.
    for _ in range(30):
      cmd = self.tick(.2)
      if cmd.brake_state == BrakeState.BRAKING:
        self.assertFalse(cmd.is_accel)
      else:
        self.assertTrue(cmd.is_accel)
        self.assertLessEqual(cmd.speed, self.out.vEgo + 1e-8)
    self.assertTrue(self.ctrl.handoff_pending)
    self.cs.hybrid_torque_request_raw_275 = self.cs.hybrid_torque_actual_raw_2c9 = 0
    self.cs.hybrid_torque_raw_12a = self.cs.hybrid_torque_raw_125 = 0
    for _ in range(5):
      cmd = self.tick(.2)
    self.assertTrue(cmd.is_accel)
    self.assertFalse(self.ctrl.restart_limited)

  def test_restricted_restart_revoked_on_adverse_input(self):
    for cause in ('brake', 'friction', 'stale', 'rise', 'closing', 'set', 'negative_plan', 'override', 'sng'):
      with self.subTest(cause=cause):
        self.setUp()
        self.prepare_restart()
        for _ in range(8):
          self.tick(.2)
        self.assertTrue(self.ctrl.restart_limited)
        if cause == 'brake':
          self.cs.hybrid_brake_request_raw_275 = -300
        if cause == 'friction':
          self.cs.hybrid_friction_raw_08c = 1
        if cause == 'rise':
          self.cs.hybrid_torque_request_raw_275 = 175
        if cause == 'closing':
          self.first.vRel = -.4
        if cause == 'set':
          self.out.cruiseState.speed = self.out.vEgo
        if cause == 'negative_plan':
          self.plan.accels[10] = -.3
        if cause == 'override':
          self.out.gasPressed = True
        if cause == 'sng':
          self.out.vEgo = self.out.vEgoRaw = 5.
        cmd = self.tick(.2, stale='125' if cause == 'stale' else None)
        self.assertFalse(self.ctrl.restart_limited)
        # V11.0 contract: the positive-propulsion veto lives in the target bound
        # (<= vEgo), not in the 0x273 mode bits. Genuine hydraulic BRAKING keeps
        # DECEL framing; the handoff/recovery phase is the stock-like controlled
        # non-neutral ACCEL mode.
        if cmd is not None:
          if cmd.brake_state == BrakeState.BRAKING:
            self.assertFalse(cmd.is_accel)
          else:
            self.assertTrue(cmd.is_accel)
            self.assertLessEqual(cmd.speed, self.out.vEgo + 1e-8)

  def test_new_braking_interrupts_restricted_restart(self):
    self.prepare_restart()
    for _ in range(10):
      self.tick(.2)
    self.assertTrue(self.ctrl.restart_limited)
    self.first.dRel, self.first.vRel = 6., -6.
    self.plan.accels = [-1.]*17
    cmd = self.tick(.2)
    self.assertFalse(cmd.is_accel)
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)

  def test_corrupt_feedback_revokes_freshness_immediately(self):
    from selfdrive.car.dnga.dnga_hybrid_feedback import apply_hybrid_feedback_frame, hybrid_feedback_snapshot
    self.tick()
    self.assertTrue(hybrid_feedback_snapshot(self.cs, self.frame)['fresh'])
    self.assertFalse(apply_hybrid_feedback_frame(self.cs, self.frame, 0x275, bytes(8)))
    self.assertFalse(hybrid_feedback_snapshot(self.cs, self.frame)['fresh'])

  def test_eco_lookup_lengths_and_high_speed(self):
    tree = ast.parse((ROOT / 'selfdrive/controls/lib/longitudinal_planner.py').read_text())
    d = {n.targets[0].id:ast.literal_eval(n.value) for n in tree.body
         if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
         and n.targets[0].id in ('_DP_CRUISE_MIN_BP','_DP_CRUISE_MIN_V_ECO')}
    self.assertEqual(len(d['_DP_CRUISE_MIN_BP']), len(d['_DP_CRUISE_MIN_V_ECO']))
    self.assertAlmostEqual(d['_DP_CRUISE_MIN_V_ECO'][3], -.3)


if __name__ == '__main__':
  unittest.main()
