"""No-output v11 control path, without any vehicle or native CAN dependencies."""
import ast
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

  def stamp(self):
    self.sm.logMonoTime = dict.fromkeys(self.sm.valid, self.now)
    self.plan.modelMonoTime = self.radar.mdMonoTime = self.now - 10000000

  def resolve(self, pid=-.2):
    return from_controls(self.sm, self.out, pid, self.now)

  def tick(self, pid=-.2, fresh=True, active=True, enabled=True, cancel=False):
    self.frame += 5
    self.now += 50000000
    if fresh:
      self.stamp()
    for suffix in ('275', '2c9', '12a', '125', '08c'):
      setattr(self.cs, 'hybrid_feedback_rx_frame_' + suffix, self.frame)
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
      self.assertFalse(self.tick(.15).is_accel)
    self.assertTrue(self.ctrl.handoff_pending)
    self.cs.hybrid_torque_request_raw_275 = 0
    self.cs.hybrid_friction_raw_08c = 1
    for _ in range(4):
      self.assertFalse(self.tick(.15).is_accel)
    self.cs.hybrid_friction_raw_08c = 0
    for _ in range(5):
      cmd = self.tick(.15)
    self.assertFalse(self.ctrl.handoff_pending)
    self.assertTrue(cmd.is_accel)

  def test_actual_carcontroller_does_not_transmit(self):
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
        self.assertEqual(tx, [])
        self.assertEqual(feedback.accel, 0.)
        self.assertEqual(len(cc.last_candidate), 4 if active else 0)

  def interface(self):
    class Base:
      @staticmethod
      def get_std_params(candidate, fingerprint):
        return NS(lateralTuning=NS(init=lambda _: None, pid=NS()), lateralParams=NS(), longitudinalTuning=NS())
    params = NS(SafetyModel=NS(noOutput=19), TransmissionType=NS(automatic=1), SteerControlType=NS(torque=1))
    car = dict(STD_CARGO_KG=136, scale_rot_inertia=lambda *a: 1,
               scale_tire_stiffness=lambda *a, **kw: (1, 1), gen_empty_fingerprint=dict,
               get_safety_config=lambda model: NS(safetyModel=model))
    with patch.dict(sys.modules, {'selfdrive.car.interfaces': NS(CarInterfaceBase=Base)}), \
         patch.multiple(sys.modules['selfdrive.car'], create=True, **car), \
         patch.multiple(sys.modules['cereal'], create=True, car=NS(CarParams=params),
                        log=NS(Event=NS(from_bytes=lambda x: x))):
      env = runpy.run_path(str(DIR.parent / 'interface.py'))
    return env['CarInterface'](), env['CAR'].YARISCROSSHEV

  def test_interface_is_read_only_and_discards_output(self):
    ci, candidate = self.interface()
    params = ci.get_params(candidate)
    self.assertTrue(params.dashcamOnly)
    self.assertEqual([conf.safetyModel for conf in params.safetyConfigs], [19])
    ci.frame, ci.CS, ci.dragonconf = 1, self.cs, None
    ci.CC = NS(update=lambda *a, **kw: (0, ['unexpected']))
    hud = NS(visualAlert=0, leftLaneVisible=False, rightLaneVisible=False, leadVisible=True,
             leftLaneDepart=False, rightLaneDepart=False)
    c = NS(enabled=True, active=True, actuators=NS(), cruiseControl=NS(cancel=False), hudControl=hud)
    self.assertEqual(ci.apply(c, self.resolve()), (0, []))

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

  def test_eco_lookup_lengths_and_high_speed(self):
    tree = ast.parse((ROOT / 'selfdrive/controls/lib/longitudinal_planner.py').read_text())
    d = {n.targets[0].id:ast.literal_eval(n.value) for n in tree.body
         if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
         and n.targets[0].id in ('_DP_CRUISE_MIN_BP','_DP_CRUISE_MIN_V_ECO')}
    self.assertEqual(len(d['_DP_CRUISE_MIN_BP']), len(d['_DP_CRUISE_MIN_V_ECO']))
    self.assertAlmostEqual(d['_DP_CRUISE_MIN_V_ECO'][3], -.3)


if __name__ == '__main__':
  unittest.main()
