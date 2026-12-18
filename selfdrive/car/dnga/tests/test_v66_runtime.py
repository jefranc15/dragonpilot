"""Exercise the actual inherited controller and final 0x273 reference state.

Offline tests only. CAN transport, ECU behavior and vehicle response are not
simulated here.
"""
from copy import deepcopy
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS
import sys
import unittest

ROOT = Path(__file__).resolve().parents[4]
if str(ROOT) not in sys.path:
  sys.path.insert(0, str(ROOT))
try:
  from opendbc.can.packer import CANPacker as NativeCANPacker
except (ImportError, OSError):
  NativeCANPacker = None


def package(name, path):
  module = ModuleType(name)
  module.__path__ = [str(path)]
  sys.modules[name] = module
  return module


def interp(x, xp, fp):
  if x <= xp[0]:
    return fp[0]
  for i in range(1, len(xp)):
    if x <= xp[i]:
      return fp[i - 1] + (fp[i] - fp[i - 1]) * (x - xp[i - 1]) / (xp[i] - xp[i - 1])
  return fp[-1]


package('selfdrive', ROOT / 'selfdrive')
car_package = package('selfdrive.car', ROOT / 'selfdrive/car')
car_package.dbc_dict = lambda *args: {}
car_package.make_can_msg = lambda *args: None
package('selfdrive.car.dnga', ROOT / 'selfdrive/car/dnga')
package('common', ROOT / 'common')
fast = ModuleType('common.numpy_fast')
fast.clip = lambda value, low, high: max(low, min(high, value))
fast.interp = interp
sys.modules[fast.__name__] = fast
config = ModuleType('selfdrive.config')
config.Conversions = NS(KPH_TO_MS=1.0 / 3.6, MS_TO_KPH=3.6)
sys.modules[config.__name__] = config
cereal = ModuleType('cereal')
cereal.car = NS(CarParams=NS(Ecu=NS(fwdCamera=1)))
cereal.messaging = NS()
sys.modules[cereal.__name__] = cereal
package('opendbc', ROOT / 'opendbc')
package('opendbc.can', ROOT / 'opendbc/can')
packer = ModuleType('opendbc.can.packer')
packer.CANPacker = None
sys.modules[packer.__name__] = packer
swaglog = ModuleType('selfdrive.swaglog')
swaglog.cloudlog = None
sys.modules[swaglog.__name__] = swaglog

from selfdrive.car.dnga.carcontroller import CarController
from selfdrive.car.dnga.dngacan import dnga_create_accel_command
from selfdrive.car.dnga.longitudinal import LongitudinalController, R2_TARGET_GAP_MAX_KPH
from selfdrive.car.dnga.longitudinal_v50_legacy import BrakeRequest, PropulsionState
from selfdrive.car.dnga.values import BrakeState, LongitudinalParams as P


import runpy
fixture = runpy.run_path(str(Path(__file__).with_name('v66_policy.py')))
Reference = fixture['historical'](LongitudinalController, sys.modules[LongitudinalController.__module__])


class RuntimeController(Reference):
  """Feed signals while retaining the actual lead and inherited brake logic."""
  def __init__(self):
    super().__init__()
    self.inputs = NS(source='lead0', has_lead=True, status=True, distance=40.0,
                     relative_speed=-0.1, accel=-0.1, future=-0.1,
                     second_status=False, second_distance=0.0, second_relative_speed=0.0,
                     fresh_plan=True, fresh_radar=True)

  def _update_messages(self, frame):
    z = self.inputs
    self.plan_frame = frame if z.fresh_plan else frame - 200
    self.plan_source = z.source
    self.plan_has_lead = z.has_lead
    self.plan_turn_speed = 0.0
    self.plan_speeds = (12.0,) * 17
    self.plan_accel = z.accel
    self.plan_accel_next = z.accel
    self.plan_lead_accel = z.future
    self.plan_curve_accel = z.accel
    self.lead0_status = z.status
    self.lead0_drel = z.distance
    self.lead0_vrel = z.relative_speed
    self.lead1_status = z.second_status
    self.lead1_drel = z.second_distance
    self.lead1_vrel = z.second_relative_speed
    self.radar_frame = frame if z.fresh_radar else frame - 200


class V66RuntimeTests(unittest.TestCase):
  def setUp(self):
    self.ctrl = RuntimeController()
    self.out = NS(vEgo=12.5, vEgoRaw=12.5, aEgo=0.0, canValid=True,
                  standstill=False, brakePressed=False, gasPressed=False,
                  cruiseState=NS(speed=13.0, enabled=True))
    self.cs = NS(out=self.out, op_distance_val=1,
                 hybrid_brake_request_raw_275=0, hybrid_torque_request_raw_275=0,
                 hybrid_torque_actual_raw_2c9=0, hybrid_torque_raw_12a=0,
                 hybrid_torque_raw_125=0, hybrid_friction_raw_08c=0)
    self.car = NS(longitudinal=self.ctrl)
    self.frame = 0

  def tick(self, pid=-0.1, visible=True, cancel=False, enabled=True):
    self.frame += 5
    for suffix in ('275', '2c9', '12a', '125', '08c'):
      setattr(self.cs, 'hybrid_feedback_rx_frame_' + suffix, self.frame)
    cmd = self.ctrl.update(enabled, self.cs, self.frame, pid, cancel, visible)
    self.assertIsNotNone(cmd)
    cmd = CarController._apply_brake_propulsion_interlock(self.car, cmd, self.cs, self.frame)
    value = int(round(max(0.0, cmd.speed) * 360.0)) if cmd.enabled else 0
    payload = b'\x00\x00' + value.to_bytes(2, 'big') + b'\x00' * 4
    CarController._remember_sent_reference(self.car, cmd, self.cs, payload)
    return cmd

  def test_stable_trusted_lead_does_not_become_moving_urgency(self):
    for _ in range(15):
      cmd = self.tick()
    self.assertEqual(self.ctrl.lead_counter, P.LEAD_TRUST_COUNT)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'none')
    self.assertFalse(self.ctrl.urgent_brake)
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)

  def test_single_preview_spike_is_filtered_but_sustained_preview_brakes(self):
    z = self.ctrl.inputs
    z.accel, z.future, z.relative_speed, z.distance = .1, .1, -1.0, 15.0
    for _ in range(12):
      self.tick(pid=.1)
    z.future = -.1
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.READY)
    z.future = .1
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.READY)
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.READY)
    z.future = -.1
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.READY)
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.BRAKING)

  def test_preview_confirmation_tolerates_one_missing_sample(self):
    z = self.ctrl.inputs
    z.accel, z.future, z.relative_speed, z.distance = .1, .1, -1.0, 15.0
    for _ in range(12):
      self.tick(pid=.1)
    z.future = -.1
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.READY)
    z.future = .1
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.READY)
    z.future = -.1
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.BRAKING)

  def test_stop_guard_interrupts_release_without_preview_confirmation(self):
    self.ctrl.prev_enabled = True
    self.ctrl.lead_counter = P.LEAD_TRUST_COUNT
    self.ctrl.r2_release_until_frame = 80
    self.ctrl.r2_normal_reentry_until_frame = 20
    self.ctrl._update_stop_guard = lambda *args: NS(
      active=True, stock_active=False, request=.1)
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = .1, -.15, 15.0, -1.0
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.BRAKING)

  def test_fast_closing_preview_interrupts_release_without_mild_filter(self):
    self.ctrl.prev_enabled = True
    self.ctrl.lead_counter = P.LEAD_TRUST_COUNT
    self.ctrl.r2_release_until_frame = 80
    self.ctrl.r2_normal_reentry_until_frame = 20
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = .1, -.1, 40.0, -3.5
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.BRAKING)
    self.assertTrue(self.ctrl.v66_fast_preview)

  def test_new_emergency_lead_interrupts_release_without_trust_delay(self):
    self.ctrl.prev_enabled = True
    self.ctrl.r2_release_until_frame = 80
    self.ctrl.r2_normal_reentry_until_frame = 20
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = -.3, -.3, 10.0, -3.0
    cmd = self.tick(pid=-.4)
    self.assertEqual(self.ctrl.lead_counter, 1)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'emergency')
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)
    self.assertGreaterEqual(self.ctrl.apply_brake, .08)

  def test_new_critical_lead_with_preview_can_brake_immediately(self):
    self.ctrl.prev_enabled = True
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = .1, -.3, 8.0, -4.0
    cmd = self.tick(pid=-.1)
    self.assertEqual(self.ctrl.lead_counter, 1)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'critical')
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)

  def test_new_lead_with_strong_planned_braking_is_not_delayed(self):
    self.ctrl.prev_enabled = True
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = -.5, -.5, 25.0, -.1
    cmd = self.tick(pid=.2)
    self.assertEqual(self.ctrl.lead_counter, 1)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'strong_plan')
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)

  def test_new_selected_second_lead_can_trigger_emergency(self):
    self.ctrl.prev_enabled = True
    z = self.ctrl.inputs
    z.source, z.status, z.has_lead = 'lead1', False, False
    z.second_status, z.second_distance, z.second_relative_speed = True, 10.0, -3.0
    z.accel, z.future = -.3, -.3
    cmd = self.tick(pid=-.4, visible=False)
    self.assertEqual(self.ctrl.lead_counter, 0)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'emergency')
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)

  def test_stopped_new_lead_with_fresh_geometry_responds_immediately(self):
    self.ctrl.prev_enabled = True
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = -.3, -.3, 25.0, -12.5
    cmd = self.tick(pid=-.4)
    self.assertEqual(self.ctrl.lead_counter, 1)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'emergency')
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)

  def test_stale_radar_cannot_invent_a_new_emergency_lead(self):
    self.ctrl.prev_enabled = True
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = -.3, -.3, 10.0, -3.0
    z.fresh_radar = False
    cmd = self.tick(pid=-.4)
    self.assertEqual(self.ctrl.lead_counter, 1)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'none')
    self.assertEqual(cmd.brake_state, BrakeState.READY)

  def test_invalid_can_cannot_invent_a_new_emergency_lead(self):
    self.ctrl.prev_enabled = True
    self.out.canValid = False
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = -.3, -.3, 10.0, -3.0
    cmd = self.tick(pid=-.4)
    self.assertEqual(self.ctrl.lead_counter, 1)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'none')
    self.assertEqual(cmd.brake_state, BrakeState.READY)

  def test_strong_cruise_deceleration_can_interrupt_release(self):
    self.ctrl.prev_enabled = True
    self.ctrl.r2_release_until_frame = 80
    self.ctrl.r2_normal_reentry_until_frame = 20
    self.out.vEgo = self.out.vEgoRaw = 14.0
    self.out.cruiseState.speed = 12.0
    z = self.ctrl.inputs
    z.source, z.has_lead, z.status = 'cruise', False, False
    z.accel, z.future = -.8, -.8
    cmd = self.tick(pid=-.8, visible=False)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'strong_plan')
    self.assertEqual(cmd.brake_state, BrakeState.BRAKING)

  def test_sustained_urgent_braking_reaches_retained_ceiling(self):
    self.ctrl.prev_enabled = True
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = -1.0, -1.0, 35.0, -.1
    for _ in range(120):
      self.tick(pid=-1.0)
    self.assertGreaterEqual(self.ctrl.apply_brake, .599)
    self.assertLessEqual(self.ctrl.apply_brake, .60)

  def test_urgency_clear_does_not_clip_established_braking(self):
    self.ctrl.prev_enabled = True
    self.ctrl.lead_counter = P.LEAD_TRUST_COUNT
    self.ctrl.brake_active = True
    self.ctrl.r2_moving = True
    self.ctrl.apply_brake = self.ctrl.brake_target = .45
    z = self.ctrl.inputs
    z.accel, z.future, z.distance, z.relative_speed = -.3, -.3, 10.0, -3.0
    self.tick(pid=-.3)
    before = self.ctrl.apply_brake
    self.assertEqual(self.ctrl.v66_urgent_reason, 'emergency')
    z.distance, z.relative_speed = 40.0, -.1
    self.tick(pid=-.3)
    self.assertEqual(self.ctrl.v66_urgent_reason, 'none')
    self.assertLessEqual(before - self.ctrl.apply_brake, P.BRAKE_STEP_DOWN + 1e-8)
    self.assertGreater(self.ctrl.apply_brake, .3)

  def test_weak_return_pauses_release_and_persistent_return_resets_it(self):
    self.ctrl.prev_enabled = True
    self.ctrl.lead_counter = P.LEAD_TRUST_COUNT
    self.ctrl.brake_active = True
    self.ctrl.r2_moving = True
    self.ctrl.apply_brake = self.ctrl.brake_target = .08
    self.ctrl.release_counter = 9
    z = self.ctrl.inputs
    z.accel, z.future, z.relative_speed = -.03, -.03, 0.0
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.BRAKING)
    self.assertEqual(self.ctrl.release_counter, 9)
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.BRAKING)
    self.assertEqual(self.ctrl.release_counter, 0)

  def test_single_weak_return_does_not_restart_release_count(self):
    self.ctrl.prev_enabled = True
    self.ctrl.lead_counter = P.LEAD_TRUST_COUNT
    self.ctrl.brake_active = True
    self.ctrl.r2_moving = True
    self.ctrl.apply_brake = self.ctrl.brake_target = .08
    self.ctrl.release_counter = 9
    z = self.ctrl.inputs
    z.accel, z.future, z.relative_speed = -.03, -.03, 0.0
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.BRAKING)
    z.accel, z.future = 0.0, 0.0
    self.assertEqual(self.tick(pid=.1).brake_state, BrakeState.READY)

  def test_overspeed_correction_persists_until_speed_returns_to_set(self):
    self.ctrl.prev_enabled = True
    self.ctrl.v63_recovery_active = True
    self.ctrl.handoff_pending = True
    self.out.cruiseState.speed = 12.5
    self.out.vEgo = self.out.vEgoRaw = 13.0
    self.out.aEgo = .5
    z = self.ctrl.inputs
    z.source, z.has_lead, z.status, z.accel, z.future = 'cruise', False, False, .05, .05
    self.assertEqual(self.tick(pid=-.8, visible=False).brake_state, BrakeState.READY)
    self.assertEqual(self.tick(pid=-.8, visible=False).brake_state, BrakeState.READY)
    self.assertEqual(self.tick(pid=-.8, visible=False).brake_state, BrakeState.BRAKING)
    self.out.aEgo = -.4
    self.out.vEgo = self.out.vEgoRaw = 12.7
    self.assertEqual(self.tick(pid=.1, visible=False).brake_state, BrakeState.BRAKING)
    self.assertTrue(self.ctrl.r2_overspeed_brake_active)
    self.out.vEgo = self.out.vEgoRaw = 12.5
    self.tick(pid=.1, visible=False)
    self.assertFalse(self.ctrl.r2_overspeed_brake_active)

  def test_acc_target_tracks_encoded_output_and_does_not_jump_on_reentry(self):
    self.ctrl.prev_enabled = True
    self.ctrl.v63_recovery_active = True
    self.ctrl.handoff_pending = True
    self.out.vEgo = self.out.vEgoRaw = 45.16 / 3.6
    self.out.cruiseState.speed = 43.33 / 3.6
    release = NS(enabled=True, brake_state=BrakeState.READY, pump=-.4,
                 speed=44.86 / 3.6, is_accel=False, is_decel=False)
    release = CarController._apply_brake_propulsion_interlock(self.car, release, self.cs, 5)
    self.assertAlmostEqual(release.speed * 3.6, 43.33)
    encoded = b'\x00\x00' + (4333).to_bytes(2, 'big') + b'\x00' * 4
    CarController._remember_sent_reference(self.car, release, self.cs, encoded)
    self.assertAlmostEqual(self.ctrl.v63_recovery_reference_mps * 3.6, 43.33)
    self.ctrl.v63_recovery_active = False
    self.ctrl.r2_moving = True
    self.ctrl.brake_active = True
    self.ctrl.apply_brake = self.ctrl.brake_target = .08
    plan = self.ctrl._get_plan(5, -.7)
    lead = self.ctrl._update_lead(self.cs, 5, True, plan)
    session = self.ctrl._update_session(True, self.cs, 5, False)
    brake = BrakeRequest(True, False, False, state=BrakeState.BRAKING)
    cmd = self.ctrl._build_command(self.cs, 5, session, plan, lead, brake, PropulsionState())
    cmd = CarController._apply_brake_propulsion_interlock(self.car, cmd, self.cs, 5)
    self.assertLessEqual(cmd.speed * 3.6, 43.33 + 1e-8)
    self.assertLessEqual((self.out.vEgo - cmd.speed) * 3.6, R2_TARGET_GAP_MAX_KPH + 1e-8)

  def test_reference_memory_uses_encoded_value_not_unrounded_command(self):
    self.ctrl.v63_recovery_active = True
    self.out.vEgo = self.out.vEgoRaw = 45.0 / 3.6
    command = NS(enabled=True, brake_state=BrakeState.READY, speed=43.337 / 3.6)
    payload = b'\x00\x00' + (4334).to_bytes(2, 'big') + b'\x00' * 4
    CarController._remember_sent_reference(self.car, command, self.cs, payload)
    self.assertAlmostEqual(self.ctrl.v66_last_sent_reference_mps * 3.6, 43.34)
    self.assertAlmostEqual(self.ctrl.v63_recovery_reference_mps * 3.6, 43.34)

  @unittest.skipIf(NativeCANPacker is None, 'native opendbc packer is unavailable')
  def test_reference_memory_decodes_real_dnga_acc_packet(self):
    self.ctrl.v63_recovery_active = True
    self.out.vEgo = self.out.vEgoRaw = 45.0 / 3.6
    speed = 43.337 / 3.6
    command = NS(enabled=True, brake_state=BrakeState.READY, speed=speed)
    native = NativeCANPacker('dnga_hev')
    packet = dnga_create_accel_command(native, 13.0, True, True, True,
                                       speed, False, False, 1)
    self.assertEqual(packet[0], 0x273)
    self.assertEqual(int.from_bytes(packet[2][2:4], 'big'), 4334)
    CarController._remember_sent_reference(self.car, command, self.cs, packet[2])
    self.assertAlmostEqual(self.ctrl.v66_last_sent_reference_mps * 3.6, 43.34)

  def test_normal_and_urgent_use_same_target_for_the_same_brake_state(self):
    self.ctrl.prev_enabled = True
    self.ctrl.r2_moving = self.ctrl.brake_active = True
    self.ctrl.apply_brake = self.ctrl.brake_target = .30
    self.ctrl.v66_last_sent_reference_mps = 12.4
    self.ctrl.v66_last_sent_was_braking = True
    self.ctrl._update_messages(5)
    session = self.ctrl._update_session(True, self.cs, 5, False)
    plan = self.ctrl._get_plan(5, -.2)
    lead = self.ctrl._update_lead(self.cs, 5, True, plan)
    brake = BrakeRequest(True, False, False, state=BrakeState.BRAKING)
    normal, urgent = deepcopy(self.ctrl), deepcopy(self.ctrl)
    normal.urgent_brake, urgent.urgent_brake = False, True
    a = normal._build_command(self.cs, 5, session, plan, lead, brake, PropulsionState())
    b = urgent._build_command(self.cs, 5, session, plan, lead, brake, PropulsionState())
    self.assertAlmostEqual(a.speed, b.speed)
    self.assertAlmostEqual(normal.r2_gap_kph, urgent.r2_gap_kph)

  def test_gap_limit_overrides_reentry_continuity_when_necessary(self):
    self.ctrl.prev_enabled = True
    self.ctrl.r2_moving = self.ctrl.brake_active = True
    self.ctrl.apply_brake = self.ctrl.brake_target = .08
    self.out.vEgo = self.out.vEgoRaw = 50.0 / 3.6
    self.ctrl.v66_last_sent_reference_mps = 25.0 / 3.6
    self.ctrl._update_messages(5)
    session = self.ctrl._update_session(True, self.cs, 5, False)
    plan = self.ctrl._get_plan(5, -.2)
    lead = self.ctrl._update_lead(self.cs, 5, True, plan)
    brake = BrakeRequest(True, False, False, state=BrakeState.BRAKING)
    cmd = self.ctrl._build_command(self.cs, 5, session, plan, lead, brake, PropulsionState())
    self.assertAlmostEqual(cmd.speed * 3.6, 50.0 - R2_TARGET_GAP_MAX_KPH)

  def test_gas_and_brake_overrides_clear_new_moving_braking(self):
    for field in ('gasPressed', 'brakePressed'):
      with self.subTest(field=field):
        self.setUp()
        self.ctrl.prev_enabled = True
        self.ctrl.inputs.accel = self.ctrl.inputs.future = -.8
        self.ctrl.inputs.distance, self.ctrl.inputs.relative_speed = 8.0, -4.0
        setattr(self.out, field, True)
        cmd = self.tick(pid=-.8)
        self.assertNotEqual(cmd.brake_state, BrakeState.BRAKING)

  def test_low_speed_delegates_to_same_inherited_controller(self):
    self.out.vEgo = self.out.vEgoRaw = 4.0
    self.ctrl.inputs.accel = self.ctrl.inputs.future = -.2
    self.ctrl._update_messages(5)
    session = self.ctrl._update_session(True, self.cs, 5, False)
    plan = self.ctrl._get_plan(5, -.2)
    lead = self.ctrl._update_lead(self.cs, 5, True, plan)
    one = deepcopy(self.ctrl)
    two = deepcopy(self.ctrl)
    actual = one._update_hydraulic(self.cs, 5, session, -.2, plan, lead)
    inherited = super(LongitudinalController, two)._update_hydraulic(self.cs, 5, session, -.2, plan, lead)
    self.assertEqual(actual, inherited)
    for field in ('brake_active', 'apply_brake', 'brake_target', 'sng_armed',
                  'stop_hold', 'sng_release_count', 'release_counter'):
      self.assertEqual(getattr(one, field), getattr(two, field), field)


if __name__ == '__main__':
  unittest.main()
