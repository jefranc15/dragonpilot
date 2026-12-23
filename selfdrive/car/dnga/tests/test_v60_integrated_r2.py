"""DNGA v6.0 R2/V5-scale regression tests with an isolated V5 facade.

These are *offline* algorithm tests, not physical ECU, Panda or CAN tests.
"""
from dataclasses import dataclass
from importlib import util
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import patch
import ast
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
CONTROLLER = ROOT / "carcontroller.py"
LONGITUDINAL = ROOT / "longitudinal.py"


def clip(x, lo, hi):
  return max(lo, min(hi, x))


def interp(x, bp, fp):
  if x <= bp[0]:
    return fp[0]
  for i in range(1, len(bp)):
    if x <= bp[i]:
      alpha = (x - bp[i - 1]) / (bp[i] - bp[i - 1])
      return fp[i - 1] + alpha * (fp[i] - fp[i - 1])
  return fp[-1]


P = SimpleNamespace(
  CURVE_HYDRAULIC_MIN_SPEED=5.6,
  CURVE_SPEED_ERROR_RELEASE=0.2,
  CURVE_SPEED_ERROR_ENTRY=0.7,
  CURVE_ENTRY_COUNT=3,
  CURVE_BRAKE_ENTRY=0.12,
  STOP_HOLD_MIN_DISTANCE=1.0,
  STOP_HOLD_MAX_DISTANCE=12.0,
  HOLD_RESUME_LEAD_SPEED=0.35,
  SNG_RELEASE_ACCEL=0.08,
  RADAR_MAX_AGE_FRAMES=50,
  HOLD_RESUME_COUNT=6,
  SNG_HOLD_BRAKE=0.05,
  SNG_RELEASE_COUNT=5,
  RELEASE_LEAD_HOLD_FRAMES=80,
  CRUISE_DECEL_MARGIN=0.3,
  LEAD_LOOKAHEAD_TARGET_CAP=0.2,
  LEAD_LOOKAHEAD_MIN_CLOSING=0.5,
  LEAD_LOOKAHEAD_MAX_TTC=20.0,
  PID_BRAKE_ALLOWANCE=0.08,
  PID_BRAKE_BLEND=0.25,
  URGENT_HARD_DECEL=0.7,
  URGENT_PLANNER_DECEL=0.45,
  URGENT_CLOSING_SPEED=2.5,
  URGENT_TTC=7.0,
  PLANNER_RELEASE=0.05,
  PREDICTIVE_INITIAL_BRAKE=0.16,
  STOCK_SMOOTH_ENTRY_MAX=0.12,
  EMERGENCY_CLOSING_SPEED=2.0,
  EMERGENCY_TTC=8.0,
  EMERGENCY_PLANNER_BRAKE=0.2,
  DECEL_GOVERNOR_CRITICAL_CLOSING=3.0,
  DECEL_GOVERNOR_CRITICAL_TTC=3.0,
  DECEL_DEADBAND=0.02,
  AEGO_FILTER_ALPHA=0.2,
  URGENT_BRAKE_MAX=0.60,
  STOP_BRAKE_MAX=0.87,
  HIGHWAY_MIN_SPEED=8.0,
  HIGHWAY_BRAKE_CAP_MIN=0.25,
  HIGHWAY_BRAKE_CAP_MAX=0.30,
  BRAKE_STEP_DOWN=0.015,
  RELEASE_CONFIRM_COUNT=10,
  BRAKE_FILTER_UP=0.08,
  BRAKE_FILTER_DOWN=0.08,
  BRAKE_STEP_UP=0.006,
  BRAKE_STEP_UP_URGENT=0.015,
  BRAKE_MIN=0.05,
  PUMP_05_THRESHOLD=0.75,
  EMERGENCY_BRAKE_FILTER_UP=0.20,
  EMERGENCY_BRAKE_STEP_UP=0.03,
  STOCK_SMOOTH_FILTER_UP=0.12,
  STOCK_SMOOTH_STEP_UP=0.012,
  STOCK_URGENT_STEP_UP=0.03,
  STOP_BRAKE_FILTER_UP=0.3,
  STOP_BRAKE_STEP_UP=0.05,
  DECEL_GOVERNOR_START=-0.9,
  DECEL_GOVERNOR_STEP_DOWN=0.015,
)


@dataclass
class BrakeRequest:
  hydraulic: bool
  release_pump: bool
  sng_release: bool
  state: int = 0x01


@dataclass
class Command:
  enabled: bool = True
  lead: bool = True
  speed: float = 20.0
  is_accel: bool = False
  is_decel: bool = True
  brake_state: int = 0x21
  pump: float = -0.4
  magnitude: int = 1216


class FakeV50Controller:
  """Fixture emulates only inherited method contracts; no extra SNG object."""
  def __init__(self):
    self.sng_calls = 0
    self._reset(0, 0.0)

  def _reset(self, frame, a_ego):
    self.brake_active = False
    self.apply_brake = 0.0
    self.brake_target = 0.0
    self.release_counter = 0
    self.curve_brake_active = False
    self.urgent_brake = False
    self.sng_armed = False
    self.stop_hold = False
    self.sng_release_count = 0
    self.filtered_aego = a_ego
    self.hold_resume_counter = 0
    self.speed_offset = 0.0
    self.release_lead_until_frame = frame
    self.plan_source = "lead0"
    self.lead1_status = False
    self.radar_frame = frame
    self.handoff_pending = False
    self.handoff_ready_counter = 0
    self.kinematic_ready_counter = 0

  def _update_hydraulic(self, CS, frame, session, apply_accel, plan, lead_state):
    self.sng_calls += 1
    # Tests confirm the original persistent instance receives state. The
    # fixture does NOT claim that V5's full low-speed brake is reproduced.
    return BrakeRequest(self.brake_active, False, False)

  def _update_stop_guard(self, CS, frame, plan_brake, moving_allowed, lead):
    return SimpleNamespace(stock_active=False, active=False, request=0.0)

  def _apply_brake_target(self, raw_target, floor, ceiling, emergency, critical, guard):
    alpha = P.BRAKE_FILTER_UP if raw_target > self.brake_target else P.BRAKE_FILTER_DOWN
    self.brake_target = clip(self.brake_target + alpha * (raw_target - self.brake_target), floor, ceiling)
    up = P.BRAKE_STEP_UP_URGENT if self.urgent_brake else P.BRAKE_STEP_UP
    if emergency:
      up = 0.03
    self.apply_brake = clip(
      min(self.brake_target, self.apply_brake + up)
      if self.brake_target > self.apply_brake else
      max(self.brake_target, self.apply_brake - P.BRAKE_STEP_DOWN),
      floor, ceiling,
    )

  def _clear_hydraulic(self, frame, reentry=True):
    self.apply_brake = 0.0
    self.brake_target = 0.0
    self.brake_active = False
    self.release_counter = 0
    self.curve_brake_active = False
    self.urgent_brake = False

  def _start_staged_release(self, frame):
    self.release_pump_until_frame = frame + 120

  def _build_command(self, CS, frame, session, plan, lead_state, brake, propulsion):
    return Command(speed=CS.out.vEgo, brake_state=brake.state)


def module_under_test():
  stubs = {}
  for name in ("common", "common.numpy_fast", "selfdrive", "selfdrive.config",
               "selfdrive.car", "selfdrive.car.dnga",
               "selfdrive.car.dnga.longitudinal_v50_legacy",
               "selfdrive.car.dnga.longitudinal_kinematic_guard",
               "selfdrive.car.dnga.values"):
    mod = ModuleType(name)
    mod.__path__ = []
    stubs[name] = mod
  stubs["common.numpy_fast"].clip = clip
  stubs["common.numpy_fast"].interp = interp
  stubs["selfdrive.config"].Conversions = SimpleNamespace(KPH_TO_MS=1.0 / 3.6, MS_TO_KPH=3.6)

  legacy = stubs["selfdrive.car.dnga.longitudinal_v50_legacy"]
  legacy.BrakeRequest = BrakeRequest
  # Load the exact helper functions and the original _apply_brake_target
  # implementation from the retained V5.0 source. Nothing is reimplemented
  # in the test fixture for demand filtering, envelope or brake encoding.
  original = ast.parse((ROOT / "longitudinal_v50_legacy.py").read_text())
  helper_names = ("distance_profile", "curve_brake_cap", "progressive_brake_cap",
                  "low_speed_brake_cap", "high_speed_brake_cap",
                  "stop_guard_brake_cap", "encode_hev_brake")
  nodes = [node for node in original.body
           if isinstance(node, ast.FunctionDef) and node.name in helper_names]
  if {node.name for node in nodes} != set(helper_names):
    raise AssertionError("V5.0 helper missing")
  namespace = {"P": P, "clip": clip, "interp": interp}
  exec(compile(ast.Module(body=nodes, type_ignores=[]), str(ROOT / "longitudinal_v50_legacy.py"), "exec"),
       namespace)
  for name in helper_names:
    setattr(legacy, name, namespace[name])

  cls = next(node for node in original.body if isinstance(node, ast.ClassDef)
             and node.name == "LongitudinalController")
  filt = next(node for node in cls.body if isinstance(node, ast.FunctionDef)
              and node.name == "_apply_brake_target")
  inherited_hold = next(node for node in cls.body if isinstance(node, ast.FunctionDef)
                        and node.name == "_update_stop_hold")
  exec(compile(ast.Module(body=[inherited_hold], type_ignores=[]),
               str(ROOT / "longitudinal_v50_legacy.py"), "exec"), namespace)
  FakeV50Controller._update_stop_hold = namespace["_update_stop_hold"]
  exec(compile(ast.Module(body=[filt], type_ignores=[]),
               str(ROOT / "longitudinal_v50_legacy.py"), "exec"), namespace)
  FakeV50Controller._apply_brake_target = namespace["_apply_brake_target"]

  stubs["selfdrive.car.dnga.longitudinal_kinematic_guard"].LongitudinalController = FakeV50Controller
  stubs["selfdrive.car.dnga.values"].BrakeState = SimpleNamespace(
    DISABLED=0, READY=1, BRAKING=0x21, CREEPING=0x31, HOLD=0x30)
  stubs["selfdrive.car.dnga.values"].LongitudinalParams = P

  with patch.dict(sys.modules, stubs):
    spec = util.spec_from_file_location("v60_r2_compatibility_fixture", LONGITUDINAL)
    mod = util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    try:
      spec.loader.exec_module(mod)
    finally:
      sys.modules.pop(spec.name, None)
  # The retired decision rules remain available only to historical tests.
  import runpy
  fixture = runpy.run_path(str(ROOT / "tests" / "v66_policy.py"))
  mod.LongitudinalController = fixture["historical"](mod.LongitudinalController, mod)
  return mod


class V60V50ScalingTests(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.module = module_under_test()

  def setUp(self):
    self.ctrl = self.module.LongitudinalController()
    self.cs = SimpleNamespace(out=SimpleNamespace(
      vEgo=20.0, vEgoRaw=20.0, canValid=True, aEgo=-0.1, standstill=False,
      cruiseState=SimpleNamespace(speed=20.0)),
      op_distance_val=1)
    self.plan = SimpleNamespace(
      fresh=True, has_lead=True, curve_active=False, turn_speed=0.0,
      source="lead0", accel=-0.30, brake=0.30,
      lead_lookahead_brake=0.1)
    self.lead = SimpleNamespace(
      relevant=True, visible=True, status=True, urgent=False, stopped=False,
      speed=5.0, distance=15.0, closing_speed=1.5, ttc=12.0)
    self.session = SimpleNamespace(allowed=True, enabled=True, gas_override=False)

  def tick(self, frame=5, pid=-.2):
    return self.ctrl._update_hydraulic(
      self.cs, frame, self.session, pid, self.plan, self.lead)

  def test_uses_exact_original_v50_encoder(self):
    native = self.module.__dict__["encode_hev_brake"] if "encode_hev_brake" in self.module.__dict__ else None
    # The active longitudinal module imports V5 helper methods by name.
    # Retrieve the real implementation directly from the source AST.
    original = ast.parse((ROOT / "longitudinal_v50_legacy.py").read_text())
    node = next(n for n in original.body
                if isinstance(n, ast.FunctionDef) and n.name == "encode_hev_brake")
    ns = {"P": P, "clip": clip}
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(ROOT / "longitudinal_v50_legacy.py"), "exec"), ns)
    self.assertEqual(ns["encode_hev_brake"](.08), (-.4, 1216))
    self.assertEqual(ns["encode_hev_brake"](.086), (-.4, 1215))

  def test_first_normal_brake_is_exactly_1216(self):
    req = self.tick()
    self.assertTrue(req.hydraulic)
    self.assertAlmostEqual(self.ctrl.apply_brake, .08)
    magnitude = (4 << 8) | round(200 - 100 * self.ctrl.apply_brake)
    self.assertEqual(magnitude, 1216)
    self.assertEqual(self.ctrl.sng_calls, 0)

  def test_brake_scales_after_1216_with_stock_gentle_step(self):
    # A normal nonurgent demand large enough to reach the slew limit.
    self.plan.brake = .30
    self.plan.accel = -.30
    self.tick(5)
    self.assertAlmostEqual(self.ctrl.apply_brake, .08, places=6)
    self.tick(10)
    # 75% of the observed OEM positive median (+0.020 / 50 ms).
    self.assertGreater(self.ctrl.apply_brake, .08)
    self.assertLessEqual(self.ctrl.apply_brake, .095)
    self.tick(15)
    self.assertGreater(self.ctrl.apply_brake, .093)
    self.assertLessEqual(self.ctrl.apply_brake, .110001)

  def test_stock_derived_acc_gap_softened_only_in_normal_mode(self):
    stock = self.module.r2_stock_acc_gap_kph(60.0, .30)
    normal = self.module.r2_acc_gap_kph(60.0, .30)
    urgent = self.module.r2_acc_gap_kph(60.0, .30, urgent=True)
    self.assertAlmostEqual(stock, 3.8235129, places=4)
    self.assertAlmostEqual(normal, .85 * stock, places=6)
    self.assertAlmostEqual(urgent, stock, places=6)

  def test_acc_gap_clamped_outside_stock_domain(self):
    self.assertEqual(self.module.r2_acc_gap_kph(0.0, .3), 0.0)
    self.assertGreaterEqual(self.module.r2_acc_gap_kph(120.0, .2), 0.0)
    self.assertLessEqual(self.module.r2_acc_gap_kph(120.0, .9), 10.7)

  def test_urgent_braking_uses_bounded_first_entry_and_v50_urgent_ramp(self):
    self.lead.urgent = True
    self.plan.brake = .60
    self.plan.accel = -.60
    self.tick(5)
    # A confirmed lead with strong planner demand gets the historical
    # stock-smooth entry ceiling instead of the ordinary 0.08 floor.
    self.assertAlmostEqual(self.ctrl.apply_brake, .12, places=6)
    self.tick(10)
    # Urgent V5 rate +0.015 (50 ms) is not replaced by comfort-only logic.
    self.assertAlmostEqual(self.ctrl.apply_brake, .135, places=6)

  def test_production_urgent_brake_max_is_060(self):
    tree = ast.parse((ROOT / "values.py").read_text())
    params = next(node for node in tree.body
                  if isinstance(node, ast.ClassDef) and node.name == "LongitudinalParams")
    assignment = next(node for node in params.body
                      if isinstance(node, ast.Assign)
                      and any(isinstance(target, ast.Name) and target.id == "URGENT_BRAKE_MAX"
                              for target in node.targets))
    self.assertEqual(ast.literal_eval(assignment.value), .60)

  def test_urgent_authority_reaches_060_below_independent_speed_caps(self):
    self.lead.urgent = True
    self.plan.brake = 1.0
    self.plan.accel = -1.0
    for frame in range(5, 1005, 5):
      self.tick(frame, pid=-1.0)
    self.assertAlmostEqual(self.ctrl.apply_brake, .60, places=6)

  def test_urgent_authority_still_obeys_high_speed_cap(self):
    self.cs.out.vEgo = 35.0
    self.lead.urgent = True
    self.plan.brake = 1.0
    self.plan.accel = -1.0
    for frame in range(5, 1005, 5):
      self.tick(frame, pid=-1.0)
    self.assertAlmostEqual(self.ctrl.apply_brake, .52, places=6)

  def test_emergency_first_entry_is_demand_aware_and_bounded(self):
    self.lead.urgent = True
    self.lead.closing_speed = 3.0
    self.lead.ttc = 3.0
    self.plan.brake = .8
    self.plan.accel = -.8
    req = self.tick(5, pid=-.8)
    self.assertTrue(req.hydraulic)
    # Reuse the inherited predictive entry ceiling, not an uncontrolled jump.
    self.assertAlmostEqual(self.ctrl.apply_brake, .16, places=6)
    self.tick(10, pid=-.8)
    self.assertGreater(self.ctrl.apply_brake, .16)
    self.assertLessEqual(self.ctrl.apply_brake, .19)

  def test_urgent_classification_without_authorized_lead_cannot_brake(self):
    self.plan.brake = .9
    self.plan.accel = -.9
    self.lead.urgent = True
    self.lead.status = True
    self.lead.relevant = False
    self.lead.visible = False
    self.plan.source = "cruise"
    self.lead.closing_speed = 4.0
    self.lead.ttc = 2.0
    req = self.tick(5, pid=-.9)
    self.assertFalse(req.hydraulic)
    self.assertAlmostEqual(self.ctrl.apply_brake, 0.0)

  def test_urgent_turn_does_not_bypass_curve_envelope(self):
    self.plan.has_lead = False
    self.plan.source = "turn"
    self.plan.curve_active = True
    self.plan.turn_speed = 15.0
    self.plan.brake = .8
    self.plan.accel = -.8
    self.lead.relevant = False
    self.lead.status = False
    self.lead.urgent = False
    self.assertFalse(self.tick(5, pid=-.8).hydraulic)
    self.assertFalse(self.tick(10, pid=-.8).hydraulic)
    req = self.tick(15, pid=-.8)
    self.assertTrue(req.hydraulic)
    self.assertAlmostEqual(self.ctrl.apply_brake, .08)

  def test_moving_authority_respects_high_speed_ceiling(self):
    self.cs.out.vEgo = 25.0
    self.plan.brake = 0.6
    self.plan.accel = -.6
    self.lead.urgent = False
    for frame in range(5, 600, 5):
      self.tick(frame, -.2)
    self.assertLessEqual(self.ctrl.apply_brake, .600001)
    self.assertGreater(self.ctrl.apply_brake, .30)

  def test_curve_cap_uses_existing_v50_curve_envelope(self):
    self.plan.has_lead = False
    self.plan.source = "turn"
    self.plan.curve_active = True
    self.plan.turn_speed = 13.0
    self.lead.relevant = False
    for frame in range(5, 600, 5):
      self.tick(frame)
    self.assertLessEqual(self.ctrl.apply_brake, .256)

  def test_normal_brake_releases_by_ramp_not_immediate_off(self):
    for frame in range(5, 205, 5):
      self.tick(frame)
    strength = self.ctrl.apply_brake
    self.plan.brake = 0.0
    self.plan.accel = 0.0
    self.plan.lead_lookahead_brake = 0.0
    self.tick(205, pid=0.1)
    self.assertTrue(self.ctrl.brake_active)
    self.assertAlmostEqual(self.ctrl.apply_brake, max(.08, strength - .015))

  def test_release_confirmations_are_consecutive(self):
    self.tick(5)
    self.plan.brake = 0.0
    self.plan.accel = 0.0
    self.plan.lead_lookahead_brake = 0.0
    for frame in range(10, 25, 5):
      self.assertTrue(self.tick(frame, pid=.1).hydraulic)
    self.assertEqual(self.ctrl.release_counter, 3)
    self.plan.brake = .20
    self.plan.accel = -.20
    self.assertTrue(self.tick(25).hydraulic)
    self.assertEqual(self.ctrl.release_counter, 0)
    self.plan.brake = 0.0
    self.plan.accel = 0.0
    for frame in range(30, 75, 5):
      self.assertTrue(self.tick(frame, pid=.1).hydraulic)
    self.assertEqual(self.ctrl.release_counter, 9)
    self.assertFalse(self.tick(75, pid=.1).hydraulic)

  def test_sustained_postrelease_overspeed_reenters_braking(self):
    self.cs.out.vEgo = 13.4
    self.cs.out.vEgoRaw = 13.4
    self.cs.out.cruiseState.speed = 12.5
    self.cs.out.aEgo = .55
    self.ctrl.v63_recovery_active = True
    self.ctrl.handoff_pending = True
    self.plan.source = 'cruise'
    self.plan.accel = .05
    self.plan.brake = 0.0
    self.plan.lead_lookahead_brake = 0.0
    self.assertFalse(self.tick(5, pid=-.8).hydraulic)
    self.assertFalse(self.tick(10, pid=-.8).hydraulic)
    self.assertTrue(self.tick(15, pid=-.8).hydraulic)
    self.assertAlmostEqual(self.ctrl.apply_brake, .08)
    self.assertTrue(self.ctrl.r2_overspeed_brake_active)
    self.assertTrue(self.tick(20, pid=-.8).hydraulic)
    self.cs.out.aEgo = -.4
    self.assertTrue(self.tick(25, pid=-.8).hydraulic)
    self.assertTrue(self.ctrl.r2_overspeed_brake_active)
    self.cs.out.vEgo = self.cs.out.cruiseState.speed
    self.cs.out.vEgoRaw = self.cs.out.vEgo
    self.assertTrue(self.tick(30, pid=-.8).hydraulic)
    self.assertFalse(self.ctrl.r2_overspeed_brake_active)

  def test_overspeed_requires_valid_speed_fresh_plan_and_stable_set(self):
    self.cs.out.vEgo = 13.4
    self.cs.out.vEgoRaw = 13.4
    self.cs.out.cruiseState.speed = 12.5
    self.cs.out.aEgo = .5
    self.plan.source = 'cruise'
    self.plan.accel = .05
    self.plan.brake = 0.0
    self.plan.lead_lookahead_brake = 0.0
    self.assertFalse(self.tick(5, pid=-.8).hydraulic)
    self.ctrl.v63_recovery_active = True
    self.ctrl.handoff_pending = True
    self.cs.out.canValid = False
    self.assertFalse(self.tick(10, pid=-.8).hydraulic)
    self.cs.out.canValid = True
    self.cs.out.vEgoRaw = 15.0
    self.assertFalse(self.tick(15, pid=-.8).hydraulic)
    self.cs.out.vEgoRaw = 13.4
    self.plan.fresh = False
    self.assertFalse(self.tick(20, pid=-.8).hydraulic)
    self.plan.fresh = True
    self.lead.relevant = False
    self.assertFalse(self.tick(25, pid=-.8).hydraulic)
    self.lead.relevant = True
    self.assertFalse(self.tick(30, pid=-.8).hydraulic)
    self.assertFalse(self.tick(35, pid=-.8).hydraulic)
    self.cs.out.cruiseState.speed += 1.0 / 3.6
    self.assertFalse(self.tick(40, pid=-.8).hydraulic)
    self.assertEqual(self.ctrl.r2_overspeed_counter, 0)
    self.session.allowed = False
    self.assertFalse(self.tick(45, pid=-.8).hydraulic)
    self.assertFalse(self.ctrl.r2_overspeed_brake_active)

  def test_sng_uses_same_controller_and_inherited_state(self):
    self.tick(5)
    self.cs.out.vEgo = 5.0
    state = self.ctrl.brake_active
    self.tick(10)
    self.assertEqual(self.ctrl.sng_calls, 1)
    self.assertEqual(self.ctrl.brake_active, state)
    self.assertEqual(self.ctrl.r2_authority, "v50_sng_or_inactive")

  def test_stop_hold_bypasses_r2_at_any_speed(self):
    self.ctrl.stop_hold = True
    self.tick()
    self.assertEqual(self.ctrl.sng_calls, 1)

  def test_curve_target_reached_does_not_keep_braking(self):
    self.plan.has_lead = False
    self.plan.curve_active = True
    self.plan.source = "turn"
    self.plan.turn_speed = 19.95
    self.lead.relevant = False
    result = self.tick()
    self.assertFalse(result.hydraulic)

  def test_r2_below_vego_acc_target_keeps_decel_mode(self):
    self.tick(5)
    req = BrakeRequest(True, False, False, state=0x21)
    cmd = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead, req, None)
    self.assertLess(cmd.speed, self.cs.out.vEgo)
    self.assertFalse(cmd.is_accel)
    self.assertTrue(cmd.is_decel)

  def test_native_command_target_uses_bounded_gap_at_entry(self):
    self.tick(5)
    req = BrakeRequest(True, False, False, state=0x21)
    first = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead, req, None)
    first_gap = (self.cs.out.vEgo - first.speed) * 3.6
    self.assertAlmostEqual(first_gap, self.module.R2_GAP_STEP_UP_KPH, places=5)
    self.assertLessEqual(first_gap, self.ctrl.v62_legacy_gap_kph)
    self.tick(10)
    second = self.ctrl._build_command(
      self.cs, 10, self.session, self.plan, self.lead, req, None)
    self.assertLessEqual(second.speed, first.speed)

  def test_v62_reference_interpolates_at_hev_actuator_horizon(self):
    speeds = tuple(20.0 - t for t in self.module.V62_PLAN_TIMES)
    reference = self.module.v62_plan_reference_mps(speeds)
    self.assertAlmostEqual(reference,
                           20.0 - self.module.V62_TARGET_HORIZON_S,
                           places=6)

  def test_v62_planner_above_ego_is_diagnostic_and_cannot_neutralize_braking(self):
    # The recorded 0.45 s point is retained for diagnostics, but the supplied
    # replay showed that using it as a gap would neutralize most BRAKING frames.
    self.ctrl.plan_speeds = (21.0,) * 17
    self.ctrl.plan_frame = 5
    req = self.tick(5)
    self.assertTrue(req.hydraulic)
    self.assertAlmostEqual(self.ctrl.apply_brake, .08)
    cmd = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.assertLess(cmd.speed, self.cs.out.vEgo)
    self.assertEqual(self.ctrl.v62_phase, "BRAKING")
    self.assertTrue(self.ctrl.v62_active_cycle)
    self.assertEqual(self.ctrl.v62_reference_reason,
                     "v66_last_sent_reference")
    self.assertEqual(self.ctrl.v62_planner_gap_kph, 0.0)
    self.assertLessEqual(self.ctrl.v62_applied_gap_kph,
                         self.ctrl.v62_legacy_gap_kph)
    self.assertFalse(cmd.is_accel)
    self.assertTrue(cmd.is_decel)

  def test_v62_planner_gap_is_logged_but_bounded_brake_gap_owns_command(self):
    self.ctrl.plan_speeds = (19.0,) * 17
    self.ctrl.plan_frame = 5
    self.tick(5)
    cmd = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.assertGreater(self.ctrl.v62_planner_gap_kph, 0.0)
    self.assertAlmostEqual(self.ctrl.v62_applied_gap_kph,
                           self.module.R2_GAP_STEP_UP_KPH, places=6)
    self.assertLessEqual(self.ctrl.v62_applied_gap_kph,
                         self.ctrl.v62_legacy_gap_kph)

  def test_v62_ready_preparation_is_bounded_and_does_not_create_hydraulic_brake(self):
    self.ctrl.plan_speeds = (20.0,) * 17
    self.ctrl.plan_frame = 5
    self.plan.brake = .01
    self.plan.accel = -.01
    self.plan.lead_lookahead_brake = 0.0
    req = self.tick(5, pid=-.01)
    self.assertFalse(req.hydraulic)
    self.assertTrue(self.ctrl.v62_ready_prepare_active)
    cmd = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead, req, None)
    self.assertEqual(self.ctrl.v62_phase, "READY")
    self.assertEqual(self.ctrl.v62_reference_reason, "stock_ready_prepare")
    self.assertAlmostEqual((self.cs.out.vEgo - cmd.speed) * 3.6,
                           self.module.R2_GAP_STEP_UP_KPH, places=6)
    self.assertTrue(cmd.is_accel)
    self.assertFalse(cmd.is_decel)

  def test_v62_ready_preparation_requires_valid_recorded_plan_schema(self):
    self.ctrl.plan_speeds = (20.0, 19.9)
    self.ctrl.plan_frame = 5
    self.plan.brake = .01
    self.plan.accel = -.01
    self.plan.lead_lookahead_brake = 0.0
    req = self.tick(5, pid=-.01)
    self.assertFalse(req.hydraulic)
    self.assertFalse(self.ctrl.v62_ready_prepare_active)
    cmd = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead, req, None)
    self.assertAlmostEqual(cmd.speed, self.cs.out.vEgo)

  def test_v62_ready_preparation_rejects_subthreshold_noise(self):
    self.ctrl.plan_speeds = (20.0,) * 17
    self.ctrl.plan_frame = 5
    self.plan.brake = .005
    self.plan.accel = -.005
    self.plan.lead_lookahead_brake = 0.0
    req = self.tick(5, pid=-.005)
    self.assertFalse(req.hydraulic)
    self.assertFalse(self.ctrl.v62_ready_prepare_active)

  def test_v62_urgent_braking_preserves_v60_reference(self):
    self.ctrl.plan_speeds = (25.0,) * 17
    self.ctrl.plan_frame = 5
    self.lead.urgent = True
    self.plan.brake = .60
    self.plan.accel = -.60
    self.tick(5, pid=-.60)
    cmd = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.assertLess(cmd.speed, self.cs.out.vEgo)
    self.assertTrue(self.ctrl.v62_active_cycle)
    self.assertEqual(self.ctrl.v62_reference_reason, "v66_last_sent_reference")

  def test_v62_normal_target_cannot_recover_upward_while_0x271_is_braking(self):
    self.ctrl.plan_speeds = (19.0,) * 17
    self.ctrl.plan_frame = 5
    self.tick(5)
    first = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.plan.brake = .03
    self.plan.accel = -.03
    self.plan.lead_lookahead_brake = 0.0
    self.cs.out.vEgo = 20.2
    self.tick(10, pid=-.03)
    second = self.ctrl._build_command(
      self.cs, 10, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.assertLessEqual(second.speed, first.speed)
    self.assertTrue(self.ctrl.v62_reference_clamped)
    self.assertLessEqual((self.cs.out.vEgo - second.speed) * 3.6,
                         self.module.R2_TARGET_GAP_MAX_KPH)

  def test_v62_new_cycle_does_not_reuse_expired_release_reference(self):
    self.ctrl.v62_active_cycle = True
    self.ctrl.v62_cycle_reference_mps = 5.0
    self.ctrl.v62_release_reference_mps = 5.0
    self.ctrl.r2_release_until_frame = 10
    self.ctrl.r2_moving = False
    self.ctrl.brake_active = False
    req = self.tick(15)
    self.assertTrue(req.hydraulic)
    cmd = self.ctrl._build_command(
      self.cs, 15, self.session, self.plan, self.lead, req, None)
    self.assertGreater(cmd.speed, 15.0)
    self.assertTrue(self.ctrl.v62_active_cycle)

  def test_v63_release_recovers_absolute_target_at_bounded_rate(self):
    self.ctrl.plan_speeds = (19.0,) * 17
    self.ctrl.plan_frame = 5
    self.tick(5)
    braking = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    held_target = braking.speed
    self.ctrl.r2_moving = False
    self.ctrl.r2_release_until_frame = 100
    self.cs.out.vEgo = 21.0
    release = self.ctrl._build_command(
      self.cs, 10, self.session, self.plan, self.lead,
      BrakeRequest(False, True, False, state=0x01), None)
    self.assertAlmostEqual(release.speed, held_target + self.module.V63_RECOVERY_STEP_KPH / 3.6)
    self.assertEqual(self.ctrl.v62_phase, "RELEASE")
    self.assertEqual(self.ctrl.v62_reference_reason,
                     "v63_accel_release_recovery")
    self.assertTrue(release.is_accel)
    self.assertFalse(release.is_decel)
    self.assertLessEqual(release.speed, self.cs.out.vEgo + 1e-8)
    self.assertTrue(self.ctrl.v63_recovery_active)

  def test_v63_release_recovery_stays_inside_v60_max_gap(self):
    self.ctrl.plan_speeds = (19.0,) * 17
    self.ctrl.plan_frame = 5
    self.tick(5)
    self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.ctrl.r2_moving = False
    self.ctrl.r2_release_until_frame = 100
    self.cs.out.vEgo = 40.0
    release = self.ctrl._build_command(
      self.cs, 10, self.session, self.plan, self.lead,
      BrakeRequest(False, True, False, state=0x01), None)
    self.assertAlmostEqual((self.cs.out.vEgo - release.speed) * 3.6,
                           self.module.R2_TARGET_GAP_MAX_KPH, places=6)
    self.assertTrue(release.is_accel)
    self.assertFalse(release.is_decel)
    self.assertLessEqual(release.speed, self.cs.out.vEgo + 1e-8)

  def test_v62_invalid_plan_shape_is_diagnostic_only_during_braking(self):
    self.ctrl.plan_speeds = (19.0, 18.0, 17.0)
    self.ctrl.plan_frame = 5
    self.tick(5)
    cmd = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.assertLess(cmd.speed, self.cs.out.vEgo)
    self.assertTrue(self.ctrl.v62_active_cycle)
    self.assertIsNone(self.ctrl.v62_plan_reference_mps)
    self.assertEqual(self.ctrl.v62_reference_reason,
                     "v66_last_sent_reference")

  def test_v62_old_plan_point_is_diagnostic_only_during_braking(self):
    self.ctrl.plan_speeds = (21.0,) * 17
    self.ctrl.plan_frame = 5
    self.tick(20)
    cmd = self.ctrl._build_command(
      self.cs, 20, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.assertLess(cmd.speed, self.cs.out.vEgo)
    self.assertEqual(self.ctrl.v62_plan_age_frames, 15)
    self.assertTrue(self.ctrl.v62_active_cycle)
    self.assertIsNone(self.ctrl.v62_plan_reference_mps)
    self.assertEqual(self.ctrl.v62_reference_reason,
                     "v66_last_sent_reference")

  def test_r2_never_changes_the_v50_sng_braking_domain(self):
    self.cs.out.vEgo = 4.0
    self.ctrl.apply_brake = .30
    self.ctrl.sng_armed = True
    self.tick(5)
    self.assertEqual(self.ctrl.sng_calls, 1)
    self.assertAlmostEqual(self.ctrl.apply_brake, .30)

  def test_no_hydraulic_or_r2_gap_from_unauthorized_e2e_decel(self):
    # A negative planner acceleration is not sufficient authority.
    # This safeguard protects against the historical unexpected braking.
    self.plan.source = "e2e"
    self.plan.has_lead = False
    self.plan.brake = .45
    self.plan.accel = -.45
    self.lead.relevant = False
    self.lead.status = False
    req = self.tick(5, pid=-.5)
    self.assertFalse(req.hydraulic)
    self.assertFalse(req.release_pump)
    cmd = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(False, False, False, state=0x01), None)
    self.assertEqual(self.ctrl.r2_gap_kph, 0.0)
    self.assertEqual(cmd.speed, self.cs.out.vEgo)

  def test_new_brake_event_sets_coordinated_decel_and_below_speed(self):
    req = self.tick(5)
    self.assertTrue(req.hydraulic)
    cmd = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.assertAlmostEqual(self.ctrl.apply_brake, .08)
    self.assertLess(cmd.speed, self.cs.out.vEgo)
    self.assertFalse(cmd.is_accel)
    self.assertTrue(cmd.is_decel)

  def test_moving_ready_release_is_16_acc_updates_only(self):
    self.assertEqual(self.module.R2_RELEASE_FRAMES, 80)
    self.tick(5)
    self.plan.brake = 0.0
    self.plan.accel = 0.0
    self.plan.lead_lookahead_brake = 0.0
    for frame in range(10, 60, 5):
      req = self.tick(frame, pid=0.0)
    self.assertTrue(req.release_pump)
    self.assertEqual(self.ctrl.r2_release_until_frame, 135)
    for frame in range(60, 135, 5):
      req = self.tick(frame, pid=0.0)
      self.assertTrue(req.release_pump)
      self.assertFalse(req.hydraulic)
    req = self.tick(135, pid=0.0)
    self.assertFalse(req.release_pump)
    self.assertFalse(req.hydraulic)

  def test_r2_release_pump_uses_accel_framing(self):
    self.tick(5)
    first = self.ctrl._build_command(
      self.cs, 5, self.session, self.plan, self.lead,
      BrakeRequest(True, False, False, state=0x21), None)
    self.assertLess(first.speed, self.cs.out.vEgo)
    self.plan.brake = 0.0
    self.plan.accel = 0.0
    self.plan.lead_lookahead_brake = 0.0
    request = None
    for frame in range(10, 110, 5):
      request = self.tick(frame, pid=0.0)
      if request.release_pump:
        break
    self.assertIsNotNone(request)
    self.assertTrue(request.release_pump)
    self.assertFalse(request.hydraulic)
    cmd = self.ctrl._build_command(
      self.cs, frame, self.session, self.plan, self.lead,
      BrakeRequest(False, True, False, state=0x01), None)
    self.assertLessEqual(cmd.speed, self.cs.out.vEgo + 1e-8)
    self.assertTrue(cmd.is_accel)
    self.assertFalse(cmd.is_decel)

  def test_pid_positive_does_not_force_coast_with_negative_planner(self):
    self.tick(5)
    req = self.tick(10, pid=.2)
    self.assertTrue(req.hydraulic)
    self.assertEqual(self.ctrl.r2_authority, "r2_braking")

  def test_positive_planner_negative_pid_does_not_create_brake(self):
    # From Nov 10 marked chatter: +0.281 planner, -0.103 downstream PID,
    # source=cruise, planner has trusted lead, no negative lookahead.
    self.plan.source = "cruise"
    self.plan.accel = 0.281
    self.plan.brake = 0.0
    self.plan.lead_lookahead_brake = 0.0
    req = self.tick(5, pid=-0.103)
    self.assertFalse(req.hydraulic)
    self.assertFalse(req.release_pump)
    self.assertAlmostEqual(self.ctrl.apply_brake, 0.0)

  def test_real_closing_lead_lookahead_still_brakes_with_positive_immediate_plan(self):
    self.plan.source = "cruise"
    self.plan.accel = 0.20
    self.plan.brake = 0.0
    self.plan.lead_lookahead_brake = 0.12
    self.lead.closing_speed = 1.5
    self.lead.ttc = 12.0
    req = self.tick(5, pid=-0.10)
    self.assertFalse(req.hydraulic)
    req = self.tick(10, pid=-0.10)
    self.assertTrue(req.hydraulic)
    self.assertAlmostEqual(self.ctrl.apply_brake, 0.08)

  def test_no_lookahead_authority_without_real_closing(self):
    self.plan.source = "cruise"
    self.plan.accel = 0.20
    self.plan.brake = 0.0
    self.plan.lead_lookahead_brake = 0.20
    self.lead.closing_speed = 0.1
    req = self.tick(5, pid=-0.2)
    self.assertFalse(req.hydraulic)

  def test_curve_tiny_future_dip_and_invalid_turn_speed_cannot_brake(self):
    self.plan.has_lead = False
    self.plan.curve_active = True
    self.plan.source = "turn"
    self.plan.turn_speed = 5.0
    self.plan.brake = 0.032
    self.plan.accel = -0.032
    self.lead.relevant = False
    for frame in range(5, 55, 5):
      self.assertFalse(self.tick(frame).hydraulic)
    self.plan.brake = 0.20
    self.plan.accel = -0.20  # lookahead-derived request
    self.ctrl.plan_accel = 0.20  # near-term planner still says ACCEL
    self.plan.turn_speed = 0.0
    for frame in range(55, 105, 5):
      self.assertFalse(self.tick(frame).hydraulic)

  def test_curve_without_turn_speed_can_brake_on_real_near_term_plan(self):
    # Older 0.8.13 recorded no usable visionTurnSpeed even with turn selected.
    self.plan.has_lead = False
    self.plan.curve_active = True
    self.plan.source = "turn"
    self.plan.turn_speed = 0.0
    self.plan.brake = .2
    self.plan.accel = -.2
    self.ctrl.plan_accel = -.2
    self.lead.relevant = False
    self.assertFalse(self.tick(5).hydraulic)
    self.assertFalse(self.tick(10).hydraulic)
    self.assertTrue(self.tick(15).hydraulic)

  def test_curve_entry_confirmed_after_three_stable_updates(self):
    self.plan.has_lead = False
    self.plan.curve_active = True
    self.plan.source = "turn"
    self.plan.turn_speed = 15.0
    self.plan.brake = 0.25
    self.plan.accel = -0.25
    self.lead.relevant = False
    self.ctrl.plan_speeds = (18.0,) * 17
    self.ctrl.plan_frame = 5
    self.assertFalse(self.tick(5).hydraulic)
    self.assertFalse(self.ctrl.v62_ready_prepare_active)
    self.assertFalse(self.tick(10).hydraulic)
    self.assertTrue(self.ctrl.v62_ready_prepare_active)
    self.assertTrue(self.tick(15).hydraulic)

  def test_curve_source_flicker_resets_entry_confirmation(self):
    self.plan.has_lead = False
    self.plan.curve_active = True
    self.plan.source = "turn"
    self.plan.turn_speed = 15.0
    self.plan.brake = 0.25
    self.plan.accel = -0.25
    self.lead.relevant = False
    self.assertFalse(self.tick(5).hydraulic)
    self.plan.source = "cruise"
    self.plan.curve_active = False
    self.plan.brake = 0.0
    self.plan.accel = 0.1
    self.assertFalse(self.tick(10).hydraulic)
    self.plan.source = "turn"
    self.plan.curve_active = True
    self.plan.brake = 0.25
    self.plan.accel = -0.25
    self.assertFalse(self.tick(15).hydraulic)
    self.assertFalse(self.tick(20).hydraulic)
    self.assertTrue(self.tick(25).hydraulic)

  def _begin_normal_ready_release(self):
    self.tick(5)
    self.plan.brake = 0.0
    self.plan.accel = 0.0
    self.plan.lead_lookahead_brake = 0.0
    for frame in range(10, 60, 5):
      req = self.tick(frame, pid=0.0)
    self.assertTrue(req.release_pump)
    self.assertFalse(req.hydraulic)
    return 55

  def test_small_normal_demand_cannot_chatter_during_ready_pump(self):
    start = self._begin_normal_ready_release()
    self.plan.brake = 0.03
    self.plan.accel = -0.03
    for frame in range(start + 5, start + 55, 5):
      req = self.tick(frame, pid=-0.05)
      self.assertFalse(req.hydraulic)
      self.assertTrue(req.release_pump)

  def test_meaningful_normal_braking_reenters_after_bounded_confirmation(self):
    self._begin_normal_ready_release()
    self.plan.brake = 0.20
    self.plan.accel = -0.20
    # Release began at frame 55; cooldown lasts through frame 70.
    self.assertFalse(self.tick(60).hydraulic)
    self.assertFalse(self.tick(65).hydraulic)
    self.assertFalse(self.tick(70).hydraulic)
    self.assertFalse(self.tick(75).hydraulic)
    self.assertTrue(self.tick(80).hydraulic)

  def test_authorized_urgent_can_interrupt_ready_pump_immediately(self):
    self._begin_normal_ready_release()
    self.plan.brake = 0.7
    self.plan.accel = -0.7
    self.lead.urgent = True
    req = self.tick(60, pid=-0.7)
    self.assertTrue(req.hydraulic)
    self.assertGreaterEqual(self.ctrl.apply_brake, 0.08)
    self.assertFalse(req.release_pump)

  def _prepare_standstill_hold(self):
    self.ctrl.stop_hold = True
    self.ctrl.sng_armed = True
    self.ctrl.brake_active = True
    self.ctrl.apply_brake = 0.05
    self.ctrl.radar_frame = 100
    self.ctrl.plan_source = "lead0"
    self.cs.out.vEgo = 0.0
    self.cs.out.standstill = True
    self.plan.source = "lead0"
    self.plan.accel = 0.2
    self.plan.brake = 0.0
    self.lead.speed = 0.8
    self.lead.distance = 4.0
    self.lead.visible = True
    self.lead.status = True
    self.lead.stopped = False

  def test_sng_hold_ignores_velocity_only_radar_jitter(self):
    self._prepare_standstill_hold()
    for i in range(16):
      frame = 105 + 5 * i
      self.ctrl.radar_frame = frame
      self.lead.distance = 4.0 + (0.08 if i % 2 else 0.0)
      self.ctrl._update_stop_hold(
        self.cs, frame, self.session, 0.2, self.plan, self.lead)
      self.assertTrue(self.ctrl.stop_hold)
      self.assertEqual(self.ctrl.hold_resume_counter, 0)

  def test_sng_hold_requires_distance_advance_then_old_six_count_resume(self):
    self._prepare_standstill_hold()
    released = False
    for i in range(20):
      frame = 105 + 5 * i
      self.ctrl.radar_frame = frame
      self.lead.distance = 4.0 + 0.04 * i
      self.ctrl._update_stop_hold(
        self.cs, frame, self.session, 0.2, self.plan, self.lead)
      if not self.ctrl.stop_hold:
        released = True
        break
    self.assertTrue(released)
    self.assertGreaterEqual(i, 10)
    self.assertGreater(self.lead.distance, 4.15)

  def test_sng_hold_driver_override_preserves_original_exit(self):
    self._prepare_standstill_hold()
    self.session.allowed = False
    self.ctrl._update_stop_hold(
      self.cs, 105, self.session, 0.2, self.plan, self.lead)
    self.assertFalse(self.ctrl.stop_hold)

  def test_one_controller_and_interlock_are_kept(self):
    src = CONTROLLER.read_text()
    interface_src = (ROOT / "interface.py").read_text()
    self.assertIn("self.longitudinal = LongitudinalController()", src)
    self.assertNotIn("vehicle controller disabled", src)
    self.assertIn("ret.openpilotLongitudinalControl = True", interface_src)
    self.assertNotIn("V6_R2_ACTIVE_CAN", src)
    self.assertNotIn("V50LongitudinalController()", src)
    self.assertNotIn("R2LongitudinalController()", src)
    self.assertEqual(src.count("self.longitudinal.update("), 1)
    self.assertIn("self._apply_brake_propulsion_interlock(command, CS, frame)", src)
    self.assertNotIn("r2_v4_shadow", src)

  def _real_interlock(self, command, *, v_ego=None, frame=5, fresh=True, physical=False):
    # Extract the actual CarController interlock rather than emulating it.
    tree = ast.parse(CONTROLLER.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
               and n.name == "CarController")
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef)
                  and n.name == "_apply_brake_propulsion_interlock")
    namespace = {
      "R2_MOVING_MIN_SPEED": self.module.R2_MOVING_MIN_SPEED,
      "R2_TARGET_GAP_MAX_KPH": self.module.R2_TARGET_GAP_MAX_KPH,
      "isfinite": __import__("math").isfinite,
      "BrakeState": SimpleNamespace(HOLD=0x30, BRAKING=0x21, CREEPING=0x31),
      "hybrid_feedback_snapshot": lambda cs, fr: {},
      "hybrid_brake_feedback_state": lambda snapshot: (fresh, physical),
    }
    exec(compile(ast.Module(body=[method], type_ignores=[]),
                 str(CONTROLLER), "exec"), namespace)
    out = SimpleNamespace(
      vEgo=self.cs.out.vEgo if v_ego is None else v_ego,
      standstill=self.cs.out.standstill,
      canValid=self.cs.out.canValid,
      cruiseState=self.cs.out.cruiseState,
    )
    fake_car = SimpleNamespace(longitudinal=self.ctrl)
    return namespace["_apply_brake_propulsion_interlock"](
      fake_car, command, SimpleNamespace(out=out), frame)

  def test_integrated_interlock_preserves_moving_lower_acc_cmd(self):
    self.tick(5)
    cmd = Command(speed=19.8, brake_state=0x21, pump=-.4,
                  is_accel=True, is_decel=False)
    result = self._real_interlock(cmd)
    self.assertAlmostEqual(result.speed, 19.8)
    self.assertFalse(result.is_accel)
    self.assertTrue(result.is_decel)

  def test_integrated_interlock_preserves_historical_low_speed_sng(self):
    self.cs.out.vEgo = 4.0
    self.ctrl.r2_moving = False
    self.ctrl.r2_release_until_frame = 0
    self.ctrl.speed_offset = -.1
    cmd = Command(speed=3.5, brake_state=0x31, pump=-.4,
                  is_accel=True, is_decel=False)
    result = self._real_interlock(cmd, frame=10)
    self.assertAlmostEqual(result.speed, 4.0)
    self.assertEqual(self.ctrl.speed_offset, 0.0)
    self.assertFalse(result.is_accel)
    self.assertTrue(result.is_decel)

  def test_integrated_interlock_preserves_moving_release_gap(self):
    self.tick(5)
    self.ctrl.r2_moving = False
    self.ctrl.r2_release_until_frame = 150
    self.ctrl.v63_recovery_active = True
    cmd = Command(speed=19.7, brake_state=0x01, pump=-.4,
                  is_accel=True, is_decel=False)
    result = self._real_interlock(cmd, frame=25)
    self.assertAlmostEqual(result.speed, 19.7)
    self.assertLessEqual(result.speed, self.cs.out.vEgo + 1e-8)
    self.assertTrue(result.is_accel)
    self.assertFalse(result.is_decel)

  def test_integrated_interlock_preserves_postrelease_recovery_gap(self):
    self.tick(5)
    self.ctrl.r2_moving = False
    self.ctrl.r2_release_until_frame = 0
    self.ctrl.v63_recovery_active = True
    self.ctrl.handoff_pending = True
    cmd = Command(speed=19.7, brake_state=0x01, pump=0.,
                  is_accel=True, is_decel=True)
    result = self._real_interlock(cmd, frame=105)
    self.assertAlmostEqual(result.speed, 19.7)
    self.assertLessEqual(result.speed, self.cs.out.vEgo + 1e-8)
    self.assertTrue(result.is_accel)
    self.assertFalse(result.is_decel)

  def test_postrelease_target_stops_at_set_through_release_and_ready(self):
    self.cs.out.vEgo = 13.7
    self.cs.out.cruiseState.speed = 12.5
    self.ctrl.v63_recovery_active = True
    self.ctrl.handoff_pending = True
    for pump in (-.4, 0.0):
      cmd = Command(speed=13.6, brake_state=0x01, pump=pump,
                    is_accel=True, is_decel=False)
      result = self._real_interlock(cmd, frame=105)
      self.assertAlmostEqual(result.speed, 12.5)
      self.assertLessEqual(result.speed, self.cs.out.vEgo + 1e-8)
      self.assertTrue(result.is_accel)
      self.assertFalse(result.is_decel)

  def test_postrelease_target_obeys_gap_limit_after_set_change(self):
    self.cs.out.vEgo = 20.0
    self.cs.out.cruiseState.speed = 19.5
    self.ctrl.v63_recovery_active = True
    self.ctrl.handoff_pending = True
    cmd = Command(speed=19.0, brake_state=0x01, pump=0.0,
                  is_accel=True, is_decel=False)
    result = self._real_interlock(cmd, frame=105)
    self.assertAlmostEqual(result.speed, 19.0)
    self.cs.out.cruiseState.speed = 10.0
    cmd = Command(speed=19.0, brake_state=0x01, pump=0.0,
                  is_accel=True, is_decel=False)
    result = self._real_interlock(cmd, frame=110)
    self.assertAlmostEqual(result.speed, 20.0 - self.module.R2_TARGET_GAP_MAX_KPH / 3.6)

  def test_postrelease_target_does_not_follow_invalid_set(self):
    self.cs.out.vEgo = 13.7
    self.cs.out.cruiseState.speed = 0.0
    self.ctrl.v63_recovery_active = True
    self.ctrl.handoff_pending = True
    cmd = Command(speed=13.4, brake_state=0x01, pump=0.0,
                  is_accel=False, is_decel=False)
    result = self._real_interlock(cmd, frame=105)
    self.assertAlmostEqual(result.speed, 13.4)

  def test_integrated_interlock_neutralizes_postrelease_handoff(self):
    self.tick(5)
    self.ctrl.r2_moving = False
    self.ctrl.r2_release_until_frame = 100
    self.ctrl.handoff_pending = True
    cmd = Command(speed=20.5, brake_state=0x01, pump=0.,
                  is_accel=True, is_decel=False)
    result = self._real_interlock(cmd, frame=105)
    self.assertEqual(result.speed, self.cs.out.vEgo)
    self.assertTrue(result.is_accel)
    self.assertFalse(result.is_decel)

  def test_integrated_interlock_feedback_veto_after_release(self):
    self.ctrl.r2_moving = False
    self.ctrl.r2_release_until_frame = 0
    cmd = Command(speed=20.5, brake_state=0x01, pump=0.,
                  is_accel=True, is_decel=False)
    result = self._real_interlock(cmd, frame=105, physical=True)
    self.assertTrue(self.ctrl.handoff_pending)
    self.assertEqual(result.speed, self.cs.out.vEgo)
    self.assertTrue(result.is_accel)
    self.assertFalse(result.is_decel)

  def test_single_state_machine_not_second_low_speed_instance(self):
    src = LONGITUDINAL.read_text()
    self.assertNotIn("self.low_speed = ", src)
    self.assertIn("return super()._update_hydraulic(CS", src)
    self.assertIn("self._apply_brake_target(", src)
    ast.parse(src)


if __name__ == "__main__":
  unittest.main()

