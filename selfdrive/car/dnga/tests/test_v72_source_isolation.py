"""V7.2 selects model 29 for bench-only use with both TX locks intact."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[4]
SAFETY = (ROOT / "panda/board/safety.h").read_text()
CAN_COMMON = (ROOT / "panda/board/drivers/can_common.h").read_text()
V72 = (ROOT / "panda/board/safety/safety_dnga_v72.h").read_text()
V70 = (ROOT / "panda/board/safety/safety_dnga_stock.h").read_text()
IFACE = (ROOT / "selfdrive/car/dnga/interface.py").read_text()
CTRL = (ROOT / "selfdrive/car/dnga/carcontroller.py").read_text()
CAR = (ROOT / "cereal/car.capnp").read_text()


class V72SourceIsolationTests(unittest.TestCase):
  def test_distinct_enum_ids(self):
    self.assertIn("dngaStock @28;", CAR)
    self.assertIn("dngaV72 @29;", CAR)
    self.assertIn("#define SAFETY_DNGA_V72 29U", SAFETY)
    self.assertIn("{SAFETY_DNGA_V72, &dnga_v72_hooks}", SAFETY)
    self.assertIn('{SAFETY_DNGA_STOCK, &dnga_stock_hooks}', SAFETY)

  def test_v72_selected_by_bench_interface(self):
    self.assertIn("get_safety_config(car.CarParams.SafetyModel.dngaV72)", IFACE)
    self.assertNotIn("get_safety_config(car.CarParams.SafetyModel.dngaStock)", IFACE)
    self.assertIn("ret.openpilotLongitudinalControl = False", IFACE)
    self.assertIn("ret.steerRatio = 17.0", IFACE)
    self.assertIn("self.bench_only = mode == car.CarParams.SafetyModel.dngaV72", CTRL)
    self.assertIn("if not self.bench_only and frame % CarControllerParams.STEER_STEP == 0:", CTRL)
    self.assertIn("assert not can_sends", CTRL)
    self.assertIn("SafetyModel.dngaStock", CTRL)

  def test_v72_tx_unconditionally_locked(self):
    body = V72.split("static int dnga_v72_tx_hook(", 1)[1].split(
      "static int dnga_v72_fwd_hook(", 1)[0]
    self.assertRegex(body, r"return\s+0\s*;")
    self.assertNotIn("return 1", body)
    self.assertNotIn("#ifdef", body)
    self.assertNotIn("SAFETY_PARAM", body)

  def test_v72_forwards_camera_steering_while_locked(self):
    body = V72.split("static int dnga_v72_fwd_hook(", 1)[1].split(
      "static const addr_checks *dnga_v72_init(", 1)[0]
    self.assertRegex(body, r"if \(bus_num == 2\)[\s\S]*?return 0;")
    self.assertNotIn("GET_ADDR(m)", body)

  def test_unmodified_v7_ownership(self):
    self.assertIn("return GET_ADDR(to_send) == 0x1D0 && GET_BUS(to_send) == 0", V70)
    self.assertIn("create_can_steer_command(", CTRL)
    for banned in ("dnga_create_brake_command", "dnga_create_accel_command",
                   "dnga_create_hud"):
      self.assertNotIn(banned, CTRL)

  def test_host_tx_dispatch_rejects_negative_relay_fault_result(self):
    self.assertIn("relay_malfunction ? -1 : current_hooks->tx(to_send)", SAFETY)
    body = CAN_COMMON.split("void can_send(", 1)[1]
    self.assertIn("skip_tx_hook || safety_tx_hook(to_push) > 0", body)
    self.assertNotIn("safety_tx_hook(to_push) != 0", body)

  def test_v6_derived_mode_is_separate_and_locked(self):
    self.assertIn("dngaV6StocklongBench @30;", CAR)
    self.assertIn("#define SAFETY_DNGA_V6_STOCKLONG_BENCH 30U", SAFETY)
    self.assertIn("{SAFETY_DNGA_V6_STOCKLONG_BENCH, &dnga_v6_stocklong_bench_hooks}", SAFETY)
    self.assertNotIn("SafetyModel.dngaV6StocklongBench", IFACE)
    candidate = (ROOT / "panda/board/safety/safety_dnga_v6_stocklong_bench.h").read_text()
    self.assertIn(".tx = dnga_v72_tx_hook", candidate)
    self.assertIn(".fwd = dnga_v72_fwd_hook", candidate)
    self.assertNotIn("controls_allowed = true", candidate)

  def test_v72_provisional_not_road_certified(self):
    self.assertIn("BENCH-ONLY", V72)
    self.assertIn("controls_allowed = false;", V72)
    self.assertIn("dnga_v72_steer_checksum_ok", V72)
    self.assertIn("dnga_v72_steer_candidate_ok", V72)
    self.assertIn("dnga_v72_driver_torque", V72)
    self.assertIn("dnga_v72_cam_engaged", V72)


if __name__ == "__main__":
  unittest.main()
