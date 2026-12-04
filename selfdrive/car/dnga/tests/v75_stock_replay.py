#!/usr/bin/env python3
"""Native cereal replay of recorded factory behavior; entirely offline.

Run in the matching 0.8.13 checkout with PYTHONPATH pointing at that checkout.
No Panda connection, CAN sends, controller calls or vehicle actuation.
Segment gaps are not bridged. Raw hybrid values are not calibrated torque.
"""
import argparse
import bz2
from collections import Counter
import json
import math
import zipfile

BRAKING = (0x21, 0x30, 0x31)
NEUTRAL = (0, 1)
OBSERVED = {(2, 0x271), (2, 0x273), (2, 0x274),
            (1, 0x275), (1, 0x08c), (1, 0x125), (1, 0x12a), (1, 0x2c9)}
WINDOW_NS = 2000000000
MAX_GAP_NS = 150000000  # audit continuity threshold, not a control limit


def valid_frame(addr, data):
  expected = 7 if addr in (0x125, 0x12a) else 8
  return (len(data) == expected and data[-1] ==
          ((addr & 255) + (addr >> 8) + len(data) + sum(data[:-1])) & 255)


class SegmentAudit:
  def __init__(self):
    self.counts = Counter()
    self.states = Counter()
    self.sources = Counter()
    self.last_brake = None
    self.last_brake_ns = None
    self.windows = []
    self.pending = []
    self.last_state_ns = None

  def camera_brake(self, ts, state):
    self.states[hex(state)] += 1
    if (self.last_brake in BRAKING and state in NEUTRAL + (0x20,)
        and 0 <= ts - self.last_brake_ns <= MAX_GAP_NS):
      self.counts["release_edges"] += 1
      self.pending.append({"start_ns": ts, "exit_state": hex(state),
                           "samples": 0, "pedal_seen": False,
                           "peak_accel": None, "peak_rpm": None,
                           "continuous": True})
    self.last_brake, self.last_brake_ns = state, ts

  def car_state(self, ts, accel, rpm, gas, brake, speed):
    self.counts["car_state_samples"] += 1
    if speed < 0.3:
      self.counts["near_standstill_samples"] += 1
    gap = (self.last_state_ns is None or
           not 0 <= ts - self.last_state_ns <= MAX_GAP_NS)
    self.last_state_ns = ts
    for w in self.pending[:]:
      age = ts - w["start_ns"]
      if age < 0:
        continue
      if age > WINDOW_NS:
        w["continuous"] &= not gap
        self.windows.append(w)
        self.pending.remove(w)
        continue
      w["continuous"] &= not gap
      w["samples"] += 1
      w["pedal_seen"] |= bool(gas or brake)
      for key, value in (("peak_accel", accel), ("peak_rpm", rpm)):
        if math.isfinite(value):
          w[key] = value if w[key] is None else max(w[key], value)
        else:
          w["continuous"] = False

  def report(self):
    usable = [w for w in self.windows if w["continuous"] and
              w["samples"] and not w["pedal_seen"] and
              w["peak_accel"] is not None]
    return {"counts": dict(self.counts), "camera_brake_states": dict(self.states),
            "planner_sources": dict(self.sources),
            "completed_release_windows": self.windows,
            "incomplete_release_windows": len(self.pending),
            "continuous_no_pedal_release_windows": len(usable),
            "peak_post_release_accel_mps2": max(
              (w["peak_accel"] for w in usable), default=None)}


def audit_events(events):
  a = SegmentAudit()
  for event in events:
    ts = int(event.logMonoTime)
    kind = event.which()
    if kind == "can":
      for msg in event.can:
        addr, bus, dat = int(msg.address), int(msg.src), bytes(msg.dat)
        if (bus, addr) not in OBSERVED:
          continue
        label = "bus%d_%03x" % (bus, addr)
        a.counts[label + "_seen"] += 1
        if not valid_frame(addr, dat):
          a.counts[label + "_invalid"] += 1
          if (bus, addr) == (2, 0x271):
            a.last_brake = None
          continue
        a.counts[label + "_valid"] += 1
        if (bus, addr) == (2, 0x271):
          a.camera_brake(ts, dat[1])
        if (bus, addr) == (2, 0x273) and dat[1] & 0x20:
          a.counts["factory_acc_enabled_frames"] += 1
          if dat[4] & 0x60 == 0x60:
            a.counts["factory_acc_both_mode_bits"] += 1
    elif kind == "sendcan":
      for msg in event.sendcan:
        if int(msg.address) in (0x271, 0x273, 0x274):
          a.counts["host_long_or_hud_sendcan_frames"] += 1
    elif kind == "carState":
      s = event.carState
      a.car_state(ts, float(s.aEgo), float(s.engineRPM), s.gasPressed,
                  s.brakePressed, float(s.vEgo))
    elif kind == "longitudinalPlan":
      a.sources[str(event.longitudinalPlan.longitudinalPlanSource)] += 1
  return a.report()


def replay_zip(path):
  from cereal import log
  reports = []
  with zipfile.ZipFile(path) as z:
    for name in z.namelist():
      if not name.endswith("/rlog.bz2"):
        continue
      with z.open(name) as stream:
        data = bz2.decompress(stream.read())
      events = sorted(log.Event.read_multiple_bytes(data),
                      key=lambda e: e.logMonoTime)
      reports.append({"segment": name, **audit_events(events)})
      del events, data
  if not reports:
    raise ValueError("no rlog segments")
  return {"segments": reports, "road_authorized": False,
          "hil_executed": False, "method": "native offline cereal replay"}


if __name__ == "__main__":
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument("archive")
  print(json.dumps(replay_zip(p.parse_args().archive), indent=2))
