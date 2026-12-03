#!/usr/bin/env python3
"""Offline DNGA engagement evidence exporter; never opens Panda or sends CAN."""
import argparse
from collections import Counter
import csv
from pathlib import Path

from selfdrive.car.dnga.stock_acc_decode import decode_stock_acc_cmd_273

# Capture all observed buses, including unexpected buses; classify only known
# candidate sources. Neither DBC names nor host state prove ECU authorization.
ADDRS = {0xA1, 0xA4, 0x18F, 0x1A0, 0x1AB, 0x1D0, 0x207, 0x208,
         0x271, 0x273, 0x274, 0x277}
FIELDS = ["file", "mono_ns", "event", "bus", "address", "dlc", "data",
          "candidate", "value", "integrity"]


# Observed additive checksum residuals from four uploaded factory-CAN rlogs.
# Evidence only: matching checksum is not authenticity or independent ECU ACK.
CHECKSUM_OBSERVED = {
  0x208: (6, 8), 0xA1: (8, 8), 0xA4: (8, 8),
  0x1A0: (8, 9), 0x1AB: (8, 9), 0x1D0: (8, 9),
  0x271: (8, 10), 0x273: (8, 10), 0x274: (8, 10),
  0x277: (8, 10),
}


def observed_integrity(addr, data):
  spec = CHECKSUM_OBSERVED.get(addr)
  if spec is None:
    return "not_verified"
  length, residual = spec
  if len(data) != length:
    return "invalid_length"
  expected = (addr + sum(data[:-1]) + residual) & 255
  return "observed_checksum_pass" if expected == data[-1] else "observed_checksum_fail"


def describe(bus, addr, data):
  if bus == 2 and addr == 0x273:
    v = decode_stock_acc_cmd_273(data)
    return ("camera_acc_request", "" if v is None else
            "enabled=%d lead=%d accel=%d decel=%d target_kph=%.2f" % v,
            "invalid" if v is None else "known_decoder_pass")
  expected = {0x208: (0, 6), 0x207: (0, 6), 0xA1: (0, 8),
              0xA4: (0, 8), 0x277: (1, 8), 0x274: (2, 8),
              0x1AB: (0, 8), 0x1A0: (0, 8),
              0x271: (2, 8), 0x1D0: (2, 8)}
  if addr not in expected or bus != expected[addr][0]:
    return ("raw_only", "", "not_checked")
  if len(data) != expected[addr][1]:
    return ("malformed", "", "invalid_length")
  integrity = observed_integrity(addr, data)
  if addr == 0x1A0:
    return ("wheel_speed_raw_candidate", str(int.from_bytes(data[:3], "big")), integrity)
  if addr in (0x271, 0x1D0):
    return ("factory_frame_candidate", "", integrity)
  if addr in (0x207, 0x208):
    return ("button_candidate", "set=%d res=%d cancel=%d main_bit=%d ready_bit=%d" %
            (bool(data[0]&32), bool(data[0]&64), bool(data[0]&16),
             bool(data[0]&128), bool(data[1]&2)), integrity)
  if addr == 0xA1:
    return ("brake_candidate", str(int(bool(data[0]&32))), integrity)
  if addr == 0xA4:
    raw = ((data[1]&3)<<10) | (data[2]<<2) | (data[3]>>6)
    return ("driver_torque_candidate", str(raw-4096 if raw&2048 else raw), integrity)
  if addr == 0x277:
    return ("gas_raw_candidate", str((data[1]<<8)|data[2]), integrity)
  if addr == 0x274:
    return ("camera_lkas_hud", "set=%d engaged=%d lda_off=%d aeb=%d" %
            (bool(data[2]&8), bool(data[3]&64), bool(data[1]&32),
             bool(data[2]&128)), integrity)
  return ("lkc_button_candidate", str(int(bool(data[4]&8))), integrity)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("logs", nargs="+", type=Path)
  parser.add_argument("-o", "--output", required=True, type=Path)
  args = parser.parse_args()
  from tools.lib.logreader import LogReader
  counts = Counter()
  errors = 0
  with args.output.open("w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=FIELDS)
    w.writeheader()
    for path in args.logs:
      print("Reading", path, flush=True)
      try:
        for event in LogReader(str(path), sort_by_time=True, only_union_types=True):
          kind = event.which()
          if kind in ("can", "sendcan"):
            for frame in getattr(event, kind):
              addr = int(frame.address)
              if addr not in ADDRS:
                continue
              bus = int(frame.src)
              data = bytes(frame.dat)
              candidate, value, integrity = describe(bus, addr, data)
              counts[(kind, bus, hex(addr), integrity)] += 1
              w.writerow(dict(file=str(path), mono_ns=event.logMonoTime, event=kind,
                              bus=bus, address=hex(addr), dlc=len(data), data=data.hex(),
                              candidate=candidate, value=value, integrity=integrity))
          elif kind == "carState":
            cs = event.carState
            w.writerow(dict(file=str(path), mono_ns=event.logMonoTime, event=kind,
                            candidate="host_state_NOT_ground_truth",
                            value="enabled=%d available=%d brake=%d gas=%d steerPressed=%d vEgo=%.3f" %
                            (cs.cruiseState.enabled, cs.cruiseState.available, cs.brakePressed,
                             cs.gasPressed, cs.steeringPressed, cs.vEgo),
                            integrity="host_only"))
      except Exception as exc:
        errors += 1
        print("READ ERROR", path, repr(exc), flush=True)
  for key, count in sorted(counts.items()):
    print(*key, count)
  print("CAN rows:", sum(counts.values()), "read errors:", errors)
  if not counts or errors:
    raise SystemExit("Incomplete evidence: inspect log inputs and read errors")
  print("Wrote", args.output, "(offline observations, NOT authorization)")


if __name__ == "__main__":
  main()
