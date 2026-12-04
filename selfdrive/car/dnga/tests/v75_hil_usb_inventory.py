#!/usr/bin/env python3
"""Isolated USB-only Panda inventory. NOT a CAN or closed-loop HIL test.

Prerequisite: physically remove every vehicle/ECU CAN and harness connection.
Use an idle maintenance host; do not run alongside boardd. No CAN sends,
safety-mode changes, heartbeat writes, reset, firmware flash or bus setup.
"""
import hashlib
import json
import time

from panda import Panda


def main():
  devices = Panda.list()
  if len(devices) != 1:
    raise SystemExit("Expected exactly one physically isolated Panda; found %d" % len(devices))
  panda = Panda(serial=devices[0], claim=False)
  try:
    if panda.bootstub:
      raise SystemExit("Panda in bootstub; no flash or recovery attempted")
    report = {
      "stage": "USB-only hardware inventory",
      "hardware_type_hex": panda.get_type().hex(),
      "firmware_version": panda.get_version(),
      "firmware_signature_sha256": hashlib.sha256(panda.get_signature()).hexdigest(),
      "packet_versions": list(panda.get_packets_versions()),
      "health_samples": [],
      "can_test_executed": False,
      "hil_executed": False,
      "road_authorized": False,
    }
    for index in range(3):
      report["health_samples"].append(panda.health())
      if index < 2:
        time.sleep(1)
    print("=== HIL-1 USB REPORT ===")
    print(json.dumps(report, indent=2, sort_keys=True))
  finally:
    panda.close()


if __name__ == "__main__":
  main()
