#!/usr/bin/env python3
"""V6.1 offline OEM longitudinal replication experiment.

Run only on saved CSV captures, never on a vehicle-connected runtime.
CSV columns: t (seconds, monotonic), address (0x-prefixed or decimal),
bus (decimal), data (hexadecimal payload). Source is recorded camera bus 2;
candidate, if supplied, is an independently recorded offline candidate trace.
Without a candidate, compare an in-memory identity copy of the recorded trace.
No CAN, Panda, cereal, actuator, or controller imports. No wire output.
The V6.1 branch is read-only; this CSV audit remains a separate offline test.
"""
import argparse
import csv
import json
import math
import unittest
from collections import Counter
from dataclasses import dataclass

LONG_IDS = frozenset((0x271, 0x273))


@dataclass(frozen=True)
class Observation:
  t: float
  address: int
  data: bytes


def read_rows(rows, bus):
  observations = []
  previous_t = None
  for i, row in enumerate(rows, 2):
    try:
      address = int(str(row["address"]), 0)
      source_bus = int(row["bus"])
      if address not in LONG_IDS or source_bus != bus:
        continue
      t = float(row["t"])
      data = bytes.fromhex(row["data"])
      if not math.isfinite(t) or t < 0 or len(data) != 8:
        raise ValueError("invalid timestamp or payload length")
      if previous_t is not None and t < previous_t:
        raise ValueError("timestamps out of order")
    except (KeyError, ValueError, TypeError) as exc:
      raise ValueError("capture row {}: {}".format(i, exc)) from exc
    observations.append(Observation(t, address, data))
    previous_t = t
  return observations


def identity_shadow(observations):
  # Offline records only: preserve every byte and the original timestamp.
  return [Observation(x.t, x.address, bytes(x.data)) for x in observations]


def counts(observations):
  return {"0x{:03X}".format(a): n for a, n in
          sorted(Counter(x.address for x in observations).items())}


def compare(source, candidate, identity_only=False):
  missing = max(0, len(source) - len(candidate))
  extra = max(0, len(candidate) - len(source))
  mismatches = sum((a.address, a.data) != (b.address, b.data)
                   for a, b in zip(source, candidate))
  offsets = [b.t - a.t for a, b in zip(source, candidate)]
  complete = all(any(x.address == a for x in source) for a in LONG_IDS)
  return {
    "mode": "offline_identity_demo" if identity_only else "offline_trace_comparison",
    "source_counts": counts(source),
    "candidate_counts": counts(candidate),
    "both_longitudinal_ids_present": complete,
    "missing_tail_records": missing,
    "extra_tail_records": extra,
    "ordered_payload_mismatches": mismatches,
    "max_absolute_timestamp_difference_s": max(map(abs, offsets), default=None),
    "ordered_payload_match": complete and not (missing or extra or mismatches),
    "live_can_transmitted": False,
    "limitations": (
      "Identity demo is not independent validation. Ordered comparison does not "
      "establish checksum validity, freshness, clock alignment, ECU acceptance, "
      "or safe failure handling. No live vehicle use."
    ),
  }


def load(path, bus):
  with open(path, newline="") as f:
    return read_rows(csv.DictReader(f), bus)


class AuditTests(unittest.TestCase):
  def setUp(self):
    # Synthetic bytes, not vehicle commands.
    self.rows = [
      dict(t="0.0", address="0x271", bus="2", data="00" * 8),
      dict(t="0.1", address="0x273", bus="2", data="aa" * 8),
    ]
    self.source = read_rows(self.rows, 2)

  def test_identity(self):
    result = compare(self.source, identity_shadow(self.source), True)
    self.assertTrue(result["ordered_payload_match"])
    self.assertFalse(result["live_can_transmitted"])

  def test_modified_payload(self):
    other = [self.source[0], Observation(.1, 0x273, b"\x00" * 8)]
    self.assertFalse(compare(self.source, other)["ordered_payload_match"])

  def test_missing_record(self):
    self.assertEqual(compare(self.source, self.source[:1])["missing_tail_records"], 1)

  def test_extra_record(self):
    self.assertEqual(compare(self.source, self.source + self.source[:1])["extra_tail_records"], 1)

  def test_reordered(self):
    self.assertFalse(compare(self.source, list(reversed(self.source)))["ordered_payload_match"])

  def test_empty_capture(self):
    self.assertFalse(compare([], [])["ordered_payload_match"])

  def test_single_id(self):
    self.assertFalse(compare(self.source[:1], self.source[:1])["ordered_payload_match"])

  def test_wrong_bus(self):
    self.assertEqual(read_rows(self.rows, 0), [])

  def test_bad_length(self):
    rows = [dict(self.rows[0], data="00")]
    with self.assertRaises(ValueError):
      read_rows(rows, 2)

  def test_time_order(self):
    with self.assertRaises(ValueError):
      read_rows(list(reversed(self.rows)), 2)

  def test_nonfinite_time(self):
    with self.assertRaises(ValueError):
      read_rows([dict(self.rows[0], t="nan")], 2)

  def test_timing_report(self):
    other = [Observation(x.t + .01, x.address, x.data) for x in self.source]
    self.assertAlmostEqual(compare(self.source, other)["max_absolute_timestamp_difference_s"], .01)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("source", nargs="?", help="saved OEM camera CSV")
  parser.add_argument("--candidate", help="independent offline candidate CSV")
  parser.add_argument("--candidate-bus", type=int, default=0)
  parser.add_argument("--self-test", action="store_true")
  args = parser.parse_args()
  if args.self_test:
    result = unittest.TextTestRunner(verbosity=2).run(
      unittest.defaultTestLoader.loadTestsFromTestCase(AuditTests))
    return 0 if result.wasSuccessful() else 1
  if not args.source:
    parser.error("source CSV or --self-test is required")
  source = load(args.source, 2)
  candidate = load(args.candidate, args.candidate_bus) if args.candidate else identity_shadow(source)
  result = compare(source, candidate, args.candidate is None)
  print(json.dumps(result, indent=2))
  return 0 if result["ordered_payload_match"] else 1


if __name__ == "__main__":
  raise SystemExit(main())
