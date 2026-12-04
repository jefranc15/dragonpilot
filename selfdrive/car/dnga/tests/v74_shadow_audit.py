#!/usr/bin/env python3
"""Offline audit of recorded V71 shadow messages in a ZIP of rlogs.

No CAN interface, no controller imports, no actuation. This is a text-record
audit, not native Cap'n Proto replay or a vehicle dynamics validation.
Counts describe sampled log messages, not unique brake events or duration.
"""
import argparse
import bz2
from collections import Counter
import json
import math
import re
import zipfile

RECORD = re.compile(rb'V71_OEM_FOLLOW_SHADOW ([^"\x00\r\n]+?) \(NOT TRANSMITTED\)')
FIELDS = re.compile(rb'([a-zA-Z_]+)=([^ ]+)')
NUMBERS = ("OEM_target", "hypothetical_turn_target", "OEM_brake",
           "hypothetical_brake", "OEM_pump", "hypothetical_pump")


def audit_bytes(raw):
  counts, modes, sources = Counter(), Counter(), Counter()
  max_weakening = 0.0
  for match in RECORD.finditer(raw):
    fields = {k.decode(): v.decode() for k, v in FIELDS.findall(match[1])}
    try:
      n = {key: float(fields[key]) for key in NUMBERS}
      if not all(math.isfinite(x) for x in n.values()):
        raise ValueError("nonfinite observation")
      if min(n.values()) < 0:
        raise ValueError("negative observation")
      mode, source = fields["mode"], fields["plan_source"]
      errors = int(fields["plan_errors"])
    except (KeyError, ValueError, UnicodeError):
      counts["malformed"] += 1
      continue
    counts["samples"] += 1
    modes[mode] += 1
    sources[source] += 1
    counts["plan_errors_nonzero"] += int(errors != 0)
    counts["changed_curve"] += int(n["OEM_target"] != n["hypothetical_turn_target"])
    a, b = n["OEM_brake"], n["hypothetical_brake"]
    if a > 0:
      counts["brake_positive"] += 1
      reduction = (a - b) / a
      counts["weaker"] += int(reduction > 0)
      counts["weaker_20pct"] += int(reduction > 0.20)
      max_weakening = max(max_weakening, reduction)
  return counts, modes, sources, max_weakening


def audit_zip(path):
  totals, modes, sources = Counter(), Counter(), Counter()
  segments = []
  worst = 0.0
  with zipfile.ZipFile(path) as archive:
    for member in archive.infolist():
      if member.is_dir() or not member.filename.endswith("/rlog.bz2"):
        continue
      with archive.open(member) as stream:
        counts, m, s, maximum = audit_bytes(bz2.decompress(stream.read()))
      totals.update(counts)
      modes.update(m)
      sources.update(s)
      worst = max(worst, maximum)
      segments.append({"segment": member.filename, "counts": dict(counts),
                       "max_weakening": maximum})
  if not segments:
    raise ValueError("archive contains no rlog.bz2 segments")
  return {"segments": segments, "totals": dict(totals), "modes": dict(modes),
          "sources": dict(sources), "max_weakening": worst,
          "method": "recorded shadow text only; no native event replay",
          "road_authorized": False}


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("archive")
  args = parser.parse_args()
  print(json.dumps(audit_zip(args.archive), indent=2, sort_keys=True))


if __name__ == "__main__":
  main()
