#!/usr/bin/env python3
"""Export V6.3 and earlier joined controller/ECU observations from rlogs.

The full-rate sent/received CAN remains in each rlog.  This exporter extracts
the compact V62_R4_ECU_FEEDBACK JSON summaries emitted by CarController and
writes one JSON object per line without interpreting raw torque as a calibrated
physical quantity. R3 records remain accepted for before/after comparison.
"""
import argparse
import json
from pathlib import Path
import sys


REPO_ROOT = Path(__file__).resolve().parents[4]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))


PREFIX = "V63_ECU_FEEDBACK "
V62_PREFIX = "V62_R4_ECU_FEEDBACK "
LEGACY_PREFIX = "V62_R3_ECU_FEEDBACK "


def parse_log_record(record):
  """Return the embedded diagnostic dictionary, or None for another log."""
  try:
    outer = json.loads(str(record))
    message = str(outer.get("msg", ""))
    for prefix in (PREFIX, V62_PREFIX, LEGACY_PREFIX):
      if prefix in message:
        return json.loads(message.split(prefix, 1)[1])
    return None
  except (TypeError, ValueError, json.JSONDecodeError):
    return None


def input_logs(paths):
  for raw_path in paths:
    path = Path(raw_path)
    if path.is_dir():
      for log_path in sorted(path.rglob("rlog.bz2")):
        yield log_path
    else:
      yield path


def export(log_paths, output):
  from tools.lib.logreader import LogReader

  count = 0
  output = Path(output)
  with output.open("w", encoding="utf-8") as stream:
    for log_path in input_logs(log_paths):
      for event in LogReader(str(log_path)):
        if event.which() != "logMessage":
          continue
        observation = parse_log_record(event.logMessage)
        if observation is None:
          continue
        observation["log_mono_time_ns"] = int(event.logMonoTime)
        observation["source_log"] = str(log_path)
        stream.write(json.dumps(observation, sort_keys=True, separators=(",", ":")) + "\n")
        count += 1
  return count


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("logs", nargs="+", help="rlog.bz2 files or directories containing them")
  parser.add_argument("--out", required=True, type=Path, help="output JSONL path")
  args = parser.parse_args()
  count = export(args.logs, args.out)
  print("exported {} V6.3-compatible observations to {}".format(count, args.out))


if __name__ == "__main__":
  main()

