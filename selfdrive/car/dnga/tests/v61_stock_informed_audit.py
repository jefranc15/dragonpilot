#!/usr/bin/env python3
"""Read-only comparison of aligned V6.0/stock ACC observations.

Inputs are decoded CSV observations, never commands. No CAN I/O or runtime
controller imports. Freshness limits are audit filters, not safety thresholds.
"""
import argparse
import csv
import json
import math


def number(row, key):
  try:
    value = float(row[key])
    return value if math.isfinite(value) else None
  except (KeyError, TypeError, ValueError):
    return None


def bit(row, key):
  value = str(row.get(key, '')).strip().lower()
  if value in ('1', 'true'):
    return True
  if value in ('0', 'false'):
    return False
  return None


def fresh(row, key, limit):
  age = number(row, key)
  return age is not None and 0 <= age <= limit


def mode(row, prefix):
  values = [bit(row, prefix + k) for k in ('enabled', 'is_accel', 'is_decel')]
  if None in values:
    return 'UNKNOWN'
  enabled, accel, decel = values
  if accel and decel:
    return 'CONFLICT'
  if not enabled:
    return 'INACTIVE'
  return 'ACCEL' if accel else 'DECEL' if decel else 'NEUTRAL'


def audit(rows, max_age_s=0.15):
  if not math.isfinite(max_age_s) or max_age_s < 0:
    raise ValueError('invalid audit age')
  counts, findings = {}, []
  last_t = None
  for row in rows:
    t = number(row, 't')
    if t is None or (last_t is not None and t <= last_t):
      raise ValueError('timestamps must be finite and strictly increasing')
    last_t = t
    camera = mode(row, 'camera_') if fresh(row, 'camera_age_s', max_age_s) else 'UNKNOWN'
    op = mode(row, 'op_') if fresh(row, 'op_age_s', max_age_s) else 'UNKNOWN'
    feedback = bit(row, 'feedback_brake_active') if fresh(row, 'feedback_age_s', max_age_s) else None
    override = bit(row, 'driver_override')
    if 'UNKNOWN' in (camera, op) or feedback is None or override is None:
      label = 'INSUFFICIENT_EVIDENCE'
    elif override:
      label = 'DRIVER_OVERRIDE'
    elif 'CONFLICT' in (camera, op):
      label = 'CONTRADICTORY_MODE_BITS'
    elif op == 'ACCEL' and feedback:
      label = 'OP_ACCEL_WITH_BRAKE_PROXY'
    elif {camera, op} == {'ACCEL', 'DECEL'}:
      label = 'OP_CAMERA_MODE_DISAGREEMENT'
    elif camera != op:
      label = 'DIFFERENT_MODE'
    else:
      label = 'MATCHING_MODE_NOT_VALIDATED'
    counts[label] = counts.get(label, 0) + 1
    if label in ('OP_ACCEL_WITH_BRAKE_PROXY', 'OP_CAMERA_MODE_DISAGREEMENT', 'CONTRADICTORY_MODE_BITS'):
      findings.append({'t': t, 'kind': label, 'camera_mode': camera, 'op_mode': op,
                       'brake_proxy_active': feedback, 'rpm': number(row, 'rpm'),
                       'a_ego': number(row, 'a_ego')})
  return {'samples': sum(counts.values()), 'counts': counts, 'findings': findings,
          'limitations': 'Observation only. Camera request is not ECU acknowledgement; '
                         'brake proxy is not measured brake torque. Counts are samples, '
                         'not independent incidents. No output authorizes actuation.'}


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('csv_path', help='Aligned decoded observations; see module documentation')
  args = parser.parse_args()
  with open(args.csv_path, newline='') as f:
    print(json.dumps(audit(csv.DictReader(f)), indent=2, allow_nan=False))


if __name__ == '__main__':
  main()
