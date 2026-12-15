"""Retrospective V10 phase observer. JSONL in, audit findings out; no actuation."""
import argparse
import json
import math
from collections import Counter
from statistics import median

PHASES = {'READY', 'BRAKING', 'RELEASE', 'LEGACY_SNG', 'DISABLED', 'OVERRIDE'}


def num(x):
    return type(x) in (float, int) and math.isfinite(x)


def fresh(fb, key):
    age = fb.get('ages', {}).get(key)
    return num(age) and 0 <= age <= 25


def audit(rows):
    counts, transitions, gaps, last = Counter(), Counter(), {}, {}
    for row in rows:
        if not isinstance(row, dict) or row.get('diagnostic_schema') != 4:
            counts['unsupported'] += 1
            continue
        source, t = row.get('source_log'), row.get('log_mono_time_ns')
        if not isinstance(source, str) or not source or type(t) is not int:
            counts['missing_provenance'] += 1
            continue
        phase = row.get('v62_phase')
        if phase not in PHASES:
            counts['unknown_phase'] += 1
            continue
        prev = last.get(source)
        if prev and t <= prev[0]:
            counts['nonmonotonic'] += 1
            continue
        last[source] = (t, phase)
        counts['observed_' + phase] += 1
        if prev and t - prev[0] <= 500_000_000 and prev[1] != phase:
            transitions[prev[1] + ' -> ' + phase] += 1
        elif prev and t - prev[0] > 500_000_000:
            counts['sampling_gap'] += 1
        op = row.get('op')
        if not isinstance(op, (list, tuple)) or len(op) != 7 or op[0] is not True:
            counts['disabled_or_missing_command'] += 1
            continue
        if row.get('driver_brake_pressed') is not False or row.get('driver_gas_pressed') is not False:
            counts['override_or_unknown'] += 1
            continue
        if phase not in ('READY', 'BRAKING', 'RELEASE'):
            continue
        prefix = phase + ':'
        counts[prefix + 'eligible'] += 1
        v, target = row.get('v_ego'), op[6]
        if num(v) and num(target) and min(v, target) >= 0:
            gaps.setdefault(phase, []).append((v-target)*3.6)
        fb = row.get('hybrid_feedback')
        if not isinstance(fb, dict) or not isinstance(fb.get('ages'), dict):
            counts[prefix + 'missing_feedback'] += 1
            continue
        b, f, torque = (fb.get(k) for k in ('brake_request', 'friction', 'torque_actual'))
        if fresh(fb, '275') and fresh(fb, '08c') and num(b) and num(f):
            counts[prefix + 'valid_brake_feedback'] += 1
            if (b < -100 or f > 0) and op[1] is True:
                counts[prefix + 'accel_flag_with_brake_proxy'] += 1
        else:
            counts[prefix + 'missing_brake_feedback'] += 1
        if fresh(fb, '2c9') and fresh(fb, '08c') and num(torque) and num(f):
            counts[prefix + 'valid_overlap_feedback'] += 1
            if torque > 0 and f > 0:
                counts[prefix + 'raw_positive_torque_friction'] += 1
        else:
            counts[prefix + 'missing_overlap_feedback'] += 1
    return {'counts': dict(counts), 'transitions': dict(transitions),
            'gaps': {k: {'n': len(v), 'median_kph': median(v)} for k,v in gaps.items()},
            'scope': 'sample observations only; not physical torque, closed-loop replay or actuator validation'}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('jsonl')
    args = p.parse_args()
    with open(args.jsonl, encoding='utf-8') as f:
        print(json.dumps(audit(json.loads(line) for line in f if line.strip()), indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
