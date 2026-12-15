#!/usr/bin/env python3
"""R5C7 retrospective ECU feedback audit. Reads exported JSONL only.
No imports from the runtime controller, CAN transmission or actuator output.
Statistics are sampled observations, not native-rate duration or proof of torque.
"""
import argparse
import json
import math
import statistics
from collections import Counter, defaultdict


PHASES = ("READY", "BRAKING", "RELEASE")


def number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def fresh(feedback, name):
    age = feedback.get("ages", {}).get(name)
    return number(age) and 0 <= age <= 25


def audit(records):
    groups = defaultdict(lambda: {"counts": Counter(), "gaps": [], "rpm": []})
    last_time = {}
    bad = Counter()
    for row in records:
        if not isinstance(row, dict) or row.get("diagnostic_schema") != 4:
            bad["unsupported_record"] += 1
            continue
        src = row.get("source_log")
        stamp = row.get("log_mono_time_ns")
        if not isinstance(src, str) or not src or not isinstance(stamp, int):
            bad["missing_provenance"] += 1
            continue
        if src in last_time and stamp <= last_time[src]:
            bad["duplicate_or_out_of_order"] += 1
            continue
        last_time[src] = stamp
        phase = row.get("v62_phase")
        if phase not in PHASES:
            continue
        op = row.get("op")
        if not isinstance(op, (list, tuple)) or len(op) != 7 or op[0] is not True:
            bad["disabled_or_malformed_command"] += 1
            continue
        g = groups[(src, phase)]
        c = g["counts"]
        c["samples"] += 1
        if row.get("driver_brake_pressed") or row.get("driver_gas_pressed"):
            c["driver_override"] += 1
            continue
        c["non_override_samples"] += 1
        speed, target = row.get("v_ego"), op[6]
        if number(speed) and number(target) and speed >= 0 and target >= 0:
            g["gaps"].append((speed - target) * 3.6)
        if row.get("rpm_fresh") is True and number(row.get("rpm")):
            g["rpm"].append(row["rpm"])
        fb = row.get("hybrid_feedback")
        if not isinstance(fb, dict) or not isinstance(fb.get("ages"), dict):
            c["missing_feedback"] += 1
            continue
        brake, friction, torque = (fb.get(k) for k in ("brake_request", "friction", "torque_actual"))
        if fresh(fb, "275") and fresh(fb, "08c") and number(brake) and number(friction):
            c["brake_feedback_samples"] += 1
            if brake < -100 or friction > 0:
                c["brake_proxy_active"] += 1
                if op[1] is True:
                    c["accel_flag_with_brake_proxy"] += 1
        else:
            c["stale_or_missing_brake_feedback"] += 1
        if fresh(fb, "2c9") and number(torque):
            c["torque_samples"] += 1
            c["positive_raw_torque"] += int(torque > 0)
            if fresh(fb, "08c") and number(friction):
                c["torque_friction_samples"] += 1
                c["positive_torque_friction_overlap"] += int(torque > 0 and friction > 0)
        else:
            c["stale_or_missing_torque"] += 1
    results = []
    for (src, phase), g in sorted(groups.items()):
        results.append({
            "source_log": src, "phase": phase, "counts": dict(g["counts"]),
            "gap_sample_count": len(g["gaps"]),
            "median_gap_kph": statistics.median(g["gaps"]) if g["gaps"] else None,
            "rpm_sample_count": len(g["rpm"]),
            "max_rpm": max(g["rpm"]) if g["rpm"] else None,
        })
    return {"groups": results, "rejected": dict(bad),
            "limitations": "Sample-level only; raw torque is uncalibrated; no causal or safety conclusion."}


def self_test():
    row = {"diagnostic_schema": 4, "source_log": "fixture", "log_mono_time_ns": 1,
           "v62_phase": "BRAKING", "op": [True, False, True, 33, 0, 0, 10],
           "v_ego": 11, "rpm_fresh": True, "rpm": 2200,
           "hybrid_feedback": {"ages": {"275": 0, "08c": 0, "2c9": 0},
                               "brake_request": -500, "friction": 30, "torque_actual": 120}}
    r = audit([row, row])
    g = r["groups"][0]
    assert abs(g["median_gap_kph"] - 3.6) < 1e-9
    assert g["counts"]["positive_torque_friction_overlap"] == 1
    assert r["rejected"]["duplicate_or_out_of_order"] == 1
    stale = dict(row, hybrid_feedback=dict(row["hybrid_feedback"], ages={"275": 26, "08c": 26, "2c9": 26}))
    assert audit([stale])["groups"][0]["counts"].get("positive_torque_friction_overlap", 0) == 0
    override = dict(row, driver_brake_pressed=True)
    assert audit([override])["groups"][0]["counts"]["driver_override"] == 1
    assert audit([dict(row, diagnostic_schema=3)])["rejected"]["unsupported_record"] == 1
    print("R5C7 offline synthetic checks passed")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("jsonl", nargs="?")
    p.add_argument("--self-test", action="store_true")
    args = p.parse_args()
    if args.self_test:
        self_test()
        return
    if not args.jsonl:
        p.error("provide exported JSONL or --self-test")
    with open(args.jsonl, encoding="utf-8") as stream:
        records = (json.loads(line) for line in stream if line.strip())
        print(json.dumps(audit(records), indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
