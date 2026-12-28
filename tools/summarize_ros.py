#!/usr/bin/env python3
"""Summarize the independent ROS metrics log without counting RUNNING rows as flights."""
import argparse
import csv
import math
from collections import defaultdict


def aggregate(stream):
    """Keep incomplete runs visible and use arrival-only timing statistics."""
    source = csv.DictReader(stream)
    required = {"variant", "seed", "event", "elapsed_s", "p95_ms", "rmse_m", "hit_samples"}
    if not required.issubset(source.fieldnames or ()):
        raise ValueError("Expected the ROS metrics schema, not a replay or SO3 CSV")
    groups = defaultdict(list)
    for row in source:
        if row["event"] in ("ARRIVED", "STOPPED", "TIMEOUT", "REPLACED", "SHUTDOWN"):
            groups[(row["variant"], row["seed"])].append(row)
    return groups


def mean(rows, key):
    """Drop negative sentinel values for missing measurements."""
    values = [float(r[key]) for r in rows]
    values = [x for x in values if x >= 0 and math.isfinite(x)]
    return "%.4f" % (sum(values)/len(values)) if values else "n/a"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", default="/tmp/hw9_phase5.csv")
    args = parser.parse_args()
    with open(args.csv, newline="") as stream:
        groups = aggregate(stream)
    if not groups:
        raise SystemExit("No completed ROS runs found")
    print("| Mode | Seed | Arrived | Stopped | Timeout | Interrupted | Mean arrival (s) | Mean run P95 (ms) | Mean RMSE (m) |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|---:|")
    for (mode, seed), rows in sorted(groups.items()):
        arrived = [r for r in rows if r["event"] == "ARRIVED"]
        events = [r["event"] for r in rows]
        print("| %s | %s | %d | %d | %d | %d | %s | %s | %s |" % (
            mode, seed, len(arrived), events.count("STOPPED"), events.count("TIMEOUT"),
            events.count("REPLACED")+events.count("SHUTDOWN"), mean(arrived, "elapsed_s"),
            mean(arrived, "p95_ms"), mean(arrived, "rmse_m")))


if __name__ == "__main__":
    main()
