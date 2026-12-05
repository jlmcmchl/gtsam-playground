#!/usr/bin/env python3
"""Aggregate analyze.py CSV over seeds: mean ± half-range per scenario x noise x estimator.

Usage: aggregate.py SUMMARY_CSV
"""
import collections
import csv
import statistics as st
import sys

EST = [("odom_only", "odometry alone"), ("wpilib_est", "WPILib estimator"), ("gtsam", "gtsam")]
NOISES = ["none", "gyro", "wheel", "wear", "azimuth", "carpet+", "carpet-", "quant", "all", "cam"]
SCENARIOS = ["straight", "strafe", "spin", "stationary", "square", "mixed"]
COLS = [("pos_rms_cm", "rms cm"), ("pos_max_cm", "max cm"), ("hdg_max_deg", "hdg max°")]

d = collections.defaultdict(list)
for r in csv.DictReader(open(sys.argv[1])):
    if r["n"] == "0":
        continue
    scenario, rest = r["run"].split("_", 1)
    noise = rest.rsplit("_", 1)[0]  # drop _s<seed>
    d[(scenario, noise, r["estimator"])].append(r)


def cell(rows, col):
    xs = [float(r[col]) for r in rows]
    return f"{st.mean(xs):.2f} ± {(max(xs) - min(xs)) / 2:.2f}" if xs else "-"


print("Mean ± half-range over seeds.\n")
for sc in SCENARIOS:
    print(f"### {sc}\n")
    head = ["noise"] + [f"{name} {c}" for _, name in EST for _, c in COLS]
    print("| " + " | ".join(head) + " |")
    print("|" + "---|" * len(head))
    for nz in NOISES:
        cells = [cell(d[(sc, nz, e)], col) for e, _ in EST for col, _ in COLS]
        print(f"| {nz} | " + " | ".join(cells) + " |")
    print()
