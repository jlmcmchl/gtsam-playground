#!/usr/bin/env python3
"""Aggregate analyze.py CSV over seeds: mean ± half-range per scenario x noise x estimator.

Usage: aggregate.py SUMMARY_CSV
"""
import collections
import csv
import statistics as st
import sys

from analyze import BLACKOUT_COLS

EST = [("odom_only", "odometry alone"), ("wpilib_est", "WPILib estimator"), ("gtsam", "gtsam")]
NOISES = ["none", "gyro", "wheel", "wear", "azimuth", "carpet+", "carpet-", "quant", "all", "cam", "outlier", "slip", "collision"]
SCENARIOS = ["straight", "strafe", "spin", "stationary", "square", "mixed"]
COLS = [("pos_rms_cm", "rms cm"), ("pos_max_cm", "max cm"), ("hdg_max_deg", "hdg max°")]

d = collections.defaultdict(list)
skipped = []
seeds = set()
for r in csv.DictReader(open(sys.argv[1])):
    scenario, rest = r["run"].split("_", 1)
    noise, seed = rest.rsplit("_", 1)
    seeds.add(seed)
    if r["n"] == "0":
        skipped.append(f"{r['run']} {r['estimator']}")
        continue
    d[(scenario, noise, r["estimator"])].append(r)
# Settings not in the lists above still get rows/sections, after the known ones
for sc, nz, _ in d:
    if sc not in SCENARIOS:
        SCENARIOS.append(sc)
    if nz not in NOISES:
        NOISES.append(nz)
# Blackout sweeps (SIM_BLACKOUT) also get the blackout columns (see analyze.py)
if any(r.get(BLACKOUT_COLS[0]) for rows in d.values() for r in rows):
    COLS += [(c, c.removesuffix("_cm").removesuffix("_deg").replace("_", " ")
              + (" deg" if c.endswith("_deg") else " cm")) for c in BLACKOUT_COLS]
if skipped:
    print(f"WARNING: skipped {len(skipped)} rows with no samples: " + ", ".join(skipped), file=sys.stderr)


def cell(rows, col):
    xs = [float(r[col]) for r in rows if r.get(col)]
    if not xs:
        return "-"
    short = f" ({len(xs)}/{len(seeds)} seeds)" if len(xs) < len(seeds) else ""
    return f"{st.mean(xs):.2f} ± {(max(xs) - min(xs)) / 2:.2f}{short}"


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
