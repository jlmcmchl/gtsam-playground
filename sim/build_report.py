#!/usr/bin/env python3
"""Build a self-contained HTML report for a sweep directory.

Usage: build_report.py SWEEP_DIR   (writes SWEEP_DIR/report.html)
       build_report.py SWEEP_DIR --base BASE_DIR --page PAGE.json --out FILE
         Comparison page: gtsam from BASE_DIR (same runs, other node or config) becomes a fourth, dashed
         series. PAGE.json gives title, intro (HTML), name, desc, baseName, baseDesc.
Needs SWEEP_DIR/summary.csv (from run_matrix.sh) and the .wpilog files.
"""
import csv
import subprocess
import json
import math
import os
import sys
from concurrent.futures import ThreadPoolExecutor

from analyze import load

HERE = os.path.dirname(os.path.abspath(__file__))
EST = ["odom_only", "wpilib_est", "gtsam"]
BIN_US = 100_000  # 10 Hz


def series(log):
    s = load(log)
    truth = s["truth"]
    t0 = min(truth)
    out = {"truth": [], **{e: [] for e in EST}}
    seen = set()
    for t in sorted(truth):
        b = (t - t0) // BIN_US
        if b in seen:
            continue
        seen.add(b)
        x, y, h = truth[t]
        out["truth"].append([round((t - t0) / 1e6, 2), round(x, 3), round(y, 3), round(h, 3)])
    for e in EST:
        seen = set()
        for t in sorted(s[e]):
            if t not in truth:
                continue
            b = (t - t0) // BIN_US
            if b in seen:
                continue
            seen.add(b)
            x, y, h = s[e][t]
            X, Y, H = truth[t]
            dh = abs((h - H + math.pi) % (2 * math.pi) - math.pi)
            out[e].append(
                [round((t - t0) / 1e6, 2), round(x, 3), round(y, 3),
                 round(math.hypot(x - X, y - Y) * 100, 2), round(math.degrees(dh), 2), round(h, 3)]
            )
    return out


def tag_layout(log):
    out = subprocess.run(["wpilog2json", "read", log, "-e", "NT:/gtsam_meme/input/tag_layout", "--limit", "1"],
                         capture_output=True, text=True, check=True).stdout
    lay = json.loads(json.loads(out)["value"])
    tags = []
    for t in lay["tags"]:
        tr, q = t["pose"]["translation"], t["pose"]["rotation"]["quaternion"]
        yaw = math.atan2(2 * (q["W"] * q["Z"] + q["X"] * q["Y"]), 1 - 2 * (q["Y"] ** 2 + q["Z"] ** 2))
        tags.append([t["ID"], round(tr["x"], 3), round(tr["y"], 3), round(yaw, 3)])
    return {"length": lay["field"]["length"], "width": lay["field"]["width"], "tags": tags}


def vision_config(d, run):
    """The vision={...} line the sim logs at startup (cameras, range, visible tags)."""
    try:
        for line in open(os.path.join(d, run + ".sim.txt")):
            if line.startswith("vision="):
                return json.loads(line[len("vision="):])
    except OSError:
        pass
    return {"mode": "full", "cameras": ["front", "back"], "rangeM": None, "tags": None}


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--base")
    ap.add_argument("--page")
    ap.add_argument("--out")
    a = ap.parse_args()
    d = a.dir
    summary = list(csv.DictReader(open(os.path.join(d, "summary.csv"))))
    runs = sorted({r["run"] for r in summary})
    with ThreadPoolExecutor(8) as ex:
        data = dict(zip(runs, ex.map(lambda r: series(os.path.join(d, r + ".wpilog")), runs)))
    payload = {"summary": summary, "runs": data, "field": tag_layout(os.path.join(d, runs[0] + ".wpilog")),
               "vision": vision_config(d, runs[0])}
    if a.base:
        base = [r for r in csv.DictReader(open(os.path.join(a.base, "summary.csv")))
                if r["estimator"] == "gtsam" and r["run"] in data]
        assert {r["run"] for r in base} == set(runs), "base sweep must contain every run"
        summary += [{**r, "estimator": "gtsam_base"} for r in base]
        with ThreadPoolExecutor(8) as ex:
            for r, s in zip(runs, ex.map(lambda r: series(os.path.join(a.base, r + ".wpilog")), runs)):
                data[r]["gtsam_base"] = s["gtsam"]
        payload["compare"] = json.load(open(a.page))
    html = open(os.path.join(HERE, "report_template.html")).read()
    html = html.replace("/*DATA*/null", json.dumps(payload, separators=(",", ":")))
    out = a.out or os.path.join(d, "report.html")
    open(out, "w").write(html)
    print(f"{out} ({os.path.getsize(out) / 1e6:.1f} MB, {len(runs)} runs)")


if __name__ == "__main__":
    main()
