#!/usr/bin/env python3
"""Score pose estimates in sim wpilogs against ground truth.

Usage: analyze.py LOG [LOG ...]   (prints one row per log; --csv for CSV)

Compares at the odometry timestamps (truth is logged at the same times):
  odom_only       dead-reckoned odometry from the true start pose
  wpilib_est      WPILib SwerveDrivePoseEstimator fed photon estimates
  optimized_pose  gtsam-node output
Reads logs with the wpilog2json CLI; structs are decoded here from raw bytes.
"""

import json
import math
import os
import struct
import subprocess
import sys

TOPICS = {
    "truth": "NT:/sim/truth",
    "odom_only": "NT:/sim/odom_only",
    "wpilib_est": "NT:/sim/wpilib_est",
    "gtsam": "NT:/gtsam_meme/output/optimized_pose",
}


def decode(value):
    b = bytes.fromhex(value)
    if len(b) == 24:  # Pose2d: x y theta
        return struct.unpack("<3d", b)
    x, y, _z, w, qx, qy, qz = struct.unpack("<7d", b)  # Pose3d
    return x, y, math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def load(log):
    args = ["wpilog2json", "read", log]
    for t in TOPICS.values():
        args += ["-e", t]
    out = subprocess.run(args, capture_output=True, text=True, check=True).stdout
    names = {v: k for k, v in TOPICS.items()}
    series = {k: {} for k in TOPICS}
    for line in out.splitlines():
        r = json.loads(line)
        # key by microseconds so the same timestamp matches across topics
        series[names[r["name"]]][round(r["t"] * 1e6)] = decode(r["value"])
    return series


def score(est, truth):
    pos, hdg = [], []
    unmatched = 0
    for t, (x, y, h) in est.items():
        if t not in truth:
            unmatched += 1
            continue
        X, Y, H = truth[t]
        pos.append(math.hypot(x - X, y - Y))
        hdg.append(abs((h - H + math.pi) % (2 * math.pi) - math.pi))
    if not pos:
        return {"n": 0, "unmatched": unmatched}
    rms = math.sqrt(sum(e * e for e in pos) / len(pos))
    return {
        "n": len(pos),
        "pos_rms_cm": rms * 100,
        "pos_max_cm": max(pos) * 100,
        "pos_final_cm": pos[-1] * 100,
        "hdg_max_deg": math.degrees(max(hdg)),
        "hdg_final_deg": math.degrees(hdg[-1]),
        "unmatched": unmatched,
    }


def main():
    logs = [a for a in sys.argv[1:] if not a.startswith("--")]
    csv = "--csv" in sys.argv
    if csv:
        print(
            "run,estimator,n,pos_rms_cm,pos_max_cm,pos_final_cm,hdg_max_deg,hdg_final_deg,unmatched"
        )
    for log in logs:
        run = os.path.basename(log).removesuffix(".wpilog")
        s = load(log)
        for est in ("odom_only", "wpilib_est", "gtsam"):
            r = score(s[est], s["truth"])
            if r["n"] == 0:
                print(
                    f"{run},{est},0,,,,,,{r['unmatched']}"
                    if csv
                    else f"{run:28s} {est:11s} no matching samples ({r['unmatched']} unmatched)"
                )
                continue
            if csv:
                print(
                    f"{run},{est},{r['n']},"
                    + ",".join(f"{r[k]:.3f}" for k in list(r)[1:-1])
                    + f",{r['unmatched']}"
                )
            else:
                print(
                    f"{run:28s} {est:11s} n={r['n']:5d}  pos rms {r['pos_rms_cm']:6.2f} max {r['pos_max_cm']:6.2f}"
                    f" final {r['pos_final_cm']:6.2f} cm   hdg max {r['hdg_max_deg']:5.2f} final {r['hdg_final_deg']:5.2f} deg"
                    f"  unmatched {r['unmatched']}"
                )


if __name__ == "__main__":
    main()
