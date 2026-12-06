#!/usr/bin/env python3
"""Score pose estimates in sim wpilogs against ground truth.

Usage: analyze.py LOG [LOG ...]   (prints one row per log; --csv for CSV)

Compares at the odometry timestamps (truth is logged at the same times):
  odom_only       dead-reckoned odometry from the true start pose
  wpilib_est      WPILib SwerveDrivePoseEstimator fed photon estimates
  optimized_pose  gtsam-node output
Reads logs with the wpilog2json CLI; structs are decoded here from raw bytes.

Runs with SIM_BLACKOUT also get, per estimator: position error at the end of each blackout
(mean and worst over windows) and the reacquisition jump, the largest step in the error vector
between consecutive estimates from the end of a blackout to 0.5 s after it, and the error left
0.5 s after (mean over windows).
"""

import itertools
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
BLACKOUT = "NT:/sim/blackout"  # logged on change only
JUMP_WINDOW_US = 500_000


def decode(value):
    b = bytes.fromhex(value)
    if len(b) == 24:  # Pose2d: x y theta
        return struct.unpack("<3d", b)
    x, y, _z, w, qx, qy, qz = struct.unpack("<7d", b)  # Pose3d
    return x, y, math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def load(log):
    args = ["wpilog2json", "read", log]
    for t in [*TOPICS.values(), BLACKOUT]:
        args += ["-e", t]
    out = subprocess.run(args, capture_output=True, text=True, check=True).stdout
    names = {v: k for k, v in TOPICS.items()}
    series = {k: {} for k in TOPICS}
    series["windows"] = []  # (start, end) in µs
    for line in out.splitlines():
        r = json.loads(line)
        if r["name"] == BLACKOUT:
            t = round(r["t"] * 1e6)
            if r["value"]:
                series["windows"].append((t, None))
            elif series["windows"] and series["windows"][-1][1] is None:
                series["windows"][-1] = (series["windows"][-1][0], t)
            continue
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


def blackout_metrics(est, truth, windows):
    """Drift at each blackout's end and the max error step within 0.5 s after it, in cm."""
    err = sorted(
        (t, (x - truth[t][0], y - truth[t][1]))
        for t, (x, y, _) in est.items()
        if t in truth
    )
    drift, jump, settled = [], [], []
    for _start, end in windows:
        if end is None:  # still dark when the log ended
            continue
        before = [e for t, e in err if t < end]
        after = [e for t, e in err if end <= t <= end + JUMP_WINDOW_US]
        if not before or not after:
            continue
        drift.append(math.hypot(*before[-1]))
        settled.append(math.hypot(*after[-1]))
        seq = [before[-1], *after]
        jump.append(
            max(
                math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in itertools.pairwise(seq)
            )
        )
    if not drift:
        return {}
    return {
        "drift_mean_cm": sum(drift) / len(drift) * 100,
        "drift_max_cm": max(drift) * 100,
        "jump_max_cm": max(jump) * 100,
        "settled_mean_cm": sum(settled) / len(settled) * 100,
    }


BLACKOUT_COLS = ["drift_mean_cm", "drift_max_cm", "jump_max_cm", "settled_mean_cm"]


def main():
    logs = [a for a in sys.argv[1:] if not a.startswith("--")]
    csv = "--csv" in sys.argv
    if csv:
        print(
            "run,estimator,n,pos_rms_cm,pos_max_cm,pos_final_cm,hdg_max_deg,hdg_final_deg,unmatched,"
            + ",".join(BLACKOUT_COLS)
        )
    for log in logs:
        run = os.path.basename(log).removesuffix(".wpilog")
        s = load(log)
        for est in ("odom_only", "wpilib_est", "gtsam"):
            r = score(s[est], s["truth"])
            b = blackout_metrics(s[est], s["truth"], s["windows"])
            bcsv = ",".join(f"{b[k]:.3f}" if b else "" for k in BLACKOUT_COLS)
            if r["n"] == 0:
                print(
                    f"{run},{est},0,,,,,,{r['unmatched']},{bcsv}"
                    if csv
                    else f"{run:28s} {est:11s} no matching samples ({r['unmatched']} unmatched)"
                )
                continue
            if csv:
                print(
                    f"{run},{est},{r['n']},"
                    + ",".join(f"{r[k]:.3f}" for k in list(r)[1:-1])
                    + f",{r['unmatched']},{bcsv}"
                )
            else:
                print(
                    f"{run:28s} {est:11s} n={r['n']:5d}  pos rms {r['pos_rms_cm']:6.2f} max {r['pos_max_cm']:6.2f}"
                    f" final {r['pos_final_cm']:6.2f} cm   hdg max {r['hdg_max_deg']:5.2f} final {r['hdg_final_deg']:5.2f} deg"
                    f"  unmatched {r['unmatched']}"
                    + (
                        f"  blackout drift mean {b['drift_mean_cm']:.2f} max {b['drift_max_cm']:.2f}"
                        f" jump {b['jump_max_cm']:.2f} settled {b['settled_mean_cm']:.2f} cm"
                        if b
                        else ""
                    )
                )


def _check():
    """Blackout 1.0-2.0 s; error grows 0->10 cm in it, snaps back to 0 at 2.1 s."""
    truth = {t: (0.0, 0.0, 0.0) for t in range(0, 3_000_000, 100_000)}
    est = {
        t: ((0.1 * min(max(t - 1e6, 0), 1e6) / 1e6) if t < 2_100_000 else 0.0, 0.0, 0.0)
        for t in truth
    }
    b = blackout_metrics(est, truth, [(1_000_000, 2_000_000), (2_900_000, None)])
    assert (
        abs(b["drift_max_cm"] - 9.0) < 1e-9 and abs(b["jump_max_cm"] - 10.0) < 1e-9
    ), b
    assert b["settled_mean_cm"] == 0.0, b


if __name__ == "__main__":
    if "--check" in sys.argv:
        _check()
        sys.exit()
    main()
