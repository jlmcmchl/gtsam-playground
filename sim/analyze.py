#!/usr/bin/env python3
"""Score pose estimates in sim wpilogs against ground truth.

Usage: analyze.py LOG [LOG ...]   (prints one row per log; --csv for CSV)

Compares at the odometry timestamps (truth is logged at the same times):
  odom_only       dead-reckoned odometry from the true start pose
  wpilib_est      WPILib SwerveDrivePoseEstimator fed photon estimates
  optimized_pose  gtsam-node output
Reads logs with the wpilog2json CLI; structs are decoded here from raw bytes.

Runs with SIM_BLACKOUT also get, per estimator, over the blackout windows (cm / deg):
  grow_mean/max   drift during a blackout: |e_end - e_start|, where e is the position error
                  vector at the last estimate before the blackout starts and before it ends.
                  For odom_only this is the odometry drift over that window alone.
  hdg_grow_max    the same for heading error (deg, wrapped), worst window
  end_mean/max    |e_end|, the absolute error at the end of the blackout (start error + growth)
  jump_max        largest step in the error vector between consecutive estimates from the last
                  dark estimate to 0.5 s after the blackout ends (the reacquisition correction)
  overshoot_max   how far |e| rises above |e_end| within 0.5 s after the end (0 if it only
                  falls), worst window. Includes dead reckoning until the first post-blackout
                  frame arrives (50-100 ms, about 1-2 cm here); more than that means the
                  correction made the estimate worse before it got better
  settled_mean    |e| at the last estimate within 0.5 s after the end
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
# Robot.java sets it every RUN loop, but NT drops repeated values, so the log has true at each
# blackout start and false at each end. load() ignores a repeated true anyway.
BLACKOUT = "NT:/sim/blackout"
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
            w = series["windows"]
            if r["value"]:
                if not w or w[-1][1] is not None:
                    w.append((t, None))
            elif w and w[-1][1] is None:
                w[-1] = (w[-1][0], t)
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


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def blackout_metrics(est, truth, windows):
    """Per-window drift, end error, reacquisition jump and settled error; see the module doc."""
    err = sorted(
        (t, (x - truth[t][0], y - truth[t][1], _wrap(h - truth[t][2])))
        for t, (x, y, h) in est.items()
        if t in truth
    )
    grow, hdg_grow, end_err, jump, overshoot, settled = [], [], [], [], [], []
    for start, end in windows:
        if end is None:  # still dark when the log ended
            continue
        pre = [e for t, e in err if t < start]
        before = [e for t, e in err if t < end]
        after = [e for t, e in err if end <= t <= end + JUMP_WINDOW_US]
        if not pre or not after:
            continue
        e0, e1 = pre[-1], before[-1]
        grow.append(math.hypot(e1[0] - e0[0], e1[1] - e0[1]))
        hdg_grow.append(abs(_wrap(e1[2] - e0[2])))
        end_err.append(math.hypot(e1[0], e1[1]))
        settled.append(math.hypot(after[-1][0], after[-1][1]))
        overshoot.append(
            max(0.0, max(math.hypot(e[0], e[1]) for e in after) - end_err[-1])
        )
        seq = [e1, *after]
        jump.append(
            max(
                math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in itertools.pairwise(seq)
            )
        )
    if not grow:
        return {}
    return {
        "grow_mean_cm": sum(grow) / len(grow) * 100,
        "grow_max_cm": max(grow) * 100,
        "hdg_grow_max_deg": math.degrees(max(hdg_grow)),
        "end_mean_cm": sum(end_err) / len(end_err) * 100,
        "end_max_cm": max(end_err) * 100,
        "jump_max_cm": max(jump) * 100,
        "overshoot_max_cm": max(overshoot) * 100,
        "settled_mean_cm": sum(settled) / len(settled) * 100,
    }


BLACKOUT_COLS = [
    "grow_mean_cm",
    "grow_max_cm",
    "hdg_grow_max_deg",
    "end_mean_cm",
    "end_max_cm",
    "jump_max_cm",
    "overshoot_max_cm",
    "settled_mean_cm",
]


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
                        f"  blackout grow mean {b['grow_mean_cm']:.2f} max {b['grow_max_cm']:.2f}"
                        f" (hdg {b['hdg_grow_max_deg']:.2f} deg) end {b['end_mean_cm']:.2f}"
                        f" jump {b['jump_max_cm']:.2f} overshoot {b['overshoot_max_cm']:.2f} settled {b['settled_mean_cm']:.2f} cm"
                        if b
                        else ""
                    )
                )


def _check():
    """Self-check of blackout_metrics and the window parsing on synthetic traces."""
    truth = {t: (0.0, 0.0, 0.0) for t in range(0, 4_000_000, 100_000)}
    # Blackout 1.0-2.0 s: error grows 0 -> 9 cm by the last dark sample, snaps to 0 at 2.1 s
    est = {
        t: ((0.1 * min(max(t - 1e6, 0), 1e6) / 1e6) if t < 2_100_000 else 0.0, 0.0, 0.0)
        for t in truth
    }
    b = blackout_metrics(est, truth, [(1_000_000, 2_000_000), (3_900_000, None)])
    assert abs(b["grow_max_cm"] - 9.0) < 1e-9 and abs(b["end_max_cm"] - 9.0) < 1e-9, b
    assert abs(b["jump_max_cm"] - 10.0) < 1e-9 and b["settled_mean_cm"] == 0.0, b
    # still dead-reckoning at the 2.0 s estimate (first frame lands at 2.1 s): 9 -> 10 cm
    assert abs(b["overshoot_max_cm"] - 1.0) < 1e-9, b

    # Reacquisition that swings the error from 10 cm through -15 cm before settling to 0
    est[2_100_000] = (-0.15, 0.0, 0.0)
    b = blackout_metrics(est, truth, [(1_000_000, 2_000_000)])
    assert (
        abs(b["overshoot_max_cm"] - 6.0) < 1e-9 and abs(b["jump_max_cm"] - 25.0) < 1e-9
    ), b

    # A constant 20 cm / 5 deg offset that doesn't change in the blackout: no drift, 20 cm at the end
    est = {t: (0.2, 0.0, math.radians(5)) for t in truth}
    b = blackout_metrics(est, truth, [(1_000_000, 2_000_000)])
    assert abs(b["grow_max_cm"]) < 1e-9 and abs(b["end_max_cm"] - 20.0) < 1e-9, b
    assert abs(b["hdg_grow_max_deg"]) < 1e-9, b

    # Error that shrinks in the blackout (20 cm -> 5 cm in x) is 15 cm of drift, not 5;
    # heading error crossing +-180 deg (179 -> -179) is 2 deg, not 358
    est = {
        t: (0.2 if t < 1e6 else 0.05, 0.0, math.radians(179 if t < 1e6 else -179))
        for t in truth
    }
    b = blackout_metrics(est, truth, [(1_000_000, 2_000_000)])
    assert abs(b["grow_max_cm"] - 15.0) < 1e-9 and abs(b["end_max_cm"] - 5.0) < 1e-9, b
    assert abs(b["hdg_grow_max_deg"] - 2.0) < 1e-9, b

    # /sim/blackout with repeated values parses to the same windows as on-change logging
    rows = [
        (0.5, False),
        (1.0, True),
        (1.02, True),
        (2.0, False),
        (2.02, False),
        (3.0, True),
    ]
    out = "\n".join(json.dumps({"name": BLACKOUT, "t": t, "value": v}) for t, v in rows)
    real_run = subprocess.run
    subprocess.run = lambda *a, **k: subprocess.CompletedProcess(a, 0, stdout=out)
    try:
        w = load("synthetic")["windows"]
    finally:
        subprocess.run = real_run
    assert w == [(1_000_000, 2_000_000), (3_000_000, None)], w
    print("ok")


if __name__ == "__main__":
    if "--check" in sys.argv:
        _check()
        sys.exit()
    main()
