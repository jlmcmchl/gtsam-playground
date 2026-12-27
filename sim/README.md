# PhotonVision sim harness for gtsam-node

A headless WPILib 2027 robot sim (swerve drive, two simulated PhotonVision cameras) that feeds
gtsam-node over NT and logs truth, the WPILib pose estimator and gtsam's estimate for comparison.
Odometry error sources are switched with `SIM_NOISE`; see `CHECKLIST.md` for the model and results
and `FINDINGS.md` for a summary.

## Requirements
- WPILib 2027.0.0-alpha-8 installed under `~/wpilib/2027_alpha7` (its JDK is used by default).
- photonlib with the sim frame-timing fix, published to mavenLocal: build
  `jlmcmchl/photonvision` branch `fix/sim-frame-timing` with `./gradlew photon-lib:publishToMavenLocal`
  (version `dev-v2027.0.0-alpha-2-103-g8f7582c4`, pinned in `vendordeps/photonlib.json`).
  Stock photonlib renders frames 0-20 ms away from their timestamps.
- gtsam-node built at `../build/bin/gtsam-node` (override with `NODE=`).
- `wpilog2json` on PATH for the analysis scripts.
- GNU `timeout` (on macOS: `brew install coreutils`).

## Run
```sh
./run_matrix.sh logs/matrix                     # every scenario x noise setting
SCENARIOS=MIXED NOISES="none wear" JOBS=6 SIM_SPEED=2 ./run_matrix.sh logs/quick
SIM_VISION=limited ./run_matrix.sh logs/limited # one camera, 20 ft, hub tags only
SIM_BLACKOUT=3/3 ./run_matrix.sh logs/blackout  # 3 s vision, 3 s none, repeating
SIM_CAMERAS=3538 ./run_matrix.sh logs/3538     # 3538's 2026 robot: 4 cameras, 1280x800 (gtsam_sim_3538.json)
./build_report.py logs/matrix                   # logs/matrix/report.html
```
`SIM_CAMERAS=3538` uses team 3538's 2026 cameras (FRC2026 beta `VisionConstants`): four 1280x800,
92 degree diagonal FOV, their mounts, 0.25+-0.08 px corner noise and 35+-5 ms latency, at
`SIM_FPS` (default 50). photonlib holds each frame until the previous one's latency has passed, so
35 ms latency caps a camera at ~28.6 fps (3538's real cameras ran ~28.5); `SIM_LATENCY_MS=10`
lets it reach ~47 fps at `SIM_FPS=50` (the 20 ms robot loop is the hard cap).

Each run starts its own node on its own NT port (`GTSAM_NT_PORT`): run `i` of the sweep uses
`PORT_BASE + 2i` (`PORT_BASE` defaults to 20000). Sweeps running at the same time need
non-overlapping ranges. The runner refuses to start if any of its ports is already listening, and
each run checks its port again just before it starts its node, failing that run if the port has
been taken since (two sweeps that start at the same moment can still both get past a check).
Results go to `OUT/summary.csv` (per-run status in `OUT/runs.txt`); logs are git-ignored. The
runner refuses an `OUT` that already has logs (`FORCE=1` overrides) and exits non-zero if any run
failed, has estimates that don't line up with truth (`unmatched` column) or has no gtsam estimates.
SIGINT or SIGTERM to the runner stops the sweep and every node and sim it started (exit 130 or
143). From a wrapper that starts the runner as a background job of a non-interactive shell, send
SIGTERM: SIGINT is ignored there, and bash can't trap it.

Runs are repeatable per seed on the sim side, at any `SIM_SPEED`: the sim clock is held until the
node connects and is always paced (`SIM_SPEED`, default 1), every phase lasts a fixed sim time,
and photonlib's camera noise is seeded from `SIM_SEED`. The truth, odometry and WPILib estimate are
identical sample for sample. gtsam's still varies a little, because the node batches whatever NT
updates have arrived into each ISAM2 update, which depends on wall-clock timing: at `SIM_SPEED=1`
its RMS and max error repeat to 0.01 cm; at `SIM_SPEED=2` RMS can move by ~0.1 cm on the hardest
runs and its sample count by a few (e.g. 1596 vs 1600), and speed 1 and speed 2 runs differ by
about as much.

## Replay a run against another machine (`nt-replay`)
`nt-replay` (built with the node, `build/bin/nt-replay`) plays a sim wpilog's node inputs back
over NT in real time, as the NT server, so a node on any machine (e.g. the coprocessor) sees the
same inputs with the same timing. It records everything under the root table, node outputs
included, to a new wpilog.
```sh
build/bin/nt-replay logs/run.wpilog --port 5810 --out out/run.wpilog   # [--root /gtsam_meme] [--speed 1] [--start-delay 1] [--no-flush]
GTSAM_NT_PORT=5810 build/bin/gtsam-node cfg.json   # cfg "ntServerURI": the replaying machine
```
It waits for the first client, then sends every `<root>/**/input/*` value at its original arrival
time, stamped with its original timestamp (both shifted to now), one NT flush per sim tick.
Odometry, the prior and the layout arrived when stamped. A camera frame is stamped with its
capture time but reached the node in the first robot tick after photon published its result,
right after that tick's odometry, so its arrival is the first `odom_twist` after the matching
`/photonvision/<cam>/rawBytes` record (matched on the capture time in its metadata). Frames with
no photon result to match are sent 80 ms after capture.
A robot log from `gtsam-recorder` (see [tools/README.md](../tools/README.md)) has the measured
arrival of every value, and those are used instead.

The per-tick flush sends values to the node at once, whatever its NT subscription period.
`--no-flush` only hands each tick's values to the server (`FlushLocal()`, as the rio's robot
loop does), so they go out on each client's subscription period, like on the robot. Use it to
measure NT delivery latency. ntcore sends to a client on a loopback address (127.x) at once
anyway, so for that, run the node on another machine or connect it to this one's LAN address.
