# PhotonVision sim harness for gtsam-node

A headless WPILib 2027 robot sim (swerve drive, two simulated PhotonVision cameras) that feeds
gtsam-node over NT and logs truth, the WPILib pose estimator and gtsam's estimate for comparison.
Odometry error sources are switched with `SIM_NOISE`; see `CHECKLIST.md` for the model and results.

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
SIM_CAMERAS=3538 ./run_matrix.sh logs/3538     # 3538's 2026 robot: 4 cameras, 1280x800 (gtsam_sim_3538.json)
./build_report.py logs/matrix                   # logs/matrix/report.html
```
`SIM_CAMERAS=3538` uses team 3538's 2026 cameras (FRC2026 beta `VisionConstants`): four 1280x800,
92 degree diagonal FOV, their mounts, 0.25+-0.08 px corner noise and 35+-5 ms latency, at
`SIM_FPS` (default 50). photonlib holds each frame until the previous one's latency has passed, so
35 ms latency caps a camera at ~28.6 fps (3538's real cameras ran ~28.5); `SIM_LATENCY_MS=10`
lets it reach ~47 fps at `SIM_FPS=50` (the 20 ms robot loop is the hard cap).

Each run starts its own node on its own NT port (`GTSAM_NT_PORT`). Results go to
`OUT/summary.csv` (per-run status in `OUT/runs.txt`); logs are git-ignored. The runner refuses an
`OUT` that already has logs (`FORCE=1` overrides) and exits non-zero if any run failed or has
estimates that don't line up with truth (`unmatched` column).
