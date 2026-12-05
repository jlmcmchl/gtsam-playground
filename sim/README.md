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
./build_report.py logs/matrix                   # logs/matrix/report.html
```
Each run starts its own node on its own NT port (`GTSAM_NT_PORT`). Results go to
`OUT/summary.csv` (per-run status in `OUT/runs.txt`); logs are git-ignored. The runner refuses an
`OUT` that already has logs (`FORCE=1` overrides) and exits non-zero if any run failed or has
estimates that don't line up with truth (`unmatched` column).
