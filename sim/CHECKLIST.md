# Odometry noise sim — checklist

Goal: simulate realistic odometry error sources, run the gtsam localizer (`gtsam-node`)
against them, and see how the current model handles each one. No corrective factors
are added to the estimator.

Error sources in scope: gyro (scale, drift, random walk), per-module wheel scale,
per-module azimuth offset, carpet nap along the field's long axis (either direction),
encoder quantization, wheel slip under acceleration, collisions (pushes and pins).

## Setup
- [x] Node under test has PR #1 (odom noise) and PR #2 (vision interpolation), both now merged
- [x] Copy photonlib 2026 `poseest` example into `sim/`; WPILib 2026.2.1, photonlib v2026.3.4
- [x] Headless sim (no GUI, no Driver Station extension)
- [x] Moved to WPILib 2027.0.0-alpha-8 (GradleRIO `org.wpilib.GradleRIO`, Java 25, `~/wpilib/2027_alpha7/jdk`) and photonlib built from jlmcmchl/photonvision `fix/sim-frame-timing` (mavenLocal, `dev-v2027.0.0-alpha-2-103-g8f7582c4`). `Vision` uses stock `VisionSystemSim.update` again (the hand-rolled render timing is gone, the photonlib fix does the same thing). Timestamps are NT nanoseconds on the robot side; the NT4 wire is still microseconds, so the 2026-built node works unchanged. Layout is sent in the old AprilTagFieldLayout JSON (`tags`), which both node versions read. Check: straight/spin/square/figure-8 x none/wear match `logs/matrix4` for gtsam within 0.1 cm RMS

## Noise model (`SimNoise`, `SwerveDrive`)
- [x] `SimNoise`: sources toggled by `SIM_NOISE` (gyro, wheel, azimuth, carpet+, carpet-, quant, wear, all, cam, outlier, slip, collision, none), constants drawn from `SIM_SEED`
- [x] Gyro: scale error, constant bias drift, angle random walk
- [x] Wheel scale error per module (drive encoder distance and rate)
- [x] Azimuth offset per module (steer encoder zero; controller really points the wheel wrong)
- [x] Carpet nap: true displacement scaled by `1 + c·cos(travel vs nap)`, invisible to encoders
- [x] Odometry twist: translation from wheel encoders, rotation from gyro
- [x] Scenario driving uses the true heading so every noise setting follows the same path
- [x] Encoder quantization (`quant`): sim HAL truncates to whole counts. Off = 1e-6 resolution (exact); on = 4096 counts/rev steer, 2048 counts/motor rev drive

## Vision (`Vision`, `Constants`)
- [x] Front and back cameras, 960×720, mild lens distortion, 15 fps, 50 ± 15 ms latency
- [x] WPILib `SwerveDrivePoseEstimator` still fed with photon estimates, as a baseline

## Node interface (`GtsamInterface`)
- [x] `TagDetection` struct (Java) matching the node's schema
- [x] Publish odom twist each loop
- [x] Publish per-camera tags with raw (distorted) corners and capture timestamps
- [x] Publish 12-element intrinsics `[fx fy cx cy k1 k2 p1 p2 k3 k4 k5 k6]` and `robotTcam`
- [x] Publish tag layout JSON once, then the initial pose prior once
- [x] All timestamps in one timebase (NT time); convert photon capture times
- [x] Log ground-truth pose and WPILib estimate each loop at the odom timestamp

## Scenarios and runner (`Robot`, `Main`)
- [x] Scenarios: straight (along nap), strafe (across nap), spin in place, stationary, square with stops, mixed figure-8
- [x] Select scenario via `SIM_SCENARIO`; self-enable autonomous; stop after its duration
- [x] DataLogManager writes one wpilog per run to `SIM_LOG_DIR`, captures all NT topics
- [x] Clean shutdown (flush log) and exit

## Build and smoke test
- [x] `./gradlew build` compiles
- [x] Single run with `SIM_NOISE=none`: node connects, receives layout, prior, odom and tags, and publishes an estimate
- [x] Check estimate vs truth is sane with no noise (sanity baseline): STRAIGHT/none: odom 0.00 cm, gtsam 1.83 cm RMS / 3.90 cm max, WPILib 7.80 cm RMS / 62 cm max

## Run matrix
- [x] Node config for the sim (`sim/gtsam_sim.json`: cameras front/back, noise floor and per-√m/√rad coefficients)
- [x] Script: for each scenario × noise setting, start `gtsam-node`, run sim, collect wpilog
- [x] Noise settings: none, gyro, wheel, azimuth, carpet+, carpet-, all (first matrix: 35/35 runs OK, `logs/matrix/summary.csv`)

- [x] Parallel runner: `JOBS` sim+node pairs, each on its own NT port (`SIM_NT_PORT` / `GTSAM_NT_PORT`), jar launched directly; ~6 runs in 36 s vs ~45 s per run serially
- [x] `SIM_SPEED`: sim clock paced at N x wall time (`SimHooks.stepTiming`, lockstep with the robot loop). The node keeps the robot's timestamps shifted by an NT offset that only changes when a faster ping arrives; `analyze.py`'s exact timestamp match would show a shift. Checked at 12 jobs x 2x: 12 runs in 21 s (vs 36 s at 1x), errors same as 1x within run-to-run noise, no overruns
- [x] At 2x the node publishes about 1 output per odom step instead of 2 (its loop is 10 ms of wall time), so gtsam `n` is ~1285 instead of ~1550; nearly all outputs still match truth

## Analysis
- [x] Extract truth, raw odometry, gtsam estimate, WPILib estimate per run
- [x] Metrics: position/heading error over time, RMS and max, drift between tag sightings. Blackout runs add per-window error growth (position and heading), error at the blackout end, the reacquisition jump and overshoot, and the error 0.5 s after (`analyze.py`, `aggregate.py`)
- [x] Summary table: how the model handles each error source (first pass, single run each)
- [x] WPILib baseline fixed: Vision rewrite had dropped the photonlib example's std-dev heuristic (flat 1 m for every estimate); restored, swept again (`logs/matrix3`, 120/120)
- [x] HTML report: `./build_report.py logs/<sweep>` writes `logs/<sweep>/report.html` (summary dot plots for all three estimators, per-run path + error charts)
- [x] (superseded by matrix4) gtsam vs fixed WPILib: gtsam ahead in most scenarios by ~0.2-1 cm RMS and on worst case, but behind while spinning (1.3 vs 0.7 cm, 2.4 vs 1.5 deg heading) and on figure-8 heading; consistent with the rotation/timing issue
- [x] Square scenario (3 m sides, stop/start on each side, 0.5 s corner stops, fixed heading): 24 runs added to `logs/matrix3`. gtsam worst case 2.4-4.1 cm vs WPILib 8-21 cm. Both peak at full speed mid-side, not at stops; WPILib's spikes repeat once per lap (same side: tag visibility), gtsam's are ~2.5 cm at 2 m/s on every side (~12 ms lag, fits the timing issue)
- [x] Full sweep with timing fixed: `logs/matrix4` (144/144 runs, report.html). With exact odometry gtsam is 0.03-0.05 cm RMS / 0.02 deg; remaining gtsam error is now the odometry model's response to each error source (carpet along the nap worst: straight 2.5 cm RMS, figure-8 1.9 cm / 6 cm max; wheel scale ~0.5-1.4 cm; gyro negligible). WPILib floor ~1 cm from per-frame vision noise
- [x] Wheel wear (`wear`, `SIM_WEAR_PCT`, default 5%): one shared radius loss on all modules, odometry over-reports all travel by 1/(1-w). Included in `all` (so `all` changed meaning from earlier sweeps). Worst source in the sweep: gtsam straight 5.0 cm RMS / 9 cm max, figure-8 6.9 cm RMS / 22 cm max and 2.3 deg heading; WPILib 5.9 and 10.0 cm RMS
- [x] Camera mount error (`cam`, not in `all`): per-camera offset, sigma 1 cm per axis and 1 deg roll/pitch/yaw, separate random stream; frames rendered from the real mount, estimators use the configured one. gtsam goes from 0.04 cm to 1.1-2.0 cm RMS (per seed 0.3-2.9 cm) with a ~0.7 deg heading bias; WPILib 1.1-2.5 cm. A fixed bias, so more frames don't average it out and accurate odometry can't fix it
- [x] Limited vision (`SIM_VISION=limited`): front camera only, 20 ft range, hub tags 2-11 and 18-27; one-camera node config (`gtsam_sim_1cam.json`). Full sweep in `logs/limited` (180/180). Tags seen in 0% (strafe) to 45% (figure-8) of frames, 100% stationary. Accurate odometry: gtsam far ahead (square 0.31 vs 11 cm RMS). Biased odometry (wear, carpet, all): both 9-25 cm RMS, and gtsam is *worse* than WPILib on the figure-8 (wear 25 vs 19 cm RMS, 55 vs 36 cm max) and straight/all: it corrects slowly when tags come back after a gap, consistent with its tight fixed per-step odometry noise
- [x] PR #1 per-distance odometry noise on limited vision (none, wear, carpet+, all, cam; `logs/limited_k05`, `logs/limited_k10`, configs `gtsam_sim_1cam_k05/k10.json`, rot 0.01 rad/sqrt(rad)). k=0.10 m/sqrt(m) best: figure-8 all 24.8 -> 11.6 cm RMS (59 -> 25 cm max, 4.1 -> 1.5 deg), wear 25.1 -> 14.8, carpet 9.9 -> 4.8; straight all 14.5 -> 7.2. Now ahead of WPILib everywhere it sees tags. Accurate odometry within ~0.1 cm of before. Page: `logs/pr1_report.html`
- [x] PR #2 vision interpolation: node built with its two commits reverted (`build/bin/gtsam-node-nopr2`, nearest-state snapping), full sweep `logs/matrix4_nopr2` (180/180) and limited `logs/limited_nopr2` (90/90). Accurate odometry: 0.03-0.05 cm with vs 0.2-1.4 cm without; spin 1.35 cm / 1.3 deg -> 0.03 cm / 0.02 deg; figure-8 0.94 -> 0.04 cm. Big odometry errors dominate and the two match. Page: `logs/pr2_report.html`
- [x] Comparison pages: `build_report.py DIR --base BASE --page pages/prN.json --out FILE` adds gtsam from BASE as a dashed fourth series
- [x] Vision outliers (`outlier`, not in `all`; a stress test, not a realistic detector error model): per detection sent to gtsam, 3% get a neighbouring tag's ID and 5% get one corner moved (70-130 and 110-240 per run). Originally 20-60 px, which is 1-6 widths of the small rendered tags (shortest side 16 px median) and left ~37% of the quads non-convex; now 0.2-0.5 of the tag's mean side length, redrawn until the quad stays convex with its winding (#42). The results below are from the original version. WPILib still sees clean frames. Node without a robust kernel: straight 14 cm RMS / 104 cm max, figure-8 42-62 cm RMS and one seed diverged (z 4 m, flipped) then crashed on an indeterminant system. Kernel comparison in the robust vision noise node PR
- [x] Vision blackouts (`SIM_BLACKOUT=DARK/VISIBLE` seconds; frames captured while dark go to neither estimator; logged as `/sim/blackout`). 3/3 sweep `logs/blackout-review/{default,k10}-r{1,2,3}`: STRAIGHT/SQUARE/MIXED x none/wear/carpet+/all x 3 seeds, default and k10 configs, each config run 3 times (216/216). Error growth in a 3 s gap is the same for WPILib, gtsam and odometry alone over that window (within ~1.5 cm, except odometry on fig-8/all); gtsam then corrects in one step and is 0.1-4.6 cm off 0.5 s later with k10 vs WPILib 1.9-26 cm. The default config overshoots after reacquisition on the figure-8 (12-25 cm, every run); k10 doesn't (< 2 cm). Details in `FINDINGS.md`
- [x] Wheel slip (`slip`, not in `all`): the true robot lags the wheels by 0.15 s x the field-frame acceleration above 1.5 m/s^2 (a stand-in traction limit; the scripted scenarios peak near 2 m/s^2), along the acceleration: encoders over-report when launching, under-report when braking. A launch and a matching stop cancel (STRAIGHT/STRAFE error is zero-mean and resets every half period), so lasting error comes from turning: `slip` mostly tests turning skid, not launch slip. Spinning in place has no translational acceleration, so `run_matrix.sh` skips slip on SPIN and STATIONARY. Same every seed (depends only on the path). Odometry alone: straight 3.5, square 3.5 (15 cm max), figure-8 32 cm RMS. gtsam 1.7 / 2.2 / 9.0 cm RMS (figure-8 45 cm max), about WPILib's; limited vision 4.5 / 4.3 / 11.5 cm RMS (figure-8 51 cm max, 10 deg heading)
- [x] Collisions (`collision`, not in `all`, separate random stream): while any module's wheel turns faster than 0.1 m/s (spinning in place counts), a Poisson process with mean one event per 8 s, so the count varies by seed and can be 0 (that run then repeats `none`); half pushes (0.1-0.3 m in 0.3 s, up to 10 deg yaw that the gyro sees), half pins (0.2-0.5 s held still while the wheels keep driving). Seeds 1-3 give 2, 1, 2 events on STRAIGHT/SQUARE/MIXED/SPIN (one stream per seed, drawn only while moving, so the counts matched across these scenarios). SPIN: pins barely matter (wheels report pure rotation), the seed-2 push gives gtsam 1.9 cm RMS / 19 cm max. STATIONARY never moves, so `run_matrix.sh` skips collision there. gtsam mean RMS / worst max (3 seeds): straight 6.6 / 74, square 2.9 / 37, figure-8 10.3 / 105 cm, heading up to 6.6 deg although the gyro is exact; WPILib 6.3 / 3.4 / 8.7 cm RMS. Limited vision: 14.6 / 10.8 / 17.0 cm RMS, figure-8 112 cm max and 26 deg heading. Node handling in the odometry slip node PR
- [x] Write up findings: `FINDINGS.md`

## Open issues from the first matrix
- [x] gtsam heading error scaled with rotation rate: sim artifact, not the node. Measured signed time offsets: both estimators led truth by ~10 ms, then trailed by ~10 ms after reordering, following the camera frames. Two causes: (1) Robot.simulationPeriodic gave VisionSystemSim the post-step pose (frames 20 ms ahead); (2) photonlib v2026.3.4 VisionSystemSim.update renders from the frame's scheduled time - latency while PhotonCameraSim.process stamps capture as now - latency (frames 0-20 ms behind, 10 ms mean). Fixed by feeding vision before the physics step and driving the camera sims ourselves, rendering at now - latency. Offsets now 0.0 ms for vision, WPILib and gtsam. Upstream photonlib bug worth reporting
- [x] No-noise odometry isn't exact in STRAFE (1.25 cm) and MIXED (2.1 cm): cause was 1024-count steer encoders truncating angles; now exact (0.00 cm), quantization is a separate `quant` source
- [x] Vision is nearly always available, so the odometry model is barely exercised: add vision blackout windows and measure drift during gaps + jump on reacquisition (`SIM_BLACKOUT`, see Analysis)
- [x] Single runs: run-to-run variation (~1 cm) is as large as the effects: full sweep with 3 seeds (`logs/matrix2`, 120/120 runs, 3m20s at JOBS=12 SIM_SPEED=2), mean ± half-range in `logs/matrix2/aggregate.txt`
- [x] Run-to-run noise with the same seed (#41): the spread above mixed seed spread with it (sim start followed node startup, photonlib's RNG was unseeded, SIM_SPEED=1 wasn't paced, the pre-RUN wait was 1.5 s × SIM_SPEED of sim time): 4 repeats of one config+seed varied by up to 9 cm in WPILib max error and 8 cm in gtsam's. Now the sim side is identical per seed at any SIM_SPEED and gtsam varies by <0.1 mm in its scores at SIM_SPEED=1 (sample-wise <0.6 mm), so the spread across seeds is real seed spread; sweeps from before #41 aren't comparable run for run with later ones
- [x] Node bug found by the sweep: a tag layout arriving in the same update as the prior discarded the prior (node never ready). Fixed locally by handling the layout first; candidate PR
- [x] Run ports collided with macOS AirPlay (7000); moved to 20000+
- [x] Wheel-scale error appeared to *lower* gtsam RMS: was compensating the vision timing lead; after the fix it adds error as expected (straight 1.02 vs 0.04 cm)
