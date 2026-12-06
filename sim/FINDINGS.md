# What the sim has shown

Summary of the sweeps behind PRs #1, #2, #3, #4, #6, #8, #9, #10 and the vision blackout sweep.
Details and the sweep behind each number are in `CHECKLIST.md`. Position error against truth in
cm, mean RMS / worst max over runs, unless noted.

## Error sources ranked by impact on gtsam

Full vision (two cameras), all 6 scenarios pooled (`logs/matrix4`, node before #10, which moved
these by < 0.3 cm). "Odometry alone" is dead reckoning from the true start pose.

| source | odometry alone | WPILib | gtsam | gtsam hdg max (deg) | note |
|---|---|---|---|---|---|
| outlier, no robust kernel | - | - | 14 / 104 straight, 331 / 4023 fig-8 | | one seed diverged, node crashed; fixed by #10 |
| vision blackouts (3 s every 6 s) + biased odometry | 14-67 RMS | 3-23 RMS | 2-21 RMS | | see below; gtsam only coasts on odometry |
| wear (5% radius loss, all modules) | 14.0 / 50 | 4.1 / 32 | 2.8 / 24 | 2.3 | worst odometry source; fig-8 6.9 / 22 |
| all (gyro+wheel+wear+azimuth+carpet+quant) | 22.4 / 121 | 3.6 / 38 | 2.4 / 18 | 2.3 | mostly wear and carpet |
| cam (1 cm / 1 deg mount error) | 0 | 1.6 / 12 | 1.4 / 8 | 1.7 | fixed bias, more frames don't average it out |
| carpet+ / carpet- | 21 / 115 | 1.7 / 13 | 0.8-0.9 / 6 | 0.7 | straight along the nap worst (2.5 RMS) |
| wheel (per-module scale) | 2.9 / 16 | 1.6 / 31 | 0.6 / 6 | 0.9 | |
| azimuth | 1.4 / 7 | 1.5 / 25 | 0.3 / 4 | 0.4 | |
| quant | 0.2 / 1 | 1.1 / 13 | 0.05 / 0.4 | 0.05 | |
| gyro | 2.8 / 80 | 1.3 / 19 | 0.04 / 0.1 | 0.1 | vision fixes heading fully |
| none | 0 | 1.1 / 14 | 0.04 / 0.2 | 0.03 | WPILib floor is per-frame vision noise |

Limited vision (`SIM_VISION=limited`: one camera, 20 ft, hub tags, tags in 0-45% of frames) is
the same story as blackouts: biased odometry gives 9-25 cm RMS for both estimators.

## What fixed what

| change | problem | before | after |
|---|---|---|---|
| sim timing (#6, photonlib `fix/sim-frame-timing`) | frames rendered 0-20 ms off their timestamps, looked like gtsam heading error growing with turn rate | spin 1.3 cm / 2.4 deg | 0.03 cm / 0.02 deg |
| #2 interpolate vision between odometry states | factors snapped to the nearest state, up to 10 ms off | no noise 0.2-1.4; spin 1.35 / 1.3 deg; fig-8 0.94 | 0.03-0.05; 0.03 / 0.02 deg; 0.04 |
| #1 odometry noise per √m (k = 0.10 m/√m, 0.01 rad/√rad) | fixed per-step noise trusted odometry too much; slow correction after tag gaps | limited fig-8 all 24.8 / 59, wear 25.1, carpet 9.9; straight all 14.5 | 11.6 / 25, 14.8, 4.8; 7.2 |
| #10 Cauchy kernel (k = 3) on tag corners | outliers pulled at full weight | outlier straight 14.3 / 104, fig-8 331 / 4023 (crash) | 0.86 / 6.8, 0.87 / 6.0 |
| #4 layout before prior | layout + prior in one update dropped the prior, node never ready | some runs 0 estimates | all ready |
| #8 unready camera doesn't block | one camera without intrinsics stopped all output | 0 estimates | 0.04 (none), 6.9 (fig-8 wear) |
| #3 output timestamp `* 1000 + 999` | estimates landed 1 µs before the robot's odometry stamp | 0 of ~1400 matched truth | all matched |

Costs: Cauchy makes fig-8 wear 0.2-0.4 cm worse (limited vision +1.3 cm RMS, +9 cm worst), since it
down-weights good vision that disagrees with drifted odometry. Redescending kernels are much worse
there (Geman-McClure fig-8 wear 15.9 vs 7.1) and ignore vision from a prior 0.3-1 m off.

## Vision blackouts

`SIM_BLACKOUT=3/3`: from drive start, 3 s of vision then 3 s with no frames to either estimator,
repeating (5 blackouts per 30 s run). STRAIGHT, SQUARE, MIXED (fig-8) × none, wear, carpet+, all ×
3 seeds, node from `other-stuff` (16da82e). WPILib columns are from the default-config sweep (the
node config doesn't affect it; the k10 sweep agrees within 1 cm). Two node configs: `gtsam_sim.json` (the default, fixed
per-step odometry noise) and `gtsam_sim_k10.json` (adds #1's per-√m noise, k = 0.10). 72/72 runs.

- drift: error at the last sample of each blackout (mean / worst)
- jump: largest step of the error vector between consecutive estimates from blackout end to +0.5 s
- settled: error 0.5 s after the blackout ends (mean)

| scenario / noise | WPILib RMS / max | gtsam default | gtsam k10 | drift WPILib / gtsam k10 | jump WPILib / default / k10 | settled WPILib / default / k10 |
|---|---|---|---|---|---|---|
| straight / none | 0.9 / 4 | 0.1 / 0.4 | 0.1 / 0.4 | 0.8 / 0.1 | 1.7 / 0.2 / 0.4 | 0.6 / 0.0 / 0.1 |
| straight / wear | 15.9 / 43 | 14.7 / 43 | 12.9 / 41 | 26 / 26 (max 41) | 6.4 / 22 / 36 | 11.2 / 5.3 / 1.5 |
| straight / carpet+ | 7.6 / 18 | 6.9 / 17 | 5.4 / 16 | 14 / 12 | 2.7 / 13 / 14 | 7.4 / 3.5 / 0.7 |
| straight / all | 15.0 / 54 | 13.9 / 54 | 11.7 / 48 | 23 / 21 | 6.5 / 28 / 41 | 10.8 / 4.9 / 1.3 |
| square / wear | 7.2 / 16 | 6.7 / 16 | 5.8 / 15 | 14 / 13 | 2.7 / 13 / 14 | 5.6 / 2.0 / 0.5 |
| square / carpet+ | 2.9 / 10 | 2.4 / 6 | 2.1 / 6 | 4.5 / 3.7 | 1.8 / 3.4 / 5.3 | 1.5 / 0.5 / 0.1 |
| square / all | 6.5 / 20 | 5.9 / 20 | 4.9 / 20 | 12 / 10 | 3.8 / 13 / 16 | 4.3 / 1.7 / 0.5 |
| fig-8 / wear | 22.7 / 52 | 21.1 / **86** | 16.7 / 48 | 37 / 34 | 6.4 / **79** / 40 | 22.4 / 7.5 / 3.1 |
| fig-8 / carpet+ | 7.3 / 17 | 6.6 / 23 | 5.1 / 15 | 11 / 9.3 | 2.6 / 18 / 14 | 7.5 / 2.9 / 2.0 |
| fig-8 / all | 18.8 / 62 | 17.7 / **82** | 14.3 / 61 | 30 / 28 | 9.3 / 54 / 41 | 18.0 / 13.1 / 4.1 |

(square / none and fig-8 / none: everything < 2 cm, gtsam < 1 cm.) Odometry alone drifts 15-68 cm
mean over a run with these sources.

- **During a gap both estimators just dead-reckon.** Drift at the end of a 3 s blackout is the
  same for WPILib and gtsam (within 0.2-3 cm), and as big as raw odometry over 3 s: 4-37 cm mean,
  up to 62 cm. gtsam has seen the bias for 3 s of vision but has no state to learn it.
- **gtsam snaps back, WPILib eases back.** gtsam's error drops by up to 41 cm (k10) or 79 cm (default) in one step when frames
  return (smoothing re-solves the whole window); WPILib moves 2-9 cm per step and is still 4-22 cm
  off 0.5 s later, where gtsam k10 is 0.1-4 cm. A consumer of the pose (path follower) sees the
  jump: worth rate-limiting on the robot side if it matters.
- **Default config overshoots on the figure-8.** With fixed per-step odometry noise, fig-8 worst
  error after reacquisition (82-86 cm) exceeds the blackout drift (55-62 cm) on 3 of 6 wear/all
  runs: the jump (79 cm) overshoots. With k10 the worst error equals the drift (no overshoot) and
  gtsam beats WPILib on RMS in every biased case (by 0.8-6 cm).
- k10 gives larger jumps on straight (36-41 vs 22-28 cm) because it corrects in one step instead of
  over several, and lower settled error everywhere. The node default should be k10-like.

## Open problems

| problem | evidence | candidate fix |
|---|---|---|
| odometry bias (wear, carpet) isn't learned, so every vision gap drifts at full raw-odometry rate | blackout drift gtsam ≈ WPILib ≈ odometry (4-37 cm per 3 s); limited vision 9-25 cm RMS | scale-bias state in the graph (in progress) |
| reacquisition jump of 5-79 cm in one estimate | blackout jump column | robot-side smoothing of the published pose, or publish the filtered (not smoothed) estimate |
| default config overshoots after gaps | fig-8 wear max 86 vs drift 55 | ship per-√m odometry noise (k ≈ 0.10) as the default |
| camera mount error is a fixed bias, 1-2 cm and ~0.7 deg | `cam` source | extrinsic estimation (in progress) |
| Cauchy kernel slows correction of drifted odometry | fig-8 wear +0.2-0.4 cm, limited +1.3 cm RMS | learning the bias shrinks the disagreement |
| not modelled: wheel slip/collisions, frame drops, ghost tags | | slip source (in progress) |
| outlier rates and noise magnitudes are guesses, not from real PhotonVision / robot logs | | fit sources to real wpilogs |
