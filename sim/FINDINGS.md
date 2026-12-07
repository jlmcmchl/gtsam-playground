# What the sim has shown

Summary of the sweeps behind PRs #1, #2, #3, #4, #6, #8, #9 (outlier source), #10 and the vision
blackout sweep. Position error against truth in cm, mean RMS / worst max over runs, unless noted.

**Where the numbers come from.** The first two sections are copied from the sweeps listed in
`CHECKLIST.md` (`logs/matrix4`, `logs/limited*`, `logs/matrix4_nopr2`, and the PRs' own sweeps).
They were not re-run for this summary, and each comes from a single sweep. The sim is not
deterministic per seed (#41). Rerunning the same seed and config moves mean metrics by up to about
1-2 cm and single-sample maxima by much more; the blackout section measures this. In those two
tables, treat differences under about 1 cm, and any single "max", as unconfirmed. The blackout
section was re-run for this PR with repeats, and every number in it states its spread.

## Error sources ranked by impact on gtsam

Full vision (two cameras), all 6 scenarios pooled (`logs/matrix4`). The node predates #10, which
moved these by < 0.3 cm. The outlier row comes from #9's sweep. "Odometry alone" is dead reckoning
from the true start pose. Not re-run here.

| source | odometry alone | WPILib | gtsam | gtsam hdg max (deg) | note |
|---|---|---|---|---|---|
| outlier, no robust kernel (#9) | - | - | 14 / 104 straight, 331 / 4023 fig-8 | | one seed diverged and the node crashed; fixed by #10 |
| wear (5% radius loss, all modules) | 14.0 / 50 | 4.1 / 32 | 2.8 / 24 | 2.3 | worst odometry source; fig-8 6.9 / 22 |
| all (gyro+wheel+wear+azimuth+carpet+quant) | 22.4 / 121 | 3.6 / 38 | 2.4 / 18 | 2.3 | mostly wear and carpet |
| cam (1 cm / 1 deg mount error) | 0 | 1.6 / 12 | 1.4 / 8 | 1.7 | fixed bias; more frames don't average it out |
| carpet+ / carpet- | 21 / 115 | 1.7 / 13 | 0.8-0.9 / 6 | 0.7 | straight along the nap is worst (2.5 RMS) |
| wheel (per-module scale) | 2.9 / 16 | 1.6 / 31 | 0.6 / 6 | 0.9 | |
| azimuth | 1.4 / 7 | 1.5 / 25 | 0.3 / 4 | 0.4 | |
| quant | 0.2 / 1 | 1.1 / 13 | 0.05 / 0.4 | 0.05 | |
| gyro | 2.8 / 80 | 1.3 / 19 | 0.04 / 0.1 | 0.1 | vision fixes heading fully |
| none | 0 | 1.1 / 14 | 0.04 / 0.2 | 0.03 | WPILib's floor is per-frame vision noise |

Vision gaps are the other big effect. They are a schedule, not an error source, so they aren't in
this table; see "Vision blackouts" below. Limited vision (`SIM_VISION=limited`: one camera, 20 ft,
hub tags, tags in 0-45% of frames; `logs/limited`) shows the same thing: with biased odometry, both
estimators are at 9-25 cm RMS.

## What fixed what

From each PR's sweep as recorded in `CHECKLIST.md`; not re-run here.

| change | problem | before | after |
|---|---|---|---|
| sim timing (#6, photonlib `fix/sim-frame-timing`) | frames rendered 0-20 ms off their timestamps, which looked like gtsam heading error growing with turn rate | spin 1.3 cm / 2.4 deg | 0.03 cm / 0.02 deg |
| #2 interpolate vision between odometry states | factors snapped to the nearest state, up to 10 ms off | no noise 0.2-1.4; spin 1.35 / 1.3 deg; fig-8 0.94 | 0.03-0.05; 0.03 / 0.02 deg; 0.04 |
| #1 odometry noise per √m (k = 0.10 m/√m, 0.01 rad/√rad) | fixed per-step noise trusted odometry too much, so correction after tag gaps was slow | limited fig-8 all 24.8 / 59, wear 25.1, carpet 9.9; straight all 14.5 | 11.6 / 25, 14.8, 4.8; 7.2 |
| #10 Cauchy kernel (k = 3) on tag corners | outliers pulled at full weight | outlier straight 14.3 / 104, fig-8 331 / 4023 (crash) | 0.86 / 6.8, 0.87 / 6.0 |
| #4 layout before prior | a layout and a prior in one update dropped the prior, so the node never became ready | some runs 0 estimates | all ready |
| #8 unready camera doesn't block | one camera without intrinsics stopped all output | 0 estimates | 0.04 (none), 6.9 (fig-8 wear) |
| #3 output timestamp `* 1000 + 999` | estimates landed 1 µs before the robot's odometry stamp | 0 of ~1400 matched truth | all matched |

Costs: Cauchy makes fig-8 wear 0.2-0.4 cm worse (limited vision: +1.3 cm RMS, +9 cm worst), since
it down-weights good vision that disagrees with drifted odometry. The 0.2-0.4 cm is inside the
run-to-run spread measured below, so it is not confirmed. Redescending kernels are much worse
there (Geman-McClure fig-8 wear 15.9 vs 7.1) and ignore vision when the prior is 0.3-1 m off.

## Vision blackouts

**Setup.** `SIM_BLACKOUT=3/3`: from drive start, 3 s of vision, then 3 s in which no frame
*captured* reaches either estimator, repeating (5 blackouts per 30 s run). The sweep covers
STRAIGHT, SQUARE and MIXED (fig-8) × none, wear, carpet+ and all × seeds 1-3. The node is built from
this branch, which has no C++ changes: `other-stuff` at 36fd053 plus #20, which only adds sources
not used here. Runs used `SIM_SPEED=1` and `JOBS=3`. There are two node configs: `gtsam_sim.json`
("default": fixed per-step odometry noise) and `gtsam_sim_k10.json` ("k10": adds #1's per-√m noise,
k = 0.10 m/√m, 0.01 rad/√rad). Each config was swept **three times**
(`logs/blackout-review/{default,k10}-r{1,2,3}/summary.csv`, 216/216 runs ok), so every number below
has a run-to-run spread.

**How to read a cell.** `a-b` is the range over repeats of the per-sweep value. For mean metrics
(RMS, grow, end, settled) the per-sweep value is the mean over the 3 seeds; for max metrics (max,
jump, overshoot) it is the worst seed. A single number means all repeats round to the same value.
WPILib and odometry alone don't depend on the node config, so their ranges pool all 6 sweeps.

Metrics (`analyze.py`). Each is computed per blackout window, then reported as the mean or the
worst over the 5 windows:

- **grow**: drift during the blackout, `|e_end - e_start|`, where `e` is the position error vector
  at the last estimate before the blackout starts and the last before it ends. For odometry alone,
  this is the odometry drift over that 3 s window only.
- **end**: `|e_end|`, the absolute error when vision returns (the start error plus the growth).
- **jump**: the largest step of the error vector between consecutive estimates, from the last dark
  estimate to 0.5 s after the end. It is the size of the correction, not a verdict that the
  correction is wrong.
- **overshoot**: how far `|e|` rises above `|e_end|` within 0.5 s after the end. About 1-2 cm of it
  is dead reckoning until the first post-blackout frame arrives (50-100 ms). More than that means
  the correction made the estimate worse before it got better.
- **settled**: `|e|` 0.5 s after the end.

Position RMS / worst max over the whole run:

| scenario / noise | RMS WPILib / default / k10 | max WPILib / default / k10 |
|---|---|---|
| straight / wear | 16 / 14 / 13 | 43 / 43 / 41-42 |
| straight / carpet+ | 7.4-7.8 / 6.8-6.9 / 5.2-5.3 | 17-18 / 17 / 16 |
| straight / all | 15 / 14 / 11-12 | 50-54 / 51-53 / 46 |
| square / wear | 7.0-7.4 / 6.7 / 5.8 | 16-17 / 15-17 / 16 |
| square / carpet+ | 2.9-3.3 / 2.3-2.4 / 2.0-2.1 | 8.0-18 / 6.0-6.1 / 6.0 |
| square / all | 6.2-7.3 / 5.7 / 4.7-4.8 | 20-29 / 20 / 20 |
| fig-8 / wear | 23-24 / 21 / 17 | 52-54 / 56-61 / 49 |
| fig-8 / carpet+ | 7.1-7.4 / 6.1-6.6 / 4.7-5.0 | 17-18 / 25-26 / 16 |
| fig-8 / all | 18-19 / 17 / 14 | 62-63 / 64-86 / 61-62 |

Without odometry noise (`none`), gtsam is at 0.1-0.2 cm RMS and ≤ 1.8 cm max with either config,
and WPILib at 0.7-1.9 cm RMS. WPILib's max there ranges from 2.9 to 35 cm between repeats of the
same seed (single bad-frame spikes), so it can't be compared from run to run.

During the blackout:

| scenario / noise | grow (mean) odometry / WPILib / default / k10 | end (mean) WPILib / default / k10 | heading grow (worst, deg) WPILib / k10 |
|---|---|---|---|
| straight / wear | 26 / 26 / 26 / 25-26 | 26-27 / 25 / 26 | 0.0-0.1 / 0.0 |
| straight / carpet+ | 11 / 11 / 11 / 11 | 14 / 14 / 12 | 0.0-0.1 / 0.0 |
| straight / all | 20 / 19-20 / 19 / 19 | 22-23 / 22 / 20 | 0.0-0.1 / 0.0-0.1 |
| square / wear | 13 / 12-13 / 13 / 12 | 14 / 14 / 13 | 0.1-0.2 / 0.0 |
| square / carpet+ | 3.4 / 3.4-3.8 / 3.4 / 3.3-3.4 | 4.4-4.9 / 4.1 / 3.6-3.7 | 0.1-0.4 / 0.0 |
| square / all | 9.6 / 9.4-9.9 / 9.4-9.5 / 9.4 | 11 / 11 / 9.8-9.9 | 0.1-0.3 / 0.0-0.1 |
| fig-8 / wear | 32 / 32 / 33 / 32 | 37 / 37-38 / 34 | 0.0-0.1 / 0.1-0.2 |
| fig-8 / carpet+ | 8.2-8.3 / 8.1-8.3 / 8.5-8.8 / 8.0-8.2 | 11 / 10-11 / 8.9-9.2 | 0.0-0.1 / 0.3 |
| fig-8 / all | 37 / 26 / 26-27 / 26 | 30 / 29-30 / 27-28 | 0.8 / 0.8 |

After it:

| scenario / noise | jump WPILib / default / k10 | overshoot WPILib / default / k10 | settled WPILib / default / k10 |
|---|---|---|---|
| straight / wear | 4.8-6.6 / 21-23 / 31-36 | 3.1-4.2 / 1.6-2.1 / 1.2-1.8 | 12-14 / 5.8-6.1 / 1.5-1.6 |
| straight / carpet+ | 2.0-6.4 / 12-13 / 13 | 0.6-0.7 / 0.7-0.9 / 0.7 | 7.9-8.4 / 3.7 / 0.7 |
| straight / all | 5.4-7.6 / 24-34 / 39-41 | 1.3-2.1 / 1.9-2.4 / 1.3-2.1 | 11-12 / 5.4-5.7 / 1.3-1.4 |
| square / wear | 2.3-3.2 / 12-13 / 14-15 | 0.5-1.0 / 1.9-3.7 / 0.7-0.8 | 6.1-6.5 / 2.1 / 0.6 |
| square / carpet+ | 1.5-2.1 / 3.3-3.4 / 5.2-5.4 | 0.2-0.8 / 0.2-0.3 / 0.2 | 1.9-2.3 / 0.6 / 0.1 |
| square / all | 2.9-3.5 / 11-14 / 14-16 | 0.5-0.8 / 0.5-3.4 / 0.5-0.7 | 4.7-5.3 / 1.9 / 0.5 |
| fig-8 / wear | 5.8-7.5 / 32-38 / 38-40 | 1.0-1.3 / 15-17 / 1.1-1.3 | 25-26 / 13-14 / 4.0-4.6 |
| fig-8 / carpet+ | 2.3-2.8 / 18-19 / 14-15 | 0.4-0.6 / 7.1-7.7 / 0.3-0.6 | 7.7-8.1 / 3.0-3.3 / 2.1-2.4 |
| fig-8 / all | 8.3-9.5 / 37-82 / 44-46 | 1.4-1.8 / 24-25 / 1.4-1.5 | 18-19 / 13-15 / 4.0-4.4 |

What holds across seeds and repeats ("biased cell" means a scenario with wear, carpet+ or all):

- **In a gap, both estimators only dead-reckon.** The error grows by the same amount, within 1.5 cm,
  for WPILib, gtsam (either config) and odometry alone over the same window: 3.3-33 cm mean per 3 s
  gap. The exception is fig-8/all, where odometry alone grows 37 cm against 26. Its own heading has
  drifted over the run, while the estimators' heading was corrected by vision. Heading error grows
  ≤ 0.9 deg per gap for every estimator, most on the figure-8. gtsam has seen the odometry bias for
  3 s of vision but has no state that could learn it.
- **gtsam enters gaps with less error, so it leaves them with less.** The error at the end of a gap
  is the error at its start plus the growth. With k10, the end error is 0.6-3.3 cm lower than
  WPILib's in 8 of 9 biased cells, and the same within 1 cm on straight/wear. With the default config, it is
  within about 1.5 cm of WPILib's.
- **gtsam corrects in one step; WPILib eases back.** gtsam's largest single-estimate correction is
  5-46 cm with k10, against 1.5-9.5 cm for WPILib. 0.5 s later, gtsam k10 is 0.1-4.6 cm off, where
  WPILib is 1.9-26 cm off. k10 jumps more than the default on straight (31-41 vs 21-34 cm) and on
  square, because it moves the whole way at once. Its settled error is lower than the default's in
  every biased cell.
- **The default config overshoots after reacquisition on the figure-8; k10 doesn't.** With the
  default config, right after vision returns, the error rises 12-17 cm (wear), 7-8 cm (carpet+) and
  19-25 cm (all) above the end-of-gap error. This happens in every seed of every repeat. With k10
  and with WPILib, it rises ≤ 1.8 cm on the figure-8, which is the dead reckoning until the first
  frame lands. On straight and square, the default overshoots ≤ 3.7 cm. *Which* gap overshoots
  most varies from run to run, so the run's worst error doesn't reproduce: fig-8/all seed 2 peaks at
  64, 85 and 86 cm in the three repeats (63 cm at the gap end), and the jump ranges from 37 to
  82 cm. The previous version of this summary reported "86 cm worst, 79 cm jump", which were single
  draws from that spread.
- **gtsam has lower RMS than WPILib in every biased cell**, with either config: by 0.3-2.7 cm with
  the default config and by 0.8-7 cm with k10. In no cell do the repeat ranges overlap. k10 is
  below the default in every biased cell, by 0.2-4.7 cm, again without overlap.

Not shown: other gap lengths (drift scales with gap length), one camera out instead of all,
`SIM_VISION=limited` with blackouts, and real robots.

## Open problems

| problem | evidence | candidate fix |
|---|---|---|
| odometry bias (wear, carpet) isn't learned, so every vision gap drifts at the raw-odometry rate | blackout grow is equal for gtsam, WPILib and odometry alone (3.3-33 cm per 3 s gap); limited vision 9-25 cm RMS | scale-bias state in the graph (#19, open) |
| reacquisition jump of up to 46 cm (k10) / 82 cm (default) in one estimate | blackout jump column | robot-side smoothing of the published pose, or publish the filtered (not smoothed) estimate |
| default config overshoots after gaps on the figure-8 | overshoot 7-25 cm with the default vs ≤ 1.5 cm with k10, every run | make per-√m odometry noise (k ≈ 0.10) the default. This sim supports it, but only on one blackout schedule, with simulated noise sources and this sim's vision noise |
| camera mount error is a fixed bias, 1-2 cm and ~0.7 deg | `cam` source | extrinsic estimation (#23, open) |
| Cauchy kernel slows correction of drifted odometry | fig-8 wear +0.2-0.4 cm (inside run-to-run spread), limited +1.3 cm RMS | learning the bias shrinks the disagreement |
| sim isn't deterministic per seed, so single sweeps can't separate ~1 cm effects, and maxima don't reproduce | blackout repeats above; #41 | #60 (open) |
| not modelled: frame drops, ghost tags (slip and collisions now are, #20; not swept here) | | |
| outlier rates and noise magnitudes are guesses, not from real PhotonVision / robot logs | | fit sources to real wpilogs |
