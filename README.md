# Setup

Builds on Linux (Debian trixie works out of the box), macOS and Windows; CI covers Linux, arm64/x86 cross builds and Windows.
WPILib 2027 needs:

- a C++23 compiler: gcc 14+, clang with libc++, or Apple clang
- CMake 3.28 or newer
- OpenCV 4.7 or newer (for `cv::undistortImagePoints`)

On Debian trixie:

```
sudo apt install build-essential cmake ninja-build mold libopencv-dev
```

Configure with CMake. I'm using Ninja, but any generator will work. mold is optional, just insanely fast

```
cmake -B build -GNinja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXE_LINKER_FLAGS="-fuse-ld=mold" -DCMAKE_SHARED_LINKER_FLAGS="-fuse-ld=mold"
```

For Windows, use this instead: `cmake -B build -S .`

Depending on your RAM, you may need to use `-j <number>` to control the number of jobs when building.

Build and run the node, and the unit tests (run them from the repo root). The first build takes a while

```
cmake --build build --target gtsam-node localizer_test
./build/bin/gtsam-node
./build/bin/localizer_test
```

### Dependency cache

Eigen, GTSAM, WPILib and googletest take nearly all of the build time. By default (not on
Windows or in CI) the first configure builds them once and installs them into
`~/.cache/gtsam-deps/<arch>-<key>`. After that, every checkout, worktree and branch with the
same dependency setup reuses them, for x86 and arm64 alike, and builds only this repo's code.
The key covers `cmake/deps.cmake` (pins and build options), the compiler, the toolchain file
and the build type, so changing any of them builds a new copy alongside the old one.

- `CMAKE_BUILD_PARALLEL_LEVEL=N` limits the jobs for that one-time build.
- `-DGTSAM_DEPS_CACHE=OFF` builds them in-tree with FetchContent instead, as CI does.
- `-DGTSAM_DEPS_CACHE_DIR=...` moves the cache. Delete a directory in it to rebuild that copy.

## Cross Compiling
We need to cross-compile opencv into a prefix, then we can build the project.
```bash
export WORK=$(pwd)
# in this case we're doing x86->arm64 crosscompilation
wget "https://github.com/wpilibsuite/opensdk/releases/download/v2027-1/arm64-trixie-2027-x86_64-linux-gnu-Toolchain-14.3.0.tgz"
tar xvf arm64-trixie-2027-x86_64-linux-gnu-Toolchain-14.3.0.tgz
mkdir prefix

git clone https://github.com/opencv/opencv -b 4.11.0 --depth 1
cd opencv && mkdir build && cd build
cmake .. -GNinja -DCMAKE_TOOLCHAIN_FILE=$WORK/trixie/toolchain-config.cmake -DCMAKE_INSTALL_PREFIX=$WORK/prefix -DBUILD_SHARED_LIBS=off -DBUILD_opencv_ml=OFF -DBUILD_opencv_objdetect=off -DBUILD_opencv_dnn=off -DBUILD_opencv_apps=off -DBUILD_TESTS=off -DBUILD_PERF_TESTS=off -DWITH_PROTOBUF=OFF
ninja -j10 install

cd $WORK
git clone https://github.com/the-gearheads/gtsam-playground -b other-stuff
cd gtsam-playground && mkdir build && cd build
cmake .. -GNinja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_TOOLCHAIN_FILE=$WORK/trixie/toolchain-config.cmake -DCMAKE_FIND_ROOT_PATH=$WORK/prefix
ninja -j10
```

### Deploying to a coprocessor

`scripts/arm64.sh` does the steps above and deploys over SSH. The toolchain targets Debian trixie, so the coprocessor needs glibc 2.41 or newer: PhotonVision images from v2027 on (Debian trixie, or Ubuntu 26.04 on the RUBIK Pi 3). Older Ubuntu 24.04 images can't run the binary.

```bash
ssh-copy-id photon@photonvision.local  # once; the PhotonVision image password is "vision"
scripts/arm64.sh setup                 # once: toolchain + static OpenCV into ~/gtsam-cross
scripts/arm64.sh deploy                # cross-build into build-arm64/, copy a stripped binary + configs to ~/gtsam-node
scripts/arm64.sh run                   # deploy, then run on the box in the foreground
```

To run the node on a robot coprocessor as a systemd service, with `gtsam-recorder` next to it
recording its inputs for replay (see [tools/README.md](tools/README.md)), use
`scripts/deploy.sh <host>`.

`run` uses `sim/gtsam_sim.json` with `ntServerURI` set to this machine's address on the route to the box, so the node connects to a sim running here. Pass a config path to use that file instead. `TARGET` sets the SSH destination (default `photon@photonvision.local`), and `NT_SERVER` and `GTSAM_NT_PORT` set where the node connects. To run the sim against the node on the box, use the same port on both sides:

```bash
GTSAM_NT_PORT=20000 scripts/arm64.sh run
# in another terminal, from sim/ (after ./gradlew build extractReleaseNative -x test)
SIM_NT_PORT=20000 SIM_SCENARIO=MIXED SIM_NOISE=none SIM_SEED=1 SIM_LOG_DIR=logs/box SIM_LOG_NAME=mixed \
  ~/wpilib/2027_alpha7/jdk/bin/java -Djava.library.path=$PWD/build/jni/release -jar build/libs/sim.jar
./analyze.py logs/box/mixed.wpilog
```

# Simulation

`sim/` holds a headless WPILib 2027 robot sim with simulated PhotonVision cameras that feeds gtsam-node over NT and logs truth next to the estimate, plus scripts to sweep scenarios and noise sources and score the results. See [sim/README.md](sim/README.md) to run it and [sim/CHECKLIST.md](sim/CHECKLIST.md) for results so far.

I visualize output data usually using AdvantageScope. The 3d visualizer is great.

`GTSAM_NT_PORT` overrides the NT4 server port (1-65535; default 5810), for example to run several sim and node pairs side by side, each on its own port. The node prints the server and port it connects to, and exits if the value isn't a valid port.

# NT API

As of right now, these are our publishers/subscribers. The NT4-provided set timestamp is used for latency compensation. The list of camera names is configured by changing the config JSON. If no arguments are provided, the config is pulled from the file `test/resources/simulator.json`. If one argument is provided to gtsam-node, then that argument is used as the path instead. The JSON example below shows two cameras with given tag corner pixel standard deviations, plus global odometry standard deviations on rotation and translation.

The node subscribes and publishes with a short NT period (`kNtPeriodic` in `src/config.h`; ntcore's floor is 5 ms) instead of NT's default 100 ms. The NT server on the rio sends each client its values on that client's subscription period, so with the default, inputs reached the node in 100 ms batches: it ran at ~10 Hz, and odometry waited up to 100 ms before the node saw it. The robot code doesn't need to flush; WPILib's robot loop already calls `FlushLocal()` every loop.

`rotNoise` / `transNoise` are the per-step stdev floor (rad, m) for each odometry twist, in order [x y z]. Because it is per step, the floor alone accumulates `floor * sqrt(steps)`: at 50 Hz, 4 mm per step is about 28 mm of drift per second even when stationary, so keep it small.

The optional `rotNoisePerSqrtRadian` and `transNoisePerSqrtMeter` make odometry a random walk in distance traveled: each step adds `k^2 * |motion|` of variance, where |motion| is the twist's rotation angle or translation distance, so `sigma^2 = floor^2 + k^2 * |motion|`. `k` is the stdev accumulated over 1 rad / 1 m of motion, independent of loop rate; over `d` meters it grows as `k * sqrt(d)`. They default to 0 (fixed per-step noise). As a starting point, `transNoisePerSqrtMeter` of 0.02 (2 cm after 1 m, 6 cm after 9 m) and `rotNoisePerSqrtRadian` of 0.005 with a gyro; tune from logs.

`sim/src/main/java/frc/robot/GtsamInterface.java` is a reference implementation of the robot side.

Config keys: `rootTableName` and `ntServerURI` (NT server address), `cameras` (each with `subtableName` and `pixelNoise`, the tag corner stdev in pixels), `rotNoise` and `transNoise` (required), the optional `rotNoisePerSqrtRadian` and `transNoisePerSqrtMeter`, and the optional `planarPrior`.

`planarPrior` (`true` or `false`, default `true`) gives every robot state a weak prior that holds z, roll and pitch near 0 (stdev 5 cm and 1.4 deg; x, y and yaw are left free), so they can't drift while no tags are in view and leak into x/y/yaw. It assumes a flat field with the robot frame on the floor. Set it to `false` if the robot drives over bumps or ramps or its frame sits off the floor: while the robot really is tilted, the prior reads z and pitch wrong and pulls the estimate flat against what the cameras see.

```json
{
    "rootTableName": "gtsam_meme_localizer1",
    "ntServerURI": "10.TE.AM.2",
    "cameras": [
        {
            "subtableName": "sim_camera1",
            "pixelNoise": 10
        },
        {
            "subtableName": "sim_camera2",
            "pixelNoise": 12
        }
    ],
    "rotNoise": [ 0.0017, 0.0017, 0.0017 ],
    "transNoise": [ 0.001, 0.001, 0.001 ],
    "rotNoisePerSqrtRadian": [ 0.005, 0.005, 0.005 ],
    "transNoisePerSqrtMeter": [ 0.02, 0.02, 0.02 ],
    "planarPrior": true
}

```

Stamp odometry and tag frames with the NT time they were measured. Outputs are stamped with the time of the latest odometry.

Subscribers

| Topic                                       | Type                  | Remark |
|---------------------------------------------|-----------------------|--------|
| {root}/input/odom_twist                     | struct:Twist3d        | Twist from the last odometry timestamp to this one. Send every one (the node reads the whole queue) |
| {root}/input/tag_layout                     | string                | Field layout JSON: WPILib 2027 fields JSON (`field-tags`) or a pre-2027 AprilTagFieldLayout (`tags`). Defaults to 2025 Reefscape (welded). A new layout waits for a new prior |
| {root}/input/pose_initial_guess             | struct:Pose3d         | Pose prior; resets the graph to this pose (stdev 1 rad / 1 m per axis) at its timestamp. Nothing is estimated until one arrives |
| {root}/{camera name}/input/tags             | struct:TagDetection[] | Tags seen in one frame: `uint32 id; double cx1, cy1, ... cx4, cy4` (corners in raw, distorted pixels; the node undistorts them) |
| {root}/{camera name}/input/robotTcam        | struct:Transform3d    | Robot to camera transform |
| {root}/{camera name}/input/cam_intrinsics   | double[]              | 12 values: [fx fy cx cy] then 8 OpenCV distortion coefficients [k1 k2 p1 p2 k3 k4 k5 k6] |

Publishers

| Topic                                     | Type            | Remark |
|-------------------------------------------|-----------------|--------|
| {root}/output/optimized_pose              | struct:Pose3d   | Field to robot pose at the latest odometry time |
| {root}/output/optimized_traj              | struct:Pose3d[] | Every pose in the 5 s smoother window, oldest first; sent at most 5 Hz (robot time) |
| {root}/output/pose_stddev                 | double[]        | Standard deviation of that pose. Order is [rx ry rz tx ty tz] |
| {root}/output/odom_scale                  | double          | Estimated odometry translation scale (true travel / reported); ~1 when odometry is accurate. Learned only while driving with tags in view; held otherwise |
| {root}/output/ready_to_optimize           | boolean         | True once a prior and odometry after it have arrived. A camera without intrinsics and robotTcam has its frames dropped without blocking this |
| {root}/output/had_issue                   | boolean         | True if an input was dropped this loop (non-finite prior, twist or tag corners; a tag with an unknown ID, older than the smoother window, or behind the camera at the current estimate) or the optimizer threw and the smoother restarted from the last published pose. Dropped inputs never reach the estimate, so this alone does not mean the published pose is bad; e.g. a stray tag whose ID the layout puts elsewhere sets it on every frame that sees the tag |
| {root}/output/loop_time_ms                | double          | How long the last loop iteration took |
| {root}/{camera name}/output/seen_tags     | struct:Pose3d[] | Layout poses of the tags in each frame the camera sent (input/tags), except those in rejected_tags; empty from 120 ms after the last frame that had tags. Stamped with the frame's timestamp (a frame that arrives after a later-stamped clear is stamped just after it). Poses come from the current tag_layout (2025 Reefscape until one is sent); IDs not in it are left out |
| {root}/{camera name}/output/rejected_tags | struct:Pose3d[] | Layout poses of the tags the localizer refused because the layout puts them behind the camera: a stray tag or a misread ID. Same timing as seen_tags |
| {root}/{camera name}/output/camera_pose   | struct:Pose3d   | Field to camera pose (optimized_pose * robotTcam), sent with each optimized_pose |

## Visualizing in AdvantageScope

Needs AdvantageScope 2027 beta 2 or later. In a 3D Field tab, add `{root}/output/optimized_pose` as a Robot. For each camera, add `{root}/{camera name}/output/camera_pose` as a Camera, then drag that camera's `{root}/{camera name}/output/seen_tags` onto it as a Vision Target child. Lines go from the camera to every tag in its latest frame; pick one color per camera. Add `rejected_tags` the same way, in red, to spot stray tags. No lines are drawn until the first `optimized_pose`, because `camera_pose` starts with it. Right-click the field to look through any camera (set its FOV and aspect ratio on the Camera object). On older AdvantageScope, which has no Camera object, put `seen_tags` under the Robot instead; the lines then start at the robot's origin, not the camera. The same works live, on logs from the recorder, and on nt-replay `--out` logs.

# Notes

WPILib v2027.0.0-alpha-8 vendors Eigen 5.0.1 (`tag = "5.0.1"` in [upstream_utils/eigen.py](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/upstream_utils/eigen.py)). CMakeLists.txt fetches the same Eigen 5.0.1 (`bc3b39870ecb690a623a3f49149a358b95c5781d`) and builds both GTSAM and WPILib against it (`GTSAM_USE_SYSTEM_EIGEN`, `WPILIB_USE_SYSTEM_EIGEN`). When bumping WPILib, check that file and move the Eigen pin with it.
