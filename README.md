# Setup

These instructions are intended for use on Linux (including WSL) only.

You'll probably need to install these packages:

```
build-essential cmake ninja-build mold
```

With these packages installed, configure using CMake. I'm using Ninja, but any generator will work. And mold is just insanely fast

```
cmake -B build -GNinja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXE_LINKER_FLAGS="-fuse-ld=mold" -DCMAKE_SHARED_LINKER_FLAGS="-fuse-ld=mold"
```

For Windows, use this instead: `cmake -B build -S .`

Depending on your RAM, you may need to use `-j <number>` to control the number of jobs when building.

And build and run the actual executable! This will take a while

```
clear && cmake --build build --target gtsam-node && ./build/bin/gtsam-node
```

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

`run` uses `sim/gtsam_sim.json` with `ntServerURI` set to this machine's address on the route to the box, so the node connects to a sim running here. Pass a config path to use that file instead. `TARGET` sets the SSH destination (default `photon@photonvision.local`), and `NT_SERVER` and `GTSAM_NT_PORT` set where the node connects. To run the sim against the node on the box, use the same port on both sides:

```bash
GTSAM_NT_PORT=20000 scripts/arm64.sh run
# in another terminal, from sim/ (after ./gradlew build extractReleaseNative -x test)
SIM_NT_PORT=20000 SIM_SCENARIO=MIXED SIM_NOISE=none SIM_SEED=1 SIM_LOG_DIR=logs/box SIM_LOG_NAME=mixed \
  ~/wpilib/2027_alpha7/jdk/bin/java -Djava.library.path=$PWD/build/jni/release -jar build/libs/sim.jar
./analyze.py logs/box/mixed.wpilog
```

# Running a photon sim example

[This sim example](https://github.com/PhotonVision/champs_2024/tree/gtsam-testing/sim_projects/apriltag_yaw_only) in the gtsam-testing branch is set up to provide simulated data to the current build of gtsam-playground. Just run it as a robot simulation project! The NT server URI is set by changing the JSON below. If you're running this in WSL2, the URI must be set to the IP address of your computer in **Windows**.

I visualize output data usually using advantagescope. The 3d visualizer is great.

In order for the data transfer to work properly, start advantagescope, then sim, then run gtsam-node. The /SmartDashboard/VisionSystemSim-main/Sim Field/Gtsam Robot topic will show the fused pose of the robot.

`GTSAM_NT_PORT` overrides the NT4 server port (1-65535; default 5810), for example to run several sim and node pairs side by side, each on its own port. The node prints the server and port it connects to, and exits if the value isn't a valid port.

# NT API

As of right now, these are our publishers/subscribers. The NT4-provided set timestamp is used for latency compensation. The list of camera names is configured by changing the config JSON. If no arguemnts are provided, the config is pulled from the file `test/resources/simulator.json`. If one argument is provided to gtsam-node, then that arguemnt is used as the path instead. The JSON example below shows two cameras with given tag corner pixel standard deviations, plus global odometry standard deviations on rotation and translation.

`rotNoise` / `transNoise` are the per-step stdev floor (rad, m) for each odometry twist, in order [x y z]. Because it is per step, the floor alone accumulates `floor * sqrt(steps)`: at 50 Hz, 4 mm per step is about 28 mm of drift per second even when stationary, so keep it small.

The optional `rotNoisePerSqrtRadian` and `transNoisePerSqrtMeter` make odometry a random walk in distance traveled: each step adds `k^2 * |motion|` of variance, where |motion| is the twist's rotation angle or translation distance, so `sigma^2 = floor^2 + k^2 * |motion|`. `k` is the stdev accumulated over 1 rad / 1 m of motion, independent of loop rate; over `d` meters it grows as `k * sqrt(d)`. They default to 0 (fixed per-step noise). As a starting point, `transNoisePerSqrtMeter` of 0.02 (2 cm after 1 m, 6 cm after 9 m) and `rotNoisePerSqrtRadian` of 0.005 with a gyro; tune from logs.

A [reference implementation from robot code](https://github.com/PhotonVision/champs_2024/blob/gtsam-testing/sim_projects/apriltag_yaw_only/src/main/java/frc/robot/GtsamInterface.java) is also available.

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
    "transNoisePerSqrtMeter": [ 0.02, 0.02, 0.02 ]
}

```

Subscribers

| Topic                                     | Type                  | Remark                                                                            |
|-------------------------------------------|-----------------------|-----------------------------------------------------------------------------------|
| {root}/{camera name}/input/tags           | [struct:TagDetection[]](https://github.com/PhotonVision/champs_2024/blob/gtsam-testing/sim_projects/apriltag_yaw_only/src/main/java/frc/robot/TagDetectionStruct.java) | List of currently observed tags. The image coordinates must be un-distorted first |
| {root}/{camera name}/input/robotTcam      | struct:Transform3d    | Current robot->camera transform                                                   |
| {root}/{camera name}/input/cam_intrinsics | double[]              | Camera pinhole-only intrinsics, order must be [fx fy cx cy]                       |
| {root}/input/odom_twist                   | struct:Twist3d        | Twist from the last timestamp to now                                              |

Publishers

| Topic                        | Type            | Remark                                                                         |
|------------------------------|-----------------|--------------------------------------------------------------------------------|
| {root}/output/optimized_pose | struct:Pose3d   | The optimized pose/its timestamp                                               |
| {root}/output/optimized_traj | struct:Pose3d[] | List of (some subset of) optimized past poses over time                        |
| {root}/output/pose_stddev    | double[]        | Standard deviation of most recent optimized pose. Order is [rx ry rz tx ty tz] |
| {root}/output/odom_scale     | double          | Estimated odometry translation scale (true travel / reported); ~1 when odometry is accurate. Learned only while driving with tags in view; held otherwise |

# Notes

WPILib uses a version of Eigen from https://github.com/wpilibsuite/allwpilib/blob/main/upstream_utils/update_eigen.py#L100 SHA is 96880810295b65d77057f4a7fb83a99a590122ad
