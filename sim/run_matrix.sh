#!/usr/bin/env bash
# Run every scenario x noise setting: fresh gtsam-node per run, then the sim.
# Runs JOBS pairs in parallel, each on its own NT port; launches the jar directly (no Gradle per run).
# Usage: run_matrix.sh [OUT_DIR]   (env SCENARIOS / NOISES / SEEDS / JOBS / SIM_SPEED / SIM_VISION override)
set -u
cd "$(dirname "$0")"
OUT=${1:-logs/matrix}
SCENARIOS=${SCENARIOS:-"STRAIGHT STRAFE SPIN STATIONARY SQUARE MIXED"}
NOISES=${NOISES:-"none gyro wheel wear azimuth carpet+ carpet- quant all cam"}
SEEDS=${SEEDS:-1}
JOBS=${JOBS:-6}
export JAVA_HOME=${JAVA_HOME:-$HOME/wpilib/2027_alpha7/jdk}
mkdir -p "$OUT"
./gradlew build extractReleaseNative -x test -q --console=plain || exit 1
export SIM_SPEED=${SIM_SPEED:-1}
# Limited vision runs one camera, and the node waits for every configured camera
if [ -z "${NODE_CONFIG:-}" ]; then NODE_CONFIG=gtsam_sim.json; [ "${SIM_VISION:-}" = limited ] && NODE_CONFIG=gtsam_sim_1cam.json; fi
export NODE_CONFIG
export NODE=${NODE:-$PWD/../build/bin/gtsam-node} JAR=$PWD/build/libs/sim.jar LIB=$PWD/build/jni/release OUT

run_one() {  # args: index scenario noise seed
  # NT4 on this port. Clear of 5810 (every sim binds it briefly at startup) and of
  # macOS services such as AirPlay (5000, 7000) and screen sharing (5900)
  local port=$((20000 + 2 * $1)) tag
  tag="$(echo "$2" | tr A-Z a-z)_${3/,/+}_s$4"
  GTSAM_NT_PORT=$port "$NODE" "$NODE_CONFIG" >"$OUT/$tag.node.txt" 2>&1 &
  local node_pid=$!
  SIM_NT_PORT=$port SIM_SCENARIO=$2 SIM_NOISE=$3 SIM_SEED=$4 SIM_LOG_DIR="$PWD/$OUT" SIM_LOG_NAME="$tag" \
    DYLD_LIBRARY_PATH=$LIB timeout 180 "$JAVA_HOME/bin/java" -Djava.library.path="$LIB" -jar "$JAR" \
    >"$OUT/$tag.sim.txt" 2>&1
  echo "$tag exit $?"
  kill "$node_pid" 2>/dev/null; wait "$node_pid" 2>/dev/null
}
export -f run_one

i=0
for seed in $SEEDS; do for s in $SCENARIOS; do for n in $NOISES; do
  echo "$i $s $n $seed"; i=$((i + 1))
done; done; done | xargs -P "$JOBS" -L 1 bash -c 'run_one "$@"' _

./analyze.py "$OUT"/*.wpilog --csv >"$OUT/summary.csv"
echo "summary: $OUT/summary.csv"
