#!/usr/bin/env bash
# Run every scenario x noise setting: fresh gtsam-node per run, then the sim.
# Runs JOBS pairs in parallel, each on its own NT port; launches the jar directly (no Gradle per run).
# Usage: run_matrix.sh [OUT_DIR]   (env SCENARIOS / NOISES / SEEDS / JOBS / SIM_SPEED / SIM_VISION override;
#        FORCE=1 to write into an OUT_DIR that already has logs)
# Exits non-zero if any run failed (sim error or timeout, node died, sim didn't finish) or has
# estimates that don't line up with truth; the summary is still written.
set -uo pipefail
trap 'echo "interrupted" >&2; exit 130' INT TERM
cd "$(dirname "$0")"
OUT=${1:-logs/matrix}
SCENARIOS=${SCENARIOS:-"STRAIGHT STRAFE SPIN STATIONARY SQUARE MIXED"}
NOISES=${NOISES:-"none gyro wheel wear azimuth carpet+ carpet- quant all cam outlier slip collision"}
SEEDS=${SEEDS:-1}
JOBS=${JOBS:-6}
export JAVA_HOME=${JAVA_HOME:-$HOME/wpilib/2027_alpha7/jdk}
if ls "$OUT"/*.wpilog >/dev/null 2>&1 && [ "${FORCE:-}" != 1 ]; then
  echo "$OUT already has logs; analyze.py would mix them into this sweep. Use another dir or FORCE=1." >&2
  exit 1
fi
mkdir -p "$OUT" && OUT=$(cd "$OUT" && pwd)  # runs log to $OUT from the sim dir
./gradlew build extractReleaseNative -x test -q --console=plain || exit 1
export SIM_SPEED=${SIM_SPEED:-1}
# Limited vision runs one camera, and the node waits for every configured camera
if [ -z "${NODE_CONFIG:-}" ]; then
  NODE_CONFIG=gtsam_sim.json
  [ "${SIM_VISION:-}" = limited ] && NODE_CONFIG=gtsam_sim_1cam.json
  [ "${SIM_CAMERAS:-}" = 3538 ] && NODE_CONFIG=gtsam_sim_3538.json
fi
export NODE_CONFIG
export NODE=${NODE:-$PWD/../build/bin/gtsam-node} JAR=$PWD/build/libs/sim.jar LIB=$PWD/build/jni/release OUT

run_one() {  # args: index scenario noise seed
  # NT4 on this port. Clear of 5810 (every sim binds it briefly at startup) and of
  # macOS services such as AirPlay (5000, 7000) and screen sharing (5900)
  local port=$((${PORT_BASE:-20000} + 2 * $1)) tag
  tag="$(echo "$2" | tr A-Z a-z)_${3//,/+}_s$4"
  # Background jobs of a non-interactive shell ignore SIGINT, so on Ctrl-C (or any exit) stop the
  # node and sim here. A node left running would join a later sweep's run on this port.
  local node_pid sim_pid
  trap 'kill $sim_pid $node_pid 2>/dev/null; exit 130' INT TERM
  trap 'kill $node_pid 2>/dev/null' EXIT
  GTSAM_NT_PORT=$port "$NODE" "$NODE_CONFIG" >"$OUT/$tag.node.txt" 2>&1 &
  node_pid=$!
  SIM_NT_PORT=$port SIM_SCENARIO=$2 SIM_NOISE=$3 SIM_SEED=$4 SIM_LOG_DIR="$OUT" SIM_LOG_NAME="$tag" \
    DYLD_LIBRARY_PATH=$LIB timeout 180 "$JAVA_HOME/bin/java" -Djava.library.path="$LIB" -jar "$JAR" \
    >"$OUT/$tag.sim.txt" 2>&1 &
  sim_pid=$!
  wait "$sim_pid"  # interruptible, unlike a foreground command, so the trap runs right away
  local rc=$? why=()
  [ "$rc" -eq 0 ] || why+=("sim exit $rc")
  kill -0 "$node_pid" 2>/dev/null || why+=("node died")
  grep -qx done "$OUT/$tag.sim.txt" || why+=("sim did not finish")
  kill "$node_pid" 2>/dev/null; wait "$node_pid" 2>/dev/null
  if [ ${#why[@]} -gt 0 ]; then
    echo "$tag FAILED: $(IFS=,; echo "${why[*]}")"
    return 1
  fi
  echo "$tag ok"
}
export -f run_one

i=0
for seed in $SEEDS; do for s in $SCENARIOS; do for n in $NOISES; do
  # slip needs translational acceleration and collisions need moving wheels, so these would
  # repeat none
  case "$s:$n" in SPIN:slip | STATIONARY:slip | STATIONARY:collision) continue ;; esac
  echo "$i $s $n $seed"; i=$((i + 1))
done; done; done | xargs -P "$JOBS" -L 1 bash -c 'run_one "$@"' _ | tee "$OUT/runs.txt"
status=$?

./analyze.py "$OUT"/*.wpilog --csv >"$OUT/summary.csv" || status=1
echo "summary: $OUT/summary.csv"
# Estimates are scored at exactly matching truth timestamps; more than 1% unmatched means the
# timebases disagree and the scores leave samples out
python3 - "$OUT/summary.csv" <<'PY' || status=1
import csv, sys
bad = [r for r in csv.DictReader(open(sys.argv[1]))
       if int(r["unmatched"]) > 0.01 * (int(r["n"]) + int(r["unmatched"]))]
for r in bad:
    print(f"{r['run']} {r['estimator']}: {r['unmatched']} of {int(r['n']) + int(r['unmatched'])} samples unmatched")
sys.exit(1 if bad else 0)
PY
if [ "$status" -ne 0 ]; then
  echo "SWEEP FAILED:" >&2
  grep FAILED "$OUT/runs.txt" >&2
  exit 1
fi
