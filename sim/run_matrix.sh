#!/usr/bin/env bash
# Run every scenario x noise setting: fresh gtsam-node per run, then the sim.
# Runs JOBS pairs in parallel, each on its own NT port; launches the jar directly (no Gradle per run).
# Usage: run_matrix.sh [OUT_DIR]   (env SCENARIOS / NOISES / SEEDS / JOBS / SIM_SPEED / SIM_VISION override;
#        FORCE=1 to write into an OUT_DIR that already has logs; PORT_BASE (default 20000): run i
#        uses NT port PORT_BASE + 2i, so concurrent sweeps need non-overlapping ranges)
# Exits non-zero if any run failed (sim error or timeout, node died, sim didn't finish), has
# estimates that don't line up with truth, or has no gtsam estimates; the summary is still written.
# SIGINT/SIGTERM stop the sweep and every node and sim it started.
set -uo pipefail
# Every process this script started, parents before children
descendants() { local c; for c in $(pgrep -P "$1"); do echo "$c"; descendants "$c"; done; }
# Not `kill 0`: when run from another script, that would also kill the caller's process group.
# Killing xargs first stops new runs; each run's own trap stops its node and sim (timeout runs in
# its own process group, so it has to be signalled by pid).
trap 'trap "" INT TERM; echo "interrupted" >&2; kill $(descendants $$) 2>/dev/null; wait; exit 130' INT TERM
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
if [ -z "${NODE_CONFIG:-}" ]; then NODE_CONFIG=gtsam_sim.json; [ "${SIM_VISION:-}" = limited ] && NODE_CONFIG=gtsam_sim_1cam.json; fi
export NODE_CONFIG
export NODE=${NODE:-$PWD/../build/bin/gtsam-node} JAR=$PWD/build/libs/sim.jar LIB=$PWD/build/jni/release OUT
export PORT_BASE=${PORT_BASE:-20000}
nruns=$(( $(wc -w <<<"$SEEDS") * $(wc -w <<<"$SCENARIOS") * $(wc -w <<<"$NOISES") ))
# A port already in use doesn't fail cleanly: the node can join another process's NT server and
# publish into it. Bind-test every port the sweep will use (SO_REUSEADDR: TIME_WAIT left by an
# earlier sweep is fine, a listener isn't).
python3 - "$PORT_BASE" "$nruns" <<'PY' || exit 1
import socket, sys
base, n = int(sys.argv[1]), int(sys.argv[2])
busy = []
for p in range(base, base + 2 * n, 2):
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(("", p))
    except OSError:
        busy.append(p)
    finally:
        s.close()
if busy:
    print(f"NT ports in use: {busy}; another sweep may be running. Set PORT_BASE to a free range "
          f"({n} runs need ports PORT_BASE..PORT_BASE+{2 * (n - 1)})", file=sys.stderr)
    sys.exit(1)
PY

run_one() {  # args: index scenario noise seed
  # NT4 on this port. Clear of 5810 (every sim binds it briefly at startup) and of
  # macOS services such as AirPlay (5000, 7000) and screen sharing (5900)
  local port=$((PORT_BASE + 2 * $1)) tag
  tag="$(echo "$2" | tr A-Z a-z)_${3//,/+}_s$4"
  # Background jobs of a non-interactive shell ignore SIGINT, so on Ctrl-C (or any exit) stop the
  # node and sim here. A node left running would join a later sweep's run on this port.
  local node_pid sim_pid
  trap 'kill $sim_pid $node_pid 2>/dev/null; exit 130' INT TERM
  trap 'kill $sim_pid $node_pid 2>/dev/null' EXIT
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

# In the background so a signal runs the trap right away; bash defers traps until a foreground
# pipeline finishes
{
  i=0
  for seed in $SEEDS; do for s in $SCENARIOS; do for n in $NOISES; do
    echo "$i $s $n $seed"; i=$((i + 1))
  done; done; done | xargs -P "$JOBS" -L 1 bash -c 'run_one "$@"' _ | tee "$OUT/runs.txt"
} &
wait $!
status=$?

./analyze.py "$OUT"/*.wpilog --csv >"$OUT/summary.csv" || status=1
echo "summary: $OUT/summary.csv"
# Estimates are scored at exactly matching truth timestamps; more than 1% unmatched means the
# timebases disagree and the scores leave samples out. A node that stays up but never publishes
# leaves gtsam with no samples at all.
python3 - "$OUT/summary.csv" <<'PY' || status=1
import csv, sys
rows = list(csv.DictReader(open(sys.argv[1])))
bad = [r for r in rows if int(r["unmatched"]) > 0.01 * (int(r["n"]) + int(r["unmatched"]))]
for r in bad:
    print(f"{r['run']} {r['estimator']}: {r['unmatched']} of {int(r['n']) + int(r['unmatched'])} samples unmatched")
empty = [r for r in rows if r["estimator"] == "gtsam" and int(r["n"]) == 0]
for r in empty:
    print(f"{r['run']} gtsam: no estimates")
sys.exit(1 if bad or empty else 0)
PY
if [ "$status" -ne 0 ]; then
  echo "SWEEP FAILED:" >&2
  grep FAILED "$OUT/runs.txt" >&2
  exit 1
fi
