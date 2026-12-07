#!/usr/bin/env bash
# Run every scenario x noise setting: fresh gtsam-node per run, then the sim.
# Runs JOBS pairs in parallel, each on its own NT port; launches the jar directly (no Gradle per run).
# Usage: run_matrix.sh [OUT_DIR]   (env SCENARIOS / NOISES / SEEDS / JOBS / SIM_SPEED / SIM_VISION /
#        SIM_BLACKOUT / PORT_BASE override; FORCE=1 to write into an OUT_DIR that already has logs)
# Run i uses NT port PORT_BASE + 2i (PORT_BASE defaults to 20000), so concurrent sweeps need
# non-overlapping ranges.
# Exits non-zero if any run failed (sim error or timeout, node died, sim didn't finish), has
# estimates that don't line up with truth, or has no gtsam estimates; the summary is still written.
# SIGINT/SIGTERM stop the sweep and every node and sim it started (exit 130/143). A wrapper that
# starts this as a background job of a non-interactive shell should send SIGTERM: SIGINT is ignored
# there and bash can't trap it.
set -uo pipefail
# Every process this script started, parents before children
descendants() { local c; for c in $(pgrep -P "$1"); do echo "$c"; descendants "$c"; done; }
# Not `kill 0`: when run from another script, that would also kill the caller's process group.
# xargs is frozen first so it can't start a run between the walk and the kill; each run's own trap
# stops its node and sim (timeout runs in its own process group, so it has to be signalled by pid).
cleanup() {  # args: exit code
  trap "" INT TERM
  echo "interrupted" >&2
  local p xs=()
  for p in $(descendants $$); do [ "$(ps -o comm= -p "$p")" = xargs ] && xs+=("$p"); done
  [ ${#xs[@]} -gt 0 ] && kill -STOP "${xs[@]}" 2>/dev/null
  kill $(descendants $$) 2>/dev/null
  [ ${#xs[@]} -gt 0 ] && kill -CONT "${xs[@]}" 2>/dev/null
  wait
  exit "$1"
}
trap 'cleanup 130' INT
trap 'cleanup 143' TERM
# Prints which of the ports first, first+2, ... (count of them) already have a listener. A port in
# use doesn't fail cleanly: the node can join another process's NT server and publish into it.
# SO_REUSEADDR: TIME_WAIT left by an earlier sweep is fine, a listener isn't.
busy_ports() {  # args: first count
  python3 - "$1" "$2" <<'PY'
import socket, sys
base, n = int(sys.argv[1]), int(sys.argv[2])
for p in range(base, base + 2 * n, 2):
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(("", p))
    except OSError:
        print(p)
    finally:
        s.close()
PY
}
export -f busy_ports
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
export PORT_BASE=${PORT_BASE:-20000}
# One line per run: index scenario noise seed
runs=$(
  i=0
  for seed in $SEEDS; do for s in $SCENARIOS; do for n in $NOISES; do
    # slip needs translational acceleration and collisions need moving wheels, so these would
    # repeat none
    case "$s:$n" in SPIN:slip | STATIONARY:slip | STATIONARY:collision) continue ;; esac
    echo "$i $s $n $seed"; i=$((i + 1))
  done; done; done
)
nruns=$(wc -l <<<"$runs")
# Up front, so an overlapping sweep stops before it starts anything. This is a snapshot (the other
# sweep binds its later ports only as its runs start), so run_one checks its own port again.
busy=$(busy_ports "$PORT_BASE" "$nruns")
if [ -n "$busy" ]; then
  echo "NT ports in use: $(echo $busy); another sweep may be running. Set PORT_BASE to a free range" \
    "($nruns runs need ports PORT_BASE..PORT_BASE+$((2 * (nruns - 1))))" >&2
  exit 1
fi

run_one() {  # args: index scenario noise seed
  # NT4 on this port. Clear of 5810 (every sim binds it briefly at startup) and of
  # macOS services such as AirPlay (5000, 7000) and screen sharing (5900)
  local port=$((PORT_BASE + 2 * $1)) tag
  tag="$(echo "$2" | tr A-Z a-z)_${3//,/+}_s$4"
  # Checked again right before use: the startup check can't see a sweep that hasn't reached this
  # port yet
  if [ -n "$(busy_ports "$port" 1)" ]; then
    echo "$tag FAILED: NT port $port in use (another sweep in this PORT_BASE range?)"
    return 1
  fi
  # The runner's trap SIGTERMs this shell on Ctrl-C or SIGTERM; stop the node and sim here, on that
  # or any other exit. A node left running would join a later sweep's run on this port.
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
# pipeline finishes. Grouped so `wait` gets the whole pipeline's status (pipefail), not tee's.
{ xargs -P "$JOBS" -L 1 bash -c 'run_one "$@"' _ <<<"$runs" | tee "$OUT/runs.txt"; } &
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
