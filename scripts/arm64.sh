#!/usr/bin/env bash
# Cross-compile gtsam-node for arm64 coprocessors (PhotonVision images on Debian trixie or
# Ubuntu 26.04; anything with glibc >= 2.41), deploy it over SSH, and run it there.
#
#   scripts/arm64.sh setup    # once: WPILib trixie toolchain + static OpenCV into $CROSS_DIR
#   scripts/arm64.sh build    # cross-build into build-arm64/
#   scripts/arm64.sh deploy   # build, then copy stripped gtsam-node + gtsam-recorder, configs
#                             # and a VERSION file (git describe) to the box
#   scripts/arm64.sh run [config.json]
#                             # deploy, then run on the box in the foreground (Ctrl-C stops it).
#                             # Default config: sim/gtsam_sim.json with ntServerURI rewritten
#                             # to this machine's address as the box sees it, so the node
#                             # talks to a sim running here.
#
# Environment:
#   TARGET        ssh destination (default photon@photonvision.local)
#   CROSS_DIR     toolchain + OpenCV prefix (default ~/gtsam-cross)
#   NT_SERVER     NT server the node connects to in `run` (default: this machine's IP on the
#                 route to TARGET); ignored if the config is passed explicitly
#   GTSAM_NT_PORT passed through to the node (default 5810)
#   JOBS          build parallelism (default nproc - 2)
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
TARGET=${TARGET:-photon@photonvision.local}
CROSS_DIR=${CROSS_DIR:-$HOME/gtsam-cross}
BUILD_DIR=$REPO/build-arm64
REMOTE_DIR=gtsam-node
JOBS=${JOBS:-$(($(nproc) > 2 ? $(nproc) - 2 : 1))}
TOOLCHAIN=$CROSS_DIR/trixie/toolchain-config.cmake
STRIP=$CROSS_DIR/trixie/bin/aarch64-trixie-linux-gnu-strip

TOOLCHAIN_URL=https://github.com/wpilibsuite/opensdk/releases/download/v2027-1/arm64-trixie-2027-x86_64-linux-gnu-Toolchain-14.3.0.tgz
OPENCV_TAG=4.11.0

SSH=(ssh -o LogLevel=error -o BatchMode=yes)

setup() {
  mkdir -p "$CROSS_DIR"
  cd "$CROSS_DIR"
  if [[ ! -f $TOOLCHAIN ]]; then
    echo "== Fetching WPILib arm64 trixie toolchain"
    curl -sSLf "$TOOLCHAIN_URL" | tar xz
  fi
  if [[ ! -d prefix/lib/cmake/opencv4 ]]; then
    echo "== Cross-building OpenCV $OPENCV_TAG (static)"
    [[ -d opencv ]] || git clone -q https://github.com/opencv/opencv -b "$OPENCV_TAG" --depth 1
    cmake -S opencv -B opencv-build -GNinja -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" -DCMAKE_INSTALL_PREFIX="$CROSS_DIR/prefix" \
      -DBUILD_SHARED_LIBS=OFF -DBUILD_opencv_ml=OFF -DBUILD_opencv_objdetect=OFF \
      -DBUILD_opencv_dnn=OFF -DBUILD_opencv_apps=OFF -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF \
      -DWITH_PROTOBUF=OFF -DWITH_OPENEXR=OFF -DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF
    ninja -C opencv-build -j"$JOBS" install
  fi
  echo "== Cross environment ready in $CROSS_DIR"
}

build() {
  [[ -f $TOOLCHAIN && -d $CROSS_DIR/prefix/lib/cmake/opencv4 ]] ||
    { echo "No cross environment in $CROSS_DIR; run: $0 setup" >&2; exit 1; }
  if [[ ! -f $BUILD_DIR/build.ninja ]]; then
    cmake -S "$REPO" -B "$BUILD_DIR" -GNinja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
      -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" -DCMAKE_FIND_ROOT_PATH="$CROSS_DIR/prefix" \
      -DCMAKE_EXE_LINKER_FLAGS="-fuse-ld=mold" -DCMAKE_SHARED_LINKER_FLAGS="-fuse-ld=mold"
  fi
  ninja -C "$BUILD_DIR" -j"$JOBS" gtsam-node gtsam-recorder
}

deploy() {
  build
  # The unstripped binary (debug info) stays in build-arm64/bin for gdb / addr2line.
  local staged=$BUILD_DIR/deploy
  mkdir -p "$staged"
  "$STRIP" -o "$staged/gtsam-node" "$BUILD_DIR/bin/gtsam-node"
  "$STRIP" -o "$staged/gtsam-recorder" "$BUILD_DIR/bin/gtsam-recorder"
  # gtsam-recorder.service attaches this to every log, to match a run to its build
  git -C "$REPO" describe --always --dirty --abbrev=12 > "$staged/VERSION"
  cp "$REPO"/sim/gtsam_sim*.json "$REPO"/3538_*.json "$staged/"
  "${SSH[@]}" "$TARGET" "mkdir -p $REMOTE_DIR"
  rsync -az --info=stats0 -e "${SSH[*]}" "$staged/" "$TARGET:$REMOTE_DIR/"
  echo "== Deployed to $TARGET:~/$REMOTE_DIR ($(du -h "$staged/gtsam-node" | cut -f1) stripped)"
}

run() {
  deploy
  local host=${TARGET#*@} config=${1:-} remote_config
  if [[ -n $config ]]; then
    rsync -az -e "${SSH[*]}" "$config" "$TARGET:$REMOTE_DIR/run.json"
  else
    local server=${NT_SERVER:-$(ip route get "$(getent ahostsv4 "$host" | awk 'NR==1{print $1}')" |
      awk '{for (i = 1; i < NF; i++) if ($i == "src") print $(i + 1)}')}
    [[ -n $server ]] || { echo "Couldn't work out this machine's address; set NT_SERVER" >&2; exit 1; }
    python3 -I -c 'import json, sys; c = json.load(open(sys.argv[1])); c["ntServerURI"] = sys.argv[2]; print(json.dumps(c, indent=2))' \
      "$REPO/sim/gtsam_sim.json" "$server" | "${SSH[@]}" "$TARGET" "cat > $REMOTE_DIR/run.json"
    echo "== Node will connect to the NT server at $server:${GTSAM_NT_PORT:-5810}"
  fi
  # -t so Ctrl-C reaches the node; it is not restarted, unlike the systemd unit.
  exec "${SSH[@]}" -t "$TARGET" \
    "cd $REMOTE_DIR && GTSAM_NT_PORT=${GTSAM_NT_PORT:-5810} exec ./gtsam-node run.json"
}

case ${1:-} in
  setup) setup ;;
  build) build ;;
  deploy) deploy ;;
  run) shift; run "$@" ;;
  *) sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
