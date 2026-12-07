#!/usr/bin/env bash
# Deploy gtsam-node and gtsam-recorder to a coprocessor and run them as systemd services.
#
#   scripts/deploy.sh HOST [options]
#
# HOST is a hostname or user@hostname (user defaults to photon). Cross-builds both binaries
# (scripts/arm64.sh build; run `scripts/arm64.sh setup` once first), copies them, the config
# and a VERSION file (git describe) to ~/gtsam-node on the box, then installs, enables and
# restarts gtsam-node.service and gtsam-recorder.service. Needs passwordless sudo on the box
# (PhotonVision images have it).
#
# Options:
#   --config FILE     node config to deploy (default 3538_beta.json); the recorder reads the same
#                     file for the root table and NT server
#   --nt-server ADDR  rewrite the deployed config's ntServerURI, e.g. to a sim or nt-replay
#                     running on this machine instead of the robot
#   --no-node         install only the recorder; leave gtsam-node.service alone
#   --no-recorder     install only the node; leave gtsam-recorder.service alone
#   --logs DIR        where the recorder writes on the box (default ~/gtsam-logs)
#   --max-mb N        the recorder deletes its oldest logs past this (default 4096)
#   --photon          the recorder also records /photonvision/ (raw results, all cameras)
#   --no-build        deploy what is already in build-arm64/
#   --remove          stop, disable and uninstall both services (files in ~/gtsam-node stay)
#
# Environment:
#   GTSAM_NT_PORT  NT server port, written into both units (default 5810)
#   JOBS           build parallelism, passed to scripts/arm64.sh
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD_DIR=$REPO/build-arm64
STRIP=${CROSS_DIR:-$HOME/gtsam-cross}/trixie/bin/aarch64-trixie-linux-gnu-strip
SSH=(ssh -o LogLevel=error -o BatchMode=yes -o ConnectTimeout=10)

usage() { sed -n '2,29p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-1}"; }

[[ $# -ge 1 && $1 != -* ]] || usage
TARGET=$1
shift
[[ $TARGET == *@* ]] || TARGET=photon@$TARGET

config=$REPO/3538_beta.json nt_server="" node=1 recorder=1 logs="" max_mb=4096 photon=""
build=1 remove=0
while [[ $# -gt 0 ]]; do
  case $1 in
    --config) config=$2; shift ;;
    --nt-server) nt_server=$2; shift ;;
    --no-node) node=0 ;;
    --no-recorder) recorder=0 ;;
    --logs) logs=$2; shift ;;
    --max-mb) max_mb=$2; shift ;;
    --photon) photon=" --photon" ;;
    --no-build) build=0 ;;
    --remove) remove=1 ;;
    -h|--help) usage 0 ;;
    *) echo "unknown option: $1" >&2; usage ;;
  esac
  shift
done

units=()
((node)) && units+=(gtsam-node)
((recorder)) && units+=(gtsam-recorder)
((${#units[@]})) || { echo "--no-node and --no-recorder leave nothing to do" >&2; exit 1; }

"${SSH[@]}" "$TARGET" true || { echo "can't ssh to $TARGET (try: ssh-copy-id $TARGET)" >&2; exit 1; }
"${SSH[@]}" "$TARGET" "sudo -n true" ||
  { echo "$TARGET needs passwordless sudo to install the services" >&2; exit 1; }

if ((remove)); then
  services=$(printf '%s.service ' "${units[@]}")
  "${SSH[@]}" "$TARGET" "sudo systemctl disable --now $services 2>/dev/null || true;
    cd /etc/systemd/system && sudo rm -f $services && sudo systemctl daemon-reload"
  echo "== Removed ${units[*]} from $TARGET"
  exit 0
fi

[[ -f $config ]] || { echo "no config $config" >&2; exit 1; }
port=${GTSAM_NT_PORT:-5810}
remote_home=$("${SSH[@]}" "$TARGET" 'echo $HOME')
remote_user=${TARGET%@*}
dir=$remote_home/gtsam-node
logs=${logs:-$remote_home/gtsam-logs}
cfg_name=$(basename "$config")

if ((build)); then
  "$REPO/scripts/arm64.sh" build
fi

staged=$BUILD_DIR/deploy-services
rm -rf "$staged"
mkdir -p "$staged/units"
for bin in "${units[@]}"; do
  [[ -x $BUILD_DIR/bin/$bin ]] || { echo "no $BUILD_DIR/bin/$bin; drop --no-build" >&2; exit 1; }
  "$STRIP" -o "$staged/$bin" "$BUILD_DIR/bin/$bin"
done
git -C "$REPO" describe --always --dirty --abbrev=12 > "$staged/VERSION"
if [[ -n $nt_server ]]; then
  python3 -I -c 'import json, sys; c = json.load(open(sys.argv[1])); c["ntServerURI"] = sys.argv[2]; print(json.dumps(c, indent=2))' \
    "$config" "$nt_server" > "$staged/$cfg_name"
else
  cp "$config" "$staged/$cfg_name"
fi

# The node keeps the settings of the gtsam-node.service in the repo root: high priority,
# pinned to CPU 1. The recorder is not pinned and runs at a lower priority.
cat > "$staged/units/gtsam-node.service" <<EOF
[Unit]
Description=GTSAM Meme incarnate
After=network.target

[Service]
Type=simple
User=$remote_user
WorkingDirectory=$dir
Environment=GTSAM_NT_PORT=$port
ExecStart=$dir/gtsam-node $dir/$cfg_name
Nice=-10
AllowedCPUs=1
Restart=always

[Install]
WantedBy=multi-user.target
EOF
cat > "$staged/units/gtsam-recorder.service" <<EOF
[Unit]
Description=Record gtsam-node's NT inputs and outputs for replay
After=network.target

[Service]
Type=simple
User=$remote_user
WorkingDirectory=$dir
Environment=GTSAM_NT_PORT=$port
ExecStart=$dir/gtsam-recorder $dir/$cfg_name --dir $logs --max-mb $max_mb --attach $dir/VERSION$photon
Nice=10
Restart=always

[Install]
WantedBy=multi-user.target
EOF

services=$(printf '%s.service ' "${units[@]}")
"${SSH[@]}" "$TARGET" "mkdir -p $dir/units"
# rsync replaces files by rename, so the running binaries are not touched until the restart
rsync -az --info=stats0 -e "${SSH[*]}" "$staged/" "$TARGET:$dir/"
"${SSH[@]}" "$TARGET" "cd $dir/units && sudo install -m 644 $services /etc/systemd/system/ &&
  sudo systemctl daemon-reload && sudo systemctl enable --quiet $services &&
  sudo systemctl restart $services"

echo "== Deployed $(cat "$staged/VERSION") to $TARGET:$dir (config $cfg_name, NT port $port)"
sleep 3
for unit in "${units[@]}"; do
  state=$("${SSH[@]}" "$TARGET" "systemctl is-active $unit" || true)
  echo "== $unit: $state"
  "${SSH[@]}" "$TARGET" "journalctl -u $unit -n 5 --no-pager -o cat" | sed 's/^/   /'
  [[ $state == active ]] || exit 1
done
((recorder)) && echo "== Recorder logs: $TARGET:$logs"
exit 0
