# Tools

## Record a robot run (`gtsam-recorder`)

`gtsam-recorder` runs on the coprocessor next to gtsam-node and records what the node receives
from the robot, so a real run can be replayed later with `nt-replay`. The roboRIO doesn't
log NT for this. The recorder is a second NT client on the node's machine, so it gets the
same traffic at the same time the node does.

```sh
build/bin/gtsam-recorder 3538_beta.json --dir logs   # [--photon] [--max-mb 4096] [--attach file]...
```

It reads `rootTableName` and `ntServerURI` from the node's config (port: `GTSAM_NT_PORT`,
default 5810) and records `<root>/` (the node's inputs and outputs), `/.schema/`,
`/FMSInfo/` and `/gtsam_recorder/`. That last one is for anything the robot publishes only for
the recorder, kept out of the root table so it doesn't wake the node. The robot should publish
`/gtsam_recorder/clock` = `[FPGA µs, Phoenix µs]` once per loop. The node's inputs are stamped
in Phoenix time, so this is what maps them onto the robot's own logs. With `--photon` it also records `/photonvision/`: the raw pipeline results, all
cameras, whichever coprocessor runs them. Replay doesn't need those, but they let you test
changes to the robot's vision filtering.

Each value gets two records:

| Entry | Timestamp | Value |
|---|---|---|
| `NT:<topic>` | the stamp the robot set, which the node uses in the graph (moved onto this machine's clock by ntcore) | the value |
| `NTarrival:<topic>` | when it arrived on this machine | that stamp, in ns |

`nt-replay` pairs them and sends each value at its measured arrival time. Without them it has
to guess the arrival times, as it does for sim logs. The recorder subscribes with the same NT
period as the node, so it gets values within that period (5 ms) of when the node does. Logs made before that change show
the 100 ms batches of NT's default period, and a replay of one sends its inputs in those batches.

The log also holds:
- `recorder/server_time_offset`, every second: Rio NT time = local time + offset, in ns. It
  maps this log onto the Rio's FPGA clock, to line it up with the robot's own logs.
- `recorder/config`: the node config. `recorder/attach/<name>` holds each `--attach` file, e.g.
  the `VERSION` file `scripts/arm64.sh deploy` writes.

Files are named `gtsam_<local time>.wpilog`. A new one starts on every connection to the
robot. In a match the file is renamed `..._<event>_<Q12>.wpilog`, and the next match starts a
new file. Each new file starts with the latest value of every topic, so it replays on its own
(for example, the tag layout is only sent once, at robot boot). Once the `gtsam_*.wpilog` files
pass `--max-mb`, the oldest are deleted.

To run it on the coprocessor, as systemd services with the node:

```sh
scripts/deploy.sh <host>   # [--config 3538_beta.json] [--nt-server ADDR] [--photon] [--no-node] ...
```

This cross-builds both binaries and copies them, the config and a `VERSION` file to
`~/gtsam-node`. Then it installs, enables and restarts `gtsam-node.service` and
`gtsam-recorder.service`. Logs go to `~/gtsam-logs`. `scripts/deploy.sh <host> --remove`
uninstalls both services. Run `scripts/deploy.sh --help` for every option.

Replay a recording against a node:

```sh
build/bin/nt-replay gtsam_..._Q12.wpilog --root /opi_gtsam_localizer --port 5810 --out out/q12.wpilog
```

## Replay (`nt-replay`)

See [sim/README.md](../sim/README.md#replay-a-run-against-another-machine-nt-replay).
