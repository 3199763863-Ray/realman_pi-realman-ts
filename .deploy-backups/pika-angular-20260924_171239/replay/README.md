# Pika RealMan rosbag replay

This standalone project replays the Pika velocity and optional gripper streams
from a supplied rosbag archive into the production Pika ingress boundary. It
is deliberately isolated from the `realman_pi` source tree: the Compose file
uses the host ROS graph and IPC namespace, but mounts only this project,
`config/`, `bags/`, and `logs/`. It never starts a driver or behavior-tree
executor.

`ReplayNode` owns the ROS executor and exposes `spin_once()` to the internal
scheduler; operators use the `replay.sh` wrapper. Runtime settings live in
[`config/runtime.env`](config/runtime.env), while the strict topic/frame/limit
contract lives in [`config/replay.yaml`](config/replay.yaml).

## Prerequisites

- A Linux host with Bash, Docker Compose v2, `rsync`, and SSH for deployment.
- The production-compatible base image named by
  `REALMAN_BASE_IMAGE` (default `rm65-humble-rviz:local`).
- A running `realman_pi` stack with the Pika control tree available on the same
  ROS domain. The replay defaults to domain `65`, `ROS_LOCALHOST_ONLY=0`, and
  Fast DDS UDPv4; review `config/runtime.env` before changing these values.
- `bags/pika_realman_demo.tar.xz` (or another archive directly under `bags/`).
  The wrapper rejects paths outside that directory. Bag archives and generated
  logs are ignored by Git; supply the archive separately from the clone.

Build the image without starting a replay:

```bash
cd ~/pika_realman_replay
./replay.sh build
```

## Production workflow

Start the long-lived production drivers and Web control, then explicitly start
the persistent input router. Input-mode selection remains a manual Web action:

```bash
cd ~/realman_pi
./rm65 up
REALMAN_BT_DRY_RUN=false ./rm65 bt control
```

In `http://<production-host>:8765`, select **Pika / 速度控制** (Pika / velocity) and wait
for `ACTIVE`. With `REALMAN_BT_DRY_RUN=false`, entering this mode also performs
the configured three-arm Pika entry pose; clear the cell and keep the emergency
stop reachable before selecting it. The Web selection is still required even
though the replay program never selects a mode itself.

Run the archive once as a read-only preflight. This checks the bag, required
subscribers, coordinate services, and `pikavelocity` state. It does not select a
coordinate, publish a velocity or gripper message, or perform cleanup:

```bash
cd ~/pika_realman_replay
./replay.sh run bags/pika_realman_demo.tar.xz
```

Only after reviewing that output and the physical cell should an operator opt
into real arm and gripper replay:

```bash
./replay.sh run bags/pika_realman_demo.tar.xz --execute
```

`--execute` selects the identity WORK aliases `l/work/pikabase` and
`r/work/pikabase`, then replays the archive through exactly these ingress
topics. RealMan velocity initialization does not support BASE, so zero
translation and the identity quaternion make WORK express the same vectors as
each arm's recorded BASE frame; this is not a general coordinate transform.
The Pika router requires these verified `pikabase` frames. Keyboard and other
default sessions retain their configured `cell` frames and limits.

| Arm | Recorded frame | Velocity ingress | Gripper ingress |
| --- | --- | --- | --- |
| `l` | `l/base_link` | `/pika/l/cartesian_velocity` | `/pika/l/gripper_percentage` |
| `r` | `r/base_link` | `/pika/r/cartesian_velocity` | `/pika/r/gripper_percentage` |

Velocity messages are adapted to `l/work/pikabase` or `r/work/pikabase`, capped
by vector norm at `1.0 m/s` linear and `0.25 rad/s` angular speed, and stamped
with the current ROS clock. Linear and angular vectors are scaled separately
while retaining their directions. Grippers replay by default as `std_msgs/msg/Float32` values in
`[0, 1]`: `0` is closed and `1` is open. Add `--no-grippers` to publish only
velocity records. Pose and unrelated bag topics are ignored.

The scheduler preserves bag order and uses `ReplayNode.spin_once()` internally
while waiting for each recorded timestamp. If mode, coordinate state, graph
subscriptions, timestamps, or consumers become unsafe, it stops before the
next publication. At normal completion and on failures after coordinate
selection, cleanup publishes a zero velocity for both arms, waits longer than
the driver's `100 ms` watchdog, and verifies restoration to the configured
`cell` WORK frame (`l/work/cell`, `r/work/cell`) for every arm whose replay
selection may have taken effect. Cleanup never sends a gripper zero: zero
would close a gripper rather than stop it. A terminal-zero publication is not
proof of a physical stop; coordinate restoration must also pass its service
response and fresh-state checks.

Ctrl-C (`SIGINT`) and `SIGTERM` stop playback through this same cleanup path.
Signal handlers request cancellation; the runner checks between bounded setup
operations, scheduler waits, and record publications before continuing work.
The CLI keeps the ROS context alive until terminal zeros, the watchdog wait,
and bounded coordinate restoration finish. Further termination signals are
deferred during cleanup and resource teardown, so wait for the reported exit
code instead of sending another signal to skip those steps.

## Exit codes and recovery

The command returns these stable codes:

| Code | Meaning |
| ---: | --- |
| `0` | Offline inspection, read-only preflight, or replay and cleanup completed successfully. |
| `2` | Archive/configuration, extraction, or bag validation failure. |
| `3` | ROS graph preflight or node initialization failure. |
| `4` | `pikabase` selection or coordinate verification failure. |
| `5` | Runtime scheduling/publication failure. |
| `6` | Cleanup failed, including a terminal-zero error or unverified `cell` restoration; this takes precedence over the original failure. |

The wrapper also returns `2` for invalid command arguments or archive paths;
Docker/build/SSH failures can return their own nonzero status. Read the error
text alongside the code.

If cleanup returns code `6`, keep the cell stopped and leave the router in
`none` or otherwise inactive. Inspect `/l/coordinates/state` and
`/r/coordinates/state`, then restore each affected arm explicitly and verify the
state. The following example runs both restorations in the already running
production driver container, with its ROS environment and domain:

```bash
cd ~/realman_pi
docker compose exec -T realman_bringup_remote bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/rm65_ws/install/setup.bash
  ros2 service call /l/coordinates/select_work realman_msgs/srv/SelectFrame "{name: cell}"
  ros2 service call /r/coordinates/select_work realman_msgs/srv/SelectFrame "{name: cell}"
  ros2 topic echo --once --qos-durability transient_local /l/coordinates/state std_msgs/msg/String
  ros2 topic echo --once --qos-durability transient_local /r/coordinates/state std_msgs/msg/String
'
```

Do not rerun the archive until both states report `current_work: cell`, the
respective `l/work/cell` and `r/work/cell` frames, `matched: true`,
`work_matched: true`, `motion_allowed: true`, and `api2_status: 0`, with the
configured pose. The service responses must also report success and active
name `cell`. If a service or state topic is unavailable, stop the
production control tree and follow the normal driver recovery procedure before
attempting another replay.

## Inspect, deploy, and validate

Offline archive inspection reports selected topic counts, frame mappings,
limits, observed speeds, clamp counts, and whether terminal velocity records
are zero. It does not initialize ROS:

```bash
./replay.sh inspect bags/pika_realman_demo.tar.xz
```

Deploy to the isolated remote directory `$HOME/pika_realman_replay`; deployment
uploads the project and selected bag, builds the replay image remotely, and
runs `inspect` only. It uses its own Compose project and does not change or
restart production `realman_pi` containers; the compatible base image must
already exist on the destination:

```bash
./replay.sh deploy realman_local
ssh realman_local 'cd "$HOME/pika_realman_replay" && ./replay.sh inspect bags/pika_realman_demo.tar.xz'
```

Automated validation is always no-motion. It may run shell syntax checks,
Compose config, unit/operator tests, image builds, and read-only `inspect` or
preflight checks, but it never runs a real replay with `--execute` and never
publishes a hardware velocity or gripper command. Tests of execute handling
use injected fake nodes or a fake Docker command in isolation.

Basic local checks are:

```bash
cd ~/pika_realman_replay
bash -n replay.sh
bash -n config/docker/entrypoint.sh
docker compose --env-file config/runtime.env config >/dev/null
./replay.sh build
./replay.sh inspect bags/pika_realman_demo.tar.xz
git diff --check
```

Hardware behavior remains an operator acceptance step requiring a cleared
cell, a reachable emergency stop, and explicit decisions for both the Pika
mode entry movement and the replay command above.
