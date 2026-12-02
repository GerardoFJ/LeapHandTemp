# HaptX G1 on Linux, under Wine

Runs the Windows-only HaptX SDK in Docker (Wine) and talks to the G1 gloves and
the Airpack over USB. The C++ programs live in `HaptXProject/`, and a ROS 2
bridge puts the gloves on topics.

Everything is set in **`haptx.yaml`** and started with **`./haptx`**.

## 1. Setup (once)

There are two images, one per ROS 2 version, and the rest is the same. Pick
the one that matches your robot in `haptx.yaml` (`docker.ros_distro`):

| `docker.ros_distro` | image | Ubuntu |
|---|---|---|
| `jazzy` (default) | `gerardofj/haptx-linux:jazzy` | 24.04 |
| `humble` | `gerardofj/haptx-linux:humble` | 22.04 |

The images are on Docker Hub, so the quickest way is to pull:

```bash
./haptx pull
```

To build one yourself instead, you need the HaptX SDK, packed as a Wine prefix
archive (`haptx-prefix.tar.gz`). Download it from
[Google Drive](https://drive.google.com/file/d/10KMDskOyoicYufqXMdKbBPkUN487ozwd/view?usp=drivesdk),
put it in `sdk/`, and build (about 20 minutes):

```bash
cp haptx-prefix.tar.gz sdk/
./haptx build
```

`./haptx` needs PyYAML (`sudo apt install python3-yaml`, usually already there).

## 2. Run

**Before running `./haptx`, turn on the Airpack, connect it over USB and plug
in the gloves.** The USB devices are bound only once, when the container
starts. Anything connected later isn't seen, and the Dashboard and the program
can't connect to the gloves. If that happens, stop with Ctrl-C, check the
connections and run `./haptx` again.

```bash
./haptx                                            # as set in haptx.yaml
./haptx run haptx.hand=right feedback.brakes=false # change settings for this run only
./haptx show                                       # print what would run, run nothing
```

Stop with **Ctrl-C**: the program releases the gloves on its way out.

The hand IK needs your hand's size, or the angles will be off. The easiest
way is two measurements in the program's settings, with no Dashboard profile
needed (see [hand profile](#hand-profile)):

```bash
./haptx run profile.source=hand profile.hand_length_mm=190 profile.hand_breadth_mm=85
```

### `haptx.yaml`

| setting | default | |
|---|---|---|
| `docker.ros_distro` | `jazzy` | `humble` or `jazzy`: which image |
| `docker.display` | `auto` | X display for the Dashboard (`auto`: your `$DISPLAY`) |
| `docker.xauth_dir` | `auto` | folder holding the X cookie file `Xauthority` |
| `docker.host_uid` | `auto` | user the ROS bridge runs as (`auto`: you) |
| `run.compile` | `true` | build `HaptXProject` first |
| `run.dashboard` | `true` | start the HaptX Dashboard |
| `run.bind` | `true` | bind the USB devices (`false`: already bound) |
| `run.program` | `ik_stream_feedback` | `ik_stream`, `ik_stream_feedback` or `none` |
| `run.config` | `auto` | the program's settings file in `HaptXProject/config/` (`auto`: `<program>.yaml`) |
| `run.ros` | `true` | start the ROS 2 bridge |
| `ros.domain_id` | `auto` | `ROS_DOMAIN_ID` (`auto`: your shell's, else 0) |
| `ros.localhost_only` | `auto` | ROS 2 only on this PC (`auto`: your shell's `ROS_LOCALHOST_ONLY`) |

Any of them can be changed for one run: `./haptx run run.compile=false`. To
keep several setups, copy the file and pick one: `./haptx -c robot_a.yaml`.

## 3. The programs

| program | what it does |
|---|---|
| `ik_stream` | reads the gloves, solves the finger angles, sends them over UDP |
| `ik_stream_feedback` | the same, plus it receives fingertip forces over UDP and renders them on the gloves (fingertip tactors + brakes) |

Both speak plain-text UDP, one message per glove (`L` / `R`). The ROS 2 bridge
([section 5](#5-ros-2)) handles this for you; without ROS, anything can send
and read them:

- **Out**, to `stream.host:stream.port`: `H2,<L|R>,<seq>,<t_ms>,` then per
  finger `<ok>,<mcp>,<pip>,<dip>,<add>,<ok>,<3 joint quaternions w,x,y,z>`
  (format in `libs/stream/stream.hpp`).
- **In**, on `feedback.port`, fingertip forces in N:
  `GFT,<L|R>,<seq>,<thumb>,<index>,<middle>,<ring>,<pinky>`, or
  `LFT,<L|R>,<seq>,<thumb>,<index>,<middle>,<ring>` for a 4-finger robot hand
  whose ring finger follows your pinky.

## 4. Program settings

The program's settings are in its YAML file in `HaptXProject/config/`
(`run.config`), for example `ik_stream_feedback.yaml`:

```yaml
stream:
  rate: 60
```

or for one run, on the command line: `./haptx run stream.rate=60`.
A misspelled name in the YAML file prints a warning, and on the command line
it stops the program.

| setting | default | |
|---|---|---|
| `haptx.hand` | `both` | `left`, `right` or `both` |
| `ik.method` | `alternate` | `alternate` or `default` |
| `ik.legacy_blend` | `true` | alternate IK: blend in the legacy solver |
| `profile.source` | `dashboard` | your hand: `dashboard`, `hand` or `size` (below) |
| `profile.hand_length_mm` | `0` | `hand`: tip of the middle finger to the wrist crease [mm] |
| `profile.hand_breadth_mm` | `0` | `hand`: across the index and pinky knuckles [mm] |
| `profile.size` | `medium` | `size`: `small`, `medium`, `large` or `extra_large` |
| `stream.host` | `127.0.0.1` | where the hand data goes |
| `stream.port` | `9871` | |
| `stream.rate` | `90` | frames per second, per glove |
| `stream.table` | `true` | live table in the terminal (`false`: SDK log instead) |

Only in `ik_stream_feedback`:

| setting | default | |
|---|---|---|
| `feedback.enabled` | `true` | `false`: only stream |
| `feedback.port` | `9873` | where the forces arrive |
| `feedback.timeout_ms` | `300` | no forces for this long: release everything |
| `feedback.tactors` | `true` | fingertip tactors on/off |
| `feedback.brakes` | `true` | brakes on/off |
| `feedback.touch_n` | `0.3` | force [N] where the tactors start to rise |
| `feedback.full_n` | `2.5` | force [N] where they reach `tactor_scale` |
| `feedback.tactor_scale` | `1.0` | max tactor height, 0–1 |
| `feedback.engage_n` | `1.5` | force [N] that engages a brake |
| `feedback.release_n` | `0.8` | force [N] below which it releases |
| `feedback.min_hold_ms` | `120` | shortest time a brake stays on |
| `feedback.ring` | `true` | 4-finger (`LFT`) forces only: ring finger gets the pinky's force too |

Example, a gentle first try: tactors at half height, no brakes:

```bash
./haptx run feedback.brakes=false feedback.tactor_scale=0.5
```

### Hand profile

The IK fits the glove data to a hand of your size. `profile.source` says
where that size comes from:

| `profile.source` | the hand |
|---|---|
| `dashboard` | the active user in the HaptX Dashboard |
| `hand` | built from `hand_length_mm` and `hand_breadth_mm` (the two measurements the Dashboard asks for) |
| `size` | the average hand for a glove size (`profile.size`) |

To stop using the Dashboard for this, measure your hand once and put it in
the program's YAML file:

```yaml
profile:
  source: hand
  hand_length_mm: 190   # tip of the middle finger to the wrist crease
  hand_breadth_mm: 85   # across the index and pinky knuckles
```

The program prints the hand it uses at startup. A user created in the
Dashboard is lost when the container stops, because the container is
recreated on every run, so `hand` is the setting that lasts.

## 5. ROS 2

With `run.ros: true`, the container also runs ROS 2 (the image's version) and
starts `haptx_bridge` next to the glove program. The bridge turns the glove
data into topics, and forces from a topic back into the glove:

```
docker container
  ik_stream_feedback (Wine)  --UDP-->  haptx_bridge (ROS 2)  -->  /haptx/<side>/hand_state ...
                             <--UDP--                         <--  /haptx/<side>/fingertip_forces
```

The container uses the host's network, so the topics show up on the host and
on the robot, with the same `ROS_DOMAIN_ID` (`ros.domain_id`). Use the same
ROS 2 version as the robot: Humble and Jazzy nodes are not meant to talk to
each other.

| topic (`<side>` = `left` / `right`) | type | |
|---|---|---|
| `/haptx/<side>/hand_state` | `haptx_msgs/HandState` | glove → ROS: joint angles + joint orientations |
| `/haptx/<side>/joint_states` | `sensor_msgs/JointState` | glove → ROS: joint angles [rad] (`NaN` = no data) |
| `/haptx/<side>/fingertip_forces` | `haptx_msgs/FingertipForces` | ROS → glove: force [N] per finger (thumb … pinky) |

- The bridge takes its hands and ports from the program's settings
  (`haptx.hand`, `stream.port`, `feedback.port`), so the two always match.
- Publish the forces continuously. With no message for 300 ms
  (`feedback.timeout_ms`), the glove releases everything.
- When the bridge stops, it releases the gloves right away.
- Its log is `/tmp/haptx-bridge.log` inside the container (the terminal shows
  the glove program's table).

### Using the topics on the host or the robot

`joint_states` is a standard message, so any ROS 2 tool reads it. For
`hand_state` and `fingertip_forces`, build `haptx_msgs` once in your workspace:

```bash
ln -s ~/HaptXSDK_Development/haptx-docker/ros2 ~/ros2_ws/src/haptx
cd ~/ros2_ws && colcon build --packages-select haptx_msgs
source install/setup.bash

ros2 topic echo /haptx/right/joint_states
ros2 topic pub -r 20 /haptx/right/fingertip_forces haptx_msgs/msg/FingertipForces "{force: [0.0, 1.0, 0.0, 0.0, 0.0]}"
```

**Run `ros2` commands on the host, not inside the container.** Inside, they
run as root, and root's ROS 2 can't share data with your user's on the same PC.
That is also why the bridge runs as your user (`docker.host_uid`).

## 6. Project layout

```
haptx.yaml             how ./haptx runs the container
haptx                  the launcher
docker-compose.yml     the container (read by ./haptx)
scripts/               what runs inside the container (start.sh)
ros2/                  haptx_msgs + haptx_bridge
HaptXProject/
├── CMakeLists.txt     the programs to build: foreach(src ik_stream ik_stream_feedback)
├── config/            one YAML file per program
├── libs/              shared code (options, haptx, iklib, stream, feedback, display, udp, timing)
└── src/               one .cpp per program
```

To add a program: write `src/my_program.cpp`, add `my_program` to the
`foreach` in `CMakeLists.txt` and to `PROGRAMS` in `haptx`, then
`./haptx run run.program=my_program`. Once the SDK has started, end the
program with `exitNow()`, not `return`: under Wine the SDK's shutdown hangs
forever.

## 7. Without the launcher

`./haptx` only turns `haptx.yaml` into environment variables for
`docker-compose.yml` (`./haptx show` prints them). You can set them yourself,
in `.env` or the shell:

```bash
HAPTX_ROS_DISTRO=humble docker compose build
START_ARGS="--compile --dashboard --ros --run ik_stream_feedback --run-config '-c /workspace/config/ik_stream_feedback.yaml'" \
    docker compose run --rm haptx
```

| `START_ARGS` option | does |
|---|---|
| `--compile` | builds the programs in `HaptXProject/` |
| `--dashboard` | starts the HaptX Dashboard |
| `--run <name>` | runs a program |
| `--run-config '<args>'` | the program's arguments (give `-c` a full `/workspace/...` path) |
| `--ros` | builds and starts the ROS 2 bridge |
| `--ros-config '<args>'` | extra bridge arguments, e.g. `'-p feedback_host:=10.0.0.5'` |
| `--no-bind` | skips the USB binding |
| `--kill` | kills the Dashboard and Wine, for a fresh start |

Use `docker compose run --rm haptx`, not `docker compose up`: under `up`,
Ctrl-C doesn't reach the program, so it can't release the gloves.
