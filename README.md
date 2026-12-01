# HaptX G1 on Linux, under Wine

Runs the Windows-only HaptX SDK in Docker (Wine) and talks to the G1 gloves and
the Airpack over USB. The C++ programs live in `HaptXProject/`.

## 1. Setup (once)

The image is on Docker Hub, so the quickest way is to pull it:

```bash
docker compose pull          # gerardofj/haptx-linux:stable
```

To build it yourself instead, put the SDK prefix archive (`haptx-prefix.tar.gz`)
in `sdk/` and build (about 20 minutes):

```bash
docker compose build
```

If the Dashboard window doesn't show up, set your display in `.env`
(the defaults are `DISPLAY=:1` and `XAUTH_DIR=/run/user/1000/gdm`):

```bash
echo "DISPLAY=:0" >> .env
echo "XAUTH_DIR=/path/to/folder" >> .env    # must hold a file named Xauthority
```

## 2. Run

Everything goes through `START_ARGS`:

```bash
# Dashboard only
START_ARGS="--dashboard" docker compose up

# Build, start the Dashboard, run a program with its config file
START_ARGS="--compile --dashboard --run ik_stream_feedback --run-config '-c /workspace/config/ik_stream_feedback.yaml'" \
    docker compose run --rm haptx
```

| option | does |
|---|---|
| `--compile` | builds the programs in `HaptXProject/` |
| `--dashboard` | starts the HaptX Dashboard |
| `--run <name>` | runs a program (`ik_stream`, `ik_stream_feedback`) |
| `--run-config '<args>'` | the program's arguments |
| `--no-bind` | skips the USB binding (devices already bound) |
| `--kill` | kills the Dashboard and Wine, for a fresh start |

- Use `docker compose run --rm haptx` to run programs. With `docker compose up`,
  Ctrl-C doesn't reach the program, so it can't release the gloves.
- Create a user profile in the Dashboard first. Without one, the hand IK uses
  a default hand and the angles will be off.

## 3. The programs

| program | what it does |
|---|---|
| `ik_stream` | reads the gloves, solves the finger angles, sends them over UDP |
| `ik_stream_feedback` | the same, plus it receives fingertip forces over UDP and renders them on the gloves (fingertip tactors + brakes) |

## 4. Changing settings

Every setting has one name, like `stream.rate`. You can set it in the
program's YAML file in `HaptXProject/config/`:

```yaml
stream:
  rate: 60
```

or on the command line, which wins over the file:

```bash
--run-config '-c /workspace/config/ik_stream.yaml --stream.rate 60 --haptx.hand right'
```

- Give `-c` the full path (`/workspace/config/...`). Relative paths don't work.
- `--help` lists every setting with its default:
  `--run ik_stream_feedback --run-config '--help'`.
- A misspelled name in the YAML file prints a warning.

### Settings

| setting | default | |
|---|---|---|
| `haptx.hand` | `both` | `left`, `right` or `both` |
| `ik.method` | `alternate` | `alternate` or `default` |
| `ik.legacy_blend` | `true` | alternate IK: blend in the legacy solver |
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
| `feedback.ring` | `true` | ring finger gets the pinky's force too |
| `--list` | | print each glove's fingertip tactors and brakes, then exit |

Example, a gentle first try: tactors at half height, no brakes:

```bash
--run-config '-c /workspace/config/ik_stream_feedback.yaml --feedback.brakes false --feedback.tactor_scale 0.5'
```

## 5. Project layout

```
HaptXProject/
├── CMakeLists.txt     the programs to build: foreach(src ik_stream ik_stream_feedback)
├── config/            one YAML file per program
├── libs/              shared code (options, haptx, iklib, stream, feedback, display, udp, timing)
└── src/               one .cpp per program
```

To add a program: write `src/my_program.cpp`, add `my_program` to the
`foreach` in `CMakeLists.txt`, then
`START_ARGS="--compile --run my_program" docker compose run --rm haptx`.
Once the SDK has started, end the program with `exitNow()`, not `return`:
under Wine the SDK's shutdown hangs forever.
