# beetle_patrol: autonomous security patrol for the BeetleBot

[![CI](https://github.com/SMARTS-LAB/beetle_patrol/actions/workflows/ci.yml/badge.svg)](https://github.com/SMARTS-LAB/beetle_patrol/actions/workflows/ci.yml)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20laptop%20%7C%20Jazzy%20robot-blue)
![License](https://img.shields.io/badge/license-MIT%20(our%20code)-green)

A patrol and watchdog system for the **VEEROBOT BeetleBot** ("Lyra": Raspberry Pi 5, STM32 motor controller,
RPLiDAR C1, IMU, camera), built in the SMARTS Lab ROS 2 course. The robot maps an area, then keeps patrolling it:

- every zone has a "last visited" age, shown as a **heatmap**. A zone turns green when the robot enters it and fades to red;
- the next zone is chosen by a **weighted score** (age, risk, closeness, recent alerts) and reached with **Nav2**;
- moving objects raise a **warning** from fused LiDAR + camera + IMU + wheel odometry;
- a **watchdog** on the robot disarms it if the laptop goes silent for 2 s;
- every run can be recorded to a **rosbag** and checked afterwards.

| Gazebo warehouse run | Control panel |
|---|---|
| ![intruder](media/gazebo/overview-03-intruder.png) | ![gui](media/gazebo/gui-t150.png) |

Gazebo result (2026-11-09, ~8 min): 32 zone decisions, 15 motion warnings, 0 failed goals.
Videos: [`media/gazebo/warehouse-overview.webm`](media/gazebo/warehouse-overview.webm),
[`media/gazebo/gui-timelapse.webm`](media/gazebo/gui-timelapse.webm).

**Status:** logic, node, GUI, both simulators and the robot-side stack are written and tested (244 unit tests,
CI on every push). On the real robot, comms, arm/disarm, driving, the watchdog and the live heatmap are verified; a
full patrol on the floor is **not yet**. See [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md).

## Start here

| I want to… | Read |
|---|---|
| set it up from a blank Ubuntu machine | [`docs/SETUP.md`](docs/SETUP.md) |
| check my machine is set up right | `scripts/doctor.sh laptop` / `sim` / `robot` |
| fix something that broke | [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md) |
| see how the project was built, step by step | [`docs/PROCESS.md`](docs/PROCESS.md) + `git log --reverse --stat` |
| know what works and what doesn't yet | [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md) |
| read the robot supplier's own code | [`vendor/BeetleBot/`](vendor/BeetleBot/) ([`SOURCE.md`](vendor/BeetleBot/SOURCE.md)) |
| report a problem | [Issues](https://github.com/SMARTS-LAB/beetle_patrol/issues): templates ask for the doctor output |

Quick start on Ubuntu 22.04, simulation only:

```bash
git clone https://github.com/SMARTS-LAB/beetle_patrol.git && cd beetle_patrol
scripts/install.sh laptop --sim
scripts/doctor.sh sim
sim_gazebo/run_gazebo_sim.sh && sim_gazebo/run_patrol_gz.sh
```

## How it fits together

```
 LAPTOP  Ubuntu 22.04 + ROS 2 Humble              ROBOT  Ubuntu 24.04 + ROS 2 Jazzy (Raspberry Pi 5)
 ┌──────────────────────────────┐   Wi-Fi, DDS    ┌───────────────────────────────────────────────┐
 │ beetle_gui.py   (Tk panel)   │  ROS_DOMAIN_ID  │ supplier stack ~/lyra_ws  (vendor/BeetleBot)  │
 │   ▲ /patrol/status ▼ command │      154        │   lyra_bridge ⇄ UART ⇄ STM32 (PID motors)     │
 │ patrol_node.py               │ ◀════════════▶  │   LiDAR /scan, EKF odom, IMU, camera, arm gate│
 │   patrol/ engine, heatmap,   │  NavigateToPose │ our stack ~/patrol_ws  (robot/)               │
 │   priority, motion fusion    │  /scan /odom …  │   slam_toolbox, Nav2, explore_lite,           │
 │   rosbag recorder            │                 │   camera throttle, watchdog (disarms on loss) │
 └──────────────────────────────┘                 └───────────────────────────────────────────────┘
```

## How the algorithm decides

`score = 0.5·age + 0.2·risk + 0.2·closeness + 0.1·alert` (weights in `patrol.yaml`, normalised, adjustable
from the GUI sliders). A zone visited in the last `min_revisit_s` (15 s), or one Nav2 just failed to reach, is
skipped. Motion: `fused = 0.7·lidar + 0.3·camera`. The camera can never warn alone and is ignored while the
robot drives. LiDAR is halved while the robot turns (IMU gyro / odometry decide), and a warning needs 3 hits in the last
5 updates. Goal completion is read from `/navigate_to_pose/_action/status` (the Humble laptop cannot decode
Jazzy's result message), with a 90 s timeout.

## Layout

| Path | Purpose |
|------|---------|
| `patrol/heatmap.py` | Zone grid + last-visit / alert times → heatmap data (entering a box = visited, in any mode) |
| `patrol/priority.py` | Weighted next-zone score; returns each term so the GUI can explain a choice |
| `patrol/motion.py`, `fusion.py` | LiDAR scan-differencing + camera frame-differencing, fused into one warning |
| `patrol/engine.py` | Modes (idle / mapping / patrol / estop), goals, goal-status classification, timeouts (no ROS imports) |
| `patrol/protocol.py` | JSON schemas v1 for `/patrol/status`, `/decision`, `/warning`, `/command` + validators |
| `patrol/discovery.py` | Optional dynamic zones that grow from `/map` (off by default; GUI part unfinished) |
| `patrol/bag.py`, `bagstats.py`, `overlay.py` | `ros2 bag record` wrapper; bag summary; map ↔ zone overlay |
| `patrol_node.py` | ROS node (laptop): Nav2 goals, tf, E-STOP, status topics, bag start/stop |
| `beetle_gui.py`, `gui/view_model.py` | Tkinter control panel (+ pure view-model) |
| `sim/` | Fake 3 × 3 m robot + intruder on an isolated domain (77, localhost only) |
| `sim_gazebo/` | Gazebo warehouse (12 × 9 m) + BeetleBot model + Nav2 + intruder, same domain 77 |
| `robot/` | Robot-side files: Nav2 + `explore_lite` params, launch file, camera throttle, watchdog, start scripts, `deploy.sh` ([README](robot/README.md)) |
| `tools/` | `bag_check.py` (PASS/FAIL per topic), `zone_overlay.py` (suggests the grid origin from a saved map) |
| `scripts/` | `install.sh` (per-machine installer), `doctor.sh` (environment checker) |
| `vendor/BeetleBot/` | The robot supplier's code, copied unchanged at a pinned commit (GPLv3, see `SOURCE.md`) |
| `media/gazebo/` | Screenshots, videos and the log of the Gazebo run |
| `docs/` | Setup, troubleshooting, known issues, process |
| `patrol.yaml`, `zones.yaml` | All settings; unknown YAML keys are rejected |
| `secrets.env` (gitignored) | Robot host / user / key. Template: `secrets.env.example` |
| `runs/` (gitignored) | Recorded bags |

## Tests

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q    # venv (scripts/install.sh makes it)
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q     # the interpreter the nodes run on
```

The env var is needed when ROS is sourced (ROS's pytest plugins need `lark`). GitHub Actions runs the tests,
`shellcheck`, and the doctor inside a `ros:humble` container on every push.

## License

Our code (everything outside `vendor/`) is MIT, see [`LICENSE`](LICENSE). `vendor/BeetleBot/` is VEEROBOT's
code under its own licenses (mostly GPLv3), see [`vendor/BeetleBot/SOURCE.md`](vendor/BeetleBot/SOURCE.md).
