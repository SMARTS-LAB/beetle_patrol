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
| set it up from a blank Ubuntu machine | [Step by step](#step-by-step-from-clone-to-a-running-patrol) below, details in [`docs/SETUP.md`](docs/SETUP.md) |
| check my machine is set up right | `scripts/doctor.sh laptop` / `sim` / `robot` |
| fix something that broke | [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md) |
| see how the project was built, step by step | [`docs/PROCESS.md`](docs/PROCESS.md) + `git log --reverse --stat` |
| know what works and what doesn't yet | [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md) |
| read the robot supplier's own code | [`vendor/BeetleBot/`](vendor/BeetleBot/) ([`SOURCE.md`](vendor/BeetleBot/SOURCE.md)) |
| report a problem | [Issues](https://github.com/SMARTS-LAB/beetle_patrol/issues): templates ask for the doctor output |

## Step by step: from clone to a running patrol

Every step says **where** it runs and ends with a **check**. If a check fails, fix it before the next step
(`scripts/doctor.sh` prints the fix). Full detail: [`docs/SETUP.md`](docs/SETUP.md).

**You need:** a laptop with **Ubuntu 22.04** (native install), internet, and `sudo`. For the real robot, also the
BeetleBot (Ubuntu 24.04 + ROS 2 Jazzy, supplier image) on the same Wi-Fi.

### Files you edit

| File | What to put in it | When |
|---|---|---|
| `secrets.env` (made from `secrets.env.example` by the installer; gitignored) | `BEETLE_HOST` = robot IP, `BEETLE_USER=veerobot`, `BEETLE_KEY` = SSH key path, `BEETLE_ROS_DOMAIN_ID` = your robot's private domain (ours 154, **not** 155). Leave `BEETLE_PASSWORD` empty: login is by key | step 4 |
| `~/.bashrc` (laptop and robot) | the `source` / `export` lines from step 3 and step 5 | steps 3, 5 |
| `zones.yaml` | `grid.origin` from your real map (step 8) | after the first map |
| `patrol.yaml` | optional: weights, timeouts, speeds (unknown keys are rejected) | any time |

Nothing else needs editing. The simulator uses its own settings (`sim/sim.yaml`, `sim_gazebo/*_gz.yaml`).

### 1. Clone (laptop)

```bash
sudo apt update && sudo apt install -y git
git clone https://github.com/SMARTS-LAB/beetle_patrol.git
cd beetle_patrol                      # every laptop command below runs from here
```

Check: `ls` shows `patrol_node.py`, `beetle_gui.py`, `scripts/`, `vendor/`. (Clone on Ubuntu, not Windows.)

### 2. Install (laptop)

```bash
scripts/install.sh laptop --sim       # drop --sim if you don't want the Gazebo simulation
```

It refuses anything but Ubuntu 22.04, then installs ROS 2 Humble + Nav2 + Python libraries (+ Gazebo), creates
`.venv` for the tests and `secrets.env`, and runs the doctor. It asks before each install and is safe to re-run.

### 3. Shell setup (laptop)

Add to the end of `~/.bashrc`, then **close the terminal and open a new one**:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=154                   # real robot only: your robot's private domain, must match secrets.env
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

Simulation only? Leave out the `ROS_DOMAIN_ID` line: the sim scripts set their own (77, localhost only) and
**refuse to start** while a real robot domain (154/155) is exported, so a sim can never drive the real robot.

Check: `scripts/doctor.sh laptop --no-network --tests` (or `scripts/doctor.sh sim --tests`) gives no FAIL; 244 tests pass.

**No robot? Skip to step 6.**

### 4. Connect to the robot (laptop)

1. Join the robot's Wi-Fi (network name and password come from the lab, not this repo).
2. Edit `secrets.env`: set `BEETLE_HOST`, `BEETLE_USER=veerobot`, and check `BEETLE_ROS_DOMAIN_ID`.
3. Make an SSH key and copy it to the robot. This is the only time you type the robot password:

```bash
ssh-keygen -t ed25519 -f ~/.ssh/beetlebot_ed25519 -N ''
ssh-copy-id -i ~/.ssh/beetlebot_ed25519.pub veerobot@192.168.0.154     # your robot's IP
```

Check: `scripts/doctor.sh laptop` gives PASS for ping, SSH login, robot Ubuntu 24.04 + Jazzy (the DDS line passes after step 7).

### 5. Prepare the robot (once, on the robot)

The robot needs internet for this step (apt + clone).

```bash
ssh -i ~/.ssh/beetlebot_ed25519 veerobot@192.168.0.154
sudo apt install -y git
git clone https://github.com/SMARTS-LAB/beetle_patrol.git ~/beetle_patrol
~/beetle_patrol/scripts/install.sh robot          # Nav2, slam_toolbox, image transport, explore_lite
```

Add to the **robot's** `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/lyra_ws/install/setup.bash
source ~/patrol_ws/install/setup.bash
export ROS_DOMAIN_ID=154
```

Then, **back on the laptop**, copy the robot-side files (`robot/` → `~/patrol_ws/beetle_patrol_robot/`):

```bash
robot/deploy.sh          # dry run: shows what would be copied
robot/deploy.sh --go     # copy
```

Check (on the robot): `~/beetle_patrol/scripts/doctor.sh robot` gives no FAIL.

### 6. Run in simulation (laptop, no robot)

```bash
unset ROS_DOMAIN_ID                   # only if your ~/.bashrc exports 154 (step 3)
sim_gazebo/run_gazebo_sim.sh          # Gazebo warehouse + robot + Nav2 + intruder (wait ~20 s)
sim_gazebo/run_patrol_gz.sh           # patrol node + GUI
```

In the GUI: **Arm** (confirm the dialog), then **Start**. Zones turn green as the robot visits them; the walking intruder raises
warnings. Stop everything with `sim_gazebo/run_gazebo_sim.sh --stop` and close the GUI.
(Lighter option, no Gazebo: `sim/run_sim.sh --mode fake_nav`, see [`sim/README.md`](sim/README.md).)

### 7. Run on the real robot

```bash
# ON THE ROBOT (ssh)
~/patrol_ws/beetle_patrol_robot/start_base.sh       # supplier stack: motors, LiDAR, IMU, camera
~/patrol_ws/beetle_patrol_robot/start_patrol.sh     # SLAM + Nav2 + explore_lite (paused) + watchdog

# ON THE LAPTOP (new terminal)
scripts/doctor.sh laptop                            # the DDS line must PASS now
/usr/bin/python3 patrol_node.py &
/usr/bin/python3 beetle_gui.py
```

In the GUI: **Arm** → drive with **W/A/S/D** (hold, max 0.15 m/s) → **Start** to patrol. **Space = E-STOP**
(latched; **Release E-STOP** button to continue). The robot watchdog disarms it if the laptop goes silent > 2 s. Clear the floor first and keep a hand on the E-STOP.

Stop: close the GUI, `kill %1` (the node), then on the robot `start_patrol.sh --stop` and `start_base.sh --stop`.

### 8. First time in a new room: make a map and place the zones

1. Explore: GUI **Explore start** / **Explore stop** (or `start_patrol.sh --explore`), or drive around with W/A/S/D.
2. Save the map **on the robot**: `mkdir -p ~/patrol_logs/maps && ros2 run nav2_map_server map_saver_cli -f ~/patrol_logs/maps/lab`
3. Copy it to the laptop and check the zones against it:

```bash
mkdir -p maps && scp -i ~/.ssh/beetlebot_ed25519 veerobot@192.168.0.154:patrol_logs/maps/lab.* maps/
python3 tools/zone_overlay.py --map maps/lab.yaml        # prints a suggested grid.origin + overlay.png
```

4. Put the suggested `grid.origin` into `zones.yaml`, and re-run `scripts/doctor.sh laptop` (it validates the config).

### 9. Something wrong?

`scripts/doctor.sh <laptop|sim|robot>` → [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md) → open an
[issue](https://github.com/SMARTS-LAB/beetle_patrol/issues) with `scripts/doctor.sh <role> --report doctor-report.txt`.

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
