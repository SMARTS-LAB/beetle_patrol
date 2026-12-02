# Setup from scratch

This takes you from a blank machine to a patrolling BeetleBot (or a patrolling simulated one). Every step
ends with a **check**; if a check fails, stop and read [`TROUBLESHOOTING.md`](TROUBLESHOOTING.md) before going on.

`scripts/doctor.sh` checks all of this for you and says what to fix. Run it whenever something looks wrong.

## What you need

| | Laptop (you sit here) | Robot (BeetleBot, "Lyra") |
|---|---|---|
| OS | **Ubuntu 22.04** (native install; WSL2 only for the simulation) | **Ubuntu 24.04** on the Raspberry Pi 5 (supplier image) |
| ROS 2 | **Humble** | **Jazzy** (pre-installed, supplier stack in `~/lyra_ws`) |
| Runs | `patrol_node.py` (decisions, Nav2 goals) + `beetle_gui.py` (control panel) | base stack + SLAM + Nav2 + explore_lite + watchdog |
| Network | Same Wi-Fi as the robot | Fixed IP (ours: `192.168.0.154`) |

Two different ROS releases on purpose: the laptop OS the lab gave us is 22.04 (Humble only) and the robot
image is 24.04 (Jazzy only). Topics and services work across the two; a few CLI tools don't (see
[`TROUBLESHOOTING.md`](TROUBLESHOOTING.md)).

**No robot?** Do steps 1–3 and then step 6 (simulation). That runs the same patrol node and GUI.

---

## 1. Get the code (laptop)

```bash
sudo apt update && sudo apt install -y git
git clone https://github.com/SMARTS-LAB/beetle_patrol.git
cd beetle_patrol
```

**Check:** `ls` shows `patrol_node.py`, `beetle_gui.py`, `scripts/`, `vendor/`.

> Cloning on Windows and copying across? Don't: Windows line endings break the shell scripts. Clone on Ubuntu.
> The repo's `.gitattributes` forces LF, and the doctor flags CRLF files if it happens anyway.

## 2. Install everything (laptop)

```bash
scripts/install.sh laptop          # add --sim if you also want the Gazebo warehouse
```

What it does, in order (it asks before each install, and skips anything already there):

1. Refuses to continue unless this is Ubuntu 22.04.
2. Adds the official ROS 2 apt source (the `ros2-apt-source` package, as in the
   [ROS 2 Humble install guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)).
3. Installs `ros-humble-desktop`, `ros-humble-navigation2`, `ros-humble-nav2-bringup`,
   `ros-humble-rmw-fastrtps-cpp`, colcon, rosdep (and `ros-humble-gazebo-ros-pkgs` with `--sim`).
4. Installs the system Python libraries the nodes use: `python3-numpy python3-yaml python3-opencv
   python3-pil python3-pil.imagetk python3-tk`.
5. Initialises rosdep, creates `.venv` with `requirements.txt` (only for the tests), creates `secrets.env`
   from the example.
6. Prints the lines to add to `~/.bashrc`, then runs the doctor.

Doing it by hand instead? The commands are exactly the `apt_install` lines in `scripts/install.sh`.

## 3. Shell setup (laptop)

Add to the end of `~/.bashrc`, then **open a new terminal**:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=154                   # your robot's private domain (see note)
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp # same DDS as the Jazzy robot
```

> **ROS_DOMAIN_ID:** every robot in the room needs its **own** number, and every terminal on both machines
> must use it. We found domain 155 shared by two BeetleBots, so both answered our arm/disarm calls. Ask the lab which
> number is free; 154 is ours.

**Check:**

```bash
scripts/doctor.sh laptop --no-network --tests
```

Sections 1–6 should be PASS; section 7 (robot login) fails until step 4.

## 4. Connect to the robot (laptop → robot)

1. Join the robot's Wi-Fi (the lab gives you the SSID and password; they are not in this repo).
2. Fill in `secrets.env` (`BEETLE_USER=veerobot`, `BEETLE_HOST=` your robot's IP). It is gitignored.
3. Make an SSH key and copy it to the robot. This is the only time you type the robot password:

   ```bash
   ssh-keygen -t ed25519 -f ~/.ssh/beetlebot_ed25519 -N ''
   ssh-copy-id -i ~/.ssh/beetlebot_ed25519.pub veerobot@192.168.0.154
   ```

**Check:** `scripts/doctor.sh laptop` shows PASS for ping, SSH key login, robot Ubuntu 24.04, Jazzy and
`~/lyra_ws`. The DDS line passes only once the base stack is running (step 5).

## 5. Prepare the robot (once)

Everything here runs **on the robot**: `ssh -i ~/.ssh/beetlebot_ed25519 veerobot@192.168.0.154`.

```bash
git clone https://github.com/SMARTS-LAB/beetle_patrol.git ~/beetle_patrol
cd ~/beetle_patrol
scripts/install.sh robot     # Nav2, slam_toolbox, compressed image transport, explore_lite in ~/patrol_ws
```

The installer refuses to run unless it is on the Pi (aarch64, Ubuntu 24.04) with the supplier's `~/lyra_ws`
built. It does **not** touch `~/lyra_ws`. Then add to the robot's `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/lyra_ws/install/setup.bash
source ~/patrol_ws/install/setup.bash
export ROS_DOMAIN_ID=154
```

Back **on the laptop**, copy the robot-side patrol files to the robot (`robot/` → `~/patrol_ws/beetle_patrol_robot/`):

```bash
robot/deploy.sh          # dry run: shows what would be copied
robot/deploy.sh --go     # really copy
```

**Check (on the robot):** `~/beetle_patrol/scripts/doctor.sh robot`. All PASS, apart from a WARN if
`lyra_base.service` is in its known restart loop ([`KNOWN_ISSUES.md`](KNOWN_ISSUES.md)).

## 6. Run it

### a. Simulation, no robot (laptop)

Fast fake robot (pure Python, 3 × 3 m room):

```bash
sim/run_sim.sh --mode fake_nav                      # terminal 1 (forces domain 77, localhost only)
# terminals 2 and 3 need the same env:
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
/usr/bin/python3 patrol_node.py                     # terminal 2
/usr/bin/python3 beetle_gui.py                      # terminal 3
```

Gazebo warehouse (12 × 9 m, Nav2, walking intruder). Needs `install.sh laptop --sim`; check with
`scripts/doctor.sh sim`:

```bash
sim_gazebo/run_gazebo_sim.sh        # Gazebo + robot + Nav2 + arm gate + intruder
sim_gazebo/run_patrol_gz.sh         # patrol node + GUI
sim_gazebo/run_gazebo_sim.sh --stop
```

The sim scripts refuse to start if your shell has a real robot domain (154/155) exported. That stops a
simulated patrol from driving the real robot.

### b. Real robot

```bash
# ON THE ROBOT
~/patrol_ws/beetle_patrol_robot/start_base.sh       # supplier base stack: bridge, LiDAR, EKF, IMU, camera
~/patrol_ws/beetle_patrol_robot/start_patrol.sh     # slam_toolbox + Nav2 + explore_lite (paused) + watchdog

# ON THE LAPTOP (new terminal, ~/.bashrc from step 3)
scripts/doctor.sh laptop                            # the DDS line must PASS now
/usr/bin/python3 patrol_node.py &
/usr/bin/python3 beetle_gui.py
```

In the GUI: **Arm**, hold **W/A/S/D** to drive (≤ 0.15 m/s), **Space = E-STOP** (latched; release it in
the GUI). **Start** begins the patrol. Stop the robot side with `start_patrol.sh --stop` and
`start_base.sh --stop`.

**Safety:** the watchdog on the robot disarms it if the laptop's `/patrol/status` heartbeat stops for
more than 2 s. Still, keep a hand on the GUI E-STOP and clear the floor first. Some steps are not yet proven
on hardware: see [`KNOWN_ISSUES.md`](KNOWN_ISSUES.md).

## 7. Run the tests

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` is needed whenever ROS is sourced (ROS's pytest plugins need `lark`,
which the venv does not have). The same tests run on every push in GitHub Actions (`.github/workflows/ci.yml`).

## Something wrong?

1. `scripts/doctor.sh <laptop|robot|sim>`: fix the first FAIL, re-run.
2. [`TROUBLESHOOTING.md`](TROUBLESHOOTING.md): symptoms we actually hit and their fixes.
3. Still stuck: open a GitHub issue with the **Setup problem** template and paste
   `scripts/doctor.sh <role> --report doctor-report.txt` output. It holds no passwords.
