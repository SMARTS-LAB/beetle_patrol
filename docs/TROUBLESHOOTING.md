# Troubleshooting

Run `scripts/doctor.sh <laptop|robot|sim>` first. Most of the problems below show up there as a FAIL line
with the fix next to it. Every symptom here is one we actually hit while building the project.

## The laptop cannot see the robot's topics

`ros2 topic list` shows only `/parameter_events` and `/rosout`.

1. Same Wi-Fi? `ping <robot-ip>`.
2. Same `ROS_DOMAIN_ID` in **every** terminal on **both** machines? `echo $ROS_DOMAIN_ID`.
3. `ROS_LOCALHOST_ONLY=1` left over from the simulation? `unset ROS_LOCALHOST_ONLY`.
4. Base stack running on the robot? `tail ~/patrol_logs/base.log`.
5. Firewall on the laptop: `sudo ufw status`. DDS needs UDP multicast and ports 7400+.
6. WSL2: DDS multicast does not cross the WSL NAT. Use native Ubuntu for the real robot.

## Every node appears twice, `/lyra/armed` flips between True and False

**Another robot is on your ROS domain.** In our lab, domain 155 was shared by two BeetleBots: all nodes doubled,
`/lyra/armed` had 4 publishers, and arm/disarm calls may have reached the other robot. Fix: move your robot and
laptop to a free domain (we use 154) and restart the base stack. The doctor detects this case
(`/lyra/armed has N publishers`).

## `import cv2` fails on the robot (NumPy error)

A `pip install` put NumPy 2.x in `~/.local`, and Ubuntu's OpenCV is built for NumPy 1.x. Fix (what we did):

```bash
mkdir -p ~/.local/numpy2_backup && mv ~/.local/lib/python3*/site-packages/numpy* ~/.local/numpy2_backup/
```

## `/usr/bin/env: 'bash\r': No such file or directory`

The scripts have Windows line endings: the repo was cloned on Windows and copied over. Clone on Ubuntu instead,
or in the clone: `git config core.autocrlf false && git rm -r --cached -q . && git reset --hard`.

## Nav2 accepts the goal but the patrol never moves on

The Humble laptop cannot decode the Jazzy robot's Nav2 **result** message, so the result never arrives. The
node therefore reads `/navigate_to_pose/_action/status` and gives up after 90 s. If goals still hang, check
that topic from the laptop with a small rclpy subscriber.

## `sequence size exceeds remaining buffer`, `ros2 topic hz` shows nonsense

The Humble CLI tools reading Jazzy messages print this. It is harmless for the rclpy nodes. Measure rates with a
small rclpy script, not `ros2 topic hz`.

## pytest fails at import with `No module named 'lark'`

ROS is sourced and its pytest plugins load into the venv. Run with
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q`.

## The GUI camera panel is laggy or the Wi-Fi is saturated

The raw camera stream is ~56 Hz × 29 KB (~1.6 MB/s). Make sure the robot-side throttle is running
(`start_patrol.sh` starts it); the GUI should use `/patrol/camera/compressed` at ~5 Hz.

## Background jobs die when the terminal closes

Plain `cmd &` ends with the shell. The scripts here use `setsid nohup`; do the same for anything you start
by hand over SSH.

## E-STOP is stuck

E-STOP latches in **both** the node and the GUI. Release it from the GUI window. Closing the window does not
release the node's latch: send `release` on `/patrol/command`.

## Nav2 says "Failed to create plan"

Seen with the robot lifted on a nearly empty map. Put it on the floor, make a map first (SLAM), and check
that the goal is inside known free space.

## The simulation refuses to start ("REFUSING ... REAL robot domain")

On purpose. Your shell has `ROS_DOMAIN_ID=154` or `155` exported, and the sim must never talk to a real robot.
Open a clean terminal or run `unset ROS_DOMAIN_ID`.
