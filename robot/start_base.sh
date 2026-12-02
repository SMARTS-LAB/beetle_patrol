#!/usr/bin/env bash
# ON THE ROBOT. Start the supplier base stack (motors bridge, LiDAR, EKF, IMU, camera) in the background.
#   ~/patrol_ws/beetle_patrol_robot/start_base.sh          # start
#   ~/patrol_ws/beetle_patrol_robot/start_base.sh --stop   # stop it again
# Same command that was run by hand in the lab:  ros2 launch lyra_bringup robot.launch.py mode:=teleop imu:=true camera:=true
# Log: ~/patrol_logs/base.log   PID: ~/patrol_logs/base.pid
# Domain: ROS_DOMAIN_ID from the environment, default 154. NOT 155 (shared with another BeetleBot in our lab).
set -euo pipefail
LOGS="$HOME/patrol_logs"; mkdir -p "$LOGS"
PIDF="$LOGS/base.pid"

if [ "${1:-}" = "--stop" ]; then
  if [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; then
    kill -INT -- "-$(cat "$PIDF")" && echo "base stack stopping (SIGINT to process group $(cat "$PIDF"))"
  else echo "base stack not running (no live pid in $PIDF)"; fi
  rm -f "$PIDF"; exit 0
fi

if [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; then
  echo "base stack already running (pid $(cat "$PIDF")); use --stop first" >&2; exit 1
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-154}"
[ "$ROS_DOMAIN_ID" = 155 ] && { echo "REFUSING: domain 155 is shared with another robot. export ROS_DOMAIN_ID=154" >&2; exit 2; }

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$HOME/lyra_ws/install/setup.bash"
set -u

setsid nohup ros2 launch lyra_bringup robot.launch.py mode:=teleop imu:=true camera:=true > "$LOGS/base.log" 2>&1 &
echo $! > "$PIDF"
echo "base stack started: domain $ROS_DOMAIN_ID, pid $(cat "$PIDF"), log $LOGS/base.log"
echo "check: tail -f $LOGS/base.log    (wait for the ready message before arming)"
