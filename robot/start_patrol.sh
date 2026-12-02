#!/usr/bin/env bash
# ON THE ROBOT. Start the patrol stack (slam_toolbox + Nav2 + explore_lite paused + camera throttle + watchdog)
# on top of a running base stack (start_base.sh first).
#   ~/patrol_ws/beetle_patrol_robot/start_patrol.sh             # explore paused (default)
#   ~/patrol_ws/beetle_patrol_robot/start_patrol.sh --explore   # start exploring at once
#   ~/patrol_ws/beetle_patrol_robot/start_patrol.sh --stop
# Log: ~/patrol_logs/patrol.log   PID: ~/patrol_logs/patrol.pid
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOGS="$HOME/patrol_logs"; mkdir -p "$LOGS"
PIDF="$LOGS/patrol.pid"
EXPLORE=false
case "${1:-}" in
  "") ;;
  --explore) EXPLORE=true ;;
  --stop)
    if [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; then
      kill -INT -- "-$(cat "$PIDF")" && echo "patrol stack stopping (SIGINT to process group $(cat "$PIDF"))"
    else echo "patrol stack not running (no live pid in $PIDF)"; fi
    rm -f "$PIDF"; exit 0 ;;
  *) echo "usage: $0 [--explore|--stop]" >&2; exit 2 ;;
esac

if [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; then
  echo "patrol stack already running (pid $(cat "$PIDF")); use --stop first" >&2; exit 1
fi
[ -f "$LOGS/base.pid" ] && kill -0 "$(cat "$LOGS/base.pid")" 2>/dev/null \
  || echo "WARNING: start_base.sh does not seem to be running; Nav2 needs /scan and odom from it" >&2
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-154}"
[ "$ROS_DOMAIN_ID" = 155 ] && { echo "REFUSING: domain 155 is shared with another robot. export ROS_DOMAIN_ID=154" >&2; exit 2; }

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$HOME/lyra_ws/install/setup.bash"
# shellcheck disable=SC1091
source "$HOME/patrol_ws/install/setup.bash"     # explore_lite (built by scripts/install.sh robot)
set -u

setsid nohup ros2 launch "$HERE/patrol_robot.launch.py" explore:="$EXPLORE" > "$LOGS/patrol.log" 2>&1 &
echo $! > "$PIDF"
echo "patrol stack started: domain $ROS_DOMAIN_ID, explore=$EXPLORE, pid $(cat "$PIDF"), log $LOGS/patrol.log"
echo "ready when the log shows 'Managed nodes are active'"
