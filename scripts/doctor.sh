#!/usr/bin/env bash
# doctor.sh - check that this machine is set up correctly for beetle_patrol.
#
#   scripts/doctor.sh                 # auto: "robot" on the BeetleBot's Pi, otherwise "laptop"
#   scripts/doctor.sh laptop          # Ubuntu 22.04 + Humble laptop that drives the real robot
#   scripts/doctor.sh sim             # laptop checks + Gazebo simulation, no robot needed
#   scripts/doctor.sh robot           # run ON the robot (Ubuntu 24.04 + Jazzy, Raspberry Pi 5)
#   options:  --no-network            skip ping / SSH / DDS checks against the robot
#             --tests                 also run the pytest suite
#             --report FILE           also write a plain-text report (attach it to a GitHub issue)
#
# Prints one line per check: PASS / WARN / FAIL / SKIP, with a "fix:" hint for anything not PASS.
# Exit code: 0 = no FAIL, 1 = at least one FAIL, 2 = bad usage. Read-only: it changes nothing.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROLE=""; NETWORK=1; RUN_TESTS=0; REPORT=""
while [ $# -gt 0 ]; do
  case "$1" in
    laptop|robot|sim) ROLE="$1" ;;
    --no-network) NETWORK=0 ;;
    --tests) RUN_TESTS=1 ;;
    --report) REPORT="${2:-}"; [ -n "$REPORT" ] || { echo "--report needs a file name" >&2; exit 2; }; shift ;;
    -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1 (try --help)" >&2; exit 2 ;;
  esac
  shift
done

# ---------------------------------------------------------------- output helpers
if [ -t 1 ]; then G=$'\e[32m'; Y=$'\e[33m'; R=$'\e[31m'; D=$'\e[2m'; B=$'\e[1m'; N=$'\e[0m'; else G=; Y=; R=; D=; B=; N=; fi
NPASS=0; NWARN=0; NFAIL=0; NSKIP=0; LOG=""
out()     { printf '%s\n' "$1"; LOG+="$2"$'\n'; }
section() { out "" ""; out "${B}== $1${N}" "== $1"; }
pass()    { NPASS=$((NPASS+1)); out "  ${G}PASS${N}  $1" "  PASS  $1"; }
skip()    { NSKIP=$((NSKIP+1)); out "  ${D}SKIP  $1${N}" "  SKIP  $1"; }
warn()    { NWARN=$((NWARN+1)); out "  ${Y}WARN${N}  $1" "  WARN  $1"; [ -n "${2:-}" ] && out "        ${D}fix: $2${N}" "        fix: $2"; return 0; }
fail()    { NFAIL=$((NFAIL+1)); out "  ${R}FAIL${N}  $1" "  FAIL  $1"; [ -n "${2:-}" ] && out "        ${D}fix: $2${N}" "        fix: $2"; return 0; }
have()    { command -v "$1" >/dev/null 2>&1; }

# read one key from secrets.env WITHOUT sourcing it (it is never executed; the password is never read)
SECRETS="$ROOT/secrets.env"
getv() { grep -E "^$1=" "$SECRETS" 2>/dev/null | head -n1 | cut -d= -f2- | sed -e 's/[[:space:]]*#.*$//' -e 's/^["'\'']//' -e 's/["'\'']$//' -e 's/[[:space:]]*$//'; }
expand_home() { local p="${1/#\~/$HOME}"; printf '%s' "${p/#\$HOME/$HOME}"; }

# ---------------------------------------------------------------- what are we?
OS_ID=""; OS_VER=""; OS_NAME="unknown"
if [ -r /etc/os-release ]; then
  # shellcheck disable=SC1091
  . /etc/os-release; OS_ID="${ID:-}"; OS_VER="${VERSION_ID:-}"; OS_NAME="${PRETTY_NAME:-$OS_ID $OS_VER}"
fi
ARCH="$(uname -m)"
if [ -z "$ROLE" ]; then
  if [ "$ARCH" = "aarch64" ] && [ -d "$HOME/lyra_ws" ]; then ROLE=robot; else ROLE=laptop; fi
  AUTO=" (auto-detected)"
else AUTO=""; fi
case "$ROLE" in robot) WANT_VER=24.04; DISTRO=jazzy ;; *) WANT_VER=22.04; DISTRO=humble ;; esac

out "${B}beetle_patrol doctor${N}  role=$ROLE$AUTO" "beetle_patrol doctor  role=$ROLE$AUTO"
out "  $(date '+%Y-%m-%d %H:%M %Z')  |  $OS_NAME  |  $ARCH  |  repo $(git -C "$ROOT" describe --always --dirty 2>/dev/null || echo 'not a git checkout')" \
    "  $(date '+%Y-%m-%d %H:%M %Z')  |  $OS_NAME  |  $ARCH  |  repo $(git -C "$ROOT" describe --always --dirty 2>/dev/null || echo 'not a git checkout')"

# ---------------------------------------------------------------- 1. operating system
section "1. Operating system"
if [ "$OS_ID" != "ubuntu" ]; then
  fail "not Ubuntu ($OS_NAME)" "this project needs Ubuntu $WANT_VER ($ROLE). ROS 2 $DISTRO packages exist only for that release."
elif [ "$OS_VER" = "$WANT_VER" ]; then
  pass "Ubuntu $OS_VER (needed for ROS 2 $DISTRO on the $ROLE)"
elif [ "$ROLE" != "robot" ] && [ "$OS_VER" = "24.04" ]; then
  fail "Ubuntu 24.04 on the laptop" "the laptop scripts are written for Ubuntu 22.04 + Humble (they source /opt/ros/humble). Use 22.04, or port the scripts to Jazzy."
else
  fail "Ubuntu $OS_VER, need $WANT_VER" "install Ubuntu $WANT_VER (ROS 2 $DISTRO is built only for it)"
fi
if [ "$ROLE" = "robot" ]; then
  [ "$ARCH" = "aarch64" ] && pass "arm64 (Raspberry Pi 5)" || warn "arch $ARCH, the BeetleBot Pi is aarch64" "run 'scripts/doctor.sh robot' on the robot itself (over SSH)"
else
  [ "$ARCH" = "x86_64" ] && pass "x86_64 laptop" || warn "arch $ARCH" "untested; the project was built on an x86_64 laptop"
fi
if grep -qi microsoft /proc/version 2>/dev/null; then
  warn "running inside WSL" "WSL2 cannot easily see the robot over Wi-Fi DDS (multicast). Use native Ubuntu for the real robot; the sim works in WSL2 with WSLg."
fi
case "${LANG:-}${LC_ALL:-}" in
  *UTF-8*|*utf8*) pass "UTF-8 locale" ;;
  *) warn "locale is not UTF-8 (LANG=${LANG:-unset})" "sudo locale-gen en_US en_US.UTF-8 && sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8, then log out and in" ;;
esac

# ---------------------------------------------------------------- 2. ROS 2
section "2. ROS 2 $DISTRO"
ROS_SETUP="/opt/ros/$DISTRO/setup.bash"
ROS_OK=0
if [ -f "$ROS_SETUP" ]; then
  pass "ROS 2 $DISTRO installed ($ROS_SETUP)"; ROS_OK=1
else
  fail "ROS 2 $DISTRO not installed" "scripts/install.sh $ROLE   (or docs/SETUP.md step 2)"
fi
if [ -z "${ROS_DISTRO:-}" ]; then
  warn "ROS is not sourced in this shell" "add 'source $ROS_SETUP' to ~/.bashrc (the doctor sources it itself for the checks below)"
elif [ "$ROS_DISTRO" != "$DISTRO" ]; then
  fail "this shell has ROS_DISTRO=$ROS_DISTRO, need $DISTRO" "remove the other distro's 'source' line from ~/.bashrc and open a new terminal"
else
  pass "ROS sourced in this shell (ROS_DISTRO=$ROS_DISTRO)"
fi

# source ROS (and on the robot, its workspaces) in THIS process so package checks see them
if [ $ROS_OK = 1 ]; then
  set +u
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
  if [ "$ROLE" = robot ]; then
    # shellcheck disable=SC1090,SC1091
    [ -f "$HOME/lyra_ws/install/setup.bash" ] && source "$HOME/lyra_ws/install/setup.bash"
    # shellcheck disable=SC1090,SC1091
    [ -f "$HOME/patrol_ws/install/setup.bash" ] && source "$HOME/patrol_ws/install/setup.bash"
  fi
  set -u
fi

pkg_found() {  # is <pkg> installed in any sourced prefix?
  local p IFS=:
  for p in ${AMENT_PREFIX_PATH:-/opt/ros/$DISTRO}; do [ -f "$p/share/$1/package.xml" ] && return 0; done
  return 1
}
check_pkgs() {  # check_pkgs "<apt hint>" pkg...
  local hint="$1"; shift; local p missing=()
  for p in "$@"; do pkg_found "$p" || missing+=("$p"); done
  if [ ${#missing[@]} -eq 0 ]; then pass "ROS packages: $*"
  else fail "missing ROS packages: ${missing[*]}" "$hint"; fi
}

if [ $ROS_OK = 1 ]; then
  if [ "$ROLE" = robot ]; then
    check_pkgs "the supplier stack is missing or not built: see vendor/BeetleBot/README.md (~/lyra_ws)" \
      lyra_bringup lyra_bridge lyra_slam lyra_cmd_vel_gate
    check_pkgs "sudo apt install ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup" \
      slam_toolbox nav2_planner nav2_controller nav2_behaviors nav2_bt_navigator nav2_waypoint_follower nav2_lifecycle_manager
    check_pkgs "sudo apt install ros-jazzy-compressed-image-transport" compressed_image_transport
    check_pkgs "build it: scripts/install.sh robot  (m-explore-ros2 into ~/patrol_ws)" explore_lite
  else
    check_pkgs "sudo apt install ros-humble-desktop" rclpy tf2_ros std_srvs sensor_msgs geometry_msgs nav_msgs action_msgs rosbag2_py ros2bag
    check_pkgs "sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup" nav2_msgs
    pkg_found rmw_fastrtps_cpp && pass "rmw_fastrtps_cpp (the DDS used to talk to the Jazzy robot)" \
      || fail "rmw_fastrtps_cpp missing" "sudo apt install ros-humble-rmw-fastrtps-cpp"
    if [ "$ROLE" = sim ]; then
      check_pkgs "sudo apt install ros-humble-gazebo-ros-pkgs" gazebo_ros gazebo_msgs gazebo_plugins
      check_pkgs "sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup" nav2_bringup nav2_lifecycle_manager nav2_map_server nav2_amcl
    fi
  fi
else
  skip "ROS package checks (ROS 2 $DISTRO not installed)"
fi

# ---------------------------------------------------------------- 3. Python used by the nodes
section "3. Python (the nodes run on /usr/bin/python3, NOT the venv)"
PY=/usr/bin/python3
if [ -x "$PY" ]; then
  pass "$($PY --version 2>&1) at $PY"
  py_mod() {  # py_mod <import> <apt package> [label]
    local err
    if err="$(cd "$ROOT" && $PY -c "import $1" 2>&1)"; then pass "import ${3:-$1}"
    else fail "import ${3:-$1} failed: $(printf '%s' "$err" | tail -n1)" "sudo apt install $2"; fi
  }
  py_mod numpy python3-numpy
  py_mod yaml python3-yaml PyYAML
  # cv2 is the classic break: a pip-installed NumPy 2 in ~/.local next to Ubuntu's OpenCV built for NumPy 1
  if err="$($PY -c 'import cv2' 2>&1)"; then pass "import cv2 (OpenCV)"
  else
    np_path="$($PY -c 'import numpy,sys; sys.stdout.write(numpy.__file__)' 2>/dev/null)"
    case "$np_path" in
      "$HOME/.local/"*) fail "import cv2 failed with a user-site NumPy ($np_path)" "mv ~/.local/lib/python3*/site-packages/numpy* ~/numpy_user_backup/  (Ubuntu's OpenCV needs Ubuntu's NumPy 1.x)" ;;
      *) fail "import cv2 failed: $(printf '%s' "$err" | tail -n1)" "sudo apt install python3-opencv" ;;
    esac
  fi
  if [ "$ROLE" != robot ]; then
    py_mod tkinter python3-tk
    py_mod "PIL.ImageTk" "python3-pil python3-pil.imagetk" "PIL.ImageTk (GUI map/camera panels)"
  fi
  if [ $ROS_OK = 1 ]; then py_mod rclpy "ros-$DISTRO-rclpy (re-run scripts/install.sh $ROLE)" "rclpy (with ROS sourced)"; fi
  if [ "$ROLE" != robot ]; then
    if err="$(cd "$ROOT" && $PY -c 'from patrol.config import load_settings; load_settings()' 2>&1)"; then
      pass "patrol.yaml + zones.yaml load and validate"
    else
      fail "config does not load: $(printf '%s' "$err" | tail -n1)" "fix the key named above in patrol.yaml / zones.yaml (unknown keys are rejected)"
    fi
  fi
else
  fail "/usr/bin/python3 not found" "sudo apt install python3"
fi

# ---------------------------------------------------------------- 4. this repo
section "4. Repository files"
if [ "$ROLE" = robot ]; then
  DEPLOYED="$HOME/patrol_ws/beetle_patrol_robot"
  if [ -f "$DEPLOYED/patrol_robot.launch.py" ]; then pass "robot files deployed to $DEPLOYED"
  else fail "robot files not deployed ($DEPLOYED)" "on the laptop: robot/deploy.sh --go"; fi
  for f in start_base.sh start_patrol.sh; do
    [ -x "$DEPLOYED/$f" ] && pass "$f is executable" || warn "$DEPLOYED/$f missing or not executable" "robot/deploy.sh --go from the laptop, then chmod +x $DEPLOYED/*.sh"
  done
else
  for f in patrol.yaml zones.yaml patrol_node.py beetle_gui.py robot/deploy.sh vendor/BeetleBot/SOURCE.md; do
    [ -e "$ROOT/$f" ] && pass "$f" || fail "$f missing" "git -C '$ROOT' status   (re-clone if files were deleted)"
  done
fi
# CRLF breaks every shell script with "bash\r: No such file or directory" (classic after a Windows clone)
crlf=""; for f in "$ROOT"/scripts/*.sh "$ROOT"/robot/*.sh "$ROOT"/sim/*.sh "$ROOT"/sim_gazebo/*.sh; do
  [ -f "$f" ] && grep -q $'\r' "$f" && crlf+=" ${f#"$ROOT"/}"
done
[ -z "$crlf" ] && pass "shell scripts have Linux (LF) line endings" \
  || fail "Windows (CRLF) line endings in:$crlf" "git config core.autocrlf false && git rm -r --cached -q . && git reset --hard"
noexec=""; for f in "$ROOT"/scripts/*.sh "$ROOT"/robot/*.sh "$ROOT"/sim/*.sh "$ROOT"/sim_gazebo/*.sh; do
  [ -f "$f" ] && [ ! -x "$f" ] && noexec+=" ${f#"$ROOT"/}"
done
[ -z "$noexec" ] && pass "shell scripts are executable" || warn "not executable:$noexec" "chmod +x scripts/*.sh robot/*.sh sim/*.sh sim_gazebo/*.sh"

if [ "$ROLE" != robot ]; then
  if [ -x "$ROOT/.venv/bin/python" ]; then
    if "$ROOT/.venv/bin/python" -c 'import pytest, numpy, yaml' 2>/dev/null; then pass ".venv has pytest, numpy, PyYAML"
    else fail ".venv is missing packages" "$ROOT/.venv/bin/pip install -r $ROOT/requirements.txt"; fi
  else
    warn "no .venv (only needed for the tests)" "python3 -m venv .venv && .venv/bin/pip install -r requirements.txt"
  fi
fi

# ---------------------------------------------------------------- 5. tools
section "5. Tools"
if [ "$ROLE" = robot ]; then need=(git colcon) ; else need=(ssh rsync ping setsid pkill); fi
[ "$ROLE" = sim ] && need+=(gazebo gzserver)
for t in "${need[@]}"; do
  if have "$t"; then pass "$t"; else
    case "$t" in
      gazebo|gzserver) fail "$t not found" "sudo apt install ros-humble-gazebo-ros-pkgs" ;;
      colcon) fail "colcon not found" "sudo apt install python3-colcon-common-extensions" ;;
      ping) fail "ping not found" "sudo apt install iputils-ping" ;;
      ssh) fail "ssh not found" "sudo apt install openssh-client" ;;
      *) fail "$t not found" "sudo apt install $t" ;;
    esac
  fi
done

# ---------------------------------------------------------------- 6. settings + robot login
section "6. ROS network settings"
WANT_DOMAIN="$(getv BEETLE_ROS_DOMAIN_ID)"; WANT_DOMAIN="${WANT_DOMAIN:-154}"
if [ "$ROLE" = sim ]; then
  pass "sim scripts force ROS_DOMAIN_ID=77 + localhost only (nothing to set)"
  case "${ROS_DOMAIN_ID:-}" in 154|155) warn "this shell has ROS_DOMAIN_ID=$ROS_DOMAIN_ID (a REAL robot)" "the sim scripts will refuse to start; open a clean shell or 'unset ROS_DOMAIN_ID'" ;; esac
else
  case "${ROS_DOMAIN_ID:-}" in
    "") warn "ROS_DOMAIN_ID not set in this shell" "export ROS_DOMAIN_ID=$WANT_DOMAIN   (must match the robot, in EVERY terminal)" ;;
    155) fail "ROS_DOMAIN_ID=155 is shared with another BeetleBot on the lab Wi-Fi" "use the private domain: export ROS_DOMAIN_ID=$WANT_DOMAIN (see docs/TROUBLESHOOTING.md)" ;;
    "$WANT_DOMAIN") pass "ROS_DOMAIN_ID=$ROS_DOMAIN_ID (matches secrets.env)" ;;
    *) warn "ROS_DOMAIN_ID=$ROS_DOMAIN_ID but secrets.env says $WANT_DOMAIN" "export ROS_DOMAIN_ID=$WANT_DOMAIN" ;;
  esac
  if [ "$ROLE" = laptop ]; then
    [ "${RMW_IMPLEMENTATION:-}" = rmw_fastrtps_cpp ] && pass "RMW_IMPLEMENTATION=rmw_fastrtps_cpp" \
      || warn "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-unset}" "export RMW_IMPLEMENTATION=rmw_fastrtps_cpp   (same DDS as the Jazzy robot)"
    [ "${ROS_LOCALHOST_ONLY:-0}" = 1 ] && fail "ROS_LOCALHOST_ONLY=1 (left over from the sim): the robot is invisible" "unset ROS_LOCALHOST_ONLY"
  fi
fi

HOST=""; USER_=""; KEY=""
if [ "$ROLE" = laptop ]; then
  section "7. Robot login (secrets.env)"
  if [ -f "$SECRETS" ]; then
    pass "secrets.env exists"
    perms="$(stat -c %a "$SECRETS" 2>/dev/null)"
    [ "$perms" = 600 ] && pass "secrets.env is private (600)" || warn "secrets.env permissions are $perms" "chmod 600 secrets.env"
    git -C "$ROOT" ls-files --error-unmatch secrets.env >/dev/null 2>&1 && fail "secrets.env is TRACKED by git" "git rm --cached secrets.env  (it is in .gitignore; never push it)"
  else
    fail "secrets.env missing" "cp secrets.env.example secrets.env && chmod 600 secrets.env, then fill in BEETLE_USER"
  fi
  HOST="$(getv BEETLE_HOST)"; HOST="${HOST:-192.168.0.154}"
  USER_="$(getv BEETLE_USER)"; USER_="${USER_:-veerobot}"
  KEY="$(expand_home "$(getv BEETLE_KEY)")"; KEY="${KEY:-$HOME/.ssh/beetlebot_ed25519}"
  [ -n "$(getv BEETLE_USER)" ] && pass "BEETLE_USER=$USER_" || warn "BEETLE_USER empty, assuming 'veerobot'" "set BEETLE_USER in secrets.env"
  if [ -f "$KEY" ]; then
    pass "SSH key $KEY"
    kp="$(stat -c %a "$KEY" 2>/dev/null)"
    [ "$kp" = 600 ] || [ "$kp" = 400 ] && pass "SSH key permissions $kp" || fail "SSH key permissions $kp (ssh will refuse it)" "chmod 600 $KEY"
  else
    fail "SSH key not found: $KEY" "ssh-keygen -t ed25519 -f $KEY -N '' && ssh-copy-id -i $KEY.pub $USER_@$HOST"
  fi
fi

# ---------------------------------------------------------------- 8. reach the robot
if [ "$ROLE" = laptop ]; then
  section "8. Robot connection ($USER_@$HOST)"
  if [ $NETWORK = 0 ]; then
    skip "network checks (--no-network)"
  else
    if ping -c 2 -W 2 "$HOST" >/dev/null 2>&1; then pass "ping $HOST"
    else fail "no ping reply from $HOST" "same Wi-Fi as the robot? robot powered on? correct BEETLE_HOST in secrets.env?"; fi
    SSH=(ssh -i "$KEY" -o IdentitiesOnly=yes -o BatchMode=yes -o ConnectTimeout=6 -o StrictHostKeyChecking=accept-new "$USER_@$HOST")
    if [ -f "$KEY" ] && "${SSH[@]}" true 2>/dev/null; then
      pass "SSH key login works"
      remote="$("${SSH[@]}" '. /etc/os-release; echo "$VERSION_ID"; ls /opt/ros 2>/dev/null | tr "\n" " "; echo; [ -f ~/lyra_ws/install/setup.bash ] && echo yes || echo no; [ -f ~/patrol_ws/beetle_patrol_robot/patrol_robot.launch.py ] && echo yes || echo no' 2>/dev/null)"
      r_ver="$(sed -n 1p <<<"$remote")"; r_ros="$(sed -n 2p <<<"$remote")"; r_lyra="$(sed -n 3p <<<"$remote")"; r_dep="$(sed -n 4p <<<"$remote")"
      [ "$r_ver" = 24.04 ] && pass "robot runs Ubuntu 24.04" || warn "robot runs Ubuntu '$r_ver'" "the BeetleBot image is Ubuntu 24.04; ask the lab"
      case "$r_ros" in *jazzy*) pass "robot has ROS 2 Jazzy" ;; *) fail "robot ROS distros: '${r_ros:-none}'" "the robot needs ROS 2 Jazzy (supplier image)" ;; esac
      [ "$r_lyra" = yes ] && pass "robot supplier workspace ~/lyra_ws is built" || fail "robot ~/lyra_ws not built" "ask the lab; see vendor/BeetleBot/README.md"
      [ "$r_dep" = yes ] && pass "patrol robot files deployed" || warn "patrol robot files not on the robot" "robot/deploy.sh --go"
      out "        (for the full robot-side check: ssh in and run 'scripts/doctor.sh robot' from a clone there)" "        (full robot-side check: run 'scripts/doctor.sh robot' on the robot)"
    else
      fail "SSH key login to $USER_@$HOST failed" "ssh-copy-id -i $KEY.pub $USER_@$HOST   (asks the robot password once), then retry"
    fi
    if [ $ROS_OK = 1 ] && have timeout; then
      topics="$(ROS_DOMAIN_ID="$WANT_DOMAIN" RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 timeout 20 ros2 topic list --no-daemon --spin-time 5 2>/dev/null)"
      miss_t=""; for t in /scan /odometry/filtered /imu/data /lyra/armed; do grep -qx "$t" <<<"$topics" || miss_t+=" $t"; done
      if [ -z "$topics" ]; then
        fail "no ROS topics seen on domain $WANT_DOMAIN" "is the robot base stack running (robot: start_base.sh)? Wi-Fi blocks multicast? see docs/TROUBLESHOOTING.md 'cannot see topics'"
      elif [ -n "$miss_t" ]; then
        warn "robot topics missing on domain $WANT_DOMAIN:$miss_t" "start the base stack with imu:=true camera:=true (robot/start_base.sh)"
      else
        pass "DDS works: /scan /odometry/filtered /imu/data /lyra/armed visible on domain $WANT_DOMAIN"
      fi
      pubs="$(ROS_DOMAIN_ID="$WANT_DOMAIN" RMW_IMPLEMENTATION=rmw_fastrtps_cpp timeout 10 ros2 topic info /lyra/armed 2>/dev/null | sed -n 's/^Publisher count: //p')"
      [ -n "$pubs" ] && [ "$pubs" -gt 1 ] && fail "/lyra/armed has $pubs publishers: two robots share domain $WANT_DOMAIN" "pick a free ROS_DOMAIN_ID for your robot (docs/TROUBLESHOOTING.md)"
    else
      skip "DDS topic check (needs ROS + 'timeout')"
    fi
  fi
fi

# ---------------------------------------------------------------- robot-only extras
if [ "$ROLE" = robot ] && have systemctl; then
  section "7. Robot services"
  if systemctl list-unit-files lyra_base.service >/dev/null 2>&1 && systemctl cat lyra_base.service >/dev/null 2>&1; then
    n="$(systemctl show -p NRestarts --value lyra_base.service 2>/dev/null)"
    if [ -n "$n" ] && [ "$n" -gt 20 ]; then
      warn "lyra_base.service has restarted $n times (restart loop)" "known supplier issue, see docs/KNOWN_ISSUES.md; start the stack with start_base.sh instead"
    else pass "lyra_base.service not in a restart loop (NRestarts=${n:-?})"; fi
  else
    skip "lyra_base.service not present"
  fi
fi

# ---------------------------------------------------------------- tests
if [ $RUN_TESTS = 1 ]; then
  section "9. Unit tests"
  if [ -x "$ROOT/.venv/bin/python" ]; then
    if res="$(cd "$ROOT" && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q 2>&1)"; then pass "pytest: $(tail -n1 <<<"$res")"
    else fail "pytest: $(tail -n1 <<<"$res")" "run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q   and read the first failure"; fi
  else skip "pytest (no .venv)"; fi
fi

# ---------------------------------------------------------------- summary
out "" ""
summary="PASS $NPASS   WARN $NWARN   FAIL $NFAIL   SKIP $NSKIP"
if [ $NFAIL -gt 0 ]; then out "${R}${B}$summary  -> fix the FAIL lines first, top to bottom${N}" "$summary  -> NOT READY"
elif [ $NWARN -gt 0 ]; then out "${Y}${B}$summary  -> usable; read the WARN lines${N}" "$summary  -> READY with warnings"
else out "${G}${B}$summary  -> ready${N}" "$summary  -> READY"; fi
if [ -n "$REPORT" ]; then
  printf '%s' "$LOG" > "$REPORT" && echo "report written to $REPORT (paste it into a GitHub issue; it holds no passwords)"
fi
[ $NFAIL -eq 0 ]
