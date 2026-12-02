#!/usr/bin/env bash
# install.sh - install everything beetle_patrol needs, then run the doctor.
#
#   scripts/install.sh laptop          # Ubuntu 22.04: ROS 2 Humble + Nav2 + Python libs + test venv
#   scripts/install.sh laptop --sim    # ... plus Gazebo Classic for sim_gazebo/
#   scripts/install.sh robot           # ON the BeetleBot (Ubuntu 24.04 + Jazzy): Nav2, slam_toolbox,
#                                      #   compressed image transport, explore_lite built in ~/patrol_ws
#   options:  --yes   do not ask before each step
#
# Safe to run again: every step checks first and skips what is already there. Uses sudo for apt only.
# It never edits ~/.bashrc; it prints the lines to add.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROLE=""; SIM=0; YES=0
for a in "$@"; do
  case "$a" in
    laptop|robot) ROLE="$a" ;;
    --sim) SIM=1 ;;
    --yes|-y) YES=1 ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "unknown argument: $a (try --help)" >&2; exit 2 ;;
  esac
done
[ -n "$ROLE" ] || { echo "say which machine: scripts/install.sh laptop|robot  (--help)" >&2; exit 2; }
[ "$ROLE" = robot ] && [ $SIM = 1 ] && { echo "--sim is for the laptop only" >&2; exit 2; }

step() { printf '\n\033[1m==> %s\033[0m\n' "$1"; }
ok()   { printf '    ok: %s\n' "$1"; }
die()  { printf '\n\033[31mSTOP: %s\033[0m\n' "$1" >&2; exit 1; }
ask()  { [ $YES = 1 ] && return 0; read -r -p "    $1 [Y/n] " r; [ -z "$r" ] || [[ "$r" =~ ^[Yy] ]]; }
apt_missing() { local p m=(); for p in "$@"; do dpkg -s "$p" >/dev/null 2>&1 || m+=("$p"); done; echo "${m[*]:-}"; }
apt_install() {  # apt_install pkg...   installs only the ones not already installed
  local m; m="$(apt_missing "$@")"
  if [ -z "$m" ]; then ok "already installed: $*"; return 0; fi
  echo "    to install: $m"
  ask "install them now?" || die "skipped; install them by hand: sudo apt install $m"
  # shellcheck disable=SC2086
  sudo apt-get install -y $m
}

# ------------------------------------------------------------------ 0. right OS?
step "Checking the operating system"
[ -r /etc/os-release ] || die "cannot read /etc/os-release; this needs Ubuntu"
# shellcheck disable=SC1091
. /etc/os-release
if [ "$ROLE" = laptop ]; then WANT=22.04; DISTRO=humble; else WANT=24.04; DISTRO=jazzy; fi
[ "${ID:-}" = ubuntu ] || die "this is ${PRETTY_NAME:-unknown}, not Ubuntu. The $ROLE needs Ubuntu $WANT."
[ "${VERSION_ID:-}" = "$WANT" ] || die "this is Ubuntu ${VERSION_ID:-?}; the $ROLE needs Ubuntu $WANT for ROS 2 $DISTRO."
if [ "$ROLE" = robot ] && [ "$(uname -m)" != aarch64 ]; then
  die "'install.sh robot' must run ON the BeetleBot (aarch64). On your laptop use: scripts/install.sh laptop"
fi
ok "Ubuntu $VERSION_ID ($VERSION_CODENAME), $(uname -m) -> ROS 2 $DISTRO"

# ------------------------------------------------------------------ 1. ROS 2 apt source + base
if [ "$ROLE" = laptop ]; then
  step "ROS 2 Humble apt repository"
  if [ -f /etc/apt/sources.list.d/ros2.sources ] || [ -f /etc/apt/sources.list.d/ros2.list ] || dpkg -s ros2-apt-source >/dev/null 2>&1; then
    ok "ROS 2 apt source already configured"
  else
    ask "add the official ROS 2 apt source (docs.ros.org Humble install guide)?" || die "ROS 2 apt source is required"
    sudo apt-get update
    sudo apt-get install -y software-properties-common curl
    sudo add-apt-repository -y universe
    ver="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')"
    [ -n "$ver" ] || die "could not read the ros-apt-source release from GitHub (offline? rate-limited?). See docs/SETUP.md step 2 to do it by hand."
    tmp="$(mktemp -d)"
    curl -fsSL -o "$tmp/ros2-apt-source.deb" \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${VERSION_CODENAME}_all.deb"
    sudo dpkg -i "$tmp/ros2-apt-source.deb"; rm -rf "$tmp"
    ok "ROS 2 apt source $ver added"
  fi
  sudo apt-get update
  step "ROS 2 Humble desktop + Nav2 + DDS"
  apt_install ros-humble-desktop ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rmw-fastrtps-cpp \
              python3-colcon-common-extensions python3-rosdep
  if [ $SIM = 1 ]; then
    step "Gazebo Classic for sim_gazebo/"
    apt_install ros-humble-gazebo-ros-pkgs
  fi
  step "System Python libraries (the nodes and GUI run on /usr/bin/python3)"
  apt_install python3-numpy python3-yaml python3-opencv python3-pil python3-pil.imagetk python3-tk python3-venv python3-pip
  step "Tools"
  apt_install openssh-client rsync iputils-ping git
else
  step "ROS 2 Jazzy (comes with the BeetleBot image)"
  [ -f /opt/ros/jazzy/setup.bash ] || die "/opt/ros/jazzy is missing. The supplier image ships it; ask the lab before installing ROS yourself."
  [ -f "$HOME/lyra_ws/install/setup.bash" ] || die "$HOME/lyra_ws (the supplier stack) is not built. Ask the lab; see vendor/BeetleBot/README.md."
  ok "/opt/ros/jazzy and ~/lyra_ws found"
  sudo apt-get update
  step "Nav2, slam_toolbox, compressed image transport"
  apt_install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-compressed-image-transport \
              python3-opencv python3-colcon-common-extensions python3-rosdep git
fi

# ------------------------------------------------------------------ 2. rosdep
step "rosdep"
if [ -d /etc/ros/rosdep/sources.list.d ] && ls /etc/ros/rosdep/sources.list.d/*.list >/dev/null 2>&1; then
  ok "rosdep already initialised"
else
  sudo rosdep init
fi
rosdep update >/dev/null && ok "rosdep database updated"

# ------------------------------------------------------------------ 3. robot: explore_lite
if [ "$ROLE" = robot ]; then
  step "explore_lite (frontier exploration) in ~/patrol_ws, separate from the supplier's ~/lyra_ws"
  WS="$HOME/patrol_ws"; mkdir -p "$WS/src"
  if [ -d "$WS/src/m-explore-ros2/.git" ]; then
    ok "m-explore-ros2 already cloned ($(git -C "$WS/src/m-explore-ros2" rev-parse --short HEAD))"
  else
    git clone https://github.com/robo-friends/m-explore-ros2.git "$WS/src/m-explore-ros2"
  fi
  if [ -f "$WS/install/explore_lite/share/explore_lite/package.xml" ]; then
    ok "explore_lite already built"
  else
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    set -u
    rosdep install --from-paths "$WS/src" --ignore-src -r -y
    (cd "$WS" && colcon build --packages-select explore_lite --symlink-install)
    ok "explore_lite built"
  fi
  # OpenCV + pip NumPy 2 clash (we hit this on the lab robot)
  np="$(/usr/bin/python3 -c 'import numpy,sys; sys.stdout.write(numpy.__file__)' 2>/dev/null || true)"
  if ! /usr/bin/python3 -c 'import cv2' 2>/dev/null && [[ "$np" == "$HOME/.local/"* ]]; then
    echo "    cv2 fails because a pip NumPy is installed in ~/.local ($np)."
    echo "    fix (what we did on the lab robot): mkdir -p ~/.local/numpy2_backup && mv ~/.local/lib/python3*/site-packages/numpy* ~/.local/numpy2_backup/"
  fi
fi

# ------------------------------------------------------------------ 4. laptop: venv for the tests, secrets file
if [ "$ROLE" = laptop ]; then
  step "Python venv for the tests (.venv)"
  if [ ! -x "$ROOT/.venv/bin/python" ]; then
    # outside any sourced ROS env so the venv stays clean
    env -u PYTHONPATH /usr/bin/python3 -m venv "$ROOT/.venv"
  fi
  "$ROOT/.venv/bin/pip" install -q --upgrade pip
  "$ROOT/.venv/bin/pip" install -q -r "$ROOT/requirements.txt"
  ok ".venv ready ($("$ROOT/.venv/bin/python" --version))"

  step "Robot login file (secrets.env)"
  if [ -f "$ROOT/secrets.env" ]; then ok "secrets.env exists (not touched)"
  else
    cp "$ROOT/secrets.env.example" "$ROOT/secrets.env"; chmod 600 "$ROOT/secrets.env"
    ok "created secrets.env from the example (chmod 600). Fill in BEETLE_USER (and the host if your robot differs)."
  fi
  echo "    SSH key for the robot (once):"
  echo "      ssh-keygen -t ed25519 -f ~/.ssh/beetlebot_ed25519 -N ''"
  echo "      ssh-copy-id -i ~/.ssh/beetlebot_ed25519.pub veerobot@192.168.0.154"
fi

# ------------------------------------------------------------------ 5. shell setup hint + doctor
step "Add these lines to ~/.bashrc yourself (this script does not edit it)"
if [ "$ROLE" = laptop ]; then
  cat <<'EOF'
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=154                 # your robot's private domain; NOT 155
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EOF
else
  cat <<'EOF'
    source /opt/ros/jazzy/setup.bash
    source ~/lyra_ws/install/setup.bash
    source ~/patrol_ws/install/setup.bash
    export ROS_DOMAIN_ID=154
EOF
fi

step "Running the doctor"
if [ "$ROLE" = laptop ] && [ $SIM = 1 ]; then DROLE=sim; else DROLE=$ROLE; fi
if "$ROOT/scripts/doctor.sh" "$DROLE" --no-network; then
  echo; echo "Install finished and the doctor is happy. Next: docs/SETUP.md step 4 (robot) or step 6 (simulation)."
else
  echo
  echo "Install steps finished, but the doctor reports FAIL lines above."
  [ "$DROLE" = laptop ] && echo "Section 7 (robot login) FAILs are expected until you do docs/SETUP.md step 4 (secrets.env + SSH key)."
  echo "Fix the rest, open a NEW terminal (so ~/.bashrc is read), and re-run: scripts/doctor.sh $DROLE"
fi
