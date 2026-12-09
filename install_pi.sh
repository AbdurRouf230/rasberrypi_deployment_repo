#!/usr/bin/env bash
# Fresh Raspberry Pi -> ready to fly drone 0. Run this once on a new SD card.
#
# For: Raspberry Pi 4 (4 GB+) with Ubuntu Server 22.04 64-bit  -> ROS 2 Humble
#      Raspberry Pi 5          with Ubuntu Server 24.04 64-bit  -> ROS 2 Jazzy
#
#   bash install_pi.sh            # install everything (safe to run again)
#   bash install_pi.sh --check    # only check, install nothing
#
# What it does:
#   1. system update                    4. Micro XRCE-DDS Agent, px4_msgs, YOLO (setup_pi.sh)
#   2. 4 GB swap file (for the builds)  5. ROS 2 sourcing in ~/.bashrc
#   3. ROS 2 ros-base + build tools     6. check
#
# Asks for your password once (sudo). Takes 1-2 hours on a Pi 4.
# Progress bar in a second terminal:  python3 install_progress.py
# Env: SWAP_GB (default 4), PI_WS (~/pi_ws), JOBS (2), INSTALL_YOLO (1), SKIP_UPGRADE (0),
#      LOG (~/install_pi.log), VERIFY (1: stop if the SD card corrupts files),
#      HEALTH_LOG (~/install_health.log: temperature/power every 30 s).
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PI_WS="${PI_WS:-$HOME/pi_ws}"
SWAP_GB="${SWAP_GB:-4}"
export PI_WS JOBS="${JOBS:-2}"

step() { echo; echo "== $*"; }
ok()   { echo "  [ok]      $*"; }
bad()  { echo "  [missing] $*"; FAILED=1; }
warn() { echo "  [warn]    $*"; }

apt_get() {
    sudo DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get -y \
        -o DPkg::Lock::Timeout=900 \
        -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold "$@"
}

# shellcheck disable=SC1091
. /etc/os-release
case "${VERSION_ID:-}" in
    22.04) DISTRO=humble ;;
    24.04) DISTRO=jazzy ;;
    *)     DISTRO="" ;;
esac

check_all() {
    FAILED=0
    step "Checking the installation"
    if [ "$(uname -m)" = aarch64 ]; then ok "64-bit OS (aarch64)"; else bad "64-bit OS (found $(uname -m))"; fi
    if [ -n "$DISTRO" ] && [ -f "/opt/ros/$DISTRO/setup.bash" ]; then
        ok "ROS 2 $DISTRO"
        # shellcheck disable=SC1090
        source "/opt/ros/$DISTRO/setup.bash"
    else
        bad "ROS 2 ${DISTRO:-humble/jazzy} in /opt/ros"
    fi
    if [ -f "$PI_WS/install/setup.bash" ]; then
        # shellcheck disable=SC1091
        source "$PI_WS/install/setup.bash"
    fi
    if command -v MicroXRCEAgent >/dev/null; then ok "MicroXRCEAgent"; else bad "MicroXRCEAgent"; fi
    if python3 -c "import rclpy; from px4_msgs.msg import VehicleCommand, VehicleLocalPosition" 2>/dev/null; then
        ok "rclpy + px4_msgs ($PI_WS)"
    else
        bad "rclpy + px4_msgs ($PI_WS)"
    fi
    if python3 -c "import numpy, PIL, yaml" 2>/dev/null; then ok "numpy, Pillow, yaml"; else bad "numpy / Pillow / yaml"; fi
    if python3 -c "import ultralytics, cv2" 2>/dev/null; then
        ok "YOLO (ultralytics $(python3 -c 'import ultralytics; print(ultralytics.__version__)' 2>/dev/null))"
    else
        warn "YOLO not importable: the drone flies, box detection is off"
    fi
    if [ -f "$HERE/models/box_yolo/best.pt" ]; then ok "YOLO weights"; else bad "models/box_yolo/best.pt"; fi
    swap_mb="$(free -m | awk '/^Swap:/ {print $2}')"
    if [ "${swap_mb:-0}" -ge 1000 ]; then ok "swap ${swap_mb} MB"; else warn "swap ${swap_mb:-0} MB (builds may run out of memory)"; fi
    if grep -q ">>> multidrone pi >>>" "$HOME/.bashrc" 2>/dev/null; then ok "ROS sourcing in ~/.bashrc"; else warn "ROS sourcing not in ~/.bashrc"; fi
    # SD card health: installed files must still match their packages.
    damaged="$(dpkg -V python3-pil python3-numpy "ros-${DISTRO:-humble}-rclpy" "ros-${DISTRO:-humble}-rosidl-generator-py" \
        2>/dev/null | grep -vc ' c /' || true)"
    if [ "${damaged:-0}" = 0 ]; then
        ok "installed files intact (dpkg -V sample)"
    else
        bad "$damaged installed files are damaged: the SD card is corrupting data (use a genuine card, see README)"
    fi
    manfid="$(cat /sys/block/mmcblk0/device/manfid 2>/dev/null || true)"
    if [ "$manfid" = 0x000000 ]; then
        warn "SD card has no maker ID (0x000000): often a fake-capacity card. Use a SanDisk/Samsung/Kingston card"
    fi
    echo
    echo "  Pi IP address(es): $(hostname -I 2>/dev/null || true)"
    echo
    if [ "$FAILED" = 0 ]; then echo "All required parts are installed."; else echo "Some parts are missing (see above)."; fi
    return "$FAILED"
}

# Count installed system files that no longer match their package (config files excluded).
count_damaged() { sudo dpkg -V 2>/dev/null | grep -vc ' c /' || true; }

# Stop early if the SD card / system starts corrupting files, instead of failing an hour later.
# VERIFY=0 turns this off.
health_check() {
    [ "${VERIFY:-1}" = 1 ] || return 0
    local now thr temp
    now="$(count_damaged)"
    thr="$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)"
    temp="$(vcgencmd measure_temp 2>/dev/null | cut -d= -f2)"
    echo "  [health]  after $1: damaged files ${now:-?} (start ${BASELINE_DAMAGED:-?}), throttled=${thr:-?}, temp=${temp:-?}"
    if grep -q ' / ext4 ro[ ,]' /proc/mounts; then
        echo "STOP: the root filesystem became read-only (SD card error). See: sudo dmesg | grep -i ext4"
        exit 1
    fi
    if [ "${now:-0}" -gt "${BASELINE_DAMAGED:-0}" ]; then
        echo "STOP: $((now - BASELINE_DAMAGED)) system files were damaged during: $1"
        echo "      The SD card (or power) is corrupting data. Details: sudo dpkg -V | grep -v ' c /'"
        echo "      Health samples: $HEALTH_LOG"
        exit 1
    fi
    case "$thr" in 0x0|"") ;; *) warn "throttled=$thr: under-voltage or overheating happened (use the official 5V 3A supply)";; esac
}

case "${1:-}" in
    --check) check_all; exit $? ;;
    "") ;;
    *) echo "Usage: bash install_pi.sh [--check]"; exit 2 ;;
esac

if [ "$(id -u)" = 0 ]; then
    echo "Run as your normal user (e.g. pi), not with sudo. The script uses sudo itself."; exit 1
fi
if [ "${ID:-}" != ubuntu ] || [ -z "$DISTRO" ]; then
    echo "Needs Ubuntu Server 22.04 (Pi 4) or 24.04 (Pi 5). Found: ${PRETTY_NAME:-unknown}."
    echo "Flash it with Raspberry Pi Imager: Other general-purpose OS -> Ubuntu."
    exit 1
fi
if [ "$(uname -m)" != aarch64 ]; then
    echo "Needs the 64-bit OS (found $(uname -m)). Flash the 64-bit Ubuntu Server image."; exit 1
fi
mem_mb="$(free -m | awk '/^Mem:/ {print $2}')"
if [ "${mem_mb:-0}" -lt 3000 ]; then
    warn "only ${mem_mb} MB RAM: a 4 GB+ Pi is recommended (try JOBS=1)"
fi

# Everything below is also written to ~/install_pi.log (install_progress.py reads it).
LOG="${LOG:-$HOME/install_pi.log}"
: > "$LOG"
exec > >(tee -a "$LOG") 2>&1

echo "Raspberry Pi install: Ubuntu $VERSION_ID + ROS 2 $DISTRO, workspace $PI_WS"
echo "Log: $LOG    Progress bar (2nd terminal): python3 $HERE/install_progress.py"
echo "Your password is needed once for sudo."
sudo -v
# Keep sudo alive until this script ends (the builds take longer than sudo's timeout).
( while kill -0 "$$" 2>/dev/null; do sudo -n true 2>/dev/null; sleep 50; done ) &
SUDO_KEEPALIVE=$!
# Temperature / power / memory every 30 s, to explain any failure afterwards.
HEALTH_LOG="${HEALTH_LOG:-$HOME/install_health.log}"
( echo "# time temp throttled load1 mem_avail_MB swap_used_MB" > "$HEALTH_LOG"
  while kill -0 "$$" 2>/dev/null; do
      echo "$(date +%T) $(vcgencmd measure_temp 2>/dev/null | cut -d= -f2) $(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)" \
           "$(cut -d' ' -f1 /proc/loadavg) $(free -m | awk '/^Mem:/ {print $7} /^Swap:/ {print $3}' | xargs)" >> "$HEALTH_LOG"
      sleep 30
  done ) &
HEALTH_PID=$!
trap 'kill "$SUDO_KEEPALIVE" "$HEALTH_PID" 2>/dev/null || true' EXIT

BASELINE_DAMAGED=0
if [ "${VERIFY:-1}" = 1 ]; then
    BASELINE_DAMAGED="$(count_damaged)"
    echo "  [health]  start: damaged files ${BASELINE_DAMAGED} (should be 0 on a fresh card)"
fi

step "1/6 System update"
apt_get update
if [ "${SKIP_UPGRADE:-0}" = 1 ]; then
    ok "skipped (SKIP_UPGRADE=1)"
else
    apt_get upgrade
fi
health_check "1/6 system update"

step "2/6 Swap file (${SWAP_GB} GB)"
swap_mb="$(free -m | awk '/^Swap:/ {print $2}')"
if [ "${swap_mb:-0}" -ge 1000 ]; then
    ok "already ${swap_mb} MB swap"
else
    if [ ! -f /swapfile ]; then
        sudo fallocate -l "${SWAP_GB}G" /swapfile
        sudo chmod 600 /swapfile
        sudo mkswap /swapfile
    fi
    sudo swapon /swapfile
    grep -q '^/swapfile ' /etc/fstab || echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab >/dev/null
    ok "swap on: $(free -m | awk '/^Swap:/ {print $2}') MB"
fi
health_check "2/6 swap"

step "3/6 ROS 2 $DISTRO (ros-base)"
apt_get install software-properties-common curl locales ca-certificates
sudo locale-gen en_US en_US.UTF-8 >/dev/null
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository -y universe
if dpkg -s ros2-apt-source >/dev/null 2>&1; then
    ok "ROS apt source already installed"
else
    ver="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | cut -d'"' -f4)"
    [ -n "$ver" ] || { echo "Could not find the ros-apt-source version (internet?)"; exit 1; }
    tmp="$(mktemp -d)"
    curl -fsSL -o "$tmp/ros2-apt-source.deb" \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${VERSION_CODENAME}_all.deb"
    sudo dpkg -i "$tmp/ros2-apt-source.deb"
    rm -rf "$tmp"
fi
apt_get update
apt_get install "ros-$DISTRO-ros-base" ros-dev-tools python3-colcon-common-extensions
health_check "3/6 ROS 2"

step "4/6 Micro XRCE-DDS Agent, px4_msgs, YOLO (setup_pi.sh)"
bash "$HERE/setup_pi.sh"
health_check "4/6 Agent, px4_msgs, YOLO"

step "5/6 ROS 2 sourcing in ~/.bashrc"
if grep -q ">>> multidrone pi >>>" "$HOME/.bashrc" 2>/dev/null; then
    ok "already there"
else
    cat >> "$HOME/.bashrc" <<EOF

# >>> multidrone pi >>>
source /opt/ros/$DISTRO/setup.bash
[ -f "$PI_WS/install/setup.bash" ] && source "$PI_WS/install/setup.bash"
export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-0}
# <<< multidrone pi <<<
EOF
    ok "added (open a new terminal to use it)"
fi

step "6/6 Check"
chmod +x "$HERE"/*.sh || true
check_all || true
cat <<EOF

Done. Next:
  1. On the PC start the simulation with --pi-ip <this Pi's IP>   (see README.md)
  2. Here:  bash run_pi.sh --drone 0                               (plan from the PC)
       or:  bash run_pi.sh --drone 0 --plan survey_launch.json     (plan copied from the PC)
  Check the link while the PC runs:  bash check_link.sh 0
EOF
