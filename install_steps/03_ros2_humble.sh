#!/usr/bin/env bash
# STEP 3/9 - ROS 2 Humble (ros-base + dev tools + colcon).  About 15-25 min.
#   bash 03_ros2_humble.sh
STEP_NO=3; STEP_NAME="ROS 2 Humble"; NEXT="bash 04_build_tools.sh"
. "$(dirname "$0")/_common.sh"
need_sudo

say "Locale (UTF-8)"
apt_get install software-properties-common curl locales ca-certificates
sudo locale-gen en_US en_US.UTF-8 >/dev/null
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

say "ROS 2 apt source"
sudo add-apt-repository -y universe
if dpkg -s ros2-apt-source >/dev/null 2>&1; then
    pass "ROS apt source already installed"
else
    ver="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | cut -d'"' -f4)"
    [ -n "$ver" ] || die "could not read the ros-apt-source version from GitHub (internet?)"
    tmp="$(mktemp -d)"
    curl -fsSL -o "$tmp/ros2-apt-source.deb" \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.jammy_all.deb"
    sudo dpkg -i "$tmp/ros2-apt-source.deb"
    rm -rf "$tmp"
fi

say "Installing ros-humble-ros-base"
apt_get update
apt_get install ros-humble-ros-base ros-dev-tools python3-colcon-common-extensions

say "Verifying"
[ -f /opt/ros/humble/setup.bash ] || die "/opt/ros/humble/setup.bash is missing"
err="$(bash -c 'source /opt/ros/humble/setup.bash' 2>&1)"
[ -z "$err" ] || die "setup.bash prints errors (damaged files?): $err"
pass "setup.bash loads without errors"
ros_env
check "rclpy imports" python3 -c "import rclpy"
check "ros2 command" ros2 pkg list
check "colcon command" command -v colcon

say "Talk test (publish + receive one ROS 2 message)"
out="$(mktemp)"
timeout 40 ros2 topic echo --once /install_test std_msgs/msg/String > "$out" 2>&1 &
ECHO_PID=$!
sleep 5
timeout 30 ros2 topic pub --times 6 -r 2 /install_test std_msgs/msg/String "{data: hello_from_pi}" >/dev/null 2>&1 || true
wait "$ECHO_PID" || true
if grep -q hello_from_pi "$out"; then pass "message sent and received"; else die "ROS 2 talk test failed: $(head -3 "$out")"; fi
rm -f "$out"

sd_card_ok
