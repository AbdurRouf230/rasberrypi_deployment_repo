#!/usr/bin/env bash
# STEP 6/9 - px4_msgs (PX4 message types, same copy as the PC) built into ~/pi_ws.  About 30-50 min.
#   bash 06_px4_msgs.sh          (JOBS=1 bash 06_px4_msgs.sh if the build says "Killed")
STEP_NO=6; STEP_NAME="px4_msgs"; NEXT="bash 07_yolo.sh"
. "$(dirname "$0")/_common.sh"
PI_WS="${PI_WS:-$HOME/pi_ws}"
ros_env
find_code
check "colcon (step 3)" command -v colcon
swap="$(free -m | awk '/^Swap:/ {print $2}')"
[ "${swap:-0}" -ge 1000 ] || warn "swap is ${swap:-0} MB: run 02_swap.sh first or the build may be 'Killed'"

if [ "${REBUILD:-0}" != 1 ] && [ -f "$PI_WS/install/px4_msgs/share/px4_msgs/package.xml" ] \
    && diff -rq "$CODE_DIR/ros2_ws_src/px4_msgs" "$PI_WS/src/px4_msgs" >/dev/null 2>&1; then
    pass "already built from the same source   (REBUILD=1 to build again)"
else
    say "Copying px4_msgs into $PI_WS/src"
    mkdir -p "$PI_WS/src"
    rm -rf "$PI_WS/src/px4_msgs"
    cp -r "$CODE_DIR/ros2_ws_src/px4_msgs" "$PI_WS/src/px4_msgs"

    say "Building with $JOBS jobs (this is the long part)"
    cd "$PI_WS"
    MAKEFLAGS="-j$JOBS" colcon build --packages-select px4_msgs --executor sequential \
        || die "colcon build failed (if the log says 'Killed': JOBS=1 bash 06_px4_msgs.sh)"
fi

say "Verifying"
# shellcheck disable=SC1091
source "$PI_WS/install/setup.bash"
check "px4_msgs imports in Python" python3 -c "from px4_msgs.msg import VehicleCommand, VehicleLocalPosition, VehicleStatus, TrajectorySetpoint, OffboardControlMode"
n_src="$(find "$PI_WS/src/px4_msgs/msg" -name '*.msg' | wc -l)"
n_ros="$(ros2 interface list 2>/dev/null | grep -c 'px4_msgs/msg/' || true)"
[ "$n_src" -gt 0 ] && [ "$n_ros" = "$n_src" ] || die "ROS 2 sees $n_ros of $n_src px4_msgs messages"
pass "ROS 2 sees all $n_ros px4_msgs messages"
sd_card_ok
