#!/usr/bin/env bash
# STEP 8/9 - Load ROS 2 + px4_msgs automatically in every new terminal (~/.bashrc).  A few seconds.
#   bash 08_bashrc.sh
STEP_NO=8; STEP_NAME="ROS 2 in ~/.bashrc"; NEXT="bash 09_final_check.sh"
. "$(dirname "$0")/_common.sh"
PI_WS="${PI_WS:-$HOME/pi_ws}"
ros_env
[ -f "$PI_WS/install/setup.bash" ] || die "$PI_WS/install/setup.bash missing: run 06_px4_msgs.sh first"

if grep -q ">>> multidrone pi >>>" "$HOME/.bashrc" 2>/dev/null; then
    pass "already in ~/.bashrc"
else
    cat >> "$HOME/.bashrc" <<EOF

# >>> multidrone pi >>>
source /opt/ros/humble/setup.bash
[ -f "$PI_WS/install/setup.bash" ] && source "$PI_WS/install/setup.bash"
export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-0}
# <<< multidrone pi <<<
EOF
    pass "added to ~/.bashrc"
fi

say "Verifying in a new terminal"
out="$(bash -ic 'echo "DISTRO=$ROS_DISTRO"; python3 -c "import px4_msgs; print(\"PX4MSGS_OK\")"' 2>/dev/null </dev/null || true)"
echo "$out" | grep -q "DISTRO=humble" || die "a new terminal does not load ROS 2"
pass "a new terminal loads ROS 2 humble"
echo "$out" | grep -q PX4MSGS_OK || die "a new terminal does not find px4_msgs"
pass "a new terminal finds px4_msgs"
echo "  (in this terminal run:  source ~/.bashrc)"
