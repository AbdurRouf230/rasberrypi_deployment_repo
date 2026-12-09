#!/usr/bin/env bash
# STEP 9/9 - Final check of everything (installs nothing).  About 2-3 min.
#   bash 09_final_check.sh
STEP_NO=9; STEP_NAME="Final check"; NEXT="the Pi is ready: see INSTALL-STEPS.txt, 'Fly'"
. "$(dirname "$0")/_common.sh"
PI_WS="${PI_WS:-$HOME/pi_ws}"
FAILS=0
t() { local what="$1"; shift; if "$@" >/dev/null 2>&1; then pass "$what"; else echo "  [FAIL] $what"; FAILS=$((FAILS + 1)); fi; }

say "System"
t "64-bit Ubuntu 22.04" bash -c '[ "$(uname -m)" = aarch64 ] && grep -q "VERSION_ID=\"22.04\"" /etc/os-release'
t "swap >= 1000 MB (step 2)" bash -c '[ "$(free -m | awk "/^Swap:/ {print \$2}")" -ge 1000 ]'

say "ROS 2 (step 3)"
t "setup.bash loads without errors" bash -c '[ -z "$(source /opt/ros/humble/setup.bash 2>&1)" ]'
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
t "rclpy imports" python3 -c "import rclpy"

say "Build tools (step 4)"
t "git, cmake, g++" bash -c 'command -v git && command -v cmake && command -v g++'
t "numpy, Pillow, yaml import" python3 -c "import numpy, PIL, yaml"

say "Micro XRCE-DDS Agent (step 5)"
t "MicroXRCEAgent installed" command -v MicroXRCEAgent
t "agent starts" bash -c 'timeout 4 MicroXRCEAgent udp4 -p 8899 >/dev/null 2>&1; [ $? = 124 ]'

say "px4_msgs (step 6)"
[ -f "$PI_WS/install/setup.bash" ] && source "$PI_WS/install/setup.bash"
t "px4_msgs imports" python3 -c "from px4_msgs.msg import VehicleCommand, VehicleLocalPosition"

say "YOLO (step 7, optional)"
if python3 -c "import ultralytics, cv2, torch" >/dev/null 2>&1; then
    pass "ultralytics, cv2, torch import"
    t "numpy is 1.x" python3 -c "import numpy, sys; sys.exit(0 if numpy.__version__.startswith('1.') else 1)"
else
    warn "YOLO not installed: the drone flies, box detection is off (run 07_yolo.sh)"
fi

say "~/.bashrc (step 8)"
t "ROS 2 sourcing in ~/.bashrc" grep -q ">>> multidrone pi >>>" "$HOME/.bashrc"

say "Drone code"
CODE_DIR_FOUND=""
for d in "${CODE_DIR:-}" "$STEPS_DIR/.." "$HOME/Multidrone_POC_repo/Rasberry_pi_code" "$HOME/Rasberry_pi_code"; do
    if [ -n "$d" ] && [ -f "$d/pi_drone_node.py" ]; then CODE_DIR_FOUND="$(cd "$d" && pwd)"; break; fi
done
if [ -n "$CODE_DIR_FOUND" ]; then
    pass "code folder: $CODE_DIR_FOUND"
    t "YOLO weights present" test -f "$CODE_DIR_FOUND/models/box_yolo/best.pt"
    t "pi_drone_node.py starts (--help)" timeout 120 python3 "$CODE_DIR_FOUND/pi_drone_node.py" --help
else
    echo "  [FAIL] Rasberry_pi_code folder not found"; FAILS=$((FAILS + 1))
fi

need_sudo
sd_card_ok

echo
echo "  Pi IP address(es): $(hostname -I 2>/dev/null || true)"
[ "$FAILS" = 0 ] || die "$FAILS checks failed (see [FAIL] lines above, then rerun that step)"

echo
echo "  Flags of all steps:"
for i in 01 02 03 04 05 06 07 08; do
    if [ -f "$LOGDIR/step$i.SUCCESSFUL" ]; then echo "    step $i  ✅ SUCCESSFUL"
    elif [ -f "$LOGDIR/step$i.NOT_SUCCESSFUL" ]; then echo "    step $i  ❌ NOT SUCCESSFUL"
    else echo "    step $i  -  not run with these scripts"; fi
done
