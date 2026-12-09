#!/usr/bin/env bash
# Compatibility check: is PX4 SITL (on the PC) reaching this Pi?
#
#   ./check_link.sh [drone_index]      (default 0)
#
# Run while the PC simulation is up (./run_pc.sh ...). Starts the agent if
# needed, then checks PX4 topics, swarm topics and the camera feed.
set -o pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
I="${1:-0}"
PORT="${AGENT_PORT:-8888}"

for d in humble jazzy iron rolling; do
    if [ -f "/opt/ros/$d/setup.bash" ]; then
        # shellcheck disable=SC1090
        source "/opt/ros/$d/setup.bash"
        break
    fi
done
# shellcheck disable=SC1091
source "${PI_WS:-$HOME/pi_ws}/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

ok()   { echo "  ✅ $*"; }
bad()  { echo "  ❌ $*"; }
warn() { echo "  ⚠️  $*"; }

echo "== Pi"
echo "  IP: $(hostname -I 2>/dev/null)   ROS_DISTRO=$ROS_DISTRO   ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
command -v MicroXRCEAgent >/dev/null && ok "MicroXRCEAgent installed" || bad "MicroXRCEAgent missing (./setup_pi.sh)"
python3 -c "from px4_msgs.msg import VehicleStatus" 2>/dev/null && ok "px4_msgs importable" || bad "px4_msgs not built (./setup_pi.sh)"
python3 -c "import ultralytics" 2>/dev/null && ok "ultralytics (YOLO) installed" || warn "ultralytics missing — flight works, no box detection"

STARTED=""
if ! pgrep -f "MicroXRCEAgent udp4 -p $PORT" >/dev/null; then
    MicroXRCEAgent udp4 -p "$PORT" > "/tmp/xrce_agent_$PORT.log" 2>&1 &
    STARTED=$!
    echo "  (started MicroXRCEAgent on UDP $PORT for this check)"
    sleep 5
fi

echo "== PX4 link (/px4_$I/fmu) — needs the PC sim running with --pi-ip <this Pi>"
if grep -q "session established" "/tmp/xrce_agent_$PORT.log" 2>/dev/null; then
    ok "XRCE session established with PX4"
fi
TOPICS="$(timeout 15 ros2 topic list 2>/dev/null)"
if echo "$TOPICS" | grep -q "^/px4_$I/fmu/out/vehicle_status"; then
    ok "/px4_$I/fmu topics visible: $(echo "$TOPICS" | grep -c "^/px4_$I/fmu/")"
    if timeout 10 ros2 topic echo --once "/px4_$I/fmu/out/vehicle_status_v4" px4_msgs/msg/VehicleStatus \
        --qos-reliability best_effort --qos-durability transient_local 2>/dev/null | grep -q "arming_state"; then
        ok "vehicle_status data received — Pi <-> PX4 SITL works"
    else
        bad "topic exists but no data (check ROS_DOMAIN_ID matches the PC, and px4_msgs version)"
    fi
else
    bad "no /px4_$I/fmu topics. On the PC: run_pc.sh --pi-ip <this Pi IP>. Agent log: /tmp/xrce_agent_$PORT.log"
fi

echo "== Swarm link (needs ROS 2 across PC<->Pi, i.e. WSL mirrored networking)"
N=$(echo "$TOPICS" | grep -c "/swarm_state$")
if [ "$N" -gt 0 ]; then
    ok "$N swarm_state topic(s) visible"
    timeout 6 ros2 topic echo --once "/px4_$(( (I + 1) % 6 ))/swarm_state" std_msgs/msg/String 2>/dev/null \
        | grep -q data && ok "PC drones' swarm_state received" \
        || warn "swarm topics listed but no data yet (mission not started?)"
else
    warn "no PC swarm topics — use --plan survey_launch.json on the Pi (see README)"
fi
if echo "$TOPICS" | grep -q "^/px4_$I/camera/image/compressed"; then
    ok "camera relay topic visible"
else
    warn "no camera topic — YOLO on the Pi will have no frames"
fi

[ -n "$STARTED" ] && kill "$STARTED" 2>/dev/null
exit 0
