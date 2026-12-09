#!/usr/bin/env bash
# Start the Micro XRCE-DDS Agent (if not running) and the Pi drone node.
#
#   ./run_pi.sh --drone 0                              # plan + START come from the PC (UDP link, port 8990)
#   ./run_pi.sh --drone 0 --plan survey_launch.json    # plan from a file, START from the PC
#
# Start this BEFORE or AFTER the PC — the node waits for PX4, the plan and START.
# Pictures: captures/<run>/drone1/yolo_frames/  (view: bash show_captures.sh)
# Env: AGENT_PORT (default 8888, must match run_pc.sh --pi-port), ROS_DOMAIN_ID (default 0).
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"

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
export PYTHONUNBUFFERED=1

# Wi-Fi power-save on the Pi pauses the uplink for seconds (even minutes): PX4 then gets no
# setpoints and the drone just hovers. Switch it off (needs sudo; lasts until reboot).
if command -v iw >/dev/null 2>&1; then
    for dev in $(iw dev 2>/dev/null | awk '$1=="Interface"{print $2}'); do
        if iw dev "$dev" get power_save 2>/dev/null | grep -q "on"; then
            if sudo -n iw dev "$dev" set power_save off 2>/dev/null; then
                echo "📶 Wi-Fi power-save turned OFF on $dev"
            else
                echo "⚠️  Wi-Fi power-save is ON on $dev — the drone can freeze in the air."
                echo "    Run once after each boot:  sudo iw dev $dev set power_save off"
            fi
        else
            echo "📶 Wi-Fi power-save is off on $dev"
        fi
    done
else
    echo "⚠️  'iw' is not installed, so Wi-Fi power-save can't be checked. Install it once:"
    echo "    sudo apt-get install -y iw && sudo iw dev wlan0 set power_save off"
fi

PORT="${AGENT_PORT:-8888}"
AGENT_PID=""
if pgrep -f "MicroXRCEAgent udp4 -p $PORT" >/dev/null 2>&1; then
    echo "✅ MicroXRCEAgent already running on UDP $PORT"
else
    MicroXRCEAgent udp4 -p "$PORT" > "/tmp/xrce_agent_$PORT.log" 2>&1 &
    AGENT_PID=$!
    echo "📡 MicroXRCEAgent started on UDP $PORT (PID $AGENT_PID, log /tmp/xrce_agent_$PORT.log)"
fi

cleanup() {
    if [ -n "$AGENT_PID" ]; then
        kill "$AGENT_PID" 2>/dev/null || true
    fi
}
trap cleanup EXIT

echo "🍓 Pi IP address(es): $(hostname -I 2>/dev/null || true)  — use one as --pi-ip on the PC"
python3 pi_drone_node.py "$@"
