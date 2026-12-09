#!/usr/bin/env bash
# One-time setup on the Raspberry Pi (install_pi.sh runs this for you).
#
# Needs: Ubuntu 22.04 + ROS 2 Humble (Pi 4)  or  Ubuntu 24.04 + ROS 2 Jazzy (Pi 5),
#        already installed under /opt/ros/<distro>.
#
# Installs / builds:
#   1. build tools + numpy + Pillow + OpenCV system libraries
#   2. Micro XRCE-DDS Agent v2.4.3   (talks to the PX4 uXRCE-DDS client)
#   3. px4_msgs from ./ros2_ws_src   (exact copy of the PC's, so message versions match)
#   4. CPU PyTorch + ultralytics for onboard YOLO  (skip with INSTALL_YOLO=0)
#
# Usage:  bash setup_pi.sh       (on a fresh Pi use: bash install_pi.sh)
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PI_WS="${PI_WS:-$HOME/pi_ws}"
AGENT_TAG="${AGENT_TAG:-v2.4.3}"
JOBS="${JOBS:-2}"   # keep low on a 4 GB Pi
YOLO_PKG="${YOLO_PKG:-ultralytics==8.4.216}"   # same version as the PC

DISTRO=""
for d in humble jazzy iron rolling; do
    if [ -f "/opt/ros/$d/setup.bash" ]; then DISTRO="$d"; break; fi
done
if [ -z "$DISTRO" ]; then
    echo "❌ ROS 2 not found in /opt/ros. Install ROS 2 Humble (Ubuntu 22.04) or Jazzy (Ubuntu 24.04) first:"
    echo "   https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html"
    exit 1
fi
echo "✅ ROS 2 $DISTRO"
# shellcheck disable=SC1090
source "/opt/ros/$DISTRO/setup.bash"

echo "== 1/4 apt packages"
APT=(sudo DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get -y -o DPkg::Lock::Timeout=900)
"${APT[@]}" update
# libgl1 + libglib2.0-0: needed by OpenCV (used by YOLO) on Ubuntu Server
"${APT[@]}" install git cmake build-essential python3-pip python3-colcon-common-extensions \
    python3-numpy python3-pil python3-yaml libgl1 libglib2.0-0

echo "== 2/4 Micro XRCE-DDS Agent ($AGENT_TAG)"
if command -v MicroXRCEAgent >/dev/null 2>&1; then
    echo "✅ MicroXRCEAgent already installed: $(command -v MicroXRCEAgent)"
else
    SRC="$HOME/Micro-XRCE-DDS-Agent"
    [ -d "$SRC" ] || git clone -b "$AGENT_TAG" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$SRC"
    # Build WITHOUT ROS 2 in the environment (in a subshell): otherwise cmake mixes ROS 2's
    # fastcdr with the Agent's own Fast DDS -> "fastcdr/Cdr.h: No such file or directory".
    build_agent() (
        unset CMAKE_PREFIX_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_VERSION PYTHONPATH LD_LIBRARY_PATH
        rm -rf "$SRC/build" && mkdir -p "$SRC/build" && cd "$SRC/build" \
            && cmake .. -DUAGENT_USE_SYSTEM_FASTCDR=OFF -DUAGENT_USE_SYSTEM_FASTDDS=OFF && make -j"$1"
    )
    if ! build_agent "$JOBS"; then
        echo "⚠️  Agent build failed with $JOBS jobs: trying once more from scratch with 1 job"
        build_agent 1
    fi
    cd "$SRC/build"
    sudo make install
    sudo ldconfig /usr/local/lib/
    cd "$HERE"
fi

echo "== 3/4 px4_msgs (copied from the PC) -> $PI_WS"
mkdir -p "$PI_WS/src"
rm -rf "$PI_WS/src/px4_msgs"
cp -r "$HERE/ros2_ws_src/px4_msgs" "$PI_WS/src/px4_msgs"
cd "$PI_WS"
MAKEFLAGS="-j$JOBS" colcon build --packages-select px4_msgs --executor sequential
cd "$HERE"

echo "== 4/4 YOLO (ultralytics)"
if [ "${INSTALL_YOLO:-1}" = "1" ]; then
    # CPU PyTorch (the Pi has no CUDA), then the same ultralytics as the PC.
    # numpy<2: ROS 2 Python packages are built against numpy 1.x.
    PIP=(python3 -m pip install --user)
    if python3 -c "import sys; sys.exit(0 if sys.version_info >= (3, 12) else 1)"; then
        PIP+=(--break-system-packages)   # Ubuntu 24.04 (PEP 668)
    fi
    if "${PIP[@]}" torch torchvision --index-url https://download.pytorch.org/whl/cpu \
        && "${PIP[@]}" "$YOLO_PKG" "numpy<2"; then
        python3 -c "import ultralytics, cv2; print('✅ YOLO ready: ultralytics', ultralytics.__version__)" \
            || echo "⚠️  ultralytics installed but does not import — the Pi will fly without box detection"
    else
        echo "⚠️  ultralytics install failed — the Pi will fly without box detection"
    fi
else
    echo "skipped (INSTALL_YOLO=0)"
fi

chmod +x "$HERE"/*.sh || true
echo
echo "✅ Setup done."
echo "   Check the link:  ./check_link.sh 0"
echo "   Fly:             ./run_pi.sh --drone 0"
