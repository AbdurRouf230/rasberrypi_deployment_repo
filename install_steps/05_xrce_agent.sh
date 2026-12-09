#!/usr/bin/env bash
# STEP 5/9 - Micro XRCE-DDS Agent v2.4.3 (the link between ROS 2 and PX4).  About 20-35 min.
#   bash 05_xrce_agent.sh        (JOBS=1 bash 05_xrce_agent.sh if the build says "Killed")
STEP_NO=5; STEP_NAME="Micro XRCE-DDS Agent"; NEXT="bash 06_px4_msgs.sh"
. "$(dirname "$0")/_common.sh"
AGENT_TAG="${AGENT_TAG:-v2.4.3}"
SRC="$HOME/Micro-XRCE-DDS-Agent"
check "cmake + g++ (step 4)" command -v cmake g++
need_sudo

if command -v MicroXRCEAgent >/dev/null 2>&1 && [ "${REBUILD:-0}" != 1 ]; then
    pass "already installed: $(command -v MicroXRCEAgent)   (REBUILD=1 to build again)"
else
    say "Downloading $AGENT_TAG"
    if [ -d "$SRC" ] && ! git -C "$SRC" rev-parse >/dev/null 2>&1; then rm -rf "$SRC"; fi
    [ -d "$SRC" ] || git clone -b "$AGENT_TAG" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$SRC"
    # Build WITHOUT ROS 2 in the environment: otherwise cmake mixes ROS 2's fastcdr with the
    # Agent's own Fast DDS and the build fails with "fastcdr/Cdr.h: No such file or directory".
    unset CMAKE_PREFIX_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_VERSION PYTHONPATH LD_LIBRARY_PATH
    build_agent() {   # $1 = jobs; always from an empty build folder
        rm -rf "$SRC/build"
        mkdir -p "$SRC/build"
        cd "$SRC/build"
        cmake .. -DUAGENT_USE_SYSTEM_FASTCDR=OFF -DUAGENT_USE_SYSTEM_FASTDDS=OFF && make -j"$1"
    }
    say "Building with $JOBS jobs (this is the long part)"
    if ! build_agent "$JOBS"; then
        warn "build failed with $JOBS jobs: trying once more from scratch with 1 job (slower)"
        build_agent 1 || die "Agent build failed twice. Send ~/install_logs/step05.log to Claude"
    fi
    sudo make install
    sudo ldconfig /usr/local/lib/
fi

say "Verifying"
check "MicroXRCEAgent command" command -v MicroXRCEAgent
if ldd "$(command -v MicroXRCEAgent)" | grep -q "not found"; then
    die "missing libraries: $(ldd "$(command -v MicroXRCEAgent)" | grep 'not found' | xargs)"
fi
pass "all libraries found"
out="$(timeout 4 MicroXRCEAgent udp4 -p 8899 2>&1)" && rc=0 || rc=$?
if [ "$rc" = 124 ]; then   # still running after 4 s = started fine (timeout stopped it)
    pass "agent starts and listens on UDP (test port 8899)"
else
    die "agent did not start (exit $rc): $(echo "$out" | tail -2)"
fi
sd_card_ok
