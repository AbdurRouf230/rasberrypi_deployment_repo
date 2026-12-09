#!/usr/bin/env bash
# STEP 4/9 - Build tools + Python libraries (git, cmake, g++, pip, numpy, Pillow, yaml, OpenCV libs).  About 3-5 min.
#   bash 04_build_tools.sh
STEP_NO=4; STEP_NAME="Build tools + Python libraries"; NEXT="bash 05_xrce_agent.sh"
. "$(dirname "$0")/_common.sh"
need_sudo

say "apt packages"
apt_get update
# libgl1 + libglib2.0-0: needed by OpenCV (used by YOLO) on Ubuntu Server
apt_get install git cmake build-essential python3-pip python3-colcon-common-extensions \
    python3-numpy python3-pil python3-yaml libgl1 libglib2.0-0

say "Verifying"
for c in git cmake make gcc g++; do check "$c" command -v "$c"; done
check "pip" python3 -m pip --version
check "numpy, Pillow, yaml import" python3 -c "import numpy, PIL, yaml"
tmp="$(mktemp -d)"
printf '#include <iostream>\nint main(){std::cout<<"ok";return 0;}\n' > "$tmp/t.cpp"
if g++ "$tmp/t.cpp" -o "$tmp/t" && [ "$("$tmp/t")" = ok ]; then pass "C++ compiler builds and runs a test program"; else die "g++ test program failed"; fi
rm -rf "$tmp"
sd_card_ok
