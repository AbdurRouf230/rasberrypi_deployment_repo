#!/usr/bin/env bash
# STEP 7/9 - YOLO: CPU PyTorch + ultralytics (box detection on the Pi).  About 10-20 min.
#   bash 07_yolo.sh
# Optional: the drone also flies without it (run_pi.sh --no-detect).
STEP_NO=7; STEP_NAME="YOLO (PyTorch + ultralytics)"; NEXT="bash 08_bashrc.sh"
. "$(dirname "$0")/_common.sh"
YOLO_PKG="${YOLO_PKG:-ultralytics==8.4.216}"   # same version as the PC
find_code
WEIGHTS="$CODE_DIR/models/box_yolo/best.pt"
[ -f "$WEIGHTS" ] || die "YOLO weights missing: $WEIGHTS"
pass "weights: $WEIGHTS"
check "pip (step 4)" python3 -m pip --version

say "CPU PyTorch (no CUDA on the Pi)"
python3 -m pip install --user torch torchvision --index-url https://download.pytorch.org/whl/cpu

say "ultralytics ($YOLO_PKG) + numpy<2 (ROS 2 needs numpy 1.x)"
python3 -m pip install --user "$YOLO_PKG" "numpy<2"

say "Verifying"
check "torch, torchvision, cv2, ultralytics import" python3 -c "import torch, torchvision, cv2, ultralytics"
check "numpy is 1.x" python3 -c "import numpy, sys; sys.exit(0 if numpy.__version__.startswith('1.') else 1)"
if [ -f /opt/ros/humble/setup.bash ]; then
    ros_env
    check "rclpy still imports with this numpy" python3 -c "import rclpy, numpy"
fi
say "Test detection on one image with the box weights"
if timeout 300 python3 - "$WEIGHTS" <<'PY'; then
import sys, time
import numpy as np
from ultralytics import YOLO
model = YOLO(sys.argv[1])
t = time.time()
model.predict(np.zeros((480, 640, 3), dtype=np.uint8), imgsz=640, verbose=False)
print(f"  one image took {time.time() - t:.1f} s")
PY
    pass "YOLO runs on the Pi"
else
    die "YOLO test detection failed or crashed (see the log above)"
fi
python3 -c "import ultralytics, torch; print('  ultralytics', ultralytics.__version__, '| torch', torch.__version__)"
sd_card_ok
