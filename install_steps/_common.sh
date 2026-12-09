# Shared by the step scripts (do not run this file).
# Gives every step: a log, sudo, checks, and the final flag
#   STEP n - name:  ✅ SUCCESSFUL      or      ❌ NOT SUCCESSFUL + reason
# Flags are also saved as files: ~/install_logs/stepNN.SUCCESSFUL / .NOT_SUCCESSFUL
set -Eeo pipefail

STEPS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOGDIR="$HOME/install_logs"
mkdir -p "$LOGDIR"
TAG="$(printf 'step%02d' "$STEP_NO")"
LOG="$LOGDIR/$TAG.log"
rm -f "$LOGDIR/$TAG.SUCCESSFUL" "$LOGDIR/$TAG.NOT_SUCCESSFUL"
exec > >(tee "$LOG") 2>&1
REASON=""
START=$SECONDS
JOBS="${JOBS:-2}"

echo "=================================================================="
echo "  STEP $STEP_NO - $STEP_NAME      (log: $LOG)"
echo "=================================================================="

say()  { echo; echo ">>> $*"; }
pass() { echo "  [PASS] $*"; }
warn() { echo "  [WARN] $*"; }
die()  { REASON="$*"; exit 1; }
# check "description" command...   -> PASS, or stop the step with NOT SUCCESSFUL
check() { local what="$1"; shift; if "$@" >/dev/null 2>&1; then pass "$what"; else die "check failed: $what"; fi; }

trap 'REASON="${REASON:-command failed: $BASH_COMMAND}"' ERR
trap 'REASON="stopped with Ctrl+C"; exit 130' INT
finish() {
    local rc=$? t=$((SECONDS - START))
    [ -n "${KEEPALIVE:-}" ] && kill "$KEEPALIVE" 2>/dev/null
    echo
    echo "=================================================================="
    if [ "$rc" = 0 ]; then
        echo "  STEP $STEP_NO - $STEP_NAME:  ✅ SUCCESSFUL   ($((t / 60)) min $((t % 60)) s)"
        touch "$LOGDIR/$TAG.SUCCESSFUL"
        [ -n "${NEXT:-}" ] && echo "  Next: $NEXT"
    else
        echo "  STEP $STEP_NO - $STEP_NAME:  ❌ NOT SUCCESSFUL"
        echo "  Reason: ${REASON:-stopped (exit code $rc)}"
        echo "  Log   : $LOG"
        echo "  Fix the problem, then run this step again (safe to repeat)."
        touch "$LOGDIR/$TAG.NOT_SUCCESSFUL"
    fi
    echo "=================================================================="
    sleep 0.3
}
trap finish EXIT

# Ask the sudo password once and keep it valid while the step runs.
need_sudo() {
    [ "$(id -u)" != 0 ] || die "run as your normal user (pi), not with sudo"
    echo "Your password may be asked once (sudo)."
    sudo -v || die "sudo password not accepted"
    ( while kill -0 $$ 2>/dev/null; do sudo -n true 2>/dev/null; sleep 50; done ) &
    KEEPALIVE=$!
}

apt_get() {
    sudo DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get -y \
        -o DPkg::Lock::Timeout=900 \
        -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold "$@"
}

# Installed system files must still match their packages, and / must be writable.
sd_card_ok() {
    say "SD card health"
    if grep -q ' / ext4 ro[ ,]' /proc/mounts; then
        die "the root filesystem became read-only (SD card error). See: sudo dmesg | grep -i ext4"
    fi
    local n thr
    n="$(sudo dpkg -V 2>/dev/null | grep -vc ' c /' || true)"
    [ "${n:-0}" = 0 ] || die "$n installed system files are damaged (the SD card is corrupting data). See: sudo dpkg -V | grep -v ' c /'"
    pass "0 damaged system files, / is writable"
    thr="$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2 || true)"
    case "$thr" in
        0x0 | "") pass "power and temperature OK (throttled=0x0, $(vcgencmd measure_temp 2>/dev/null | cut -d= -f2))" ;;
        *) warn "throttled=$thr: under-voltage or overheating happened (use the official 5V 3A supply)" ;;
    esac
}

ros_env() {
    [ -f /opt/ros/humble/setup.bash ] || die "ROS 2 Humble is not installed: run 03_ros2_humble.sh first"
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
}

# The Rasberry_pi_code folder (px4_msgs source, YOLO weights).
find_code() {
    local d
    for d in "${CODE_DIR:-}" "$STEPS_DIR/.." "$HOME/Multidrone_POC_repo/Rasberry_pi_code" "$HOME/Rasberry_pi_code"; do
        if [ -n "$d" ] && [ -f "$d/ros2_ws_src/px4_msgs/package.xml" ]; then
            CODE_DIR="$(cd "$d" && pwd)"
            pass "code folder: $CODE_DIR"
            return 0
        fi
    done
    die "Rasberry_pi_code folder not found. Get it first (see INSTALL-STEPS.txt, step 0) or run: CODE_DIR=/path/to/Rasberry_pi_code bash $0"
}
