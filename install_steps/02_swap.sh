#!/usr/bin/env bash
# STEP 2/9 - Swap file (default 4 GB), needed by the builds in steps 5 and 6.  About 1 min.
#   bash 02_swap.sh            (SWAP_GB=6 bash 02_swap.sh for another size)
STEP_NO=2; STEP_NAME="Swap file"; NEXT="bash 03_ros2_humble.sh"
. "$(dirname "$0")/_common.sh"
SWAP_GB="${SWAP_GB:-4}"
need_sudo

swap_mb() { free -m | awk '/^Swap:/ {print $2}'; }

if [ "$(swap_mb)" -ge 1000 ]; then
    pass "swap already on: $(swap_mb) MB"
else
    say "Creating /swapfile (${SWAP_GB} GB)"
    if [ ! -f /swapfile ]; then
        sudo fallocate -l "${SWAP_GB}G" /swapfile
        sudo chmod 600 /swapfile
        sudo mkswap /swapfile
    fi
    sudo swapon /swapfile
fi
grep -q '^/swapfile ' /etc/fstab || echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab >/dev/null

say "Verifying"
[ "$(swap_mb)" -ge 1000 ] || die "swap is only $(swap_mb) MB"
pass "swap on: $(swap_mb) MB"
if grep -q '^/swapfile ' /etc/fstab || [ "$(swapon --show=NAME --noheadings | grep -vc /swapfile)" -gt 0 ]; then
    pass "swap stays on after a reboot"
else
    die "/swapfile is not in /etc/fstab"
fi
free -h
