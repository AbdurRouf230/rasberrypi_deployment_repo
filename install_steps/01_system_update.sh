#!/usr/bin/env bash
# STEP 1/9 - System update (apt update + upgrade).  About 5-15 min.
#   bash 01_system_update.sh
STEP_NO=1; STEP_NAME="System update"; NEXT="bash 02_swap.sh"
. "$(dirname "$0")/_common.sh"

say "Checking the Pi"
# shellcheck disable=SC1091
. /etc/os-release
[ "$(uname -m)" = aarch64 ] || die "needs the 64-bit OS (found $(uname -m))"
[ "${VERSION_ID:-}" = 22.04 ] || die "needs Ubuntu Server 22.04 (found ${PRETTY_NAME:-unknown})"
pass "Ubuntu 22.04 64-bit"
check "internet (ports.ubuntu.com)" curl -fsI --max-time 15 http://ports.ubuntu.com/ubuntu-ports/
need_sudo

say "Finishing any interrupted install"
sudo dpkg --configure -a

say "apt update"
apt_get update

say "apt upgrade"
apt_get upgrade

say "Verifying"
left="$(apt-get -s upgrade 2>/dev/null | grep -c '^Inst ' || true)"
[ "${left:-0}" = 0 ] || die "$left packages still need upgrading"
pass "all packages are up to date"
sd_card_ok
if [ -f /var/run/reboot-required ]; then
    warn "a reboot is recommended now: sudo reboot   (then continue with step 2)"
fi
