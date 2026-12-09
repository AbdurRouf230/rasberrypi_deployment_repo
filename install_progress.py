#!/usr/bin/env python3
"""Live progress bar for install_pi.sh (run it in a second terminal).

    python3 install_progress.py          # refresh every 2 s until the install ends
    python3 install_progress.py --once   # print once

From the PC:
    ssh -t pi@<PI_IP> python3 ~/Multidrone_POC_repo/Rasberry_pi_code/install_progress.py

Reads the log install_pi.sh writes (~/install_pi.log). The two long builds show
real progress (compiled files on disk); apt shows packages set up; pip shows
its current package.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

HOME = Path.home()
LOG = Path(os.environ.get("LOG", HOME / "install_pi.log"))
PI_WS = Path(os.environ.get("PI_WS", HOME / "pi_ws"))
AGENT_BUILD = HOME / "Micro-XRCE-DDS-Agent" / "build"

# Compiled object files in a full build, measured on a Pi 4 (Ubuntu 22.04, Humble).
AGENT_OBJECTS = 340
PX4_MSGS_OBJECTS = 2147

# (log marker, label, share of the total time in %, how to measure progress)
STEPS = [
    ("== 1/6 ", "System update", 6, "apt"),
    ("== 2/6 ", "Swap file", 1, "quick"),
    ("== 3/6 ", "ROS 2 (ros-base)", 14, "apt"),
    ("== 1/4 ", "Build tools (apt)", 2, "apt"),
    ("== 2/4 ", "Micro XRCE-DDS Agent build", 22, "agent"),
    ("== 3/4 ", "px4_msgs build", 40, "px4_msgs"),
    ("== 4/4 ", "YOLO: PyTorch + ultralytics", 12, "pip"),
    ("== 5/6 ", "~/.bashrc", 1, "quick"),
    ("== 6/6 ", "Check", 2, "quick"),
]
DONE_MARK = "Done. Next:"
TIME_RE = re.compile(r"\[(\d\d):(\d\d):(\d\d)\]\s*$")


def count_objects(root: Path) -> int:
    if not root.is_dir():
        return 0
    try:
        out = subprocess.run(["find", str(root), "-name", "*.o"], capture_output=True, text=True, timeout=20)
        return len(out.stdout.split())
    except (OSError, subprocess.TimeoutExpired):
        return 0


def apt_fraction(segment: str) -> tuple[float, str]:
    totals = re.findall(r"(\d+) upgraded, (\d+) newly installed", segment)
    if not totals:
        return 0.02, "reading package lists"
    last = segment.rfind(totals[-1][0] + " upgraded")
    total = int(totals[-1][0]) + int(totals[-1][1])
    done = segment[last:].count("\nSetting up ")
    if total == 0:
        return 1.0, "nothing to do"
    return min(1.0, done / total), f"{done}/{total} packages set up"


def pip_fraction(segment: str) -> tuple[float, str]:
    finished = segment.count("Successfully installed")
    lines = [ln.strip() for ln in segment.splitlines() if ln.strip()]
    last = next((ln for ln in reversed(lines) if ln.startswith(("Collecting", "Downloading", "Installing", "Building"))), "")
    return min(1.0, 0.1 + 0.45 * finished), last[:60]


def install_running() -> int | None:
    """Seconds since install_pi.sh started, or None if it is not running."""
    try:
        pids = subprocess.run(["pgrep", "-f", "install_pi.sh"], capture_output=True, text=True).stdout.split()
        pids = [p for p in pids if p != str(os.getpid())]
        if not pids:
            return None
        et = subprocess.run(["ps", "-o", "etimes=", "-p", pids[0]], capture_output=True, text=True).stdout.strip()
        return int(et) if et else 0
    except (OSError, ValueError):
        return None


def fmt(seconds: float | None) -> str:
    if seconds is None:
        return "--:--"
    seconds = int(seconds)
    h, rest = divmod(seconds, 3600)
    m, s = divmod(rest, 60)
    return f"{h}:{m:02d}:{s:02d}" if h else f"{m:02d}:{s:02d}"


def bar(pct: float, width: int) -> str:
    filled = int(round(width * pct / 100))
    return "█" * filled + "░" * (width - filled)


def render() -> tuple[str, bool]:
    if not LOG.exists():
        return f"No log yet: {LOG}\nStart the install with: bash install_pi.sh", False
    text = LOG.read_text(errors="replace")
    elapsed = install_running()
    finished = DONE_MARK in text

    # Where each step starts in the log (the last run only).
    starts = []
    for marker, *_ in STEPS:
        pos = text.rfind("\n" + marker)
        if pos < 0 and text.startswith(marker):
            pos = 0
        starts.append(pos)
    current = max((i for i, p in enumerate(starts) if p >= 0), default=-1)

    rows, total = [], 0.0
    for i, (marker, label, weight, kind) in enumerate(STEPS):
        if i < current or (finished and i == current):
            frac, detail, icon = 1.0, "", "✅"
        elif i == current:
            segment = text[starts[i]:]
            if kind == "apt":
                frac, detail = apt_fraction(segment)
            elif kind == "agent":
                n = count_objects(AGENT_BUILD)
                frac, detail = min(0.99, n / AGENT_OBJECTS), f"{n} files compiled"
            elif kind == "px4_msgs":
                n = count_objects(PI_WS / "build" / "px4_msgs")
                frac, detail = min(0.99, n / PX4_MSGS_OBJECTS), f"{n} files compiled"
            elif kind == "pip":
                frac, detail = pip_fraction(segment)
            else:
                frac, detail = 0.5, ""
            icon = "⏳" if elapsed is not None else "❌"
        else:
            frac, detail, icon = 0.0, "", "· "
        total += weight * frac
        line = f"  {icon} {label:<30}"
        if icon in ("⏳", "❌"):
            line += f" {bar(frac * 100, 12)} {frac * 100:3.0f}%  {detail}"
        rows.append(line)

    pct = 100.0 if finished else min(99.0, total)
    eta = None
    if elapsed and 3 < pct < 100:
        eta = elapsed * (100 - pct) / pct
    width = max(20, min(40, shutil.get_terminal_size((80, 24)).columns - 45))
    head = f"Raspberry Pi install |{bar(pct, width)}| {pct:3.0f}%  [{fmt(elapsed)} elapsed, ~{fmt(eta)} left]"

    if finished:
        status = "✅ Install finished. Check: bash install_pi.sh --check"
        if "[missing]" in text[text.rfind("Checking the installation"):]:
            status = "⚠️  Install finished, but some parts are missing: bash install_pi.sh --check"
    elif elapsed is None:
        status = "❌ install_pi.sh is not running and did not finish. Last log lines:"
    else:
        status = "Running… (Ctrl+C closes this view, the install keeps going)"

    out = [head, "", *rows, "", status]
    if not finished:
        tail = [ln for ln in text.splitlines() if ln.strip()][-3 if elapsed is None else -1:]
        out += ["  │ " + ln[:100] for ln in tail]
    done = finished or elapsed is None
    return "\n".join(out), done


def main() -> int:
    parser = argparse.ArgumentParser(description="Progress of install_pi.sh")
    parser.add_argument("--once", action="store_true", help="print once and exit")
    parser.add_argument("--every", type=float, default=2.0, help="refresh period (s)")
    args = parser.parse_args()
    if args.once or not sys.stdout.isatty():
        print(render()[0])
        return 0
    try:
        while True:
            screen, done = render()
            sys.stdout.write("\033[H\033[J" + screen + "\n")
            sys.stdout.flush()
            if done:
                return 0
            time.sleep(args.every)
    except KeyboardInterrupt:
        print()
        return 0


if __name__ == "__main__":
    sys.exit(main())
