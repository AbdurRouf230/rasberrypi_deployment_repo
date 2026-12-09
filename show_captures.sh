#!/usr/bin/env bash
# Show what the Pi captured and what YOLO saw, and let you open the pictures from the PC browser.
#
#   bash show_captures.sh            # summary of the latest flight + picture web page on port 8000
#   bash show_captures.sh --list     # summary only
#   bash show_captures.sh --all      # summary of every flight
#
# Pictures:  captures/<run>/drone1/yolo_frames/frame_0001_nohit.jpg ... frame_0042_HIT.jpg
#            captures/<run>/drone1/yolo_hit_<time>_bbox.png   (the frame that found the box)
#            captures/<run>/drone1/yolo_log.csv               (one line per YOLO run)
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
CAP="$HERE/captures"
PORT="${PORT:-8000}"

[ -d "$CAP" ] && [ -n "$(ls -A "$CAP" 2>/dev/null)" ] || { echo "No captures yet ($CAP). Fly first: bash run_pi.sh --drone 0"; exit 1; }

summary() {
    local run="$1" d n hits csv
    echo "=== Flight $(basename "$run")"
    for d in "$run"/drone*; do
        [ -d "$d" ] || continue
        n="$(find "$d/yolo_frames" -name '*.jpg' 2>/dev/null | wc -l)"
        hits="$(find "$d/yolo_frames" -name '*_HIT.jpg' 2>/dev/null | wc -l)"
        csv="$d/yolo_log.csv"
        echo "  $(basename "$d"): $n YOLO frames saved, $hits with a box, $(find "$d" -maxdepth 1 -name 'wp*.jpg' | wc -l) waypoint photos"
        if [ -f "$csv" ]; then
            echo "    YOLO runs: $(($(wc -l < "$csv") - 1)), average time $(awk -F, 'NR>1 {s+=$5; n++} END {if (n) printf "%.0f ms", s/n; else print "-"}' "$csv")"
        fi
        for f in "$d"/yolo_hit_*_bbox.png; do
            [ -f "$f" ] && echo "    📦 BOX FOUND: ${f#"$HERE"/}"
        done
    done
}

case "${1:-}" in
    --all)  for r in "$CAP"/*/; do summary "${r%/}"; done; exit 0 ;;
    --list) summary "$(ls -d "$CAP"/*/ | sort | tail -1 | sed 's#/$##')"; exit 0 ;;
    "")     ;;
    *)      echo "Usage: bash show_captures.sh [--list|--all]"; exit 2 ;;
esac

LATEST="$(ls -d "$CAP"/*/ | sort | tail -1 | sed 's#/$##')"
summary "$LATEST"
echo
IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo "Open in the PC browser:  http://${IP:-<PI_IP>}:$PORT/$(basename "$LATEST")/"
echo "(Ctrl+C to stop the picture server)"
cd "$CAP"
exec python3 -m http.server "$PORT" --bind 0.0.0.0
