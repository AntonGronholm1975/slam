#!/usr/bin/env bash
# Maps a TUM RGB-D sequence, downloading it if needed, and shows it in the viewer.
# Usage: scripts/replay.sh [sequence] [more `slam map` options]
#   scripts/replay.sh freiburg2_pioneer_slam
#   scripts/replay.sh freiburg1_room --mode rgbd
set -euo pipefail
cd "$(dirname "$0")/.."

sequence="${1:-freiburg1_xyz}"
shift || true
camera="${sequence%%_*}"
dataset="$(scripts/download_dataset.sh "$sequence" data)"
map="maps/replay-$sequence-$(date +%Y%m%d-%H%M%S)-$$"

view=(--view)
for option in "$@"; do
  [[ "$option" == --view* ]] && view=()
done

build/bin/slam map --calib "examples/calibration/tum_$camera.json" --dataset "$dataset" \
  --depth-factor 5000 --out "$map" --no-preview "${view[@]}" "$@"
echo "map saved in $map"
