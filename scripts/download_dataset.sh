#!/usr/bin/env bash
# Downloads a TUM RGB-D benchmark sequence (CC BY 4.0) for testing.
# Usage: scripts/download_dataset.sh [sequence] [destination]
set -euo pipefail

sequence="${1:-freiburg1_xyz}"
destination="${2:-data}"
camera="${sequence%%_*}"
target="$destination/rgbd_dataset_$sequence"

if [[ ! -d "$target" ]]; then
  mkdir -p "$destination"
  url="https://cvg.cit.tum.de/rgbd/dataset/$camera/rgbd_dataset_$sequence.tgz"
  curl -fL "$url" | tar -xz -C "$destination"
fi
echo "$target"
