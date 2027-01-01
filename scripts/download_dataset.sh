#!/usr/bin/env bash
# Downloads a TUM RGB-D benchmark sequence (CC BY 4.0) for testing.
# Usage: scripts/download_dataset.sh [sequence] [destination]
set -euo pipefail

sequence="${1:-freiburg1_xyz}"
destination="${2:-data}"
camera="${sequence%%_*}"
target="$destination/rgbd_dataset_$sequence"

if [[ ! "$sequence" =~ ^[a-zA-Z0-9_-]+$ ]]; then
  echo "invalid sequence: $sequence" >&2
  exit 1
fi

if [[ ! -d "$target" ]]; then
  mkdir -p "$destination"
  staging=""
  for ((attempt = 0; attempt < 100; attempt++)); do
    candidate="$destination/.download-$sequence-$RANDOM-$RANDOM"
    if mkdir -- "$candidate" 2>/dev/null; then
      staging="$candidate"
      break
    fi
  done
  if [[ -z "$staging" ]]; then
    echo "could not create staging directory in $destination" >&2
    exit 1
  fi
  trap 'rm -rf -- "$staging"' EXIT
  url="https://cvg.cit.tum.de/rgbd/dataset/$camera/rgbd_dataset_$sequence.tgz"
  curl -fL "$url" | tar -xz -C "$staging"
  if [[ ! -d "$staging/rgbd_dataset_$sequence" ]]; then
    echo "archive does not contain rgbd_dataset_$sequence" >&2
    exit 1
  fi
  mv -T -- "$staging/rgbd_dataset_$sequence" "$target"
fi
echo "$target"
