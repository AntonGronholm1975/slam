#!/usr/bin/env bash
# Installs the Rerun viewer that the slam tool shows its data in.
# Usage: scripts/install_viewer.sh [directory for the program, default ~/.local/bin]
set -euo pipefail

version=0.47.0  # must match SLAM_RERUN_VERSION in tools/CMakeLists.txt
destination="${1:-$HOME/.local/bin}"

case "$(uname -m)" in
  x86_64) arch=x86_64 sha=cbdfdab4ddb85840f9108577dfbf2cea86429667f6237fa8c45ff9b9b1b3098d ;;
  aarch64) arch=aarch64 sha=b97b7e51e5882135d7f92058f809d0854ddf149a3cdc9dfee234158761342ce0 ;;
  *) echo "no viewer is published for $(uname -m)" >&2; exit 1 ;;
esac

mkdir -p "$destination"
download="$(mktemp "$destination/.rerun-XXXXXX")"
trap 'rm -f -- "$download"' EXIT
curl -fL --progress-bar -o "$download" \
  "https://github.com/rerun-io/rerun/releases/download/$version/rerun-cli-$version-$arch-unknown-linux-gnu"
echo "$sha  $download" | sha256sum --check --quiet
chmod 755 "$download"
mv -- "$download" "$destination/rerun"

echo "installed $destination/rerun"
echo "The viewer collects anonymous usage data. To turn that off:  $destination/rerun analytics disable"
