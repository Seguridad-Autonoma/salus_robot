#!/usr/bin/env bash
# Run inside a Humble container with the workspace sourced and networking disabled.
set -euo pipefail
cd "$(dirname "$0")/../.."
export PYTHONPATH="$PWD/src/salus_navigation:$PWD/src/salus_perception:${PYTHONPATH:-}"
tmp=$(mktemp -d)
trap 'rm -f "$tmp/footprint.so"; rmdir "$tmp"' EXIT
headers=()
for dir in /opt/ros/humble/include/*/; do headers+=(-idirafter "$dir"); done
g++ -std=c++17 -O2 -shared -fPIC -I/opt/ros/humble/include "${headers[@]}" \
  -I/usr/include/eigen3 tools/rs16_validation/footprint.cpp \
  -L/opt/ros/humble/lib -lnav2_costmap_2d_core -o "$tmp/footprint.so"
python3 -B tools/rs16_validation/replay.py "$tmp/footprint.so" "$@"
