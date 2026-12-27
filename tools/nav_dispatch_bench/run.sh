#!/usr/bin/env bash
# Run from a disposable copy inside an isolated Humble container.
set -euo pipefail
cd "$(dirname "$0")"
[[ "${ROS_LOCALHOST_ONLY:-}" == 1 && "$(ls /sys/class/net)" == lo ]] || exit 2
[[ -z "${PYTHONOPTIMIZE:-}" ]] || exit 2
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
python3 check_limits.py
tags=(A1 B1 B2 A2 B3 A3 A4 B4)
for tag in "${tags[@]}"; do
    mode=full
    if [[ "$tag" == B* ]]; then mode=native; fi
    python3 measure.py "$tag" "$mode"
done
python3 report.py "${tags[@]}"
