#!/usr/bin/env bash
# Run in the matching isolated Humble image with SALUS interfaces sourced.
set -eo pipefail
here=$(dirname "$(realpath "$0")")
archive=$(realpath "${1:?Nav2 archive}")
out=$(realpath "${2:?new output directory}")
echo "292efd83524612e94bc938b3fe6cb11288508c99076cbe48ccd7c1fc6ae36988  $archive" | sha256sum -c -
grep -Fq '<version>1.1.20</version>' /opt/ros/humble/share/nav2_collision_monitor/package.xml
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cd "$work"
tar xzf "$archive"
git apply "$here/monitor.patch"
git apply "$here/field.patch"
cp "$here"/{outer,field}.hpp nav2_collision_monitor/include/nav2_collision_monitor/
cmake -S nav2_collision_monitor -B build -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build --target collision_monitor --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
cp LICENSE build/collision_monitor build/libcollision_monitor_core.so "$out/"
cp -r nav2_collision_monitor/include "$out/"
sed '/^#include/,$d' nav2_collision_monitor/src/collision_monitor_node.cpp > "$out/NOTICE"
(cd "$here" && sha256sum monitor.patch outer.hpp field.patch field.hpp build_field.sh) > "$out/inputs"
(cd "$out" && sha256sum collision_monitor libcollision_monitor_core.so) > "$out/binaries"
