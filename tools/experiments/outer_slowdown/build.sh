#!/usr/bin/env bash
# Build against the exact Humble revision used in tools/nav2_sim_clock.
set -eo pipefail
source /opt/ros/humble/setup.bash
set -u
here=$(dirname "$(realpath "$0")")
out=$(realpath "${1:?expected empty output directory}")
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cd "$work"
grep -Fq '<version>1.1.20</version>' /opt/ros/humble/share/nav2_collision_monitor/package.xml
git init -q
git fetch --depth 1 "${2:-https://github.com/ros-navigation/navigation2.git}" a097086719c88f781aa59788eca29ac6ca5e56db
git checkout -q FETCH_HEAD -- nav2_collision_monitor LICENSE
git apply "$here/monitor.patch"
cp "$here/outer.hpp" nav2_collision_monitor/include/nav2_collision_monitor/
cmake -S nav2_collision_monitor -B build -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build --target collision_monitor --parallel 3
cp LICENSE build/collision_monitor build/libcollision_monitor_core.so "$out/"
cp -r nav2_collision_monitor/include "$out/"
sed '/^#include/,$d' nav2_collision_monitor/src/collision_monitor_node.cpp > "$out/NOTICE"
sha256sum "$here"/{monitor.patch,outer.hpp,build.sh} | cut -d' ' -f1 > "$out/inputs"
