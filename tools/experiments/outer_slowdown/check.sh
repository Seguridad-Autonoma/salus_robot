#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
set -u
here=$(dirname "$(realpath "$0")")
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cp "$here/probe.cpp" "$work/"
cat > "$work/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.10)
project(polo_probe)
find_package(ament_cmake REQUIRED)
find_package(nav2_collision_monitor REQUIRED)
add_executable(probe probe.cpp)
target_include_directories(probe BEFORE PRIVATE /out/include)
ament_target_dependencies(probe nav2_collision_monitor)
CMAKE
cmake -S "$work" -B "$work/build"
cmake --build "$work/build"
export LD_LIBRARY_PATH="/out:$LD_LIBRARY_PATH"
ldd "$work/build/probe" | grep 'libcollision_monitor_core.so => /out/'
"$work/build/probe" --ros-args --params-file "$here/../../../src/salus_navigation/config/collision_monitor.yaml"
