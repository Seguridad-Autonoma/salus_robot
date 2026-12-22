#!/usr/bin/env bash
# Build private copies of only the two Humble cores. Never source an overlay.
set -eo pipefail
source /opt/ros/humble/setup.bash
set -u
here=$(dirname "$(realpath "$0")")
dest=${1:?Expected private output directory}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cd "$work"
g++ -std=c++17 -Wall -Wextra -Werror "$here/test_timing.cpp" -o test_timing
./test_timing
for pkg in nav2_costmap_2d nav2_controller; do
    grep -Fq '<version>1.1.20</version>' "/opt/ros/humble/share/$pkg/package.xml" || {
        echo "Review the simulation patch for the installed $pkg version" >&2
        exit 1
    }
done
git init -q
git fetch --depth 1 "${2:-https://github.com/ros-navigation/navigation2.git}" \
    a097086719c88f781aa59788eca29ac6ca5e56db
git checkout -q FETCH_HEAD -- nav2_controller nav2_costmap_2d LICENSE
git apply "$here/nav2.patch"
mkdir -p "$dest"
cp LICENSE "$dest/"
for file in nav2_costmap_2d/src/costmap_2d_ros.cpp nav2_controller/src/controller_server.cpp; do
    sed '/^#include/,$d' "$file"
done > "$dest/NOTICE"
for pkg in nav2_costmap_2d nav2_controller; do
    target=nav2_costmap_2d_core
    if [[ $pkg == nav2_controller ]]; then target=controller_server_core; fi
    cp "$here/timing.hpp" "$pkg/src/"
    cmake -S "$pkg" -B "build/$pkg" -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
    cmake --build "build/$pkg" --target "$target" --parallel 2
    cp "build/$pkg/lib$target.so" "$dest/"
    cp "$pkg/package.xml" "$dest/$pkg.xml"
done
