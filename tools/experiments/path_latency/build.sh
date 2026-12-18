#!/usr/bin/env bash
# Run inside the ROS Humble dev image. Keep the shim outside ROS install/.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
includes=()
for path in /opt/ros/humble/include/*; do
  [[ -d $path ]] && includes+=("-I$path")
done
gcc -std=gnu11 -Wall -Werror -O2 -shared -fPIC "${includes[@]}" \
  "$here/trace.c" -o "${1:?output shared library}" -ldl
