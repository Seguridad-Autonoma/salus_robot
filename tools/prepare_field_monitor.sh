#!/usr/bin/env bash
# Sourced by prepare_real_runtime after colcon. Never mount a live field cache
# for writing. Publish only a complete pair that has passed the isolated probe.
salus_prepare_field_monitor() (
  set -euo pipefail
  local image="$1" workspace="$2" key="$3"
  local root="$SALUS_REAL_CACHE_DIR/field-monitors"
  local pin=a097086719c88f781aa59788eca29ac6ca5e56db
  local archive="$root/$pin.tar" out="$root/$key" tmp
  mkdir -p "$root"
  exec 8>"$root/prepare.lock"
  flock 8
  if salus_field_valid "$out"; then
    echo FIELD_ACTION=reused
    exit 0
  fi
  tmp=$(mktemp -d "$root/.build.XXXXXXXX")
  trap 'rm -rf -- "$tmp"' EXIT
  if [[ ! -s "$archive" ]]; then
    git init -q "$tmp/nav2"
    git -C "$tmp/nav2" fetch --depth 1 https://github.com/ros-navigation/navigation2.git "$pin"
    # Pin the tar bytes independently of the host Git gzip implementation.
    git -C "$tmp/nav2" -c tar.umask=0002 archive --format=tar.gz -o "$tmp/nav2.tar" "$pin" nav2_collision_monitor LICENSE
    archive="$tmp/nav2.tar"
  fi
  mkdir "$tmp/out"
  docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v "$SALUS_REPO_DIR/tools:/ros2_ws/tools:ro" \
    -v "$SALUS_REPO_DIR/src:/ros2_ws/src:ro" \
    -v "$workspace/build:/ros2_ws/build:ro" \
    -v "$workspace/install:/ros2_ws/install:ro" \
    -v "$archive:/nav2.tar:ro" -v "$tmp/out:/out" \
    "$image" bash -ec '
      source /opt/ros/humble/setup.bash
      source /ros2_ws/install/salus_interfaces/share/salus_interfaces/local_setup.bash
      export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
      export CYCLONEDDS_URI=file:///ros2_ws/tools/polo/cyclone_loopback.xml
      cd /ros2_ws/tools/experiments/outer_slowdown
      bash build_field.sh /nav2.tar /out
      bash check_field.sh
    '
  salus_field_valid "$tmp/out" || { echo "incomplete field monitor" >&2; exit 1; }
  if [[ -e "$tmp/nav2.tar" ]]; then
    mv "$tmp/nav2.tar" "$root/$pin.tar"
  fi
  if [[ -e "$out" ]]; then mv -T "$out" "$tmp/invalid"; fi
  mv -T "$tmp/out" "$out"
  echo FIELD_ACTION=built
)
