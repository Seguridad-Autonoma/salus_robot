#!/usr/bin/env bash
# Build a disposable Gazebo-only installation. Compile the exact committed sources without overlays.
set -euo pipefail
cd "$(dirname "$0")/../../.."
out=$(realpath -m "${1:?Directorio nuevo para la compilación de Polo}")
git diff --quiet HEAD -- src tools || { echo "Cambios locales en src o tools" >&2; exit 1; }
revision=$(git rev-parse HEAD)
test "$#" = 1 || { echo "El perfil consolidado no admite parches" >&2; exit 2; }
mkdir -m 700 "$out"
git archive "$revision" src | tar -x -C "$out"
image=$(docker image inspect "${SALUS_POLO_BUILD_IMAGE:-salus-robot:humble-dev}" --format '{{.Id}}')
docker run --rm --network none -v "$out:/trial" -v "$PWD:/ros2_ws:ro" \
  -e CYCLONEDDS_URI=file:///ros2_ws/tools/polo/cyclone_loopback.xml -w /ros2_ws -e CMAKE_BUILD_PARALLEL_LEVEL=2 -e MAKEFLAGS=-j2 "$image" bash -ec '
    source /opt/ros/humble/setup.bash
    colcon --log-base /trial/log build --base-paths /trial/src --build-base /trial/build \
      --install-base /trial/install --parallel-workers 3 --cmake-args -DCMAKE_BUILD_TYPE=Release
    source /trial/install/setup.bash
    export PYTHONPATH="/trial/src/salus_navigation/test:$PYTHONPATH"
    python3 -m pytest -q -p no:cacheprovider tools/polo \
      /trial/src/salus_control/test/test_sim_gazebo_backend.py \
      /trial/src/salus_navigation/test/test_{sim_clock,route_recovery,polo_retry,polo_replan,successor_probe,polo_odometry}.py \
      tools/experiments/path_latency tools/experiments/smac_hybrid_api_probe/test_transit_arrival.py \
      /trial/src/salus_navigation/test/test_{blocked_waypoint,waypoint_permit,restart_clearance,patrol_mission_coordinator,nav_goal_cancellation}.py
  '
test "$(git rev-parse HEAD)" = "$revision"
git diff --quiet HEAD -- src tools
echo "$image" > "$out/polo.image"
echo "$revision" > "$out/polo.commit"
