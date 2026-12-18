#!/usr/bin/env bash
# Build a disposable Gazebo-only installation. Never patch a working tree.
set -euo pipefail
cd "$(dirname "$0")/../../.."
out=$(realpath -m "${1:?Directorio nuevo para la compilación de Polo}")
git diff --quiet HEAD -- src tools || { echo "Cambios locales en src o tools" >&2; exit 1; }
revision=$(git rev-parse HEAD)
case "${2:-}" in
    ""|--clearance-retry) ;;
    *) echo "Opción de ensayo desconocida" >&2; exit 2 ;;
esac
mkdir -m 700 "$out"
git archive "$revision" src | tar -x -C "$out"
patchfile=tools/experiments/curved_restart/gazebo-only.patch
(cd "$out" && GIT_CEILING_DIRECTORIES="$(dirname "$out")" git apply --no-index -) < "$patchfile"
grep -q _curved_restart "$out/src/salus_navigation/salus_navigation/nav_command_server.py"
if [[ ${2:-} == --clearance-retry ]]; then
    (cd "$out" && GIT_CEILING_DIRECTORIES="$(dirname "$out")" git apply --no-index -) \
        < tools/experiments/curved_restart/clearance-retry.patch
    touch "$out/clearance-retry.enabled"
fi
image=$(docker image inspect salus-robot:humble-dev --format '{{.Id}}')
docker run --rm --network none -v "$out:/trial" -v "$PWD:/ros2_ws:ro" \
  -e CYCLONEDDS_URI=file:///ros2_ws/tools/polo/cyclone_loopback.xml -w /ros2_ws -e CMAKE_BUILD_PARALLEL_LEVEL=2 -e MAKEFLAGS=-j2 "$image" bash -ec '
    source /opt/ros/humble/setup.bash
    colcon --log-base /trial/log build --base-paths /trial/src --build-base /trial/build \
      --install-base /trial/install --parallel-workers 3 --cmake-args -DCMAKE_BUILD_TYPE=Release
    source /trial/install/setup.bash
    c=tools/experiments/curved_restart
    export PYTHONPATH="/ros2_ws/$c:/trial/src/salus_navigation/test:$PYTHONPATH"
    if [[ -f /trial/clearance-retry.enabled ]]; then
      python3 -m pytest -q -p no:cacheprovider "$c/check_clearance_retry.py" \
        /trial/src/salus_navigation/test/test_route_recovery.py
    fi
    python3 -m pytest -q -p no:cacheprovider "$c"/test_*.py "$c/check_rearm.py" tools/polo \
      tools/experiments/path_latency tools/experiments/smac_hybrid_api_probe/test_transit_arrival.py \
      /trial/src/salus_navigation/test/test_{blocked_waypoint,waypoint_permit,restart_clearance,patrol_mission_coordinator,nav_goal_cancellation}.py
  '
test "$(git rev-parse HEAD)" = "$revision"
git diff --quiet HEAD -- src tools
echo "$image" > "$out/polo.image"
echo "$revision" > "$out/polo.commit"
