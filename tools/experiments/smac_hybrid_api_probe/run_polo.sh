#!/usr/bin/env bash
# All simulation inputs stay in private temporary storage.
set -euo pipefail
source tools/polo/dds_profile.sh
profile=$(realpath "${1:?Polo profile}")
trial=$(realpath "${2:?Polo workspace with a completed Release build}")

d=$(mktemp -d /tmp/salus-full-XXXXXXXX)
probe=tools/experiments/smac_hybrid_api_probe
image=salus-robot:humble-dev
consolidated=false
if [[ ${3:-} == --obstacles ]]; then
    consolidated=true
    image=$(cat "$trial/polo.image")
    # Reuse the Release build only for an identical committed source tree.
    test "$(git rev-parse HEAD:src)" = "$(git rev-parse "$(cat "$trial/polo.commit"):src")"
    git diff --quiet HEAD -- src tools
    git rev-parse HEAD > "$profile/launch.sha"
    cp "$profile"/{launch.txt,waypoints_private.yaml,patrol_mission_private.json,replay.world,case.json} "$d/"
    printf '\nsim_wheel_hz:=20\n' >> "$d/launch.txt"
elif [[ ${3:-} == --consolidated ]]; then
    consolidated=true
    image=$(cat "$trial/polo.image")
    test "$(git rev-parse HEAD)" = "$(cat "$trial/polo.commit")" || {
        echo "La compilación no corresponde al commit actual" >&2
        exit 1
    }
    git diff --quiet HEAD -- src tools || { echo "Cambios locales en src o tools" >&2; exit 1; }
    cp "$profile"/{launch.txt,waypoints_private.yaml,patrol_mission_private.json,replay.world} "$d/"
    (cd "$d" && sha256sum --check -) < tools/experiments/curved_restart/polo.sha256
    printf '\nsim_wheel_hz:=20\n' >> "$d/launch.txt"
else
    test ! -e "$trial/polo.commit" || { echo "Usar --consolidated" >&2; exit 1; }
    replay=$(realpath "${3:?directory with val.json}")
    python "$probe/prepare_gazebo.py" "$replay" "$profile" "$d" approach
    cp "$profile/patrol_mission_private.json" "$d/"
    sed -E 's@^world:=.*@world:=/polo/replay.world@;s@^web_waypoints_file:=.*@web_waypoints_file:=/polo/waypoints_private.yaml@' "$profile/launch_args_private.txt" > "$d/launch.txt"
fi
polo_set_trial_speed "$d/replay.world" "${4:-}"
# Physical box centered at the transformed goal in the Polo world.
sed '/^polo_c /a polo_wp22 319.96 -180.87' tools/polo/obstacles.sh > "$d/obstacles.sh"
if [[ ${3:-} == --obstacles ]]; then
    # Fixtures are already in SDF. Wait for the same Gazebo readiness service.
    sed '/^geometry=/,$d' tools/polo/obstacles.sh > "$d/obstacles.sh"
fi
cat > "$d/full.sh" <<'EOF'
set -e
source /opt/ros/humble/setup.bash
source /trial/install/setup.bash
if [[ ${SALUS_POLO_OUTER_TRIAL:-false} == true ]]; then
    export LD_LIBRARY_PATH="/opt/salus/outer_trial:$LD_LIBRARY_PATH"
    ldd /opt/ros/humble/lib/nav2_collision_monitor/collision_monitor | grep -F 'libcollision_monitor_core.so => /opt/salus/outer_trial/'
fi
mission=()
if [[ "$SALUS_POLO_CONSOLIDATED" == true ]]; then
    export SALUS_SIM_ADOPT_SUCCESSOR=true SALUS_SIM_SUCCESSOR_PROBE=true SALUS_SIM_KEEP_SUCCESSOR=true
    mission=(--sim-patrol)
fi
cd /ros2_ws
probe=tools/experiments/smac_hybrid_api_probe
if [[ -f /trial/case.json ]]; then
    python3 tools/obstacles/observe.py --ros-args -p use_sim_time:=true >/trial/signals.jsonl 2>/trial/signals.err &
fi
python3 tools/polo/paths.py >/trial/paths.log 2>&1 &
python3 $probe/observe_sim.py >/trial/observer.log 2>&1 &
python3 $probe/record_paths.py >/trial/trace.jsonl 2>/trial/trace.err &
python3 $probe/observe_bypass.py >/trial/bypass.log 2>&1 &
if [[ ${SALUS_TRIAL_RVIZ:-true} == true ]]; then
rviz2 -d tools/polo/top.rviz --ros-args -r __node:=polo_viewer -p use_sim_time:=true >/trial/viewer.log 2>&1 &
fi
(bash /trial/obstacles.sh >/trial/spawn.log 2>&1 && sleep 6 && python3 tools/polo/patrol.py "${mission[@]}" >/trial/r3.log 2>&1) &
exec bash tools/polo_navigation_sim.sh /trial/launch.txt /trial/runtime > >(tee >(grep --line-buffered "SALUS_PLAN request=" > /trial/decisions.log)) 2>&1
EOF
echo "$d"
viewer=()
if [[ ${SALUS_TRIAL_RVIZ:-true} == true ]]; then
  viewer=(-e DISPLAY="${DISPLAY:?}" -e XAUTHORITY=/viewer.xauth
          -v "${XAUTHORITY:?}:/viewer.xauth:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
fi
source tools/polo/renderer.sh
polo_select_renderer "$image"
outer=()
if [[ -n ${SALUS_POLO_OUTER_DIR:-} ]]; then
    [[ ${3:-} == --obstacles ]] || exit 2
    library=$(realpath "$SALUS_POLO_OUTER_DIR")
    test -s "$library/libcollision_monitor_core.so"
    sha256sum tools/experiments/outer_slowdown/{monitor.patch,outer.hpp,build.sh} |
        cut -d' ' -f1 | cmp "$library/inputs" -
    sha256sum "$library/libcollision_monitor_core.so" "$library/collision_monitor" > "$profile/outer.sha256"
    outer=(-v "$library:/opt/salus/outer_trial:ro"
           -v "$library/collision_monitor:/opt/ros/humble/lib/nav2_collision_monitor/collision_monitor:ro"
           -e SALUS_POLO_OUTER_TRIAL=true)
fi
docker run "${outer[@]}" "${viewer[@]}" -d --name "$(basename "$d")" --network none --shm-size=1g \
  -e SALUS_SIM_LIDAR_PROFILE="${SALUS_SIM_LIDAR_PROFILE:-light}" \
  -e SALUS_TRIAL_RVIZ="${SALUS_TRIAL_RVIZ:-true}" \
  -e SALUS_POLO_SHORT_DIRECT="${SALUS_POLO_SHORT_DIRECT:-$consolidated}" \
  -e SALUS_POLO_CONSOLIDATED="$consolidated" -e SALUS_SIM_CONTINUITY=true -e SALUS_PLANNER_CLEARANCE=true \
  "${polo_dds_args[@]}" \
  -e ROS_DOMAIN_ID=118 -e ROS_LOCALHOST_ONLY=0 "${polo_render_args[@]}" \
  -v "$PWD:/ros2_ws:ro" \
  -v "$d:/polo:ro" -v "$d:/trial" -v "$trial/install:/trial/install:ro" \
  -v "$trial/build:/trial/build:ro" "$image" bash /trial/full.sh
