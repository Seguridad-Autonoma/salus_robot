#!/usr/bin/env bash
# All simulation inputs stay in private temporary storage.
set -euo pipefail
profile=$(realpath "${1:?Polo profile}")
trial=$(realpath "${2:?Polo workspace with a completed Release build}")
replay=$(realpath "${3:?directory with val.json}")
factor=${4:-1}
case "$factor" in 1|2) ;; *) exit 2;; esac
d=$(mktemp -d /tmp/salus-full-XXXXXXXX)
probe=tools/experiments/smac_hybrid_api_probe
python "$probe/prepare_gazebo.py" "$replay" "$profile" "$d" approach
cp "$profile/patrol_mission_private.json" "$d/"
sed -E 's@^world:=.*@world:=/polo/replay.world@;s@^web_waypoints_file:=.*@web_waypoints_file:=/polo/waypoints_private.yaml@' "$profile/launch_args_private.txt" > "$d/launch.txt"
sed -i "s/<real_time_factor>1<\//<real_time_factor>$factor<\//" "$d/replay.world"
grep -q "<real_time_factor>$factor<" "$d/replay.world"
# Physical box centered at the transformed goal in the Polo world.
sed '/^polo_c /a polo_wp22 319.96 -180.87' tools/polo/obstacles.sh > "$d/obstacles.sh"
cat > "$d/full.sh" <<'EOF'
set -e
source /opt/ros/humble/setup.bash
source /trial/install/setup.bash
cd /ros2_ws
probe=tools/experiments/smac_hybrid_api_probe
python3 tools/polo/paths.py >/trial/paths.log 2>&1 &
python3 $probe/observe_sim.py >/trial/observer.log 2>&1 &
python3 $probe/record_paths.py >/trial/trace.jsonl 2>/trial/trace.err &
python3 $probe/observe_bypass.py >/trial/bypass.log 2>&1 &
if [[ ${SALUS_TRIAL_RVIZ:-true} == true ]]; then
rviz2 -d tools/polo/top.rviz --ros-args -r __node:=polo_viewer -p use_sim_time:=true >/trial/viewer.log 2>&1 &
fi
(bash /trial/obstacles.sh >/trial/spawn.log 2>&1 && sleep 6 && python3 tools/polo/patrol.py >/trial/r3.log 2>&1) &
exec bash tools/polo_navigation_sim.sh /trial/launch.txt /trial/runtime > >(tee >(grep --line-buffered "SALUS_PLAN request=" > /trial/decisions.log)) 2>&1
EOF
echo "$d"
viewer=()
if [[ ${SALUS_TRIAL_RVIZ:-true} == true ]]; then
  viewer=(-e DISPLAY="${DISPLAY:?}" -e XAUTHORITY=/viewer.xauth
          -v "${XAUTHORITY:?}:/viewer.xauth:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
fi
docker run "${viewer[@]}" -d --name "$(basename "$d")" --network none --shm-size=1g \
  -e SALUS_TRIAL_RVIZ="${SALUS_TRIAL_RVIZ:-true}" \
  -e SALUS_SIM_CONTINUITY=true -e SALUS_PLANNER_CLEARANCE=true \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/tools/polo/fastdds_udp.xml \
  -e ROS_DOMAIN_ID=118 -e ROS_LOCALHOST_ONLY=0 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -v "$PWD:/ros2_ws:ro" \
  -v "$d:/polo:ro" -v "$d:/trial" -v "$trial/install:/trial/install:ro" \
  -v "$trial/build:/trial/build:ro" salus-robot:humble-dev bash /trial/full.sh
