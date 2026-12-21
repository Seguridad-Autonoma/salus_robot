#!/usr/bin/env bash
# Run from the repository root, with a previously built private Polo workspace.
set -euo pipefail
source tools/polo/dds_profile.sh
profile=$(realpath "${1:?private Polo profile}")
trial=$(realpath "${2:?Polo trial with Release build and install}")
replay=$(realpath "${3:?directory containing val.json}")
mode=${4:?stopped, approach or early}
enabled=${5:-true}
d=$(mktemp -d /tmp/salus-directed-XXXXXXXX)
probe=tools/experiments/smac_hybrid_api_probe
python "$probe/prepare_gazebo.py" "$replay" "$profile" "$d" "$mode" --lateral "${6:-0}" --heading-deg "${7:-0}"
polo_set_trial_speed "$d/replay.world"
sed '/^req = polo_request/a req.loop = False' tools/polo/patrol.py > "$d/patrol.py"
cat > "$d/run.sh" <<'EOF'
set -e
source /opt/ros/humble/setup.bash
source /trial/install/setup.bash
cd /ros2_ws
python3 tools/polo/paths.py >/trial/paths.log 2>&1 &
python3 tools/experiments/smac_hybrid_api_probe/record_paths.py >/trial/trace.jsonl 2>/trial/trace.err &
python3 tools/experiments/smac_hybrid_api_probe/observe_sim.py >/trial/observer.log 2>&1 &
(sleep 20; PYTHONPATH=/ros2_ws/tools/polo:$PYTHONPATH python3 /trial/patrol.py >/trial/r3.log 2>&1) &
exec bash tools/polo_navigation_sim.sh /trial/launch.txt /trial/runtime > >(tee >(grep --line-buffered "SALUS_PLAN request=" > /trial/decisions.log)) 2>&1
EOF
echo "$d"
source tools/polo/renderer.sh
polo_select_renderer salus-robot:humble-dev
docker run -d --name "$(basename "$d")" --network none --shm-size=1g \
  -e SALUS_SIM_CONTINUITY=true -e SALUS_PLANNER_CLEARANCE="$enabled" \
  "${polo_dds_args[@]}" \
  -e ROS_DOMAIN_ID=118 -e ROS_LOCALHOST_ONLY=0 "${polo_render_args[@]}" \
  -v "$PWD:/ros2_ws:ro" -v "$d:/polo:ro" -v "$d:/trial" \
  -v "$trial/install:/trial/install:ro" -v "$trial/build:/trial/build:ro" \
  salus-robot:humble-dev bash /trial/run.sh
