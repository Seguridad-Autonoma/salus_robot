#!/usr/bin/env bash
# Run inside an isolated simulation container with the ROS workspace sourced.
set -euo pipefail
args_file="${1:?Expected launch_args_private.txt from prepare_georeferenced_patrol_sim.py}"
runtime="${2:?Expected writable simulation directory}"
mkdir -p "$runtime"
profile="$runtime/nav2_polo.yaml"
python3 - "$(ros2 pkg prefix --share salus_navigation)/config/nav2_core_real.yaml" "$profile" <<'PY'
from pathlib import Path
import sys
import yaml
import os

def use_sim_time(node):
    if isinstance(node, dict):
        if "use_sim_time" in node:
            node["use_sim_time"] = True
        for value in node.values():
            use_sim_time(value)

config = yaml.safe_load(Path(sys.argv[1]).read_text())
use_sim_time(config)
params = config["global_costmap"]["global_costmap"]["ros__parameters"]
if os.environ.get("SALUS_POLO_CONSOLIDATED") == "true":
    if os.environ.get("SALUS_POLO_SHORT_DIRECT") == "false":
        # Explicit historical control. In normal trials use the field budget.
        config["planner_server"]["ros__parameters"].pop("DirectCandidate", None)
    config["local_costmap"]["local_costmap"]["ros__parameters"]["publish_frequency"] = 5.0
    config["planner_server"]["ros__parameters"]["GridBased"]["cost_penalty"] = 3.5
    config["controller_server"]["ros__parameters"]["FollowPath"]["desired_linear_vel"] = 1.333
    params["obstacle_layer"]["scan"]["obstacle_max_range"] = 19.0
params["route_preference_layer"]["enabled"] = True
params["route_preference_layer"]["simulation_continuity"] = os.environ.get("SALUS_SIM_CONTINUITY") == "true"
Path(sys.argv[2]).write_text(yaml.safe_dump(config))
PY
args=()
while IFS= read -r arg || [[ -n "$arg" ]]; do
  case "$arg" in
    runtime_dir:=*|'') continue ;;
    *) args+=("$arg") ;;
  esac
done < "$args_file"
# RViz has already started with its own display. Gazebo uses EGL offscreen.
if [[ ${SALUS_POLO_RENDERER:-} == nvidia ]]; then
    unset DISPLAY LIBGL_ALWAYS_SOFTWARE
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi
export SALUS_DIRECT_PATH_PROBE=true
clock_args=()
if [[ ${SALUS_POLO_CONSOLIDATED:-false} == true ]]; then
    # Use the same node and ROS arguments, with a dedicated time executor.
    clock_args=(--launch-prefix "python3 /ros2_ws/tools/nav2_sim_clock/polo_clock.py"
                --launch-prefix-filter '^nav_command_server$')
fi
exec ros2 launch "${clock_args[@]}" salus_bringup sim_operational.launch.py "${args[@]}" \
  sim_lidar_profile:="${SALUS_SIM_LIDAR_PROFILE:-light}" \
  headless:=true rviz:=false runtime_dir:="$runtime" nav2_params_file:="$profile" \
  require_fresh_route_start_pose:=true patrol_turn_profile:=r3 \
  orientation_source:="${SALUS_POLO_ORIENTATION_SOURCE:-external_heading}" \
  gnss_guard_mode:="${SALUS_POLO_GNSS_GUARD_MODE:-off}" experimental_collision_hold:=true \
  require_route_preference_ack:=true
