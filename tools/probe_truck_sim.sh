#!/usr/bin/env bash
set -euo pipefail
experiment_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SALUS_SIM_WORKSPACE:-${experiment_dir}/..}"
overlay=()
if [[ -n "${SALUS_SIM_OVERLAY:-}" ]]; then
  overlay=(-v "${SALUS_SIM_OVERLAY}:/experiment_overlay:ro")
fi
docker compose run --rm "${overlay[@]}" \
  -v "${experiment_dir}:/experiment:ro" \
  -e ROS_DOMAIN_ID="${SMOKE_ROS_DOMAIN_ID:-119}" \
  -e GZ_PARTITION="salus-truck-$$" -e IGN_PARTITION="salus-truck-$$" -e CYCLONEDDS_URI=file:///experiment/cyclone_localhost.xml \
  -e ROS_LOCALHOST_ONLY=1 \
  -v "${experiment_dir}/../src/salus_navigation/launch/navigation_core_sim.launch.py:/ros2_ws/build/salus_navigation/launch/navigation_core_sim.launch.py:ro" \
  -v "${experiment_dir}/../src/salus_bringup/launch/integration_sim.launch.py:/ros2_ws/src/salus_bringup/launch/integration_sim.launch.py:ro" \
  -v "${experiment_dir}/../src/salus_navigation/launch/safety_arbitration_sim.launch.py:/ros2_ws/build/salus_navigation/launch/safety_arbitration_sim.launch.py:ro" \
  -v "${experiment_dir}/../src/salus_navigation:/experiment_navigation:ro" \
  -e TRUCK_ORIENTATION_SOURCE="${TRUCK_ORIENTATION_SOURCE:-course_over_ground}" \
  -e TRUCK_CENTER_X_M="${TRUCK_CENTER_X_M:-14.5}" \
  -e TRUCK_RESTART_BESIDE="${TRUCK_RESTART_BESIDE:-false}" \
  -v "${experiment_dir}/../src/salus_navigation/launch/route_executor_sim.launch.py:/ros2_ws/build/salus_navigation/launch/route_executor_sim.launch.py:ro" \
  -e TRUCK_SENSOR_SEED="${TRUCK_SENSOR_SEED:-29}" \
  -e TRUCK_BLOCK_SUCCESSOR="${TRUCK_BLOCK_SUCCESSOR:-false}" \
  -e TRUCK_VERIFY_NEXT_LAP="${TRUCK_VERIFY_NEXT_LAP:-false}" \
  -e TRUCK_PATROL_BYPASS="${TRUCK_PATROL_BYPASS:-false}" \
  -e TRUCK_BLOCK_GOAL="${TRUCK_BLOCK_GOAL:-false}" \
  -e TRUCK_LONG_TRAILER="${TRUCK_LONG_TRAILER:-false}" \
  -e TRUCK_PHYSICAL_COLLISION="${TRUCK_PHYSICAL_COLLISION:-false}" \
  -e EXPERIMENTAL_COLLISION_HOLD="${EXPERIMENTAL_COLLISION_HOLD:-false}" \
  -e TRUCK_CONFIRMATION_S="${TRUCK_CONFIRMATION_S:-1.0}" \
  -e TRUCK_OFFSET_M="${TRUCK_OFFSET_M:--0.85}" \
  ros2 bash -lc '
set -eo pipefail
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
if [[ -f /experiment_overlay/local_setup.bash ]]; then
  source /experiment_overlay/local_setup.bash
fi
source /ros2_ws/tools/smoke_harness.sh
if [[ "$TRUCK_LONG_TRAILER" == true ]]; then
  smoke_init "truck-long-trailer-$EXPERIMENTAL_COLLISION_HOLD"
elif [[ "$EXPERIMENTAL_COLLISION_HOLD" == true ]]; then
  if [[ "$TRUCK_PHYSICAL_COLLISION" == true ]]; then
    smoke_init truck-hold-obstacle
  else
    smoke_init "truck-hold-restart-$ROS_DOMAIN_ID"
  fi
else
  smoke_init "truck-baseline-$ROS_DOMAIN_ID"
fi
params_file="$(mktemp --suffix=.yaml)"
trap '"'"'smoke_cleanup; rm -f "$params_file"'"'"' EXIT
cp /experiment_navigation/config/nav2_core_sim.yaml "$params_file"
printf "\npath_health:\n  ros__parameters:\n    far_persistence_s: %s\n" "$TRUCK_CONFIRMATION_S" >> "$params_file"
smoke_note "truck_confirmation_s=$TRUCK_CONFIRMATION_S"
export PYTHONPATH="/experiment_navigation:${PYTHONPATH}"
route_args=""
if [[ "$TRUCK_PATROL_BYPASS" == true ]]; then
  route_mode=single_checkpoint
  if [[ "$TRUCK_VERIFY_NEXT_LAP" == true ]]; then
    route_mode=adaptive_dense
  fi
  route_args="launch_routes:=true route_execution_mode:=$route_mode sim_sensor_seed:=$TRUCK_SENSOR_SEED"
fi
smoke_start_launch truck "ros2 launch salus_bringup integration_sim.launch.py world:=/ros2_ws/src/salus_simulation/worlds/free.world nav2_params_file:=$params_file experimental_collision_hold:=$EXPERIMENTAL_COLLISION_HOLD orientation_source:=$TRUCK_ORIENTATION_SOURCE $route_args"
if [[ "$TRUCK_PATROL_BYPASS" == true ]]; then
  smoke_start_launch world_pose_bridge "ros2 run ros_gz_bridge parameter_bridge /world/salus_empty/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V --ros-args -r /world/salus_empty/pose/info:=/truck/world_poses"
  smoke_run truck_probe "python3 /experiment/probe_waypoint_bypass.py"
elif [[ "$TRUCK_LONG_TRAILER" == true ]]; then
  smoke_start_launch world_pose_bridge "ros2 run ros_gz_bridge parameter_bridge /world/salus_empty/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V --ros-args -r /world/salus_empty/pose/info:=/truck/world_poses"
  trailer_args=--long-trailer
  if [[ "$TRUCK_RESTART_BESIDE" == true ]]; then
    trailer_args+=" --restart-beside"
  fi
  smoke_run truck_probe "python3 /experiment/probe_truck_sim.py $trailer_args --offset=${TRUCK_OFFSET_M}"
elif [[ "$EXPERIMENTAL_COLLISION_HOLD" == true ]]; then
  hold_args=--verify-collision-hold
  if [[ "$TRUCK_PHYSICAL_COLLISION" == true ]]; then
    hold_args+=" --physical-obstacle"
  fi
  smoke_run truck_probe "python3 /experiment/probe_truck_sim.py $hold_args"
else
  smoke_run truck_probe "python3 /experiment/probe_truck_sim.py --offset=${TRUCK_OFFSET_M}"
fi
'
