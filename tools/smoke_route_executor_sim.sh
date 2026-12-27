#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_dir}"
route_scenario="${SMOKE_ROUTE_SCENARIO:-open}"
default_goal_horizon="120.0"
default_leg_spacing="2.0"
default_auto_yaws="0"
if [[ "${route_scenario}" == "horizon" ]]; then
  default_goal_horizon="30.0"
elif [[ "${route_scenario}" == "loop" ]]; then
  default_leg_spacing="0.0"
  # A closed patrol follows its geometric tangents. Forcing east-facing
  # headings at every vertex introduces planner U turns on the return leg.
  # SMOKE_ROUTE_AUTO_YAWS=0 remains available as explicit negative evidence.
  default_auto_yaws="1"
fi
docker compose run --rm \
  -e SMOKE_HYBRID_DISPATCH="${SMOKE_HYBRID_DISPATCH:-false}" \
  -e ROS_DOMAIN_ID="${SMOKE_ROS_DOMAIN_ID:-47}" \
  -e GZ_PARTITION="${SMOKE_GZ_PARTITION:-salus-routes-$$}" \
  -e SMOKE_RUN_TOKEN="${SMOKE_RUN_TOKEN:-direct}" \
  -e SMOKE_RUNTIME_DIR="${SMOKE_RUNTIME_DIR:-/tmp/salus-smoke-runtime/direct}" \
  -e SMOKE_INCIDENT_RECORDING="${SMOKE_INCIDENT_RECORDING:-false}" \
  -e SMOKE_INCIDENT_MEASURE="${SMOKE_INCIDENT_MEASURE:-false}" \
  -e SMOKE_ROUTE_SCENARIO="${route_scenario}" \
  -e SMOKE_ROUTE_ACTION_INDEX="${SMOKE_ROUTE_ACTION_INDEX:--1}" \
  -e SMOKE_ROUTE_LEG_SPACING_M="${SMOKE_ROUTE_LEG_SPACING_M:-${default_leg_spacing}}" \
  -e SMOKE_ROUTE_CHUNK_SPAN_M="${SMOKE_ROUTE_CHUNK_SPAN_M:-4.5}" \
  -e SMOKE_ROUTE_CHUNK_MAX_WAYPOINTS="${SMOKE_ROUTE_CHUNK_MAX_WAYPOINTS:-3}" \
  -e SMOKE_ROUTE_AUTO_YAWS="${SMOKE_ROUTE_AUTO_YAWS:-${default_auto_yaws}}" \
  -e SMOKE_ROUTE_EXECUTION_MODE="${SMOKE_ROUTE_EXECUTION_MODE:-adaptive_dense}" \
  -e SMOKE_NAV_GOAL_HORIZON_M="${SMOKE_NAV_GOAL_HORIZON_M:-${default_goal_horizon}}" \
  -e FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-DEFAULT}" \
  ros2 bash -lc '
  set -eo pipefail
  source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; set -u
  source /ros2_ws/tools/smoke_harness.sh
  smoke_init routes-free-world
  trap smoke_cleanup EXIT
  free_world="$(ros2 pkg prefix salus_simulation)/share/salus_simulation/worlds/free.world"
  smoke_start_launch routes "ros2 launch salus_bringup integration_sim.launch.py zones_runtime_dir:=${SMOKE_RUNTIME_DIR}/zones sim_hybrid_dispatch:=${SMOKE_HYBRID_DISPATCH} experimental_collision_hold:=${SMOKE_HYBRID_DISPATCH} launch_routes:=true route_execution_mode:=${SMOKE_ROUTE_EXECUTION_MODE} nav_goal_horizon_m:=${SMOKE_NAV_GOAL_HORIZON_M} world:=${free_world} incident_recording:=${SMOKE_INCIDENT_RECORDING} incident_root:=${SMOKE_RUNTIME_DIR}/incidents"
  if [[ "${SMOKE_INCIDENT_MEASURE}" == true ]]; then
    smoke_run route_executor "python3 /ros2_ws/tools/incident_load_probe.py --output ${SMOKE_ARTIFACT_DIR}/incident_load.json -- python3 /ros2_ws/tools/smoke_route_executor_sim.py"
  else
    smoke_run route_executor "python3 /ros2_ws/tools/smoke_route_executor_sim.py"
  fi
  if [[ "${SMOKE_ROUTE_SCENARIO}" != "takeover" ]]; then
    smoke_run navigation_profiles "python3 /ros2_ws/tools/smoke_navigation_profiles.py"
  else
    smoke_note "skipped:navigation_profiles:mission_remains_paused_after_takeover"
  fi
  smoke_note "route_mission_progress_valid"
'
