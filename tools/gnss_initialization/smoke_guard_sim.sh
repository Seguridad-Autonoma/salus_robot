#!/usr/bin/env bash
# Run in a network-isolated Humble container with the workspace installed.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
set -u
source /ros2_ws/tools/smoke_harness.sh
smoke_init gnss-guard-sim
trap smoke_cleanup EXIT
free_world="$(ros2 pkg prefix salus_simulation)/share/salus_simulation/worlds/free.world"
spawn=""
if [[ ${CHECK_DISTANT_GPS:-0} == 1 ]]; then
    sed 's|<size>200 200</size>|<size>1000 1000</size>|g' "$free_world" > "$SMOKE_ARTIFACT_DIR/distant.world"
    free_world="$SMOKE_ARTIFACT_DIR/distant.world"
    spawn="spawn_x:=315.0 spawn_y:=-180.0"
fi
smoke_start_launch motion "ros2 launch salus_simulation motion_sim.launch.py world:=${free_world} ${spawn}"
smoke_start_launch control "ros2 launch salus_control control_sim.launch.py use_sim_time:=true"
smoke_start_launch local "ros2 launch salus_localization localization_sim.launch.py odometry_backend:=legacy"
smoke_start_launch global "ros2 launch salus_localization global_localization_sim.launch.py orientation_source:=external_heading gnss_guard_mode:=active"
smoke_wait_topic /clock 30
smoke_wait_node /gnss_initialization_guard 40
smoke_wait_node /ekf_filter_node_global 40
smoke_wait_topic /localization/gnss_guard/status 40
ros2 param get /ekf_filter_node_global odom1 | grep -F '/localization/gnss_guarded'
ros2 param get /ekf_filter_node_global imu1 | grep -F '/localization/heading_guarded'
smoke_run guard_probe 'python3 /ros2_ws/tools/gnss_initialization/smoke_guard_probe.py'

if [[ ${CHECK_DISTANT_GPS:-0} == 1 ]]; then
    smoke_run distant_gps 'python3 /ros2_ws/tools/gnss_initialization/check_distant_gps.py'
fi
