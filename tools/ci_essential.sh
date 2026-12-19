#!/usr/bin/env bash
# Standalone checks on a clean Ubuntu runner with pytest and PyYAML, without ROS.
set -euo pipefail
cd "$(dirname "$0")/.."
python3 -m unittest discover -s tools/obstacles
export PYTHONPATH="$PWD"
for package in src/salus_*; do
  PYTHONPATH="$PYTHONPATH:$PWD/$package"
done
python3 -m compileall -q src/salus_* src/interfaces tools
# Explicit names make deletion or a new ROS dependency fail collection.
tests=(
    src/salus_navigation/test/test_{legacy_pair_domain,maneuver_guard,navigation_profiles,patrol_domain,patrol_store,plan_regression,planner_failure,route_geometry}.py
    src/salus_control/test/test_{battery_estimator,control_logic,link_loss_pause,remote_stop_rearm,steering_curvature,steering_sensor_pause}.py
    src/salus_localization/test/test_{gnss_initialization_policy,gnss_recapture_policy,heading_turn_policy}.py
    src/salus_web/test/test_{operator_guard,operator_lease,protocol,route_repository,waypoint_repository,recording_policy}.py
    src/salus_hardware/test/test_{camera_domain,kinematic_conversion_domain,legacy_drive_measurement_domain,ntrip_protocol,pixhawk_rtk_delivery_domain,pylontech_battery,rtk_domain}.py
    src/salus_incident/test/test_archive.py
    src/salus_evaluation/test/test_{domain,artifacts}.py
)
python3 -m pytest -q --tb=short "${tests[@]}"
