#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
cd /ros2_ws
colcon --log-base /trial/build-log build --build-base /trial/build --install-base /trial/install \
    --packages-up-to salus_bringup --parallel-workers 4 >/trial/build.txt 2>&1
source /trial/install/setup.bash
python3 tools/polo/paths.py >/trial/paths.log 2>&1 &
rviz2 -d /ros2_ws/tools/polo/top.rviz --ros-args -r __node:=polo_viewer -p use_sim_time:=true >/trial/viewer.log 2>&1 &
python3 tools/polo/patrol.py >/trial/r3.log 2>&1 &
exec bash tools/polo_navigation_sim.sh /trial/launch.txt /trial/runtime > >(tee >(grep --line-buffered "SALUS_PLAN request=" > /trial/decisions.log)) 2>&1
