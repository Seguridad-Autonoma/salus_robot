#!/usr/bin/env bash
# The PR smoke job has already built the workspace. Reuse it without rebuilding.
set -euo pipefail
cd "$(dirname "$0")/.."
docker compose run --rm ros2 bash -ec '
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  colcon test --packages-select interfaces salus_interfaces salus_navigation_bt salus_navigation_costmap --return-code-on-test-failure
  colcon test-result --verbose
  python3 -m pytest -q src/salus_navigation/test/test_command_arbitration.py
'
