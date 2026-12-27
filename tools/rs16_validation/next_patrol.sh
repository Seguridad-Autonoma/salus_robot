#!/usr/bin/env bash
# Explicit manual launch. No activation, SSH password storage, or service changes.
set -euo pipefail
if [[ $# != 2 || $1 != --record || ! $2 =~ ^[1-9][0-9]{0,2}$ ]] || (( $2 < 5 || $2 > 300 )); then
  echo 'Usage: ./tools/rs16_validation/next_patrol.sh --record SECONDS (5-300)' >&2
  exit 2
fi
exec ssh -T jetson "docker exec -i salus-robot-real-runtime bash -ec 'source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; exec python3 - --record $2'" < "$(dirname "$0")/capture.py"
