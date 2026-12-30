#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_dir}"
python3 tools/validate_repository.py
python3 -m unittest tools/test_ci_smoke_selection.py tools/test_smoke_registry.py tools/test_ci_jobs.py
python3 -m unittest discover -s tools/obstacles
python3 -m unittest tools/test_real_runtime_cache.py
python3 -m unittest tools/test_real_runtime_exec_env.py
python3 -m unittest \
  tools/test_real_mvp_authority.py \
  tools/test_real_mvp_deployment.py \
  tools/test_real_mvp_readiness_probe.py \
  tools/test_real_runtime_container_identity.py
docker compose run --rm ros2 bash -lc \
  'source /opt/ros/humble/setup.bash &&
    { echo "[timing] workspace build"; time colcon build --symlink-install; } &&
    source install/setup.bash &&
    PYTHONPATH="tools:$PYTHONPATH" python3 -m unittest tools/test_capture_steering_pwm.py tools/test_heading_innovations.py tools/test_mediamtx_quality_config.py tools/test_front_video_relay.py tools/test_person_watch.py tools/test_heading_turn_metrics.py tools/test_heading_parameter_capture.py tools/test_heading_capture_failure.py tools/test_heading_variant_comparison.py tools/test_heading_route_metrics.py tools/test_wheel_curvature.py &&
    { echo "[timing] package tests"; time colcon test --packages-skip rslidar_msg --event-handlers console_direct+; } &&
    colcon test-result --verbose &&
    bash tools/test_smoke_harness.sh'
