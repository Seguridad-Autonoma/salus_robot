#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
runtime_exec="${repo_dir}/tools/real_runtime_exec.sh"

SALUS_NTRIP_CONFIG_PATH="${SALUS_NTRIP_CONFIG_PATH:-${repo_dir}/src/salus_hardware/config/rtk_sources.local.yaml}"
SALUS_LIDAR_PROFILE="${SALUS_LIDAR_PROFILE:-legacy}"
case "${SALUS_LIDAR_PROFILE}" in
  legacy|enhanced) ;;
  *) echo "SALUS_LIDAR_PROFILE must be legacy or enhanced" >&2; exit 2 ;;
esac
SALUS_FCU_URL="${SALUS_FCU_URL:-/dev/ttyACM0:921600}"
SALUS_SERIAL_PORT="${SALUS_SERIAL_PORT:-/dev/ttyUSB0}"
SALUS_BATTERY_SERIAL_PORT="${SALUS_BATTERY_SERIAL_PORT:?Set an explicit battery device path}"
SALUS_REAL_ROLLING_HORIZON="${SALUS_REAL_ROLLING_HORIZON:-true}"
case "${SALUS_REAL_ROLLING_HORIZON}" in
  true|false) ;;
  *) echo "SALUS_REAL_ROLLING_HORIZON must be true or false" >&2; exit 2 ;;
esac
# Keep legacy, non-rolling profiles on Python unless explicitly requested.
SALUS_REAL_HYBRID_DISPATCH="${SALUS_REAL_HYBRID_DISPATCH:-${SALUS_REAL_ROLLING_HORIZON}}"
case "${SALUS_REAL_HYBRID_DISPATCH}" in
  false) ;;
  true)
    if [[ "${SALUS_REAL_ROLLING_HORIZON}" != true ]]; then
      echo "SALUS_REAL_HYBRID_DISPATCH requires SALUS_REAL_ROLLING_HORIZON=true" >&2
      exit 2
    fi ;;
  *) echo "SALUS_REAL_HYBRID_DISPATCH must be true or false" >&2; exit 2 ;;
esac
SALUS_EXPERIMENTAL_PATH_BRAKE="${SALUS_EXPERIMENTAL_PATH_BRAKE:-${SALUS_REAL_ROLLING_HORIZON}}"
case "${SALUS_EXPERIMENTAL_PATH_BRAKE}" in
  false) ;;
  true)
    if [[ "${SALUS_REAL_ROLLING_HORIZON}" != true ]]; then
      echo "SALUS_EXPERIMENTAL_PATH_BRAKE requires SALUS_REAL_ROLLING_HORIZON=true" >&2
      exit 2
    fi ;;
  *) echo "SALUS_EXPERIMENTAL_PATH_BRAKE must be true or false" >&2; exit 2 ;;
esac
SALUS_USE_KEEPOUT="${SALUS_USE_KEEPOUT:-true}"
SALUS_PATROL_TURN_PROFILE="${SALUS_PATROL_TURN_PROFILE:-r3}"
case "${SALUS_PATROL_TURN_PROFILE}" in
  standard|r3) ;;
  *) echo "SALUS_PATROL_TURN_PROFILE must be standard or r3" >&2; exit 2 ;;
esac
SALUS_ZONES_RUNTIME_DIR="${SALUS_ZONES_RUNTIME_DIR:-runtime/zones}"
SALUS_PATROL_RUNTIME_DIR="${SALUS_PATROL_RUNTIME_DIR:-/ros2_ws/log/runtime/patrol}"
SALUS_WEB_ROUTES_FILE="${SALUS_WEB_ROUTES_FILE:-/ros2_ws/state/web/routes.json}"
SALUS_ENABLE_REMOTE_LINK_MONITOR="${SALUS_ENABLE_REMOTE_LINK_MONITOR:-false}"
SALUS_OPERATOR_HEALTH_URL="${SALUS_OPERATOR_HEALTH_URL:-}"
SALUS_ENABLE_UART_REMOTE_STOP="${SALUS_ENABLE_UART_REMOTE_STOP:-false}"
SALUS_REMOTE_STOP_STATE_FILE="${SALUS_REMOTE_STOP_STATE_FILE:-/ros2_ws/state/control/remote-stop.state}"
SALUS_CAMERA_HOST="${SALUS_CAMERA_HOST:-${CAMERA_HOST:-}}"
SALUS_CAMERA_PORT="${SALUS_CAMERA_PORT:-${CAMERA_PORT:-0}}"
SALUS_CAMERA_CHANNEL="${SALUS_CAMERA_CHANNEL:-${CAMERA_CHANNEL:-0}}"
SALUS_CAMERA_PRESETS_FILE="${SALUS_CAMERA_PRESETS_FILE:-/ros2_ws/log/runtime/camera/presets.json}"

if [[ ! -r "${SALUS_NTRIP_CONFIG_PATH}" ]]; then
  echo "NTRIP config is not readable: ${SALUS_NTRIP_CONFIG_PATH}" >&2
  exit 1
fi

case "${SALUS_NTRIP_CONFIG_PATH}" in
  "${repo_dir}/"*)
    ntrip_config_in_repo="${SALUS_NTRIP_CONFIG_PATH#"${repo_dir}/"}"
    ntrip_config_container="/ros2_ws/${ntrip_config_in_repo}"
    ;;
  *)
    echo "NTRIP config must be inside the repository src mount: ${repo_dir}/src/..." >&2
    exit 1
    ;;
esac

runtime_args=(
  --device /dev/ttyACM0
  --device /dev/ttyUSB0
  --device "${SALUS_BATTERY_SERIAL_PORT}"
  --container-name salus-robot-real-runtime
)
if [[ -n "${SALUS_CAMERA_PASS_FILE:-}" ]]; then
  runtime_args+=(--camera-pass-file "${SALUS_CAMERA_PASS_FILE}")
fi

exec "${runtime_exec}" "${runtime_args[@]}" -- \
  bash -lc "exec ros2 launch salus_bringup real_mvp.launch.py \
    lidar_profile:=${SALUS_LIDAR_PROFILE} \
    fcu_url:=${SALUS_FCU_URL} \
    ntrip_config_path:=${ntrip_config_container} \
    serial_port:=${SALUS_SERIAL_PORT} \
    battery_serial_port:=${SALUS_BATTERY_SERIAL_PORT} \
    patrol_turn_profile:=${SALUS_PATROL_TURN_PROFILE} \
    use_keepout:=${SALUS_USE_KEEPOUT} \
    zones_runtime_dir:=${SALUS_ZONES_RUNTIME_DIR} \
    patrol_runtime_dir:=${SALUS_PATROL_RUNTIME_DIR} \
    web_routes_file:=${SALUS_WEB_ROUTES_FILE} \
    camera_host:=${SALUS_CAMERA_HOST} \
    camera_port:=${SALUS_CAMERA_PORT} \
    camera_channel:=${SALUS_CAMERA_CHANNEL} \
    camera_presets_file:=${SALUS_CAMERA_PRESETS_FILE} \
    \"\$@\"" salus-real-launch \
    "experimental_path_brake:=${SALUS_EXPERIMENTAL_PATH_BRAKE}" \
    "real_hybrid_dispatch:=${SALUS_REAL_HYBRID_DISPATCH}" \
    "real_rolling_horizon:=${SALUS_REAL_ROLLING_HORIZON}" \
    "enable_remote_link_monitor:=${SALUS_ENABLE_REMOTE_LINK_MONITOR}" \
    "operator_health_url:=${SALUS_OPERATOR_HEALTH_URL}" \
    "enable_uart_remote_stop:=${SALUS_ENABLE_UART_REMOTE_STOP}" \
    "remote_stop_state_file:=${SALUS_REMOTE_STOP_STATE_FILE}"
