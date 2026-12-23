#!/usr/bin/env bash
set -euo pipefail

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/real_runtime_common.sh"

devices=()
container_name=""
camera_pass_file=""
while (($#)); do
  case "$1" in
    --device)
      if (($# < 2)); then
        echo "--device requires a path" >&2
        exit 2
      fi
      devices+=(--device "$2")
      shift 2
      ;;
    --container-name)
      if (($# < 2)); then
        echo "--container-name requires a name" >&2
        exit 2
      fi
      container_name="$2"
      shift 2
      ;;
    --camera-pass-file)
      if (($# < 2)); then
        echo "--camera-pass-file requires a path" >&2
        exit 2
      fi
      camera_pass_file="$2"
      shift 2
      ;;
    --)
      shift
      break
      ;;
    *)
      echo "expected -- before runtime command" >&2
      exit 2
      ;;
  esac
done

if (($# == 0)); then
  echo "usage: real_runtime_exec.sh [--device PATH]... [--container-name NAME] [--camera-pass-file PATH] -- COMMAND [ARGS...]" >&2
  exit 2
fi

# Field wrappers and the stock service share this named robot runtime.
if [[ "${container_name}" == salus-robot-real-runtime ]] &&
   [[ "$(timedatectl show --property=NTPSynchronized --value)" != yes ]]; then
  echo "SALUS real startup requires a synchronized host clock" >&2
  exit 1
fi

if [[ -n "$(git -C "${SALUS_REPO_DIR}" status --porcelain)" ]]; then
  echo "working tree is dirty; run ./tools/prepare_real_runtime.sh" >&2
  exit 1
fi

prepared_file="${SALUS_REAL_CACHE_DIR}/prepared.env"
if [[ ! -f "${prepared_file}" ]]; then
  echo "runtime is not prepared; run ./tools/prepare_real_runtime.sh" >&2
  exit 1
fi

unset SOURCE_SHA IMAGE_ID RECIPE_HASH DEPS_HASH WORKSPACE_KEY WORKSPACE_DIR CACHE_DIR DEPS_CACHE_DIR PREPARED_AT
source "${prepared_file}"

current_source_sha="$(git -C "${SALUS_REPO_DIR}" rev-parse HEAD)"
current_recipe_hash="$(salus_recipe_hash "$(id -u)" "$(id -g)")"
current_deps_hash="$(salus_deps_hash)"
current_image_id="$(salus_image_id "${SALUS_REAL_IMAGE}" 2>/dev/null || true)"

fail_stale() {
  echo "runtime preparation is stale ($1); run ./tools/prepare_real_runtime.sh" >&2
  exit 1
}

[[ "${current_source_sha}" == "${SOURCE_SHA:-}" ]] || fail_stale source
[[ "${current_recipe_hash}" == "${RECIPE_HASH:-}" ]] || fail_stale recipe
[[ "${current_deps_hash}" == "${DEPS_HASH:-}" ]] || fail_stale dependencies
[[ -n "${IMAGE_ID:-}" && "${current_image_id}" == "${IMAGE_ID}" ]] || fail_stale image
[[ -n "${WORKSPACE_DIR:-}" ]] || fail_stale workspace
[[ -d "${WORKSPACE_DIR}/build" && -d "${WORKSPACE_DIR}/install" && -d "${WORKSPACE_DIR}/log" ]] \
  || fail_stale workspace

workspace_state="${WORKSPACE_DIR}/state.env"
[[ -f "${workspace_state}" ]] || fail_stale workspace-state
unset STATE_SOURCE_SHA STATE_IMAGE_ID STATE_RECIPE_HASH STATE_DEPS_HASH STATE_PREPARED_AT
source "${workspace_state}"
[[ "${STATE_SOURCE_SHA:-}" == "${SOURCE_SHA}" ]] || fail_stale workspace-source
[[ "${STATE_IMAGE_ID:-}" == "${IMAGE_ID}" ]] || fail_stale workspace-image
[[ "${STATE_RECIPE_HASH:-}" == "${RECIPE_HASH}" ]] || fail_stale workspace-recipe
[[ "${STATE_DEPS_HASH:-}" == "${DEPS_HASH}" ]] || fail_stale workspace-dependencies

runtime_rmw_implementation="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
runtime_ros_domain_id="${ROS_DOMAIN_ID:-0}"

docker_args=(
  run --rm --network host
  -e "RMW_IMPLEMENTATION=${runtime_rmw_implementation}"
  -e "ROS_DOMAIN_ID=${runtime_ros_domain_id}"
  -e "ROS_LOCALHOST_ONLY=0"
  -e "SALUS_ALLOW_STEERING_FRICTION_TRIAL=${SALUS_ALLOW_STEERING_FRICTION_TRIAL:-false}"
  -e "SALUS_STEERING_MAINTENANCE=${SALUS_STEERING_MAINTENANCE:-false}"
  -e "SALUS_STEERING_FIRMWARE_REVISION=${SALUS_STEERING_FIRMWARE_REVISION:-}"
  -e "SALUS_ROUTE_PREFERENCE=${SALUS_ROUTE_PREFERENCE:-true}"
  -e "SALUS_DIRECT_PATH_PROBE=${SALUS_DIRECT_PATH_PROBE:-true}"
  -e "SALUS_PATROL_TURN_PROFILE=${SALUS_PATROL_TURN_PROFILE:-r3}"
  -e "SALUS_WAYPOINT_OCCUPANCY_BYPASS=${SALUS_WAYPOINT_OCCUPANCY_BYPASS:-true}"
  -e "SALUS_EARLY_OCCUPIED_BYPASS=${SALUS_EARLY_OCCUPIED_BYPASS:-true}"
  -e "SALUS_COLLISION_RESTART=${SALUS_COLLISION_RESTART:-true}"
  -e "SALUS_DETOUR_CONTINUITY=${SALUS_DETOUR_CONTINUITY:-true}"
)
if ((${#devices[@]})); then
  docker_args+=("${devices[@]}")
fi
for camera_variable in CAMERA_HOST CAMERA_USER CAMERA_PORT CAMERA_CHANNEL; do
  camera_value="${!camera_variable-}"
  if [[ -n "${camera_value}" ]]; then
    docker_args+=(-e "${camera_variable}=${camera_value}")
  fi
done
if [[ -n "${camera_pass_file}" ]]; then
  [[ -r "${camera_pass_file}" ]] || {
    echo "camera password file is not readable: ${camera_pass_file}" >&2
    exit 1
  }
  docker_args+=(
    --mount "type=bind,src=${camera_pass_file},dst=/run/secrets/salus-camera-pass,readonly"
    -e "CAMERA_PASS_FILE=/run/secrets/salus-camera-pass"
  )
fi
if [[ -n "${container_name}" ]]; then
  if [[ ! "${container_name}" =~ ^[a-zA-Z0-9][a-zA-Z0-9_.-]*$ ]]; then
    echo "invalid container name: ${container_name}" >&2
    exit 2
  fi
  docker_args+=(--name "${container_name}")
fi
# User data is independent of source checkout, dependency hashes and image cache.
runtime_state_dir="${SALUS_ROBOT_STATE_DIR:-${XDG_DATA_HOME:-${HOME}/.local/share}/salus_robot}"
[[ "${runtime_state_dir}" = /* ]] || { echo "SALUS_ROBOT_STATE_DIR must be absolute" >&2; exit 2; }
mkdir -p -- "${runtime_state_dir}"
docker_args+=(
  -v "${runtime_state_dir}:/ros2_ws/state"
  -v "${SALUS_REPO_DIR}/src:/ros2_ws/src:ro"
  -v "${DEPS_CACHE_DIR:-${SALUS_REAL_CACHE_DIR}/dependencies/${DEPS_HASH}/src}:/ros2_external/src:ro"
  -v "${WORKSPACE_DIR}/build:/ros2_ws/build"
  -v "${WORKSPACE_DIR}/install:/ros2_ws/install"
  -v "${WORKSPACE_DIR}/log:/ros2_ws/log"
)

# A supervised trial replaces the Humble executable and its matching library
# together in this container only. Never use the Gazebo build on the vehicle.
case "${SALUS_FIELD_OUTER_RESTART:-false}" in
  false) ;;
  true)
    outer="$SALUS_REAL_CACHE_DIR/field"
    test "$container_name" = salus-robot-real-runtime || fail_stale field-container
    test "$(cat "$outer/image")" = "$IMAGE_ID" || fail_stale field-image
    (
      cd "$SALUS_REPO_DIR/tools/experiments/outer_slowdown"
      sha256sum monitor.patch outer.hpp field.patch field.hpp build_field.sh
    ) | cmp -s - "$outer/inputs" || fail_stale field-sources
    (cd "$outer" && sha256sum collision_monitor libcollision_monitor_core.so) |
      cmp -s - "$outer/binaries" || fail_stale field-binaries
    docker_args+=(
      --mount "type=bind,src=$outer/collision_monitor,dst=/opt/ros/humble/lib/nav2_collision_monitor/collision_monitor,readonly"
      --mount "type=bind,src=$outer/libcollision_monitor_core.so,dst=/opt/ros/humble/lib/libcollision_monitor_core.so,readonly"
    )
    ;;
  *) fail_stale field-option ;;
esac

docker "${docker_args[@]}" "${IMAGE_ID}" "$@"
