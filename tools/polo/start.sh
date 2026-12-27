#!/usr/bin/env bash
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
profile=${1:?Indicar directorio con los datos privados de Polo}
source "$repo/tools/polo/dds_profile.sh"
profile=$(realpath "$profile")
case "${2:-}" in
    "") obstacles=false ;;
    --obstacles) obstacles=true ;;
    *) echo "Uso: $0 PERFIL [--obstacles]" >&2; exit 2 ;;
esac
for file in launch_args_private.txt free_georeferenced_private.world patrol_mission_private.json waypoints_private.yaml; do
    test -r "$profile/$file" || { echo "Falta $file" >&2; exit 1; }
done
trial=$(mktemp -d /tmp/salus-polo.XXXXXXXX)
echo "Registros de esta prueba en $trial"
cp "$profile/free_georeferenced_private.world" "$trial/replay.world"
polo_set_trial_speed "$trial/replay.world"
sed -E 's@^world:=.*@world:=/trial/replay.world@;s@^web_waypoints_file:=.*@web_waypoints_file:=/polo/waypoints_private.yaml@' "$profile/launch_args_private.txt" > "$trial/launch.txt"
source "$repo/tools/polo/renderer.sh"
polo_select_renderer salus-robot:humble-dev
docker run -d --name salus-polo-sim --network none --shm-size=1g \
    -e SALUS_SIM_LIDAR_PROFILE="${SALUS_SIM_LIDAR_PROFILE:-light}" \
    -e SALUS_POLO_OBSTACLES="$obstacles" -e SALUS_SIM_CONTINUITY="$obstacles" \
    "${polo_dds_args[@]}" \
    -e ROS_DOMAIN_ID=118 -e ROS_LOCALHOST_ONLY=0 -e DISPLAY="${DISPLAY:?Se requiere una sesión gráfica}" \
    -e XAUTHORITY=/rviz.xauth "${polo_render_args[@]}" \
    -v "${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}:/rviz.xauth:ro" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$repo:/ros2_ws:ro" \
    -v "$profile:/polo:ro" -v "$trial:/trial" salus-robot:humble-dev \
    bash /ros2_ws/tools/polo/run_sim.sh
