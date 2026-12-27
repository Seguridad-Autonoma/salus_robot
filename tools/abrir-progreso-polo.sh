#!/usr/bin/env bash
# Visor opcional. Nunca retener el lock de Gazebo ni la salida del lanzador.
[[ ${SALUS_POLO_DISPLAY:-true} != false && -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] || exit 0
viewer="$(cd "$(dirname "$0")" && pwd)/progreso-polo.py"
exec </dev/null >/dev/null 9>&-
env_args=()
for key in DISPLAY WAYLAND_DISPLAY XAUTHORITY; do
    [[ -z ${!key:-} ]] || env_args+=("--setenv=$key")
done
if command -v systemd-run >/dev/null && systemd-run --user --quiet --collect \
        "${env_args[@]}" /usr/bin/python3 "$viewer" "$@"; then
    exit 0
fi
nohup /usr/bin/python3 "$viewer" "$@" 2>/dev/null &
