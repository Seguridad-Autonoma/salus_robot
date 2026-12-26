#!/usr/bin/env bash
set -euo pipefail
umask 077
root=${SALUS_ROOT:-"$HOME/Desktop/SALUS"}
lock=$root/artifacts/pr-opt-20261217/trace391-cyclone/serial.lock
build=$(realpath "${1:?Release build}")
out=$(realpath -m "${2:?external output}")
[[ -f $lock && -w $lock ]] || { echo "Falta el lock compartido o no es escribible: $lock" >&2; exit 2; }
[[ $out != "$PWD" && $out != "$PWD/"* ]] || { echo "Usá una salida fuera del repositorio" >&2; exit 2; }
[[ -s $build/polo.commit && -s $build/polo.image && -d $build/install ]] || {
    echo "Build Release incompleto: $build" >&2; exit 2;
}
names=$(python3 tools/obstacles/fixture.py)
if [[ ${3:-all} == all ]]; then
    (( $# <= 3 )) || { echo "Usá all sin otros escenarios" >&2; exit 2; }
    read -ra cases <<<"$names"
else
    cases=("${@:3}")
    for name in "${cases[@]}"; do
        if [[ $name == polo_privado ]]; then
            [[ -f ${SALUS_POLO_LOCAL:-} ]] || { echo "Falta SALUS_POLO_LOCAL" >&2; exit 2; }
        elif [[ ! $name =~ ^[a-z0-9_]+$ || " $names " != *" $name "* ]]; then
            echo "Caso desconocido. Opciones: $names" >&2
            exit 2
        fi
    done
fi
quick=${SALUS_OBSTACLE_QUICK:-false}
case "$quick" in
    true|queued) (( ${#cases[@]} == 1 )) || { echo "El modo corto requiere un único caso" >&2; exit 2; } ;;
    false) ;;
    *) echo "SALUS_OBSTACLE_QUICK debe ser true, queued o false" >&2; exit 2 ;;
esac
short_busy(){
    echo "Cola ocupada. Se omite el ensayo corto." >&2
    exit 75
}
if [[ $quick == true ]]; then
    exec 9>>"$lock"
    flock -n 9 || short_busy
fi
# Geometry is needed only for admitted trials, before creating any output.
python3 -c 'import shapely.geometry' || { echo "Instalá tools/obstacles/requirements.txt" >&2; exit 2; }
mkdir -p "$out"
python3 -m unittest discover -s tools/obstacles > "$out/tests.log" 2>&1
export SALUS_POLO_DDS=cyclone SALUS_TRIAL_RVIZ=false
unset SALUS_POLO_SHORT_DIRECT SALUS_POLO_SPEED
busy(){
    local jobs containers
    jobs=$(ps -eo comm=,args=) || exit 2
    containers=$(docker ps --format '{{.Names}}') || exit 2
    grep -Eq '^(ruby +.*(ign gazebo|gz sim)|gzserver |gz-sim-server|ign +.*gazebo|gz +.* sim |python3 +.*ros2 launch .*sim.*launch)' <<<"$jobs" ||
    grep -Eq '^(incident391final-|wait391-|ack-|nav100bench-|polo-|anticipacion-|salus-full-|salus-directed-|salus-control-)' <<<"$containers"
}
viewer=$root/tools/abrir-progreso-polo.sh
manifest=
run(){
    local name=$1
    if [[ $quick == true ]] && { busy || { sleep 4; busy; }; }; then short_busy; fi
    dir=$(mktemp -d "$out/$name-XXXXXXXX")
    python3 tools/obstacles/fixture.py "$name" "$dir"
    git rev-parse HEAD > "$dir/sha"
    cp "$build"/polo.{commit,image} "$dir"
    # Optional local desktop viewer. One manifest per invocation, even when
    # output directories are reused. The viewer never owns the serial lock.
    if [[ -x "$viewer" && ${SALUS_POLO_DISPLAY:-true} != false && -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]]; then
        if [[ -z "$manifest" ]]; then
            manifest="$dir/queue.txt"
            printf '%s\n' "${dir##*/}" > "$manifest"
            "$viewer" "$out" --queue "$manifest" "$$" "${#cases[@]}" || :
        else
            printf '%s\n' "${dir##*/}" >> "$manifest"
        fi
    fi
    echo "$(date -Is) En cola $dir"
    if [[ $quick != true ]]; then
        exec 9>>"$lock"
        flock 9
        while busy || { sleep 4; busy; }; do sleep 10; done
    fi
    echo "$(date -Is) Inicio $dir"
    trap cleanup EXIT
    local factor
    factor=$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["rtf"])' "$dir/case.json")
    bash tools/experiments/smac_hybrid_api_probe/run_polo.sh "$dir" "$build" --obstacles "$factor" > "$dir/start.log" || {
        local rc=$?
        echo start_error > "$dir/status"
        return "$rc"
    }
    trial=$(head -1 "$dir/start.log")
    cid=$(tail -1 "$dir/start.log")
    [[ "$cid" =~ ^[0-9a-f]{64}$ && "$trial" == /tmp/salus-full-* ]]
    ln -s "$trial" "$dir/trial"
    docker inspect --format '{{.Image}} {{.HostConfig.NetworkMode}} {{json .HostConfig.Devices}}' "$cid" > "$dir/environment"
    python3 tools/obstacles/watch.py "$dir" "$cid" "$quick" > "$dir/status"
    cleanup
    trap - EXIT
    mkdir "$dir/archive"
    cp -rL "$trial"/{*.log,*.jsonl,*.err,launch.txt,runtime/nav2_polo.yaml} "$dir/archive/" || true
    python3 tools/obstacles/report.py "$out"
    echo "$(date -Is) Fin $dir $(cat "$dir/status")"
}
cleanup(){
    if [[ -s "$dir/start.log" ]]; then
        cid=$(tail -1 "$dir/start.log")
        if [[ "$cid" =~ ^[0-9a-f]{64}$ ]]; then
            docker logs "$cid" > "$dir/full.log" 2>&1 || true
            docker rm -f "$cid" >/dev/null
        fi
    fi
    exec 9>&-
}
trap 'exit 130' INT TERM
for name in "${cases[@]}"; do run "$name"; done
