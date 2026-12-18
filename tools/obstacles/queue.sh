#!/usr/bin/env bash
set -euo pipefail
umask 077
root=${SALUS_ROOT:-"$HOME/Desktop/SALUS"}
lock=$root/artifacts/pr-opt-20261217/trace391-cyclone/serial.lock
build=$(realpath "${1:?Release build}")
out=$(realpath -m "${2:?external output}")
[[ -f $lock && $out != "$PWD"* ]]
mkdir -p "$out"
python3 -m unittest discover -s tools/obstacles > "$out/tests.log" 2>&1
export SALUS_POLO_DDS=cyclone SALUS_TRIAL_RVIZ=false
unset SALUS_POLO_SHORT_DIRECT SALUS_POLO_SPEED SALUS_POLO_RENDERER
busy(){
    local jobs containers
    jobs=$(ps -eo comm=,args=) || exit 2
    containers=$(docker ps --format '{{.Names}}') || exit 2
    grep -Eq '^(ruby +.*(ign gazebo|gz sim)|gzserver |gz-sim-server|ign +.*gazebo|gz +.* sim |python3 +.*ros2 launch .*sim.*launch)' <<<"$jobs" ||
    grep -Eq '^(incident391final-|wait391-|ack-|nav100bench-|polo-|anticipacion-|salus-full-|salus-directed-|salus-control-)' <<<"$containers"
}
run(){
    local name=$1
    dir=$(mktemp -d "$out/$name-XXXXXXXX")
    python3 tools/obstacles/fixture.py "$name" "$dir"
    git rev-parse HEAD > "$dir/sha"
    cp "$build"/polo.{commit,image} "$dir"
    echo "$(date -Is) En cola $dir"
    exec 9>>"$lock"
    flock 9
    while busy || { sleep 4; busy; }; do sleep 10; done
    echo "$(date -Is) Inicio $dir"
    trap cleanup EXIT
    bash tools/experiments/smac_hybrid_api_probe/run_polo.sh "$dir" "$build" --obstacles 2 > "$dir/start.log"
    trial=$(head -1 "$dir/start.log")
    cid=$(tail -1 "$dir/start.log")
    [[ "$cid" =~ ^[0-9a-f]{64}$ && "$trial" == /tmp/salus-full-* ]]
    ln -s "$trial" "$dir/trial"
    docker inspect --format '{{.Image}} {{.HostConfig.NetworkMode}} {{json .HostConfig.Devices}}' "$cid" > "$dir/environment"
    python3 tools/obstacles/watch.py "$dir" "$cid" > "$dir/status"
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
if [[ ${3:-all} == all ]]; then
    for name in $(python3 tools/obstacles/fixture.py); do run "$name"; done
else
    shift 2
    for name in "$@"; do run "$name"; done
fi
