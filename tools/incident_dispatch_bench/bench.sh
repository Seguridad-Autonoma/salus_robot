#!/usr/bin/env bash
# Run from the root of a locally built Humble workspace. No host network or devices.
set -euo pipefail
image="${1:?local Humble image}"
out="$(realpath -m "${2:?new output path outside the checkout}")"
shift 2
[[ "$(docker context inspect --format '{{.Endpoints.docker.Host}}')" == unix:///var/run/docker.sock && -z "${DOCKER_HOST:-}" ]]
[[ ! -e "$out" && "$out" != "$PWD" && "$out" != "$PWD/"* && -f install/setup.bash ]]
[[ $# -gt 0 ]] || set -- python hybrid hybrid python
duration="${INCIDENT_BENCH_SECONDS:-11}"
[[ "$duration" == 11 || "$duration" == 300 || "$duration" == 600 ]]
opts=(-e "INCIDENT_BENCH_SECONDS=$duration")
if [[ -n "${BENCH_CPUS:-}" ]]; then opts+=(--cpuset-cpus "$BENCH_CPUS"); fi
mkdir -m 700 "$out"
git rev-parse HEAD > "$out/base"
docker image inspect "$image" --format '{{.Id}}' > "$out/image"
extra=()
if [[ -n "${SHADOW_CONTAINER:-}" ]]; then extra+=(--name "$SHADOW_CONTAINER"); fi
docker run "${extra[@]}" --pull never --rm --network none --cap-drop=ALL "${opts[@]}" \
    --user "$(id -u):$(id -g)" -e SOURCE_SHA="$(cat "$out/base")" -e HOME=/tmp -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=87 \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e CYCLONEDDS_URI=file:///ros2_ws/tools/cyclone_localhost.xml \
    -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1 -e PYTHONDONTWRITEBYTECODE=1 \
    -v "$PWD:/ros2_ws:ro" -v "$out:/results" -w /ros2_ws --entrypoint bash "$(cat "$out/image")" -ec '
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    cd tools/incident_dispatch_bench
    i=0
    for mode in "$@"; do
        i=$((i+1))
        dir="/results/$i-$mode"
        timeout "$((INCIDENT_BENCH_SECONDS + 155))s" python3 trial.py "$mode" "$dir"
        python3 verify.py "$dir"
    done
    ' bench "$@"
