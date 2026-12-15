#!/usr/bin/env bash
# Run only for a trial created with run_polo.sh. A loop counter can advance
# while the vehicle is still approaching the first checkpoint.
set -euo pipefail
dir=$(realpath "${1:?trial directory}")
name=$(basename "$dir")
[[ "$dir" == /tmp/salus-full-* && "$name" =~ ^salus-full-[a-zA-Z0-9]+$ ]]
[[ $(docker inspect -f '{{.HostConfig.NetworkMode}}' "$name") == none ]]
[[ $(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/trial"}}{{.Source}}{{end}}{{end}}' "$name") == "$dir" ]]
probe=$(dirname "$0")
# The reader exits on a match and tail receives SIGPIPE on the next line.
if ! (set +o pipefail; timeout 100m tail -n +1 -F "$dir/bypass.log" |
    grep -m1 -E " ROUTE_CHECKPOINT_REACHED .*'input_index': '0'" >"$dir/first-return.txt"); then
    echo "No se confirmó el regreso al inicio" >&2
    exit 1
fi
python3 "$probe/audit_polo.py" "$dir" >"$dir/audit.json"
cat "$dir/audit.json"
grep -q '"accounted_for": true' "$dir/audit.json"
docker logs "$name" >"$dir/runtime.log" 2>&1
docker stop -t 6 "$name"
