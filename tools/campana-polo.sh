#!/usr/bin/env bash
set -euo pipefail
tools_dir="$(cd "$(dirname "$0")" && pwd)"
export SALUS_ROOT=${SALUS_ROOT:-"$HOME/Desktop/SALUS"}
repo=${POLO_REPO:-"$tools_dir/.."}
if [[ -n ${POLO_VENV:-} ]]; then export PATH="$POLO_VENV/bin:$PATH"; fi
if [[ ! -f "$repo/tools/obstacles/campaign.py" ]]; then
    echo "Definí POLO_REPO con el checkout que incluye nav_eval.sh campaign." >&2
    exit 2
fi
if (( $# == 0 )); then set -- quick; fi
# La campaña anuncia su carpeta antes de compilar. Sus colas comparten el visor.
SALUS_POLO_DISPLAY=false bash "$repo/tools/nav_eval.sh" campaign "$@" |
while IFS= read -r line; do
    printf '%s\n' "$line"
    if [[ "$line" == "$SALUS_ROOT"/artifacts/campanas-polo/* && -d "$line" ]]; then
        "$tools_dir/abrir-progreso-polo.sh" "$line" || :
    fi
done
