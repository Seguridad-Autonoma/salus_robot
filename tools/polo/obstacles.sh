#!/usr/bin/env bash
# Only called inside the isolated Polo simulator. Coordinates are Gazebo-local.
set -eu
service=/world/salus_empty/create
deadline=$((SECONDS + 120))
until ign service -l | grep -Fxq "$service"; do
    if (( SECONDS >= deadline )); then echo "Servicio ausente: $service"; exit 1; fi
    sleep 1
done
geometry='<geometry><box><size>1.6 2 2</size></box></geometry>'
while read -r name x y; do
    model="<sdf version='1.8'><model name='$name'><static>true</static><pose>$x $y 1 0 0 0</pose><link name='body'><collision name='shape'>$geometry</collision><visual name='visible'>$geometry</visual></link></model></sdf>"
    result=$(ign service -s "$service" --reqtype ignition.msgs.EntityFactory \
        --reptype ignition.msgs.Boolean --timeout 3000 --req "sdf: \"$model\"" </dev/null)
    echo "$name $result"
    grep -Eq 'data:[[:space:]]*true' <<<"$result"
done <<'BOXES'
polo_a 314.9 -52
polo_b 313.8 -105
polo_c 312.1 -144
BOXES
