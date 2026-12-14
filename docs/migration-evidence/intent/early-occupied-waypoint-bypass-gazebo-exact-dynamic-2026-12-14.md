# Obstáculo dinámico desde las dos poses exactas

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`. Ambas corridas
compilaron 14 paquetes en `salus-robot:humble-dev`, con el workspace de solo
lectura, `--network none` y ROS domain 118. El SHA de
`route_executor_node.py` fue
`f9e54f40b2c32e514bdf57625652abdbd10d96ad4592c7a4d73da4cf406f0be0`. No hubo
conexión con el Rover.

Cada caso usó el fixture local preparado para su propia pose exacta. El primer
intento combinó por error el perfil de una pose con la ruta de la otra y queda
excluido; el fixture completo de 78 puntos también se rechazó por
`ambiguous_forward_segments`. Los logs de esos intentos están descritos en
[`el intento anterior`](early-occupied-waypoint-bypass-gazebo-exact-dynamic-attempt-2026-12-14.md).
En las dos corridas válidas se esperaron 120 s de pared para estabilizar los
sensores antes de enviar la misión. La primera obtuvo anclaje y estado de
Nav2 activos antes del despacho.

En ambos contenedores, `early_occupied_bypass`,
`experimental_waypoint_occupancy_evidence` y
`require_route_preference_ack` devolvieron `True`. El ACK y las comprobaciones
de ocupación permanecieron activos.

## Resultado por pose

| Evidencia | Primera pose | Segunda pose |
| --- | ---: | ---: |
| Anclaje | ROS 123,102 s; segmento `0→1`, distancia 0,011 m, error de rumbo 24,5° | ROS 123,102 s; segmento `0→1`, distancia 0,009 m, error de rumbo 38,0° |
| WP22 ocupado | ROS 167,778 s, índice 1 | ROS 168,036 s, índice 1 |
| Preview | ROS 167,886 s; 0,108 s después | ROS 168,141 s; 0,105 s después |
| Yaw original / enviado a WP23 | −4,299282° / −4,299282° | −4,350330° / −4,350330° |
| ACK de preferencia | `waited_s=0,162` | `waited_s=0,185` |
| Objeto dinámico | Creado desde la pose medida, 5 m hacia el sucesor; servicio devolvió `data: true` | Creado desde la pose medida, 5 m hacia el sucesor; servicio devolvió `data: true` |
| Lectura LiDAR | 3,87 m frente a 4,00 m previstos | 3,97 m frente a 4,00 m previstos |
| Validación Nav2 | DirectCandidate rechazado por `clearance_degraded`; GridBased aceptado como `path_healthy` | DirectCandidate aceptado como `path_healthy` después de la inserción; no hubo rechazo por margen |
| WP22 | `ROUTE_CHECKPOINT_SKIPPED`, sin `ROUTE_CHECKPOINT_REACHED` | `ROUTE_CHECKPOINT_SKIPPED`, sin `ROUTE_CHECKPOINT_REACHED` |
| WP23 | ROS 194,778 s, `nav2_succeeded` | ROS 194,685 s, `nav2_succeeded` |
| WP24 | ROS 227,001 s, odometría fresca, 2,441816 m | ROS 226,935 s, odometría fresca, 2,449677 m |

No apareció `ROUTE_PREFERENCE_ACK_TIMEOUT`. La secuencia confirma que el
obstáculo apareció después del preview, el sensor lo observó y Nav2 evaluó la
ruta con el verificador vigente. El punto ocupado no recibió crédito; WP23 y
WP24 sí se alcanzaron. La lectura LiDAR se comparó con la distancia frontal
esperada, con diferencia de 0,13 m y 0,03 m respectivamente.

El tiempo del preview desde la confirmación de ocupación estuvo dentro del
objetivo de 0,5 s. La transición completa reportó
`transition_duration_s=3,522 s` para la primera pose y `3,069 s` para la
segunda, ambas por encima del objetivo inicial de 2 s. Esta muestra demuestra
el comportamiento, no el tiempo objetivo. El límite del ACK sí se mantuvo: las
esperas medidas fueron inferiores a 0,2 s. No se capturó en esta prueba una
muestra aislada del valor 254 de la celda alrededor del objeto dinámico; la
traza de LiDAR y la admisión/rechazo de candidatos son la evidencia disponible.

## Artefactos privados

- Primera pose: `/tmp/salus-polo-dynfirst.cEmHEC/`.
- Segunda pose: `/tmp/salus-polo-dynsecond.GYstAD/`.
- Fixtures combinados y de solo lectura: rutas `*-profile.*` junto a cada
  corrida, registradas fuera de Git.

Cada directorio contiene `build.txt`, `launch.txt`, `params.txt`,
`dynamic_audit.log`, `nav.log`, `r3.log`, `paths.log` y el registro de creación
de obstáculos. Los contenedores se detuvieron después de alcanzar WP24. Estas
repeticiones cubren dos perfiles locales; no son una patrulla completa ni diez
repeticiones estadísticas.
