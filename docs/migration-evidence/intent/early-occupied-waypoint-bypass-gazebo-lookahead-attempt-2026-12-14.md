# Intento Gazebo de observación anticipada de checkpoint

Fecha: 2026-12-14. Build `salus-robot:humble-dev`, `--network none`, fuente
montada de solo lectura. Rama `agent/early-occupied-waypoint-bypass`, código
HEAD `f1e6daa`,
del ejecutor con SHA-256
`cab1d8dee3626dd1063bf64bd80545c97a0c4834f7648f6c645e333a6c88967a`.
Parámetros consultados dentro del contenedor: `early_occupied_bypass=True`,
`experimental_waypoint_occupancy_evidence=True` y
`require_route_preference_ack=True`. No se conectó ni actuó sobre el Rover.

## Diseño y resultado

Se utilizó un loop de prueba curvo de cinco puntos derivado del datum privado,
con el robot en el inicio real de ese fixture. Después del primer despacho
`[1,2,3,4]`, el auditor creó un bloque de 2 × 2 m sobre el checkpoint 2. La
distancia inicial estimada era 14,42 m, dentro del alcance de marcado global
configurado (15 m). El servicio de Gazebo devolvió `data: true`.

| Tiempo ROS | Resultado |
| ---: | --- |
| 3,405 s | Anclaje aceptado en el segmento `0→1`, error lateral 0,013 m |
| 3,720 s | Despacho `[1,2,3,4]`; waypoint 1 activo y waypoint 2 como lookahead |
| 7,569 s | WP1 (índice 1) alcanzado por odometría fresca |
| 13,569 s | WP2 (índice 2) alcanzado por odometría fresca |

El auditor no registró retorno coherente en `/scan`, celdas 254 cerca de WP2
ni `ROUTE_LOOKAHEAD_CHECKPOINT_OCCUPIED`. Por tanto, esta corrida no demuestra
que el ejecutor haya recibido evidencia de ocupación del checkpoint futuro;
que Gazebo acepte el modelo no demuestra que el LiDAR o el costmap lo hayan
observado. El robot llegó a WP1 y WP2 sin activar la observación anticipada.
El resultado queda como intento inconcluso y no se cuenta como aceptación ni
como regresión del bypass.

Los primeros diseños de la misma prueba se excluyen: uno colocó el obstáculo a
35 m del inicio, fuera de los 15 m de marcado; otro usó una ruta lineal de
retorno que activó `PLANNER_U_TURN` y adelantó el cambio de tramo. No se usan
para afirmar detección anticipada.

## Artefactos y límite

El último intento se conserva en `/tmp/salus-polo-lookahead-compact-20261214/`
(`lookahead_audit.log`, `nav.log`, `r3.log`, `params.txt`, fixture y script del
auditor). Esta evidencia deja pendiente una corrida que capture LiDAR y
costmap letales en el checkpoint futuro mientras el waypoint activo continúa
pendiente. La observación de candidato tiene cobertura unitaria, pero no tiene
confirmación Gazebo extremo a extremo.
