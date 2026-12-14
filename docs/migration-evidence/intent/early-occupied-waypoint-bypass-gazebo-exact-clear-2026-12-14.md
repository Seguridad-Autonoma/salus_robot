# Restauración de WP22 al despejar desde las poses exactas

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`. Se ejecutó una
corrida independiente por pose exacta en `salus-robot:humble-dev`, con
`--network none`, workspace de solo lectura y ROS domains 120/121. Cada build
compiló 14 paquetes desde el worktree actual; SHA-256 del ejecutor:
`f9e54f40b2c32e514bdf57625652abdbd10d96ad4592c7a4d73da4cf406f0be0`. No se
usó `ClearEntireCostmap`: al iniciarse el preview se retiraron los modelos de
Gazebo por `/world/salus_empty/remove`, especificando `type=MODEL`. `/scan_clean`
y `/global_costmap/costmap_raw` se observaron durante toda la operación.

## Resultados emparejados

| Evento | Primera pose | Segunda pose |
| --- | ---: | ---: |
| Anclaje sin ajuste artificial | ROS 127,602 s; segmento `0→1`, distancia 0,007 m, error de rumbo 24,59° | ROS 93,000 s; segmento `0→1`, distancia 0,003 m, error de rumbo 37,69° |
| WP22 confirmado ocupado | ROS 171,564 s | ROS 136,704 s |
| Preview iniciado | ROS 171,591 s (0,027 s después) | ROS 136,776 s (0,072 s después) |
| Modelos del obstáculo retirados | 4/4; todos respondieron `data: true` | 5/5; todos respondieron `data: true` |
| Costmap en torno a WP22 tras ray tracing | ROS 172,881 s: 0 celdas 254, 0 desconocidas, máximo 36 | ROS 138,948 s: 0 celdas 254, 0 desconocidas, máximo 34 |
| Retención y revalidación | Hold liberado ROS 174,378 s; `WAYPOINT_BYPASS_PREVIEW_INVALIDATED` por `OCCUPANCY_CLEARED` en ROS 174,384 s | `WAYPOINT_BYPASS_PREVIEW_INVALIDATED` por `OCCUPANCY_CLEARED` en ROS 139,074 s |
| WP22 | ROS 181,200 s; `fresh_odometry_radius`, 2,467191 m | ROS 143,601 s; `fresh_odometry_radius`, 2,442171 m |
| WP23 | ROS 200,163 s; `nav2_succeeded` | ROS 161,418 s; `nav2_succeeded` |
| WP24 | ROS 232,668 s; `fresh_odometry_radius`, 2,456406 m | ROS 193,434 s; `fresh_odometry_radius`, 2,465123 m |

En las dos poses se despachó otra vez el checkpoint original mientras el hold
seguía aplicado. En la primera, el chunk restaurado fue `[1,2]` con yaw
`[-36,637920°, -4,378067°]`; en la segunda fue `[1,2]` con yaw
`[-30,025635°, -4,350330°]`. Así WP22 volvió a ser objetivo normal, no se
publicó `ROUTE_CHECKPOINT_SKIPPED`, y solo recibió crédito al llegar por
odometría fresca. Después se alcanzaron WP23 y WP24. Los escaneos en dirección
al checkpoint dejaron de tener retornos válidos una vez retirados los
modelos; no hubo clear manual de la costmap. No apareció
`ROUTE_PREFERENCE_ACK_TIMEOUT`.

Los tres parámetros del nodo simulado se consultaron y dieron `True` en ambas
corridas: `early_occupied_bypass`,
`experimental_waypoint_occupancy_evidence` y `require_route_preference_ack`.
La protección no interpretó la pérdida de la caja como permiso para saltear:
esperó el borrado observable, canceló la navegación provisional y revalidó el
objetivo original antes de continuar.

## Artefactos privados

- Primera pose: `/tmp/salus-polo-clearfirst-072510/`.
- Segunda pose: `/tmp/salus-polo-clearsecond-073033/`.
- Cada carpeta conserva build, `clear_audit.log`, `r3.log`, `nav.log`,
  `spawn.log`, `params.txt`, el fixture y los modelos que se retiraron.
- Ambos contenedores se detuvieron al alcanzar WP24 (la segunda continuó hasta
  WP25). No hubo conexión con el Rover.
