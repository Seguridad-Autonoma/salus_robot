# Celdas letales en obstáculo dinámico desde las poses exactas

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`. Dos corridas
separadas, una por pose exacta, en contenedores `salus-robot:humble-dev` con
`--network none`, workspace de solo lectura y ROS domain 118. Ambas compilaron
14 paquetes desde el mismo SHA-256 de `route_executor_node.py`:
`f9e54f40b2c32e514bdf57625652abdbd10d96ad4592c7a4d73da4cf406f0be0`. El
auditor se suscribió a `/global_costmap/costmap_raw`; LiDAR y obstáculos
funcionaron en Gazebo. No se accedió al Rover.

## Resultados

| Evento | Primera pose | Segunda pose |
| --- | ---: | ---: |
| Anclaje de misión | ROS 187,800 s; segmento `0→1`, distancia 0,000 m, rumbo −93,263°, error 24,59° | ROS 81,702 s; segmento `0→1`, distancia 0,004 m, rumbo −93,576°, error 38,00° |
| WP22 ocupado | ROS 231,549 s | ROS 125,685 s |
| Preview iniciado | ROS 231,567 s (0,018 s después) | ROS 125,730 s (0,045 s después) |
| Yaw de WP23 original / despachado | −4,350330° / −4,350330° | −4,350330° / −4,350330° |
| ACK de preferencia | `waited_s=0,256` | `waited_s=0,245` |
| Inserción dinámica y retorno LiDAR | 3,87 m frente a 4,00 m esperados | 3,97 m frente a 4,00 m esperados |
| Costmap global bruto | 8 celdas 254; ROS 232,791 s; 0,631 s tras crear el objeto | 6 celdas 254; ROS 126,936 s; 0,642 s tras crear el objeto |
| Preview aceptado | ROS 234,477 s; `path_healthy`; transición 3,023 s | ROS 128,574 s; `path_healthy`; transición 2,967 s |
| WP23 alcanzado | ROS 257,859 s; `nav2_succeeded` | ROS 152,226 s; `nav2_succeeded` |
| WP24 alcanzado | ROS 290,136 s; odometría fresca, 2,499940 m | ROS 184,602 s; odometría fresca, 2,488606 m |

En las dos corridas el objeto apareció durante el cambio de objetivo, después
del preview, a 5 m hacia el sucesor desde la pose medida. El costmap que usa
Nav2 registró costos 254 dentro de 0,65 s; el LiDAR informó un retorno frontal
coherente con el objeto. WP22 se omitió sin crédito. No se registró
`ROUTE_PREFERENCE_ACK_TIMEOUT` y las esperas de ACK reportadas por el nodo
fueron menores de 0,3 s.

La transición completa aún excede el objetivo de 2 s en ambas poses. Estos
resultados cierran la falta de evidencia de celdas 254 para la aparición
dinámica exacta; no resuelven el objetivo de latencia ni prueban ausencia de
colisiones en una patrulla completa.

## Procedencia y límites de las corridas

- Primera pose: `/tmp/salus-polo-dynfirst-costmap-070652/`.
- Segunda pose: `/tmp/salus-polo-dynsecond-costmap-071308/`.
- Las dos carpetas contienen `build.txt`, `params.txt`, `nav.log`,
  `dynamic_audit.log`, `paths.log`, `spawn.log` y el auditor ejecutado.
- En la primera carpeta el envío automático de la misión tuvo un timeout de
  consulta lifecycle durante el arranque. Se excluyó ese intento. Una vez que
  `/planner_server/get_state` respondió `active`, se envió la misión una sola
  vez; el anclaje y la secuencia de ruta de esta tabla pertenecen a esa misión.
- En la segunda carpeta, `params.txt` confirma `True` para
  `early_occupied_bypass`, `experimental_waypoint_occupancy_evidence` y
  `require_route_preference_ack`. En la primera repetición esos mismos tres
  parámetros se habían consultado en una corrida anterior del mismo perfil y
  SHA; no se conservó una segunda consulta para esta repetición.
- Los contenedores se detuvieron tras alcanzar WP24 (la segunda continuó hasta
  WP25). Ninguno queda activo.
