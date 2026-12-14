# Corrida Gazebo dinámica con revisión actual

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`, HEAD
`7b369131fdc6042e9127fb4e67af828bbed1d9c3` más los cambios locales descritos.
El contenedor `salus-robot:humble-dev` se ejecutó con `--network none`; el
checkout se montó de solo lectura. No se conectó ni actuó sobre el Rover.

La compilación aislada terminó con 15 paquetes y la suite completa del paquete
`salus_navigation` pasó 467/467. El SHA-256 de
`route_executor_node.py` tanto en la fuente montada como en la revisión
compilada fue
`cab1d8dee3626dd1063bf64bd80545c97a0c4834f7648f6c645e333a6c88967a`.
El contenedor consultó estos parámetros después de iniciar `/route_executor`:

```text
early_occupied_bypass: True
experimental_waypoint_occupancy_evidence: True
require_route_preference_ack: True
```

## Secuencia observada

La ruta reducida de cinco waypoints comenzó desde `(0, 0)` con yaw de
simulación −93,263°. El anclaje seleccionó el segmento de avance `0→1`, a
0,019 m de la pose. No se movió el inicio para facilitar la selección.

| Tiempo ROS | Resultado |
| ---: | --- |
| 123,201 s | `ROUTE_ANCHOR_SELECTED`, segmento `0→1`, distancia 0,019 m |
| 123,432 s | Despacho inicial `[1,2]`, yaws `[-36,6379205°, -4,3780671°]` |
| 167,481 s | Ocupación letal confirmada en WP22 (índice 1) |
| 167,595 s | Preview iniciado 0,114 s después; yaw original y elegido de WP23: −4,3780671° |
| 168,159 s | ACK aplicado (`waited_s=0,163`); despacho real `[2]`, yaw −4,3780671° |
| 171,042 s | Hold liberado, bypass aceptado; transición steady `3,574 s`; índice 1 omitido |
| 194,430 s | WP23 (índice 2) alcanzado con `nav2_succeeded` |
| 194,628 s | Despacho `[3,4]`, con índice 3 como WP24 |
| 226,602 s | WP24 (índice 3) alcanzado por odometría fresca, distancia 2,464 m |

El log no contiene `ROUTE_CHECKPOINT_REACHED` para el índice 1: sólo se
registró `ROUTE_CHECKPOINT_SKIPPED`. El estado de patrulla mostró el contador
en 1 al alcanzar el índice 2 y en 2 al alcanzar el índice 3. El contenedor se
detuvo tras guardar esa secuencia; el monitor llegó a registrar después la
continuación al índice 4, que no se usa como criterio de aceptación.

## Obstáculo durante la transición y relojes

El auditor creó un bloque dinámico de 2 × 2 m a 5 m del sucesor, calculado
desde la pose medida al iniciar el preview. Gazebo confirmó la creación,
`/scan` lo detectó a 3,87 m frente a 4,00 m esperados y
`/global_costmap/costmap_raw` registró 8 celdas 254 a 0,562 s de la creación.
El plan quedó saludable y el bypass continuó hasta WP24. La transición de
3,574 s supera la meta inicial de 2 s; también queda por debajo del objetivo
secundario de 5 s.

No apareció `ROUTE_PREFERENCE_ACK_TIMEOUT`. Los ACK de los chunks registraron
esperas steady de 0,163 s, 0,197 s y 0,243 s, todas por debajo del límite de
1,5 s. Entre el anclaje y la llegada a WP24 el reloj ROS avanzó 103,401 s y el
tiempo de pared 103,547 s (razón 0,9986); no hay evidencia de una pausa o
aceleración relevante de `/clock` que explique un timeout. Los valores
`waited_s` proceden de `_steady_now()`; no se sustituyó ni se relajó el ACK.
La corrida no reproduce el timeout intermitente previo, por lo que no determina
por qué faltó un ACK en aquella repetición.

La prueba no observó `ROUTE_LOOKAHEAD_CHECKPOINT_OCCUPIED`: el checkpoint
siguiente a WP22 no estaba ocupado. La observación anticipada y el candidato
lógico se cubren con pruebas unitarias; aún falta una corrida Gazebo diseñada
para bloquear el checkpoint futuro mientras el actual sigue pendiente. El
candidato se usa sólo para diagnóstico y no despacha ni sustituye objetivos.

## Artefactos

Todos los archivos se conservaron fuera del repositorio en
`/tmp/salus-polo-current-20261214/`:

- `provenance.txt`: rama, HEAD, SHA de fuente y entorno;
- `params.txt`: consultas ROS dentro del contenedor;
- `build-log/` y `test-log-final/`: build aislado y suite focalizada, en
  `/tmp/salus-polo-followup-current/`;
- `nav.log`: lanzamiento, Nav2, ACK y comandos simulados;
- `dynamic_audit.log`: anclaje, eventos de ruta, pose, LiDAR y celdas del
  costmap bruto;
- `r3.log`, `paths.log`, `spawn.log`: estado de la misión y objetos Gazebo.

El contenedor fue detenido después de la captura. El resultado valida esta
revisión en el escenario reducido; no representa una patrulla Polo completa ni
una validación de hardware.
