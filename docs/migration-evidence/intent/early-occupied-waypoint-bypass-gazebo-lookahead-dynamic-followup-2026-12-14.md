# Seguimiento Gazebo de lookahead con obstáculo dinámico

Fecha: 2026-12-14. Corrida aislada en `salus-robot:humble-dev`,
`--network none`, checkout montado de solo lectura. No se conectó al Rover.
Los artefactos permanecen en
`/tmp/salus-polo-lookahead-curve-20261214/`.

## Procedencia y escenario

El SHA-256 de `route_executor_node.py` cargado fue
`cab1d8dee3626dd1063bf64bd80545c97a0c4834f7648f6c645e333a6c88967a`. Las
consultas de `/route_executor` devolvieron `True` para
`early_occupied_bypass`, `experimental_waypoint_occupancy_evidence` y
`require_route_preference_ack`. Nav2 estaba activo antes de enviar la misión.

Se usó un loop local de cinco puntos en el datum de la simulación, con una
primera recta orientada según el rumbo inicial. No se movió el origen para
forzar el anclaje. El ejecutor eligió el segmento forward `0→1`, a 0,007 m de
la pose, y despachó `[1,2,3,4]`; WP1 quedó activo y WP2 fue el checkpoint
siguiente. El auditor creó el bloque de 2 × 2 m en Gazebo en el centro de WP2
cuando el Rover virtual estaba en `y=-3,029 m`, a 10,91 m del modelo. El
servicio de creación devolvió `data: true`.

## Observaciones

- `/scan` en `base_footprint` registró el retorno esperado de la cara frontal
  del bloque: por ejemplo, 9,51 m observados frente a 9,51 m calculados cuando
  el centro estaba a 10,51 m.
- `/global_costmap/costmap_raw` mostró 9 celdas 254 alrededor de WP2 a ROS
  15,819 s. En esa muestra el objetivo activo seguía siendo WP1.
- WP1 se acreditó por odometría fresca a ROS 16,101 s. No se registró
  `ROUTE_LOOKAHEAD_CHECKPOINT_OCCUPIED` antes de esa llegada.
- La muestra siguiente del costmap en ROS 22,404 s dio cero celdas letales en
  la región de WP2; muestras posteriores volvieron a dar 9, pero llegaron en
  ROS 28,467 s y después. En los registros conservados, los intervalos entre
  mensajes exceden los 2 s de continuidad que conserva `WaypointOccupancy`, y
  una muestra posterior fue libre. `/scan` siguió mostrando el bloque.
- El log registró `PREDICTED_COLLISION_LATCHED` a ROS 21,747 s. No hubo evento
  de lookahead ni se atribuyó crédito anticipado a WP2. La corrida se detuvo
  sin contar WP2 como alcanzado.

## Conclusión y límites

El modelo quedó efectivamente en el campo de visión del LiDAR y fue observado
como letal por el costmap mientras WP1 aún estaba activo. Sin embargo, la
evidencia de costmap no se mantuvo en muestras consecutivas durante el segundo
requerido; por eso esta corrida no valida extremo a extremo la confirmación de
ocupación anticipada. Tampoco permite distinguir si los intervalos largos y
la desaparición temporal de las celdas se deben a la publicación del costmap,
su actualización o a la carga de planificación del escenario.

No se relajó la persistencia, no se inyectó ocupación al planificador y no se
modificó el código del ejecutor. La prueba deja un diagnóstico reproducible y
mantiene pendiente una corrida con muestras frescas y consecutivas en la
huella del waypoint futuro. Logs: `audit.log`, `nav.log`, `patrol.log`,
`params.log`, `readiness.log`, `paths.log` y `runtime/nav2.yaml` en el
directorio de artefactos arriba indicado.
