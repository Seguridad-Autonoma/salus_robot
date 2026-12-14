# Cancelación Gazebo durante la previsualización del bypass

Fecha: 2026-12-14. Prueba aislada en `salus-robot:humble-dev` con
`--network none`; el checkout se montó de solo lectura. No se conectó ni operó
el Rover. Artefactos: `/tmp/salus-polo-bypass-cancel-20261214/`.

## Configuración

El contenedor cargó el build `/tmp/salus-polo-followup-current`; la fuente
`route_executor_node.py` tiene SHA-256
`cab1d8dee3626dd1063bf64bd80545c97a0c4834f7648f6c645e333a6c88967a`.
Las consultas dentro del contenedor devolvieron
`early_occupied_bypass=True`,
`experimental_waypoint_occupancy_evidence=True` y
`require_route_preference_ack=True`. El primer `ros2 param get` ocurrió antes
de que apareciera el nodo y devolvió `Node not found`; el mismo bucle esperó y
las tres consultas siguientes devolvieron `True` antes de iniciar la misión.

Se utilizó una misión sintética de cinco puntos conservando el datum y el
anclaje exacto. El ejecutor seleccionó el segmento forward `0→1`, con
`distance_m=0.001`, y despachó `[1,2]` (WP1 activo, WP2 siguiente), con yaws
`[-36.5759786°, -4.3061701°]`. Un bloque tipado se insertó sobre WP1 en
respuesta al despacho.

## Cancelación e invalidación

Nav2 detectó WP1 ocupado a ROS 191.955 s. A ROS 191.970 s emitió
`WAYPOINT_BYPASS_PREVIEW_STARTED` para `input_index=1`, con WP2 como siguiente
y motivo `WAYPOINT_OCCUPIED`. El auditor solicitó inmediatamente
`/route_executor/cancel_route_mission`; el servicio respondió `ok=true`.
Después se registraron `ROUTE_LOOP_CANCELLED`, `GOAL_CANCELLED` y
`BRAKE_REQUESTED` con `brake_pct=100`. El estado final de la misión fue
`CANCELLED`, `reached_checkpoint_count=0`, `current_index=1`.

No hubo `WAYPOINT_BYPASS_PREVIEW_ACCEPTED`, `ROUTE_CHECKPOINT_SKIPPED` ni
crédito de checkpoint. Tampoco se despachó un chunk sucesor tras la
previsualización. El ACK de preferencias estuvo habilitado; se aplicó en
0.075 s para el primer chunk.

## Resultado y límites

Esta corrida verifica en Gazebo que cancelar la misión mientras se evalúa un
bypass provisional invalida el trabajo en vuelo, termina la navegación y
solicita freno sin aceptar la candidata ni acreditar puntos. Es evidencia de
cancelación durante preview; no cubre por sí sola la sustitución de misión,
pérdida de localización ni un resultado tardío de planificación después de
esas invalidaciones. No valida hardware.
