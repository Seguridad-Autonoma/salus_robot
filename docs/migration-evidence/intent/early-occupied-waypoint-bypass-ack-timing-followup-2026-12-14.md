# Seguimiento del ACK y la transición del bypass

Fecha: 2026-12-14. Revisión de solo logs sobre la corrida Gazebo descrita en
[`early-occupied-waypoint-bypass-gazebo-current-build-dynamic-2026-12-14.md`](early-occupied-waypoint-bypass-gazebo-current-build-dynamic-2026-12-14.md).
No se cambió el código ni la configuración del timeout.

## Procedencia y parámetros

La corrida cargó `route_executor_node.py` con SHA-256
`cab1d8dee3626dd1063bf64bd80545c97a0c4834f7648f6c645e333a6c88967a`. Dentro
del contenedor aislado se consultó `/route_executor`; devolvió
`early_occupied_bypass=True`,
`experimental_waypoint_occupancy_evidence=True` y
`require_route_preference_ack=True`. El ACK y el límite de 1,5 s permanecieron
activos.

## Medición del ACK

El timeout se calcula con `_steady_now()` (`time.monotonic()`), no con ROS
`/clock`. En la transición que salteó WP22, el log registra la aplicación del
ACK y despacho del sucesor en ROS 168,159 s con `waited_s=0,163`. El ACK llegó
por debajo del límite de 1,5 s. Los otros ACK de esta misma corrida reportaron
0,226 s, 0,197 s y 0,243 s. Ninguno generó
`ROUTE_PREFERENCE_ACK_TIMEOUT`.

El auditor externo registró ROS y tiempo de pared: del anclaje (ROS 123,201 s)
a WP24 (ROS 226,602 s) transcurrieron 103,401 s ROS y 103,547 s de pared,
razón 0,9986. Es una comparación global de esa corrida, no una medición del
reloj monotónico durante cada ACK. Para el intervalo del ACK, `waited_s` es la
medición monotónica autoritativa que emitió el ejecutor. No se resta un sello
ROS de un cronómetro monotónico.

El registro histórico donde sí faltó el ACK mostró 1,548 s ROS y 1,550 s de
pared desde la publicación de la referencia candidata hasta la pausa (véase
[`early-occupied-waypoint-bypass-ack-clock-review-2026-12-14.md`](early-occupied-waypoint-bypass-ack-clock-review-2026-12-14.md)).
Es compatible con el límite monotónico actual y con la cadencia de observación;
no identifica por sí solo por qué el ACK no coincidió con la referencia. La
corrida actual no reproduce ese fallo. El límite, la validación de coincidencia
y el comportamiento de pausa se conservan sin cambios.

## Dónde transcurrió el resto de la transición

Desde la confirmación de ocupación de WP22 (ROS 167,481 s) hasta el comienzo
del preview (167,595 s) pasaron 0,114 s. Nav2 canceló el objetivo anterior a
167,622 s. El sucesor se despachó a 168,159 s y fue aceptado a 168,174 s. El
evento `COLLISION_HOLD_RELEASED` llegó a 171,039 s y el bypass se aceptó a
171,042 s: 2,868 s después de la aceptación del objetivo sucesor. El tiempo
steady total del bypass reportado por el propio ejecutor fue 3,574 s.

El log muestra en ese intervalo una lectura LiDAR del obstáculo dinámico y ocho
celdas letales en el costmap global; el evento de aceptación reporta
`path_health_state=0`, `path_health_reason=path_healthy`. Estos artefactos no
desglosan por separado cuánto costó el ACK, la espera/cancelación de acciones,
la actualización del costmap, la planificación o la persistencia del
verificador. Por tanto, no atribuyo los 2,868 s a un subcomponente concreto ni
reduzco las esperas de validación basándome sólo en esta corrida.

## Resultado

No se encontró evidencia de que la escala o la pausa de `/clock` causara el
timeout intermitente. En la repetición actual el ACK se aplicó correctamente y
el bypass continuó; el incidente sin ACK sigue sin causa raíz demostrada. No se
desactivó ACK, no se relajó su cotejo, y no se modificó el timeout. El log
completo permanece en `/tmp/salus-polo-current-20261214/dynamic_audit.log` y
`nav.log`.
