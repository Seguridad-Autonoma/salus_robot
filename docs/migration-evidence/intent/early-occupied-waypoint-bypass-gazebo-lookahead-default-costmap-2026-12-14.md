# Lookahead Gazebo con el costmap de 1 Hz

Fecha: 2026-12-14. Corrida aislada en `salus-robot:humble-dev`,
`--network none`; el checkout se montó de solo lectura. No hubo conexión con el
Rover. Artefactos: `/tmp/salus-polo-lookahead-default-costmap-20261214/`.

## Configuración y anclaje

El ejecutor cargado tuvo SHA-256
`cab1d8dee3626dd1063bf64bd80545c97a0c4834f7648f6c645e333a6c88967a`. El
contenedor consultó `early_occupied_bypass=True`,
`experimental_waypoint_occupancy_evidence=True`,
`require_route_preference_ack=True` y el parámetro efectivo del costmap
`publish_frequency=1.0`. No se modificó la configuración del repositorio.

La misión de cinco puntos fue un fixture local en el datum de Polo. El
anclaje se hizo sin mover la pose: segmento forward `0→1`, a 0,004 m. Se
despachó la lista normal `[1,2,3,4]` con WP1 como objetivo activo y WP2 como
lookahead. El bloque de 2 × 2 m se creó en Gazebo sobre WP2 cuando el Rover
virtual avanzaba por la primera recta, a 12,93 m de su centro; el servicio
confirmó `data: true`.

## Evidencia de sensor, costmap y ejecución

`/scan` registró retornos del bloque a la distancia esperada. El costmap bruto
mostró 9 celdas 254 en WP2 a ROS 16,752 s y nuevamente a 18,099 s; los sellos
están separados por 1,347 s, dentro de la ventana de continuidad de evidencia.
En ROS 18,111 s el ejecutor publicó:

```text
ROUTE_LOOKAHEAD_CHECKPOINT_OCCUPIED
active_input_index=1
input_index=2
candidate_successor_index=3
reason_code=LOOKAHEAD_OCCUPIED
```

WP1 se acreditó recién a ROS 18,801 s, 0,690 s después del evento. Entre el
evento de lookahead y esa llegada no hubo despacho de un chunk alternativo ni
crédito de WP2. Más tarde Nav2 registró `PREDICTED_COLLISION_LATCHED`; WP2 no
se acreditó. Se detuvo la simulación después de guardar los registros.

## Resultado

Esta corrida valida en Gazebo la **observación anticipada** del checkpoint
futuro con la frecuencia de publicación de costmap de 1 Hz: el modelo se
detectó por sensores, dos mapas consecutivos confirmaron su ocupación mientras
el checkpoint anterior seguía activo, y se registró el sucesor lógico. El
candidato siguió siendo diagnóstico; la prueba no despachó ese candidato ni
valida la ejecución de una ruta alternativa anticipada. El rechazo seguro de
la planificación posterior sigue sujeto a los verificadores existentes.

Los logs, incluidos los parámetros, readiness, pose, retornos LiDAR, muestras
del costmap, eventos y estado de misión, están en el directorio de artefactos
indicado. Este fixture reducido no es una vuelta completa Polo ni evidencia de
hardware.
