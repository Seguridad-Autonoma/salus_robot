# Reproducción Gazebo desde pose exacta y continuidad hasta WP24

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`, fuente
`7feaf1ad924248cdd936cd3910962a12bd892fe2`. El contenedor
`salus-polo-sim` compiló 14 paquetes desde el checkout de la rama montado en
solo lectura, con `--network none` y ROS domain 118. No se accedió ni se actuó
sobre el Rover.

## Preparación y anclaje

La primera solicitud usó el recorrido completo de 78 waypoints y fue rechazada
con `ROUTE_ANCHOR_REJECTED`, motivo `ambiguous_forward_segments`; no despachó
ningún objetivo y queda excluida como intento de navegación. Se redujo la
solicitud privada a la secuencia local necesaria para observar el tramo hasta
WP24, manteniendo el cierre de loop para ejercitar la política de waypoints
bloqueados. Los datos privados de coordenadas permanecen en
`/tmp/salus-polo-exact-pose-repros-2026-12-14/0_confirma_0/`.

La odometría inicial guardada en `/tmp/salus-polo.46DmTFCV/initial_odom.yaml`
fue `(0, 0)` en `map`, con yaw −93,26299°. La ruta seleccionó el segmento
`0 → 1`, que contiene la pose inicial real y continúa hacia el checkpoint
ocupado. El evento `ROUTE_ANCHOR_SELECTED` registró distancia 0,017 m y error
de rumbo 24,59°. Así, WP22 no se desplazó artificialmente para facilitar el
anclaje.

## Parámetros y ACK

Consultas `ros2 param get` al nodo `/route_executor` dentro de esta corrida:

```text
early_occupied_bypass: Boolean value is: True
experimental_waypoint_occupancy_evidence: Boolean value is: True
require_route_preference_ack: Boolean value is: True
```

El ACK se mantuvo obligatorio y se aceptó antes de cada despacho. Los eventos
`ROUTE_PREFERENCE_APPLIED` registraron esperas steady de 0,159 s, 0,071 s y
0,035 s. No ocurrió `ROUTE_PREFERENCE_ACK_TIMEOUT`.

La comparación de un timeout anterior está documentada en
[`verificación de parámetros Gazebo`](early-occupied-waypoint-bypass-gazebo-params-2026-12-14.md):
en esa captura el intervalo hasta la pausa fue 1,749 s de reloj ROS y 1,7385 s
de pared (razón 1,006). `_steady_now()` usa `time.monotonic()` y fija el límite
en 1,5 s; la diferencia medida no explica el timeout. Los registros de aquella
corrida apuntan a ausencia de ciclos posteriores de `updateBounds`/`updateCosts`
tras recibir la preferencia, junto con cancelación de Nav2. Es una pista de
causa, no una causa aislada. Esta repetición satisfactoria no reproduce el
timeout.

## Ocupación, orientación y avance

Se generaron cuatro modelos estáticos desde componentes del costmap de
incidente; Gazebo informó `data: true` para cada creación. La posición de los
modelos no se publicó directamente al planificador. El evento de ocupación
registró edad del costmap de 0,213 s. Esta corrida no guardó una captura LiDAR
simultánea con ese evento; por eso el resultado acredita la observación del
costmap y no se usa como una medición independiente del retorno LiDAR.

| Tiempo ROS | Resultado |
| ---: | --- |
| 232,701 s | Anclaje aceptado en segmento `0 → 1`; índice de entrada 1 (WP22) |
| 232,860 s | Despacho inicial de índices `[1,2]`; yaws −36,57595° y −4,35033° |
| 276,876 s | `WAYPOINT_BYPASS_PREVIEW_STARTED`, WP22 ocupado, sucesor índice 2 |
| 277,353 s | ACK aplicado y despacho solo del índice `[2]`; yaw −4,35033°, idéntico al original |
| 278,307 s | `COLLISION_HOLD_RELEASED`; se autorizó el avance tras validar la alternativa |
| 278,313 s | WP22 registrado en `ROUTE_CHECKPOINT_SKIPPED`; preview aceptado con `path_healthy` |
| 301,542 s | WP23, índice 2, alcanzado con `completion_source=nav2_succeeded` |
| 333,669 s | WP24, índice 3, alcanzado por odometría fresca a 2,496851 m |

El log registra `ROUTE_CHECKPOINT_SKIPPED` para índice 1 y no registra
`ROUTE_CHECKPOINT_REACHED` para ese índice. El servicio informó tres
checkpoints alcanzados después de WP24; el contador no incluye el objetivo
omitido. La simulación se detuvo después de conservar esta evidencia. El
resultado valida esta transición y la continuidad hasta WP24 en una ruta
reducida; no es una repetición completa de Polo ni un pase de regresión integral.

## Artefactos

Logs y estado de la corrida: `/tmp/salus-polo.46DmTFCV/` (`build.txt`,
`events-live.yaml`, `r3.log`, `initial_odom.yaml`, `incident_spawn.log`,
`launch.txt`). El contenedor simulado fue detenido tras WP24. El intento inicial
de anclaje ambiguo y el resultado de esta ruta reducida se reportan por
separado; no se alteró el código fuente durante la corrida.
