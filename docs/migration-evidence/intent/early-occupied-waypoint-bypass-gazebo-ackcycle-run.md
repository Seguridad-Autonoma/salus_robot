# Repetición Gazebo — auditoría ACK y patrulla Polo

Fecha: 2026-12-14. Rama: `agent/early-occupied-waypoint-bypass`.
SHA del repositorio al iniciar: `090cf5154b4156605686ae21922ad5b61bfa5fa6`.

## Entorno y revisión cargada

La corrida usó el código de la rama indicado arriba. El plugin de costmap se
compiló desde una copia temporal fuera del repositorio con trazas de recepción,
`updateBounds` y `updateCosts`; la instrumentación no modificó su lógica ni los
archivos de la rama. Workspace de simulación montado de solo lectura, contenedor
sin red (`--network none`), ROS domain 130 y mundo/perfil privado de Polo. La
imagen construyó 14 paquetes. La corrida no conectó con el Rover real. Los
registros y el workspace temporal están en
`/tmp/salus-polo-ackcycle-debug-090cf51/trial/`.

Consultas dentro del contenedor simulado:

```text
ros2 param get /route_executor early_occupied_bypass
Boolean value is: True
ros2 param get /route_executor experimental_waypoint_occupancy_evidence
Boolean value is: True
```

## ACK, relojes y ciclos del costmap

La capa recibió rutas sucesoras en `map` y ejecutó sus ciclos durante toda la
repetición. Hubo 4.760 trazas `COSTS_DONE` en una ventana procesada de 361 × 361
celdas; duración por ciclo: mínimo 0,46 ms, mediana 1,41 ms y máximo 11,69 ms.
En ROS 68–72 s, alrededor del bypass, aparecen 12 ciclos; `updateCosts` tardó
0,54–2,76 ms (mediana 1,215 ms). No se observa el hueco entre recepción y ciclo
que apareció en la corrida anterior con timeout.

El reloj ROS avanzó 1.618,2 s mientras la pared avanzó 1.622,528 s (razón
0,9973), compatible con tiempo simulado en tiempo real. Para las 33 aplicaciones
de preferencia registradas, `waited_s` —medido por el ejecutor con su reloj
steady— fue 0,025–0,348 s (mediana 0,177 s). No hubo
`ROUTE_PREFERENCE_ACK_TIMEOUT`. No se desactivó el ACK ni se relajó su
validación.

La ejecución anterior que agotó el ACK sigue siendo un fallo real de esa
repetición: el intervalo publicado coincidió con el límite steady y el reloj
simulado no quedó detenido. Esta repetición no reproduce el timeout, por lo que
no determina la causa intermitente de que el plugin no completara el ciclo en
aquella ejecución.

## Obstáculo dinámico y bypass

Se crearon los obstáculos del perfil, incluida una caja en el waypoint 22, y
se añadió una caja dinámica de 1,6 × 2 × 2 m a 5 m del sucesor, calculada desde
la pose de navegación medida al iniciar el preview. Gazebo confirmó la
creación. `/scan` observó el bloque a 3,88 m frente a 4,00 m esperados, 0,088 s
después. El monitor leyó directamente `/global_costmap/costmap_raw` en frame
`map`: la celda objetivo estuvo dentro del mapa; una muestra a los 3,657 s
registró seis celdas letales (costo 254) con la más cercana a 1,18 m. La
ocupación fue confirmada por las celdas del costmap además del retorno LiDAR.

Secuencia de interés, en índices de waypoint de la ruta:

| Tiempo ROS | Evidencia |
| ---: | --- |
| 68,742 s | `WAYPOINT_BYPASS_PREVIEW_STARTED`: índice 20 ocupado, sucesor índice 21; yaw original y seleccionado −2,311786° |
| 69,300 s | ACK aplicado y `ROUTE_CHUNK_DISPATCHED` del índice 21 (sucesor), yaw −2,311786°, igual al original; espera steady 0,152 s |
| 71,439 s | `COLLISION_HOLD_RELEASED` |
| 71,442 s | `ROUTE_CHECKPOINT_SKIPPED` para índice 20 y `WAYPOINT_BYPASS_PREVIEW_ACCEPTED`, `path_healthy` |
| 95,400 s | siguiente despacho del índice 22, con checkpoint occurrence explícita |
| 149,634 s | despacho posterior de índices 23 y 24; el estado del servicio avanzó hasta el siguiente chunk y aumentó el contador de checkpoints |

`r3.log` conserva los snapshots de `GetPatrolMissionState` y
`GetRouteMissionState`; el contador de checkpoints sube mientras el índice 20
omitido queda sin acreditación. No se publicó un evento individual de llegada
por waypoint en esta corrida. La secuencia de siguientes chunks y los snapshots
del servicio son la evidencia de avance por los índices 21 y 22, no una
estimación a partir de la pose enviada.

El índice 20 se registró como omitido después de aceptar el preview; los
waypoints sintéticos aparecen en `synthetic_offsets` y no generan crédito de
checkpoint. La pose de robot se registró en cada evento de despacho. El
ejecutor no adelantó el índice ocupado ni contó el salto como llegada.

## Resultado de la patrulla completa

La patrulla arrancó desde el índice 19, recorrió el final de la ruta hasta el
índice 50 y continuó con `loop_iteration=1` para cerrar el tramo anterior al
punto de inicio. En esa vuelta alcanzó el índice 17 de nuevo y quedó en
`NEEDS_OPERATOR` por `PLANNER_U_TURN`; antes se registró
`candidate_invalid:clearance_degraded`. El estado del servicio al detener la
corrida fue `active=True`, `paused=False`, `reached_checkpoint_count=48` de 51,
con los puntos pendientes conservados. Por tanto, la patrulla no completó el
ciclo integral y esta corrida no es pase de regresión de navegación.

El controlador simulado sostuvo velocidad cero y freno al 100 % durante el
bloqueo. No se forzó un waypoint, no se deshabilitó el Collision Monitor ni se
acreditó la llegada al objetivo bloqueado. Se detuvo el contenedor después de
capturar el estado de bloqueo. Los registros finales muestran `cmd_vel_final`
a cero y ciclos del costmap todavía respondiendo; el bloqueo es de
admisión/navegación, no el timeout del ACK.

## Artefactos

- `dynamic_audit.log`: eventos de ruta, pose, LiDAR y muestreo directo del
  costmap.
- `nav.log`: trazas temporales `ACKCYCLE`, Nav2 y comandos del controlador.
- `r3.log`: estado de patrulla y contadores de checkpoints.
- `build.txt`, `launch.txt`: build y lanzamiento de la simulación.
- `obstacles.sh`: geometría de obstáculos usada en el contenedor temporal.

Los artefactos están fuera de Git en
`/tmp/salus-polo-ackcycle-debug-090cf51/trial/`. Esta evidencia de simulación
no valida ni autoriza el uso del Rover real.
