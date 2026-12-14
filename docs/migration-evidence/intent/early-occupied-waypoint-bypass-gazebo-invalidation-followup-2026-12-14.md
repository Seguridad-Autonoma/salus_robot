# Revalidación de un waypoint ocupado en Gazebo

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`. Base `HEAD`
`aee6194019c6032a714f5c5ba2a4c6bd25080708` más los cambios locales de
`route_executor_node.py` descritos en esta revisión. El contenedor final se
construyó desde ese worktree de solo lectura con `salus-robot:humble-dev`,
`--network none`; el build de los 14 paquetes terminó correctamente. No hubo
acceso al Rover ni al servicio real.

## Auditoría del retiro de obstáculo

Los nueve intentos previos listados abajo enviaban `ignition.msgs.Entity` con
nombre, pero sin `type=MODEL`. El servicio podía responder `data: true` sin
quitar el modelo. En el intento intermedio a 4 m, el LiDAR siguió midiendo
2,64 m hasta que se envió el tipo correcto; `ign model --list` aún mostraba
`polo_waypoint22` tras la respuesta exitosa sin tipo. Al enviar
`type: MODEL`, el servicio respondió y el modelo desapareció de la lista. Por
tanto, los intentos anteriores no prueban despeje ni invalidación; sus tiempos
y decisiones se conservan solo como diagnóstico del harness.

| Artefactos anteriores | Revisión |
| --- | --- |
| `early-occupied-waypoint-bypass-gazebo-invalidation-run.md` | Request sin `type=MODEL`; `data: true` no prueba que la caja se retirara. ACK y persistencia de costmap quedan como observaciones inconclusas. |
| `invalidation-clean`, `invalidation-fast`, `invalidation-clearmap`, `invalidation-audited`, `invalidation-near-wp22`, `invalidation-near3m-wp22`, `invalidation-fastclient` | Excluidos como pruebas de retiro: el request omitía `type=MODEL`. El caso cercano también alcanzó estado terminal y el de auditoría con mezcla de ejecutores seguía excluido por instrumentación. |
| `/tmp/salus-polo.ocLgdNCN/` | Intento con spawn a 4 m, también con request sin tipo. Excluido: el modelo siguió presente y la carrera terminó en `WAYPOINT_BYPASS_GOAL_TERMINAL`. |

La solicitud corregida usa `ignition.msgs.Entity{name="polo_waypoint22",
type=MODEL}`. El cliente nativo ya conectado obtuvo respuesta en 0 ms. La prueba
final no llamó a ningún servicio de vaciado de costmap: `/scan_clean` pasó de
2,645 m a sin retorno y la costmap alrededor de WP22 pasó de 13 celdas letales a
cero por observación y ray tracing normales.

## Corrida corregida

La caja mide 2 × 2 × 2 m y está centrada en WP22. El Rover simulado arranca a
4 m de ese checkpoint, orientado hacia él. La ruta usa el fixture real de ocho
waypoints del ensayo, sin marcar llegadas ni suministrar la posición del
obstáculo al planificador. El auditor observó `/scan_clean`,
`/global_costmap/costmap_raw` y `/nav_command_server/events`.

Las tres consultas dentro del contenedor dieron `True`:
`early_occupied_bypass`, `experimental_waypoint_occupancy_evidence` y
`require_route_preference_ack`. El ACK siguió requerido.

| ROS simulado | Evidencia |
| ---: | --- |
| 48,573 s | `ROUTE_CHECKPOINT_OCCUPIED` para índice 1. |
| 48,771 s | `WAYPOINT_BYPASS_PREVIEW_STARTED`, sucesor índice 2; yaw original y seleccionado −4,3503296°. El preview comenzó 0,198 s ROS (0,192 s pared) después de la confirmación. |
| 48,900 s | `/scan_clean` quedó sin retorno; la muestra anterior, ROS 48,600 s, midió 2,645 m. El retiro tipado había respondido en 0 ms. |
| 49,257 s | Se despachó provisionalmente el sucesor `[2]`; preferencia aplicada con `waited_s=0,087`. |
| 49,599 s | La costmap alrededor de WP22 pasó de 13 celdas letales a cero sin clear manual. |
| 50,280 s | Detectado el despeje durante la validación: se canceló el objetivo provisional, se rearmó el hold y se despachó el tramo original `[1,2]`, con yaw `[-30,0256351°, -4,3503296°]`. Preferencia aplicada en `0,111 s`. |
| 50,871 s | Se liberó el hold después de validar el objetivo original y se publicó `WAYPOINT_BYPASS_PREVIEW_INVALIDATED` con `OCCUPANCY_CLEARED`. No hubo `ROUTE_CHECKPOINT_SKIPPED` ni `WAYPOINT_BYPASS_PREVIEW_ACCEPTED`. |
| 52,068 s | Índice 1 alcanzado por `fresh_odometry_radius`, distancia observada 2,431896 m. |
| 70,680 s | Índice 2 alcanzado por `nav2_succeeded` (WP23). |
| 102,969 s | Índice 3 alcanzado por `fresh_odometry_radius`, distancia 2,426541 m (WP24). |

El waypoint original no se saltó: se revalidó bajo hold y se acreditó solo al
observar llegada dentro del radio configurado. El primer objetivo al sucesor
se canceló antes de enviar el tramo original; no hubo dos objetivos activos ni
créditos duplicados. El yaw de WP23 en el tramo restaurado coincide con el
original. No apareció `ROUTE_PREFERENCE_ACK_TIMEOUT`.

El intervalo entre el preview y la invalidación fue 2,100 s tanto en reloj ROS
como en pared; es una prueba de restauración, no de un bypass aceptado. El ACK
reportó tiempos monotónicos de 0,087 s y 0,111 s en ambos despachos. No hubo
`ROUTE_PREFERENCE_ACK_TIMEOUT`; no se relajaron el verificador, la política de
ocupación ni el ACK.

La corrección conserva evidencia del checkpoint durante la validación del
sucesor, cancela ese objetivo al confirmar despeje, rearma el hold y despacha
el checkpoint original para la validación normal. Un último guard en el evento
de liberación detiene y pausa la misión si el despeje llega entre ticks.
Pruebas unitarias cubren la cancelación, el rearme y el despacho restaurado.

## Verificación de código

El build final compiló los paquetes hasta `salus_navigation` (4 paquetes) y
`colcon test --packages-select salus_navigation` pasó 461/461 pruebas. El build
de Gazebo compiló 14 paquetes y ejecutó el código de este worktree. No se hizo
commit, push ni despliegue.

## Artefactos privados

La corrida final sin clear manual está en `/tmp/salus-polo.JgQgKKFj/` e incluye
build, `invalidation_audit.log`, `r3.log`, `paths.log`, `spawn.log`,
`remove.log`, `fast_remove_model.cpp`, el cliente compilado, el auditor y las
consultas de parámetros. La repetición `/tmp/salus-polo.BHiZ3Rka/` hizo un
clear manual y solo queda como verificación auxiliar, no como evidencia de
despeje sensor-driven. La compilación y suite de navegación están en
`/tmp/salus-polo-bypass-retest-2026-12-14/`. Los contenedores de estas corridas
se detuvieron al terminar. Evidencia exclusivamente de simulación; no valida
hardware.
