# Reproducción Gazebo desde la segunda pose de incidente

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`, fuente
`3cc9670` (código de navegación idéntico a `7feaf1a`; el commit intermedio
solo añadió evidencia documental). `salus-polo-sim-case1-ext` compiló 14
paquetes desde el checkout de la rama montado en solo lectura, con
`--network none` y ROS domain 118. El Rover no se consultó ni se operó.

## Perfil y anclaje

La primera reproducción usó el perfil privado original de cuatro puntos. El
bypass de WP22 y la llegada a WP23 funcionaron, pero el cierre inmediato
provocó `PLANNER_U_TURN` antes de WP24; el robot estaba a 32,3 m del objetivo.
Esa corrida no acredita WP24 y sus logs se guardaron en
`/tmp/salus-polo-case1-exact-pose-2026-12-14/`.

Para la repetición válida se extendió una copia temporal del perfil con cuatro
puntos consecutivos de la ruta original, sin tocar `analisis-polo-22` ni los
archivos originales. La odometría inicial del contenedor fue
`(-0,0061, -0,0105)` m en `map`, yaw −93,5757°. `ROUTE_ANCHOR_SELECTED` eligió
el segmento `0 → 1`, entrada al waypoint ocupado; el despacho inicial registró
los índices `[1,2]`. No se alteró la pose para forzar la selección.

## Parámetros y recorrido

Las consultas efectivas dentro del nodo `/route_executor` devolvieron `True`
para `early_occupied_bypass`,
`experimental_waypoint_occupancy_evidence` y
`require_route_preference_ack`. El ACK se conservó obligatorio. Las esperas
steady registradas en `ROUTE_PREFERENCE_APPLIED` fueron 0,158 s, 0,223 s,
0,209 s y 0,335 s. No apareció `ROUTE_PREFERENCE_ACK_TIMEOUT`.

| Tiempo ROS | Resultado |
| ---: | --- |
| 89,568 s | Despacho inicial `[1,2]`, yaws −30,02564° y −4,38339° |
| 133,455 s | Preview de bypass de índice 1 (WP22) hacia índice 2 |
| 134,082 s | ACK aplicado; despacho solo del sucesor índice 2 con yaw −4,38339° |
| 135,372 s | Índice 1 omitido sin llegada acreditada; preview aceptado, `path_healthy` |
| 158,745 s | WP23 (índice 2) alcanzado por `nav2_succeeded` |
| 191,403 s | WP24 (índice 3) alcanzado por odometría fresca a 2,481939 m |
| 191,612 s | Siguiente checkpoint (índice 4) alcanzado; continuidad confirmada |

Se crearon cinco modelos del costmap de incidente y Gazebo confirmó cada uno;
el perfil también creó sus tres obstáculos estándar. El evento de ocupación
registró edad del costmap 0,063 s. No se conservó una captura LiDAR simultánea
con ese evento, así que no se cuenta como medición independiente del retorno
del sensor. El índice 1 aparece como `ROUTE_CHECKPOINT_SKIPPED` y no como
`ROUTE_CHECKPOINT_REACHED`; los puntos alcanzados después del bypass son los
índices 2, 3 y 4.

La combinación de yaw para WP23, omisión sin crédito y llegada a WP24 queda
reproducida desde esta segunda pose. El recorrido validado es local; no
constituye una patrulla completa ni reemplaza las repeticiones estadísticas
V0–V4.

## Artefactos

Corrida extendida: `/tmp/salus-polo-case1-extended-2026-12-14/` (`build.txt`,
`events-live.yaml`, `initial_odom.yaml`, `incident_spawn.log`, `r3_retry.log`,
`param_*.txt`, `launch.txt`). Perfil privado extendido:
`/tmp/salus-polo-exact-pose-repros-2026-12-14/1_confirma_0_extended/`.
Ambos contenedores de esta pose se detuvieron después de capturar el bloqueo
del perfil corto y el avance de la ruta extendida.
