# Evidencia Gazebo — bypass anticipado del waypoint ocupado

Fecha: 2026-12-14. Rama: `agent/early-occupied-waypoint-bypass`.

## Corrida acotada con auditoría ROS

El contenedor `salus-polo-yaw-audit` se ejecutó con `--network none`,
`ROS_LOCALHOST_ONLY=1`, ROS domain 121 y el workspace montado de solo lectura.
La imagen Humble compiló 14 paquetes. El perfil privado de Polo y el mundo
georreferenciado no se agregan al repositorio. El registro completo queda en
`/tmp/salus-polo-yaw-audit.gXvtHs89/`.

Se consultaron los parámetros en el nodo simulado:

```text
ros2 param get /route_executor early_occupied_bypass
Boolean value is: True
ros2 param get /route_executor experimental_waypoint_occupancy_evidence
Boolean value is: True
```

Un suscriptor ROS separado guardó `/nav_command_server/events` y
`/route_executor/active_chunk_path`. Para la vuelta 0:

| Evento | Tiempo de simulación |
| --- | ---: |
| WP22 ocupado confirmado (índice 20) | 106,329 s |
| Inicio del bypass a WP23 (índice 21) | 106,422 s |
| Preferencia de ruta aplicada al despacho | 107,028 s (espera 0,200 s) |
| Hold de colisión liberado y WP22 omitido | 107,478 s |
| WP23 alcanzado (índice 21) | 130,497 s |
| WP24 alcanzado (índice 22) | 162,738 s |

El evento `WAYPOINT_BYPASS_PREVIEW_ACCEPTED` registró yaw original y elegido
de −3,130088° y `path_healthy`; el evento `ROUTE_CHUNK_DISPATCHED` confirmó ese
mismo yaw para el objetivo índice 21. La transición desde el comienzo hasta
la liberación tomó 1,055 s monotónicos. El índice 20 figura como omitido y no
como alcanzado. Los checkpoints siguientes se acreditaron normalmente.

## ACK y relojes

En una corrida previa, el historial registró `ROUTE_PREFERENCE_ACK_TIMEOUT`
en ROS 28,167 s, 1,950 s después de iniciar el tramo de bypass en ROS
26,217 s. Las marcas de pared aumentaron de 04:12:41.474 a 04:12:43.425 UTC
(1,951 s). No se observó pausa ni salto del reloj simulado que explique ese
caso: venció el límite de 1,5 s de `_steady_now` sin que la preferencia se
considerara aplicada. Esa corrida no validó la revisión y no se usó como pase.

En la nueva corrida auditada, la preferencia se aplicó en 0,200 s monotónicos
tras el inicio de transición, no hubo timeout y el ACK siguió siendo requisito
para el despacho. No se relajó la validación. `ros2 param get` confirmó ambos
parámetros de simulación habilitados. La corrida completa posterior también
terminó sin eventos `ROUTE_PREFERENCE_ACK_TIMEOUT`.

## Patrulla completa en simulación

Con el código de revisión actual, otra corrida inició antes del checkpoint 21
y ejecutó el circuito de 51 waypoints con los tres obstáculos estáticos del
perfil más una caja centrada en WP22. El perfil se corrigió para anclar el
inicio al segmento entrante del checkpoint 21; no se movieron los waypoints
ni se alteraron sus anclas. El ejecutor omitió el índice 20, alcanzó los
índices 21 y 22 y acreditó los 51 checkpoints del circuito antes de continuar
en la vuelta 1. Los registros muestran retorno al índice 19 y un nuevo bypass
del índice 20 en la siguiente vuelta. El contenedor se detuvo después de
completar el circuito y se conservaron sus logs en
`/tmp/salus-polo-final-waypoint22.hO1pCF77/`.

Esta corrida demuestra continuidad de la misión en una vuelta con obstáculos
estáticos, pero no constituye diez repeticiones, no mide todas las métricas de
aceptación y no valida un obstáculo que aparezca durante el rodeo. Tampoco
reproduce por separado las dos poses registradas en los incidentes. Las
corridas son evidencia de simulación; no son validación ni despliegue en Rover.

Se hizo además un intento con un bloque dinámico de 2 × 2 m creado en Gazebo
tras `WAYPOINT_BYPASS_PREVIEW_STARTED`, a 5 m de la pose medida en la línea al
nuevo objetivo del `active_chunk_path`. El servicio de creación devolvió
`data: true`. El ejecutor se pausó 1,833 s simulados después del inicio con
`ROUTE_PREFERENCE_ACK_TIMEOUT` antes de registrar aceptación/rechazo del plan;
la hora de pared transcurrida fue 1,950 s. Por ello no se afirma que el LiDAR
haya confirmado detección ni que se haya validado una replanificación con el
obstáculo dinámico. El hold y la pausa segura no se desactivaron. El registro
de este intento inconcluso queda en
`/tmp/salus-polo-dynamic2.XJJiEMDT/`. Un intento exploratorio previo calculó la
posición dinámica desde un índice incorrecto de `mission_path`; se excluye de
la evidencia funcional.

## Pendiente

- Reproducir las dos poses registradas por separado y caracterizar la salida
  con los datos de cada incidente.
- Repetir la inyección dinámica resolviendo el ACK de la capa de preferencia y
  confirmar la detección del obstáculo en costmap/LiDAR junto con la
  revalidación/retención del bypass.
- Ejecutar perturbaciones pequeñas de posición y yaw.
- Comparar V0–V4 diez veces en Gazebo por escenario, guardando pose, trayectoria,
  margen mínimo de huella, tiempos y resultado del verificador.
- Añadir visualizaciones de huella proyectada y margen mínimo a la comparación.
- Completar la regresión de recuperación, invalidación, localización y
  seguridad, y ejecutar la validación completa del workspace para el SHA final.
