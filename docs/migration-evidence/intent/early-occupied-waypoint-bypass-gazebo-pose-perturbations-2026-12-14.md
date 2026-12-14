# Repeticiones Gazebo con pequeñas perturbaciones de pose y yaw

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`. Las cuatro
repeticiones nuevas se compilaron desde `aee6194019c6032a714f5c5ba2a4c6bd25080708`
en `salus-robot:humble-dev`, con `--network none` y el workspace montado de
solo lectura. Cada build terminó con 14 paquetes. Los tres parámetros del
ejecutor fueron consultados en el contenedor simulado y devolvieron `True`:
`early_occupied_bypass`, `experimental_waypoint_occupancy_evidence` y
`require_route_preference_ack`. El ACK y el verificador siguieron activos.

Cada caso usó la misma ruta de ocho waypoints desde la segunda pose del
incidente, una caja de 2 × 2 m en Gazebo sobre WP22 y el LiDAR/costmap del
simulador. Los offsets describen la pose de spawn respecto de ese perfil; la
ruta y sus waypoints no se movieron. El anclaje/primer despacho incluyó WP22 y
WP23 en el orden `[1,2]` en todos los casos.

| Corrida | Offset X/Y | Offset yaw | Transición bypass | Resultado |
| --- | ---: | ---: | ---: | --- |
| `perturb-negx-negyaw` | −0,10 / 0,00 m | −1° | 2,225 s | WP22 omitido sin crédito; WP23 y WP24 alcanzados. Excede el objetivo de 2 s. |
| `perturb-posy-posyaw` | −0,10 / +0,10 m | +1° | 1,652 s | WP22 omitido sin crédito; WP23 y WP24 alcanzados. |
| `perturb-negy-negyaw` | −0,10 / +0,10 m | −1° | 0,997 s | WP22 omitido sin crédito; WP23 y WP24 alcanzados. |
| `perturb-yneg-yaw0` | 0,00 / −0,10 m | 0° | 1,255 s | WP22 omitido sin crédito; WP23 y WP24 alcanzados. |

En las cuatro repeticiones, `ROUTE_CHUNK_DISPATCHED` envió únicamente WP23
después del preview; el yaw seleccionado coincidió con el original. El hold se
liberó tras `ROUTE_PREFERENCE_APPLIED`; no se observó
`ROUTE_PREFERENCE_ACK_TIMEOUT`, doble despacho ni llegada acreditada a WP22.
WP23 y WP24 se acreditaron en la misma misión. La corrida previa con offset
`+0,10 m` en X y `+1°` de yaw también llegó a WP23/WP24 en 1,188 s de transición
y está registrada en
[`early-occupied-waypoint-bypass-gazebo-followup.md`](early-occupied-waypoint-bypass-gazebo-followup.md).

La muestra amplía la cobertura de perturbaciones pequeñas, pero no constituye
una búsqueda de tolerancia ni satisface el umbral de 2 s en todos los casos:
una de las cuatro repeticiones nuevas lo superó. La geometría del obstáculo y
el resto de los parámetros se mantuvieron constantes.

## Artefactos privados

- `/tmp/salus-polo-perturb-negx-negyaw-2026-12-14/`
- `/tmp/salus-polo-perturb-posy-posyaw-2026-12-14/`
- `/tmp/salus-polo-perturb-negy-negyaw-2026-12-14/`
- `/tmp/salus-polo-perturb-yneg-yaw0-2026-12-14/`
- `/tmp/salus-polo-perturb-x0.10-yaw1.0-b357b39/` (corrida previa)

Cada nueva carpeta conserva `event_audit.log`, `r3.log`, `nav.log`,
`build.txt`, `params.txt`, `spawn.log` y los archivos de ruta privados. No se
incluyen coordenadas de campo ni perfiles de patrulla en Git. Solo se hicieron
pruebas de simulación; no se consultó ni se operó el Rover real.
