# Evidencia Gazebo — bypass anticipado del waypoint ocupado

La repetición instrumentada de ACK y recorrido de patrulla se documenta por
separado en [auditoría ACK y recorrido Polo](early-occupied-waypoint-bypass-gazebo-ackcycle-run.md).
La consulta de parámetros y el análisis del timeout en un arranque nuevo se
registran en [verificación de configuración del 14/12](early-occupied-waypoint-bypass-gazebo-params-2026-12-14.md).
El intento de retirar el obstáculo durante el preview, que terminó sin poder
confirmar el despeje en el costmap, está en
[evidencia de invalidación](early-occupied-waypoint-bypass-gazebo-invalidation-run.md).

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
en ROS 28,167 s, 1,950 s después del evento de inicio de bypass en ROS
26,217 s. Las marcas de pared aumentaron de 04:12:41.474 a 04:12:43.425 UTC
(1,951 s). Una repetición instrumentada de `preference_path` y
`preference_applied` mostró el mismo patrón: se publicó la nueva referencia
del sucesor en ROS 44,154 s, pero no llegó una respuesta aplicada que
coincidiera con esa referencia antes de la pausa en ROS 45,702 s. El ACK que
sí se observó correspondía a la referencia anterior. El intervalo desde la
nueva publicación hasta la pausa fue 1,548 s tanto en reloj ROS como en pared;
es compatible con el límite de 1,5 s monotónicos y la frecuencia del timer, no
con un reloj simulado detenido o acelerado. La causa por la que la capa no
confirmó la nueva referencia en esas corridas todavía no está aislada. Esa
corrida no validó el bypass y no se usó como pase. El registro de tópicos
completo queda en `/tmp/salus-polo-ack-audit.nszLOTBw/`.

Para acotar el origen se compiló una copia diagnóstica temporal del plugin con
trazas de recepción, `updateBounds` y `updateCosts`, sin cambiar la lógica. En
la corrida sin RViz, el plugin recibió la ruta nueva (frame `map`, dos poses)
en ROS 36,138 s; no hay traza de `updateBounds` ni `updateCosts` para esa
referencia antes de la pausa en ROS 37,689 s. La referencia anterior sí había
llegado a `updateCosts` y producido ACK. Por tanto el fallo observado ocurre
antes de la publicación del ACK: el ciclo de la capa no procesó la referencia
nueva dentro del límite. Los logs no identifican por qué se interrumpió ese
ciclo. La copia diagnóstica y sus registros, fuera del repositorio, están en
`/tmp/salus-polo-layerdiag.sU4Pjd41/`.

En la nueva corrida auditada, el ACK para el despacho del chunk sucesor tardó
0,200 s monotónicos desde que se publicó ese chunk; no hubo timeout y el ACK
siguió siendo requisito. El evento llegó 0,606 s simulados después del inicio
de la transición y el hold se liberó 1,055 s después. No se relajó la
validación. `ros2 param get` confirmó ambos parámetros de simulación
habilitados. La corrida completa posterior también terminó sin eventos
`ROUTE_PREFERENCE_ACK_TIMEOUT`.

### Nueva reproducción de huella/margen offline

Se generó una vista SVG V1/V2 para ambas capturas de incidente, cada par sobre
la misma pose, objetivos, costmap y parámetros. La huella se proyecta a lo
largo del plan Smac; el contorno resaltado marca la pose de menor despeje. Se
midió el mayor crecimiento rectangular adicional de la huella hasta tocar una
celda letal, con muestreo de trayectoria a 5 cm y búsqueda binaria de 1 cm
aproximado sobre la cuadrícula de 25 cm:

| Captura emparejada | V1, yaw de aproximación | V2, yaw original del sucesor |
| --- | ---: | ---: |
| Vuelta 1 | 2,455 m | 2,197 m |
| Vuelta 2 | 1,898 m | 1,822 m |

La medición es geométrica sobre el costmap guardado; no equivale a distancia
continua exacta entre superficies ni a una prueba de colisión física. La
huella usa el rectángulo canónico de Nav2 con su padding efectivo de 5 cm. Los
mapas y la imagen permanecen fuera de Git, bajo
`analisis-polo-22/early-occupied-waypoint-bypass/V1-V2-footprint-margin.svg`.
Se puede regenerar con `tools/offline_smac_replay/render_footprint_margin.py`
indicando la ruta local privada a `analisis-polo-22`. El script verifica que
cada par use el mismo costmap y no copia coordenadas ni mapas al repositorio.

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

### Repetición dinámica auditada

El 14/12 se repitió el circuito desde la rama actual, sin RViz, con los
obstáculos habituales, una caja en WP22 y un bloque dinámico de 2 × 2 m
insertado 5 m por delante del sucesor desde la pose recibida en el momento de
`WAYPOINT_BYPASS_PREVIEW_STARTED`. Ambos parámetros del ejecutor devolvieron
`True`: `early_occupied_bypass` y
`experimental_waypoint_occupancy_evidence`.

La secuencia ROS fue: bypass iniciado en 102,558 s; el sucesor WP23 se despachó
en 103,164 s con yaw −3,130088° (igual al yaw original de WP23); Gazebo confirmó
la creación del bloque y `/scan` registró un retorno a 3,88 m, frente a 4,00 m
esperados, 0,078 s después. En 104,229 s la candidata directa se rechazó como
`candidate_invalid:clearance_degraded` y GridBased se aceptó como
`path_healthy`. El hold se liberó en 104,445 s y WP22 se omitió sin crédito en
104,448 s. El siguiente ciclo acreditó WP23 y WP24 normalmente; el ejecutor
continuó a WP25. No hubo `ROUTE_PREFERENCE_ACK_TIMEOUT` ni pausa por colisión.

El rechazo de clearance y la admisión GridBased muestran que la trayectoria
pasó por la validación dinámica con el costmap; el retorno LiDAR confirma que
la caja estaba visible para el sensor. El monitor de esta corrida no dejó una
muestra aislada del valor de la celda ocupada. Una repetición posterior sí
confirmó ocho celdas letales directamente; está documentada en el informe
separado de auditoría ACK enlazado arriba. Los registros completos y el cliente relanzado
tras estar listo `/bt_navigator/get_state` quedan en
`/tmp/salus-polo-dynamic-verified.b357b39/`. La primera ejecución del cliente
arrancó antes del servicio y terminó por timeout; no se usó como resultado.

### Perturbación pequeña de pose y yaw

Se ejecutó otra repetición con los obstáculos estáticos y el inicio desplazado
`+0,10 m` en X y `+1°` de yaw respecto del perfil nominal. El bypass inició en
24,150 s. `/route_executor/preference_applied` llegó 0,247 s después de la
publicación; a continuación `ROUTE_CHUNK_DISPATCHED` envió WP23 con yaw
−3,130088°, igual al yaw original de la ruta. El hold se liberó y WP22 se
registró omitido sin crédito; WP23 y WP24 se acreditaron, y la patrulla avanzó
al objetivo siguiente. No hubo `ROUTE_PREFERENCE_ACK_TIMEOUT`. Registros:
`/tmp/salus-polo-perturb-x0.10-yaw1.0-b357b39/`.

Esta repetición corrige el intento anterior, que había pausado durante el ACK.
Valida un punto perturbado; faltan más magnitudes/direcciones para acotar la
tolerancia y no equivale a diez ensayos.

## Pendiente

- La repetición instrumentada registrada en el archivo enlazado arriba confirmó
  el salto del índice 20 al 21 y avanzó hasta WP24. En el ciclo siguiente llegó
  al índice 17 y quedó en `NEEDS_OPERATOR` por `PLANNER_U_TURN`, conservando los
  puntos pendientes y el freno. No cuenta como pase integral de patrulla.
- El intento de invalidación retiró el modelo de Gazebo, pero el costmap siguió
  mostrando celdas letales y la ruta se pausó por `ROUTE_PREFERENCE_ACK_TIMEOUT`.
  Sigue pendiente comprobar la restauración del waypoint después del despeje.
- Reproducir las dos poses registradas por separado y caracterizar la salida
  con los datos de cada incidente.
- La captura de auditoría ACK enlazada arriba confirmó celdas letales
  directamente alrededor del bloque dinámico. Falta repetir esa captura y
  hacerlo desde ambas poses de incidente; una muestra aislada no da cobertura
  estadística.
- Ampliar la matriz de perturbaciones pequeñas de posición y yaw; una
  repetición con +0,10 m en X y +1° pasó y queda registrada arriba. El intento
  anterior que se pausó por ACK está en
  `/tmp/salus-polo-perturb-x-yaw.p7KxVbFC/`.
- Comparar V0–V4 diez veces en Gazebo por escenario, guardando pose, trayectoria,
  margen mínimo de huella, tiempos y resultado del verificador.
- Completar la regresión de recuperación, invalidación, localización y
  seguridad, y ejecutar la validación completa del workspace para el SHA final.
