# Salteo anticipado de waypoints ocupados — Polo, 13/12/2026

Última revisión y resultados de pérdida de pose y reemplazo en la [auditoría de entrega](polo-bypass-handoff.md). Los pendientes indicados debajo corresponden a las corridas previas.

## Hechos observados

- La nota de incidentes del 13/12/2026 identifica dos esperas para el waypoint
  22 de PatrullaSencillaPolo: 78 s desde su confirmación de ocupación en la
  primera vuelta y 54 s en la segunda. Nav2 terminó rechazando la planificación
  antes de que el ejecutor salteara al 23.
- `route_executor_node.py` ya observa el costmap global, exige observaciones
  letales consistentes durante al menos 1 s y publica
  `ROUTE_CHECKPOINT_OCCUPIED`. Sin embargo, antes del cambio, el inicio del
  bypass estaba limitado a `NO_VALID_PATH`, errores de trayectoria o ciertos
  errores de maniobra. La observación de ocupación por sí sola no iniciaba la
  transición.
- El bypass existente cancela el objetivo Nav2, solicita una retención en
  `nav_command_server`, envía el sucesor por `SetNavGoalLL` y espera la
  validación de trayectoria y el evento `COLLISION_HOLD_RELEASED` antes de
  registrar `ROUTE_CHECKPOINT_SKIPPED`. El punto omitido no recibe crédito.
- `bypass_checkpoint()` crea un chunk singleton para el siguiente waypoint
  original. Con la política `route_tangent`, `dispatch_yaws()` ajusta un primer
  objetivo singleton respecto al rumbo actual de aproximación. Por eso el yaw
  preparado del waypoint 23 (aprox. −4,37° en la entrada aportada) puede
  convertirse en el rumbo de aproximación (aprox. −93°). Los datos offline
  entregados muestran esa diferencia; todavía falta medir el envío corregido
  dentro de la reproducción de Smac.

## Cambio propuesto en esta rama

Cuando la evidencia de ocupación continúa vigente, el ejecutor inicia el mismo
flujo de cancelación y retención sin esperar un fallo de Nav2. El cálculo de un
plan provisional no se ejecuta en paralelo con una acción de navegación: se
usa una transición controlada para evitar competir por el servidor de
planificación. El sucesor pasa por el canal de navegación habitual y por sus
validaciones. El bypass conserva el yaw ya resuelto del sucesor original.

Se mantienen la elegibilidad actual, el margen de huella de 0,35 m, los mapas
letales sin celdas desconocidas, la frescura de pose/costmap, la política de
checkpoints, la retención de colisión y la admisión de maniobras.

## Evidencia local disponible

La reproducción original está en el directorio privado `analisis-polo-22/`.
Sus entradas registran los costmaps y los objetivos de ambas vueltas.
`tools/offline_smac_replay/` ejecuta
Smac en un contenedor sin red, sin sensores, controladores ni órdenes de
movimiento; por sí sola no reproduce la secuencia de Nav2 ni la física.

### Auditoría de la comparación offline

Se repitieron diez ensayos por vuelta de V0–V2 en el contenedor Humble
aislado. Cada terna usa el mismo costmap interno, la misma pose y la misma
configuración en la primera captura de solicitud disponible después de
confirmar la ocupación. V1 usa la orientación del salto observado más tarde
como hipótesis de comparación. V2 conserva la del tramo original.
Se contrastó la salida de Smac con PathHealthPolicy (horizonte habitual y
trayectoria completa) e inspect_maneuver. Las cifras de tiempo corresponden
a generación de trayectorias en PC, sin el controlador ni la espera de Nav2.

| Caso | Generados | Admitidos por ambas políticas | Mediana | P95 | Máximo |
| --- | ---: | ---: | ---: | ---: | ---: |
| V0, 22 y 23 | 0/20 | 0/20 | 4770 ms | 5216 ms | 5336 ms |
| V1, rumbo del salto | 20/20 | 20/20 | 47,73 ms | 61,17 ms | 64,40 ms |
| V2, rumbo original | 20/20 | 20/20 | 6,97 ms | 8,66 ms | 8,88 ms |
| V3, antes del 21, petición con 22 y 23 | 40/40 | 40/40 | 9,96 ms | 11,43 ms | 13,66 ms |
| V4, mapa posterior, dos orientaciones | 20/20 | 0/20 | 16,39 ms | 24,67 ms | 27,91 ms |

V3 representa dos aproximaciones por vuelta a costos de OccupancyGrid
(límites inferior y superior), aún sin ocupación confirmada. No demuestra
detección anticipada. V4 usa una sola captura posterior de la primera vuelta
y dos orientaciones. Todas las propuestas fallan por clearance_degraded.
No es una prueba dinámica ni una demostración de recuperación.

La comparación inicial mezclaba el instante de inicio en V0 y el instante
del salto en V1/V2. En esas capturas posteriores de V1, 10 de 20 planes
generados también incurren en PLANNER_U_TURN. Quedan los resultados originales
y la repetición corregida en el análisis privado, subdirectorio supervisor
(repeat.py, input.json, results.json, audit.py, verified.json, report.txt).
No se incluyen coordenadas ni mapas privados en Git.

El parámetro early_occupied_bypass es falso por defecto en el nodo. El launch
del ejecutor simulado lo habilita junto con la evidencia de ocupación cuando
esta se activa. Una observación vencida, desconocida o sin confirmación
suficiente no acredita que el punto se despejó. Durante cancelación y retención
se revisan nuevamente pose, entradas, identidad del checkpoint y mapa antes
del despacho. Si los datos son inválidos, el ejecutor pausa la transición.

La compilación completa del workspace terminó con 15 paquetes. La suite
completa registró 1.628 pruebas, cero errores, cero fallas y cinco omitidas;
después se añadieron escenarios de invalidación y la suite focalizada de
`salus_navigation` pasó 467/467 en el build más reciente. Las pruebas
auxiliares de herramientas pasaron y
`tools/test_smoke_harness.sh` terminó correctamente. `tools/validate_repository.py`
y `git diff --check` también pasaron. Los resultados nuevos están en
`/tmp/salus-polo-full-validation.veGYc1/`; build e instalación se escribieron
fuera del checkout, en un contenedor `--network none`.

## Evidencia Gazebo

La primera prueba acotada (antes de los cambios de revisión) ejercitó una
transición con caja estática, pero no valida el código revisado. Luego se hizo
una corrida de 51 waypoints desde el tramo entrante a WP21, con la caja de WP22
y tres obstáculos estáticos del perfil. El circuito acreditó sus 51 puntos,
continuó a la vuelta siguiente, volvió a alcanzar WP21 y volvió a iniciar el
bypass de WP22. Los detalles de esa corrida y de una repetición con suscriptor
ROS se registran por separado en
[`early-occupied-waypoint-bypass-gazebo-followup.md`](early-occupied-waypoint-bypass-gazebo-followup.md).

En la repetición auditada, el bypass empezó 93 ms simulados después de
confirmar la ocupación. El hold se liberó y el waypoint 22 se registró omitido
1,149 s simulados después de esa confirmación. El evento de aceptación indicó
`path_healthy`; el yaw del sucesor WP23 fue −3,130088° tanto en la aceptación
como en `ROUTE_CHUNK_DISPATCHED`. WP23 y WP24 se acreditaron en la misma
misión. Se consultaron en el nodo simulado ambos parámetros habilitados.

Una corrida previa a los cambios revisados terminó en
`ROUTE_PREFERENCE_ACK_TIMEOUT`. Sus relojes ROS y pared avanzaron 1,950 y
1,951 s respectivamente durante el vencimiento de 1,5 s monotónicos. La
preferencia no se marcó aplicada; no se desactivó el ACK ni se relajó la
validación. Esa corrida no cuenta como validación de la revisión. En las
corridas revisadas no ocurrió ese timeout.

El 14/12 se verificaron en un contenedor Gazebo nuevo y compilado desde el SHA
actual los parámetros `early_occupied_bypass=True`,
`experimental_waypoint_occupancy_evidence=True` y
`require_route_preference_ack=True`. La ruta avanzó parcialmente, sin alcanzar
el checkpoint ocupado ni activar el bypass. El análisis detallado de relojes y
el resultado de esa corrida quedan en
[`verificación de parámetros Gazebo`](early-occupied-waypoint-bypass-gazebo-params-2026-12-14.md).

Las dos poses de incidente tienen ahora corridas Gazebo del tramo local hasta
WP24. En ambas, el anclaje conservó la pose, WP22 quedó omitido sin
crédito, el ACK siguió habilitado y el yaw despachado a WP23 coincidió con el
original. Una de las corridas necesitó extender el fixture para evitar un
cierre de loop artificial antes de WP24. Esto no cubre una patrulla completa
ni pruebas Gazebo para cada escenario offline V0–V4. Los registros separados
son:

- [`reproducción desde pose exacta hasta WP24`](early-occupied-waypoint-bypass-gazebo-exact-pose-2026-12-14.md)
- [`reproducción desde la segunda pose hasta WP24`](early-occupied-waypoint-bypass-gazebo-case1-2026-12-14.md)
- [`repeticiones con perturbaciones pequeñas de pose/yaw`](early-occupied-waypoint-bypass-gazebo-pose-perturbations-2026-12-14.md)
- [`intento dinámico desde la primera pose exacta`](early-occupied-waypoint-bypass-gazebo-exact-dynamic-attempt-2026-12-14.md)
- [`obstáculo dinámico desde ambas poses exactas`](early-occupied-waypoint-bypass-gazebo-exact-dynamic-2026-12-14.md)
- [`auditoría de celdas 254 desde ambas poses exactas`](early-occupied-waypoint-bypass-gazebo-exact-dynamic-costmap-2026-12-14.md)
- [`restauración al despejar desde ambas poses exactas`](early-occupied-waypoint-bypass-gazebo-exact-clear-2026-12-14.md)
- [`corrida dinámica del build actual y ACK`](early-occupied-waypoint-bypass-gazebo-current-build-dynamic-2026-12-14.md)
- [`intento de lookahead en Gazebo`](early-occupied-waypoint-bypass-gazebo-lookahead-attempt-2026-12-14.md)
- [`lookahead dinámico inconcluso`](early-occupied-waypoint-bypass-gazebo-lookahead-dynamic-followup-2026-12-14.md)
- [`lookahead con costmap de 1 Hz`](early-occupied-waypoint-bypass-gazebo-lookahead-default-costmap-2026-12-14.md)
- [`ACK y revisión de relojes`](early-occupied-waypoint-bypass-ack-timing-followup-2026-12-14.md)
- [`cancelación durante preview`](early-occupied-waypoint-bypass-gazebo-cancel-preview-2026-12-14.md)

## Límites y validación pendiente

- El recorrido completo de 78 puntos produjo `ambiguous_forward_segments` en
  esta pose y fue excluido. La ruta reducida que ejercitó el bypass ancló en el
  segmento real de entrada a WP22. Falta reproducir la misión completa con una
  entrada válida y documentar ese rechazo del anclaje sin relajar el criterio
  que evita escoger un segmento ambiguo.
- La vuelta completa de simulación se hizo una vez. No sustituye las diez
  repeticiones por escenario ni prueba la ausencia de colisiones.
- Ambas poses exactas tienen reproducciones reducidas válidas hasta WP24. En
  una repetición por pose, el obstáculo dinámico se creó 5 m hacia el sucesor
  desde la pose medida; el LiDAR lo observó, WP22 quedó omitido sin crédito, y
  WP23/WP24 se alcanzaron. En la primera pose DirectCandidate se rechazó por
  `clearance_degraded` y GridBased fue aceptado; en la segunda DirectCandidate
  fue aceptado tras la inserción. El preview inició en 0,105–0,108 s, pero la
  transición completa tardó 3,069–3,522 s, fuera del objetivo de 2 s. En una
  repetición adicional por pose, `/global_costmap/costmap_raw` capturó 8 y 6
  celdas 254 a 0,631–0,642 s de la inserción; esas transiciones duraron
  2,967–3,023 s. Un intento anterior con
  fixture cruzado o con un action goal no activo se excluye; sus logs quedan en
  [`intento dinámico inconcluso`](early-occupied-waypoint-bypass-gazebo-exact-dynamic-attempt-2026-12-14.md).
  La repetición de invalidación con retiro `type=MODEL`
  corrigió el harness: `/scan_clean` quedó sin retorno, la costmap se despejó,
  el objetivo provisional se canceló y WP22 se revalidó bajo hold; la ruta
  avanzó a WP23 y WP24 sin saltear ni duplicar créditos. Los anteriores retiros
  que omitían `Entity.type` quedan excluidos. La nueva evidencia separa la
  lectura LiDAR y la costmap del evento de invalidación.
  Las perturbaciones tienen cuatro repeticiones adicionales con offsets de hasta
  0,10 m y ±1° de yaw, además del caso previo +0,10 m X/+1°. Tres de las nuevas
  quedaron por debajo de 2 s; una tardó 2,225 s. La muestra no define la
  tolerancia máxima ni acredita el objetivo de tiempo en todos los casos.
- La comparación V0–V4 se completó diez veces por escenario en la reproducción
  offline; no se requiere repetirla diez veces dentro de Gazebo. La vista offline
  de huella/margen V1/V2 ya está generada; sus métricas y reproducción se
  registran en
  [`early-occupied-waypoint-bypass-gazebo-followup.md`](early-occupied-waypoint-bypass-gazebo-followup.md).
- Debe verificarse la invalidación por cambio de misión/objetivo y pérdida de
  localización en Gazebo. La cancelación durante preview sí se ejercitó: el
  servicio devolvió `ok`, Nav2 canceló su objetivo y se solicitó freno completo,
  sin aceptar la candidata ni acreditar checkpoints. Si la ocupación desaparece antes de terminar la
  transición, se restaura el objetivo original; con hold activo, ese objetivo
  debe superar la misma validación antes de liberar el movimiento.
- La auditoría de nueve intentos previos encontró que el request Gazebo omitía
  `Entity.type=MODEL`; sus respuestas `data: true` no demostraban retiro y no
  cuentan como prueba de invalidación. Con el request corregido, una corrida
  controlada desde 4 m sí retiró el modelo, despejó la costmap y produjo
  `WAYPOINT_BYPASS_PREVIEW_INVALIDATED`; se revalidó y alcanzó WP22, WP23 y
  WP24. La protección ante clear durante la validación ya tiene prueba unitaria
  y evidencia Gazebo. La restauración se reprodujo desde ambas poses exactas:
  la costmap llegó a cero celdas letales/desconocidas, WP22 se revalidó y alcanzó,
  y WP23/WP24 continuaron sin skip. Pruebas unitarias cubren además reemplazo de
  misión, respuesta tardía, pérdida de pose y cancelación. Falta ejercitar el
  cambio de misión y la pérdida de localización en una corrida Gazebo si se
  requiere evidencia extremo a extremo. La cancelación durante preview se
  documenta por separado. Evidencia en
  [`restauración exacta`](early-occupied-waypoint-bypass-gazebo-exact-clear-2026-12-14.md),
  [`seguimiento Gazebo de invalidación`](early-occupied-waypoint-bypass-gazebo-invalidation-followup-2026-12-14.md)
  y en el [`primer intento`](early-occupied-waypoint-bypass-gazebo-invalidation-run.md).
- El build actual repitió el anclaje reducido con el obstáculo dinámico y los
  parámetros consultados dentro del contenedor. El ACK obligatorio fue
  confirmado; el yaw −4,378067° se despachó y WP23/WP24 se alcanzaron sin
  acreditar WP22. La transición duró 3,574 s. No ocurrió un timeout; la razón
  ROS/pared de 0,9986 no sugiere una anomalía del reloj simulado. El timeout
  intermitente no se reprodujo y se conserva sin cambios el ACK basado en reloj
  monotónico. Para Fase C, una corrida aislada con el costmap normal de 1 Hz
  detectó WP2 por LiDAR y dos mapas letales separados por 1,347 s mientras WP1
  seguía activo; `ROUTE_LOOKAHEAD_CHECKPOINT_OCCUPIED` seleccionó WP3 como
  candidato diagnóstico. El candidato no se despachó ni se acreditaron puntos;
  esta evidencia valida observación/selección, no una ejecución anticipada.
  Otras corridas de lookahead sin evidencia suficiente permanecen excluidas.
  Ver [`lookahead a 1 Hz`](early-occupied-waypoint-bypass-gazebo-lookahead-default-costmap-2026-12-14.md)
  y [`auditoría del ACK`](early-occupied-waypoint-bypass-ack-timing-followup-2026-12-14.md).
- No se ejecutó ni se ejecutará un launch real, una misión real, acceso de
  escritura a la Jetson ni despliegue desde esta tarea. La validación pendiente
  es exclusivamente de reproducción offline y simulación.

## Retorno al tramo pendiente del 18/12/2026

En el ensayo de WP36 con 45946eb se canceló el sucesor antes de liberar
el movimiento. El ejecutor volvió a pedir tres poses, incluida WP35 ya
acreditada. El primer plan volvió a 0,15 m del inicio del recorrido y se
rechazó por giro en U. La traza no permite reconstruir las celdas que
motivaron la cancelación. En el control con recinto cerrado se agotaron
tres reintentos sin acreditar WP36. Se observaron consignas positivas
durante unos 2,4 s después de la detención física simulada.

La restauración ahora usa el mismo sufijo pendiente que la recuperación.
La regresión en test_blocked_waypoint.py fallaba en dos casos antes del
cambio. Comprueba el cruce de vuelta, créditos ajenos, el orden de los
objetivos y la guía fuera de tolerancia. Se conserva el requisito de mapa
libre reciente para autorizar el retorno. Falta observar la reversión en
Gazebo con el cambio y determinar por qué se perdió la confirmación.

## Confirmación con una sola celda del 18/12/2026

En f3552b7 un reintento ya había reducido el tramo a WP36 antes del
desvío. El retorno mantuvo un único objetivo. No se reprodujo la
restauración de tres poses. Hubo 23 rechazos por giro en U y 44 por
margen insuficiente en toda la ejecución. WP37 quedó pendiente.

Al reconstruir la huella con la posición redondeada del objetivo se
observó una celda letal a 77,400, 78,045 y 78,705 s. El mapa de 79,296 s
ya no la incluía. Durante los siguientes 55 mapas contando ese primero
no hubo celdas letales dentro de la huella ampliada. Sí había retornos
cercanos y costos de inflación. El intervalo máximo de los 1125 barridos
fue de 102 ms. Una retención temporal de la evidencia no resuelve esa
ausencia sostenida.

Se pospone solo el inicio del desvío anticipado cuando la primera
confirmación depende de una sola celda letal. Se requiere confirmación
en un mapa posterior. No se prolonga la autorización ni se cambian las
condiciones de detección, los márgenes o la validación de trayectorias.
La reproducción de los 176 mapas conserva el aviso y suprime la
cancelación transitoria. Falta validar continuidad en Gazebo. Se completó
también el doble de prueba de restauración con el registro de créditos.

## Desvío ya adoptado · 18/12/2026

En 9903c24 se esperó la cuarta observación de una sola celda letal.
El mapa se despejó antes de despachar al sucesor. Se reenvió WP36 y
se solicitó intervención a 79,410 s. Hubo un rechazo por giro en U y
14 por separación insuficiente. La suite terminó con 1943 pruebas,
7 omitidas y ningún fallo. El ensayo no comprobó qué sucede al
despejarse el objetivo después de adoptar una alternativa.

En simulación se ensaya conservar el sucesor bajo retención si se
despeja un punto normal de patrulla. Se correlacionan el sello del
plan adoptado por el controlador y el destino admitido por path_health
después del despacho. Se comprueba la vigencia del objetivo, los datos
y la evaluación favorable en cada permiso y en la entrega. El permiso
vence como máximo al cumplirse 500 ms de esa evaluación en tiempo ROS.
La llegada al punto original se decide con TransitVisit y odometría.
Un plan provisional sin adopción mantiene el comportamiento anterior.
La prueba dirigida retira un obstáculo simulado al adoptar el desvío.
Si la liberación precede al despeje del mapa, el resultado no prueba
la rama nueva. El lanzamiento real queda sin cambios.

## Consulta anticipada en simulación · 18/12/2026

En 4621a19, la primera señal far_obstacle_persistent apareció a 13,59 m
del punto con 10 Hz y a 13,87 m con 20 Hz. Cuando el ejecutor pidió la
alternativa por NO_VALID_PATH quedaban 3,94 y 3,95 m respectivamente.

Sobre las dos capturas se probaron dos curvas laterales completas hacia
el sucesor. Se usaron posiciones redondeadas de Nav2 y dos aproximaciones
de la orientación terminal, saliente y tangente. Las curvas tempranas
pasaron la evaluación geométrica y de maniobras en los mapas guardados,
con costo máximo 96. En las poses tardías se descartaron por radio. Es
una hipótesis sobre un mapa parcial, sin garantía de seguimiento.

El ensayo de Gazebo usa exclusivamente EvaluatePathHealth.PROBE con el
destino y yaw preparados. El servicio evalúa el camino completo sin
publicar una nueva evaluación activa. Las curvas son hipótesis geométricas
para tramos largos, sin permiso de ejecución. El desplazamiento lateral
de 3,4 m y el radio mínimo de 4 m corresponden al ensayo. El aviso se
consume una vez por ocurrencia. Los resultados solo se registran en el log
y nunca se despachan, aunque el plan pase las comprobaciones.

## Adopción anticipada en Gazebo · 18/12/2026

En e043744 el verificador respondió path_healthy en ambos lados a 13,97 m
de WP36. Las respuestas tardaron 62 y 101 ms de pared, con radios estimados
de 8,21 y 7,78 m. El modo PROBE devolvía estado y causa sin copiar las
mediciones, de modo que los ceros del registro no eran mediciones. La
reproducción sobre el mapa anterior a la alerta, con posiciones redondeadas
y orientación 148,37°, produjo 522 y 523 muestras con máximo 96. En modo
observación se intentó el desvío a 3,94 m y se solicitó intervención.

La opción adicional de simulación permite usar la primera respuesta
favorable vigente como referencia de planificación. Se envía primero la
curva de mayor radio. Se comprueban la ocurrencia, el sucesor, la alerta
vigente, los datos, el desplazamiento desde la consulta y la presencia de
una celda letal en la aproximación final. Se conservan la cancelación y la
retención de tránsito, el acuse del mapa para esa referencia, el nuevo plan
de Nav2 y las verificaciones de rearranque. El modo PROBE informa ahora la
hora de evaluación y las métricas sin publicar sobre la ruta activa.
La curva es una preferencia, no una orden para el controlador. El ensayo
debe comparar el plan adoptado y el recorrido físico con la referencia,
además de verificar liberación, paso por el punto original y llegada al
sucesor. El resultado no está validado en hardware.

### WP36 · Gazebo 20 Hz · 31a2957

A los 61,59 s se eligió el desvío izquierdo a 13,62 m. La cancelación
se confirmó a los 61,773 s. A los 62,403 s el mapa de 61,362 s ya tenía
1,041 s y se rechazó la transición por WAYPOINT_OCCUPANCY_UNCONFIRMED.
El siguiente mapa llegó a los 62,622 s. No se publicó el desvío ni hubo
plan de Nav2 hacia WP37. La caja seguía presente.

Para la referencia experimental durante cancelación o retención, esperar
una actualización dentro del plazo original de la fase. Exigir edad menor
a un segundo en ambos relojes antes de avanzar. Mantener los controles de
pose, objetivo, entradas, ACK y permiso. Si vence el plazo, bloquear.
Repetir el mismo escenario antes de evaluar el seguimiento del desvío.

### Gazebo WP36 · replanificación al bloquear el rearranque

En 85e5c76 con obstáculo persistente se llegó a WP37 en los cuatro
recorridos completos. Una retención por zona lenta duró hasta que Nav2
detectó falta de progreso. La parada física fue de 7,602 s. Las tres
repeticiones no activaron esa retención. Los cortes breves de la segunda
repetición se contabilizan aparte.

Objetivo exclusivo de Polo en Gazebo. Pedir un plan posterior al bloqueo
una vez al entrar en retención, incluso por pérdida de barrido. El ciclo
ACTIVE debe solicitarlo sin esperar el fallo de progreso. Mantener los
controles del permiso, el freno y el mínimo de 1,2 m/s. Una llegada sin
retención no demuestra una mejora de latencia.

### Consolidación de Polo para una vuelta completa

Activar en el perfil consolidado de Gazebo la búsqueda, adopción y retención
del desvío validado. Al quedar detenido por una reducción inferior a la
velocidad mínima, pedir un nuevo plan una vez por transición. Esta señal
solo invalida planes anteriores. Mantener las cuatro zonas de Nav2, sin
reconstruir velocidades a partir de la orden segura. Acortar solo la primera
espera por separación degradada sin colisión. Conservar los demás plazos y
la validación de datos. Comprobar el cierre después del último checkpoint.

## Perfil compartido de patrulla · 18/12/2026

Separar la selección de recuperación del reloj. El perfil real requiere
activación explícita, guarda GNSS activa, confirmación de la preferencia,
ocupación temprana y retención y validación de rearranque. Conservar
la cancelación, el límite temporal del permiso, las cuatro zonas de Nav2,
los límites de separación y los tiempos de frescura. Enviar una referencia
al planificador nunca autoriza al controlador a mover el vehículo.
Probar ambos relojes y la configuración incompleta. Reproducir en ARM64
mapa y odometría de la aproximación con ROS aislado y sin actuadores.
El paso por un punto solo se acredita con odometría. La prueba física
de maniobra y frenado queda pendiente.
