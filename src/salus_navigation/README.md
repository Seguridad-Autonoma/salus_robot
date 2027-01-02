# salus_navigation

El watchdog manual identifica su parada en `/cmd_vel_final` con
`SOURCE_SAFETY` y velocidad cero. Conserva freno completo si la última
orden pedía freno. Así se distingue un mando vencido de la liberación
voluntaria de Cockpit. Ver [ADR 0022](../../docs/decisions/0022-manual-service-brake.md).

La observabilidad espacial tiene su contrato y límites definidos en el ADR
0004. `nav_snapshot_server` genera bajo demanda PNGs deterministas de costmaps,
keepout, footprint, zonas de colisión, `/scan_clean` y plan, sin ser dueño de
WebSocket, rosbag ni telemetría compacta. El renderizador conserva el gris de
las celdas desconocidas y limita la mezcla de zonas vectoriales al rectángulo
que incluye todos los píxeles cubiertos, también los bordes suavizados.
Ver la [comparación de CPU y equivalencia de imágenes](../../docs/OPTIMIZACIONES_JETSON.md#coste-de-las-instantáneas-en-pc).

Responsabilidad: navegación segura, Nav2 y zonas no-go. El corte actual ofrece
goals LL escalares, chunks LL multi-pose, rutas abiertas/circulares y zonas dinámicas GeoJSON; el
runtime real también compone las APIs de rutas y patrol/HOME sin crear otra
autoridad de velocidad.

- API de zonas: `/zones_manager/set_geojson`, `/zones_manager/get_state` y
  `/zones_manager/reload_from_disk`.
- Las zonas se convierten con `/fromLL` y publican
  `/zones_manager/projected_keepouts` como estado vectorial revisionado,
  reliable y transient-local. Los datos operativos persisten en `runtime/zones/`
  y no se versionan; no se genera una máscara global PGM.
- API de rutas: `/route_executor/set_route_mission_ll`,
  `/route_executor/cancel_route_mission` y `/route_executor/get_route_mission_state`.
### Contratos de despacho y llegada

- El ejecutor convierte la ruta a coordenadas de mapa al prepararla. Nav2
  recibe esas mismas coordenadas y el ejecutor verifica la llegada contra el
  mismo punto. La tolerancia terminal sigue siendo de 2,5 m. Las metas GPS
  que llegan sin posiciones preparadas se convierten en el servidor.
- Un waypoint inicial automático, sin acción y dentro de tolerancia se
  acredita con odometría fresca antes del despacho. La misión conserva la
  evidencia de llegada y el siguiente objetivo pendiente.
- Si Nav2 anuncia éxito con la pose vencida, el ejecutor espera hasta dos
  segundos por una muestra fresca. Si no llega, pausa la ruta. Si llega
  fuera de tolerancia, se evalúa la recuperación.
- Las pruebas habituales aíslan el despacho, la llegada y el rumbo de
  arranque. En el perfil de simulación con rumbo externo, la referencia
  absoluta proviene de Gazebo. Una vuelta completa de PatrullaSencillaPolo
  se reserva para investigaciones puntuales.

- Al iniciar un loop nuevo, `route_executor` usa posición y yaw disponibles de
  `/odometry/global` (muestra reciente según `route_progress_pose_max_age_s`,
  0,5 s por defecto) para elegir un tramo cercano cuyo avance concuerde con el
  rumbo del robot. Publica `ROUTE_ANCHOR_SELECTED` por el `NavEvent` existente,
  con segmento, anchor, distancia lateral, proyección, diferencia angular y
  candidatos. Si no hay orientación válida, tramo dentro de
  `route_segment_start_tolerance_m` (5 m por defecto), o una elección única,
  publica `ROUTE_ANCHOR_REJECTED` y no activa ni despacha la misión loop. Las
  rutas abiertas mantienen su selección existente.
- La aceptación de una solicitud de ruta incluye un `preparation_id`.
  El estado de rutas expone ese identificador y `preparation_rejection` para
  correlacionar los rechazos asíncronos con el envío del operador. El canal
  `NavEvent` comunica el resultado al completarse la preparación, con el mismo
  identificador.
- Los checkpoints sin yaw manual siguen por defecto la tangente de la curva,
  también en Patrol/HOME. El gateway de Cockpit puede enviar
  `auto_yaw_policy=route_tangent` explícitamente; `legacy` solicita el cálculo
  anterior. En un primer checkpoint automático intermedio, la bisectriz se
  compara con el rumbo robot→checkpoint: sólo una diferencia mayor de 60°
  sustituye la bisectriz por ese rumbo de aproximación. Esta referencia se
  aplica cuando la aproximación difiere como máximo 60° del rumbo del robot;
  una entrada lateral más cerrada mantiene la protección anterior. El
  singleton conserva
  la referencia a la orientación actual del robot, también usada como fallback
  si falta una aproximación geométrica válida. Los siguientes checkpoints
  conservan la bisectriz. Los yaws manuales siempre prevalecen.
- En bucles con `preview_patrol_entry` (perfil `r3`) y tangentes automáticas,
  el ejecutor puede consultar un rumbo alternativo para un punto normal.
  En el reintento por `candidate_invalid:clearance_degraded` de un solo
  checkpoint prueba el arco hacia el siguiente punto normal. En una entrada
  lateral a un tramo múltiple prueba la tangente original si la regla de 60°
  la sustituyó por el rumbo del robot. La tangente pertenece a la ruta y
  sigue siendo válida durante la frenada. Solo la entrada obligatoria y el
  arco de reintento exigen no superar 25 cm de desplazamiento ni 5° de giro
  durante la consulta. Siempre se exige posición reciente y rumbo disponible.
  Se excluyen los desvíos en curso.
  Se hace como máximo una consulta adicional por envío. Se comprueba el tramo
  completo con `GridBased` y `/path_health/evaluate` en modo `PROBE`. Ante un
  rechazo se mantiene la consigna habitual. El camino consultado nunca se
  ejecuta directamente. Nav2 vuelve a planificar y validar, con los mismos
  puntos, tolerancias de llegada y presupuesto de reintentos. Los eventos
  `ROUTE_ENTRY_PLAN_SELECTED` y `ROUTE_ENTRY_PLAN_REJECTED` registran la decisión.
- `/goal_pose` es entrada pública exclusiva de `nav_command_server`. El
  listener directo de RViz que Nav2 crea por defecto se remapea a
  `/nav2/internal_goal_pose`, sin productor SALUS; así una publicación no
  genera dos goals ni saltea el arbitraje. Los cores real y sim comparten
  esta frontera, verificada en el grafo por el test real de PC y el smoke.
- Recuperación de rutas bloqueadas mediante una política pura con espera por
  datos, cooldown, limpieza de costmaps y límite de intentos observable en los
  campos `blocked_*`. El retry conserva el sufijo del chunk activo posterior a
  checkpoints acreditados consecutivamente, incluso al cruzar el cierre de
  un loop; la proximidad no acredita checkpoints originales.
  Al reintentar o restaurar un tramo tras un desvío, una pose fresca
  permite retirar guías sintéticas ya superadas sobre una recta, hasta
  el primer checkpoint. Ver [casos del punto 38](../../docs/migration-evidence/intent/polo-point38-blockages.md).
  Ante `candidate_invalid:clearance_degraded`, un reintento con pose fresca
  puede omitir el primer subobjetivo generado si el siguiente es un checkpoint
  original. Conserva ese checkpoint y todas las metas posteriores. Usa el
  presupuesto habitual de tres intentos, conserva el costmap y exige un plan
  validado antes de dar por recuperada la navegación.
  En el perfil real y en la simulación con retención de colisión, el
  controlador debe haber adoptado un plan posterior al despacho del reintento.
  La evaluación favorable debe tener un sello igual o posterior al del plan.
  Esto evita anunciar recuperación al reevaluar el camino anterior durante
  una limpieza del mapa. La simulación básica carece de este observador.
  Si Nav2 aborta después de que `planner_server` informó que no pudo crear un
  plan para ese goal, `failure_code=NO_VALID_PATH` identifica ese diagnóstico
  y `blocked_reason_text` indica al operador que revise el camino. Un aborto
  genérico conserva `NAV_ABORTED` sin atribuirlo a un obstáculo. Al agotar los
  intentos (`NEEDS_OPERATOR`), se puede aplicar otro perfil antes de enviar
  una ruta nueva; la misión no se reanuda sola.
  `./tools/smoke_route_recovery_sim.sh` inyecta un STOP sim después de
  progreso acreditado y registra el plan, la odometría y el comando final
  durante el retry y cancelación.
  La preparación LL es asíncrona y atómica; el ejecutor no publica velocidad
  ni invoca Nav2 directamente. Normalmente el chunk termina en el siguiente
  checkpoint. Si una pose queda fuera del horizonte radial de navegación,
  termina en la última pose alcanzable, que puede ser un sintético, y continúa luego
  hasta el checkpoint real. `nav_goal_horizon_m` es `float`, default `120.0 m`,
  rango finito `(0, +inf)`: limita la distancia de todas las poses del pedido
  desde el robot al despacharlo. El costmap global actual mide 300×300 m y
  deja así 30 m de margen. Si la primera pose pendiente ya está fuera se pausa con
  `ROUTE_GOAL_HORIZON_UNREACHABLE`. La expansión descarta sintéticos situados
  a menos de medio `leg_spacing_m` del checkpoint siguiente para evitar metas
  casi coincidentes con yaws diferentes. El chunk se despacha por
  `nav_command_server`: una pose usa `NavigateToPose` y varias usan
  `NavigateThroughPoses`. Sólo los checkpoints originales incrementan el
  progreso de misión o ejecutan acciones; un sintético terminal no acredita
  un checkpoint.
- En `adaptive_dense` con tangentes automáticas, dos tramos consecutivos
  que empiezan con guías y terminan en un único checkpoint normal pueden
  viajar en una misma acción. La recta debe avanzar sin retroceso y con
  desviación lateral de hasta 5 cm desde el predecesor. La unión respeta
  `chunk_span_m`, `chunk_max_waypoints` y el horizonte radial completo.
  Se conserva el final del segundo tramo. La odometría debe confirmar
  el primero. Se excluyen acciones, roles especiales, yaw obligatorio y
  cruces del cierre de vuelta. Ver [pruebas y límites](../../docs/migration-evidence/intent/straight-route-pairs.md).
- En simulación, `SALUS_SIM_ROLLING_HORIZON=true` permite que una acción
  atraviese curvas y el cierre de vuelta. Cada solicitud deslizante incluye
  hasta cinco poses dentro de 120 m. El modo está desactivado por defecto.
  La protección de odometría de simulación queda activa con ambos modos.
  El perfil real selecciona por defecto el mismo árbol con reloj de sistema
  y servicio independiente. Se desactiva con `SALUS_REAL_ROLLING_HORIZON=false`
  en el servicio o `real_rolling_horizon:=false` en el lanzamiento directo.
  Su uso en hardware queda pendiente de validación.
  Ver [condiciones, seguridad y evidencia](../../docs/migration-evidence/intent/rolling-horizon-sim.md).
- La capa de preferencia del costmap usa el chunk activo y su predecesor
  inmediato como referencia. Así distingue los tramos de ida y vuelta aun
  cuando sean paralelos. El costo favorece el corredor y permite rodeos
  cuando el camino directo está ocupado.
- En una transición sin freno de llegada, el árbitro publica la
  telemetría terminal de Nav2 al recibir el éxito. El ejecutor puede
  preparar el tramo siguiente en ese momento y la frecuencia de
  telemetría periódica se conserva para los demás estados.
- Cuando la navegación real habilita la preferencia, el ejecutor publica
  el trazado del tramo nuevo al despacharlo y espera que el costmap
  confirme haberlo aplicado. La confirmación debe corresponder a los
  mismos puntos y a la publicación vigente. La espera máxima es de 1,5 s
  de reloj monotónico. Al vencer, la ruta queda en pausa con
  `ROUTE_PREFERENCE_ACK_TIMEOUT`. El paso de un tramo al siguiente
  conserva la política de frenado existente. En simulación con la capa
  configurada, usar `require_route_preference_ack:=true`.
- En el perfil `r3`, la vista previa de entrada prueba distintos rumbos
  para el primer checkpoint automático cercano de la patrulla. Si todos
  generan un bucle o giro en U, y ese checkpoint es opcional y la pose
  está dentro del corredor de reincorporación, se puede probar una vez
  el sufijo hacia delante. Los checkpoints con acciones, roles especiales
  o rumbo explícito quedan protegidos. La admisión verifica maniobra,
  objetivo terminal y vigencia de la pose inicial. Si no hay un plan
  admisible, la misión queda en pausa antes del despacho.
- **Empalme recto al reincorporarse.** En esa alternativa, la referencia
  parte de la pose inicial validada y empalma con el tramo de salida
  12 m por delante del punto omitido o de la proyección de Rover, si ya
  avanzó más allá de ese punto. En tramos más cortos, el empalme acaba
  en el siguiente punto. Geométricamente sólo cambia la referencia de
  preferencia para la vista previa y ese chunk. El pedido a Nav2 conserva
  las visitas restantes y el destino terminal. Al pasar al siguiente
  chunk se vuelve a usar su predecesor. El punto omitido queda registrado
  como `ROUTE_CHECKPOINT_SKIPPED` con motivo `PLANNER_FORWARD_REJOIN`.
- Con `early_occupied_bypass` y `experimental_waypoint_occupancy_evidence` activos, una ocupación letal
  confirmada durante al menos 1 s en un checkpoint normal puede iniciar el
  bypass antes de que Nav2 agote sus reintentos. Si la confirmación depende
  de una sola celda letal, la cancelación espera otra observación confirmada
  con sello posterior. El aviso de ocupación es inmediato al confirmar.
  El ejecutor cancela el objetivo activo, solicita la retención de colisión
  y valida el tramo desde el siguiente checkpoint. Ante ocupación anticipada
  confirmada, conserva los objetivos posteriores de la misma ventana dentro
  del horizonte actual. El sucesor normal pasa a verificarse por odometría
  cuando queda en el interior. Si el tramo ya terminaba o hay un sucesor
  protegido, se mantiene el objetivo único. La recuperación por tránsito
  conserva su alcance anterior. Si la ocupación se despeja mientras valida ese
  sucesor, cancela el objetivo provisional, rearma el hold y revalida el
  checkpoint original antes de liberar el movimiento. Al restaurar el tramo
  conserva los créditos de la misma misión y vuelta. Omite las guías ya
  superadas solo si la pose reciente y la proyección lo permiten.
  En el ensayo de simulación con `SALUS_SIM_KEEP_SUCCESSOR=true`, el
  ejecutor conserva el sucesor si el controlador ya adoptó el plan admitido
  para ese destino y la evaluación sigue vigente y favorable. La opción
  está desactivada por defecto.
  En patrulla coordinada, el árbol directo de varias poses puede terminar la
  planificación tras dos fallos consecutivos de ambos planificadores para el
  mismo tramo con limpieza intermedia. El ejecutor debe confirmar reposo
  (<0,05 m/s), datos vigentes y obstrucción persistente de la aproximación
  a un checkpoint elegible a 18 m o menos. Una sospecha de ocupación del
  propio punto o un reintento de recuperación mantienen el presupuesto normal.
  Al abortar se descarta la evidencia previa. El desvío por aproximación
  requiere nuevas observaciones y validación del sucesor bajo freno.
  En un desvío de tránsito, la visita al punto original se resuelve cuando
  la odometría fresca posterior a la liberación confirma el paso por su radio.
  Desde entonces se puede evaluar otro desvío con los controles habituales.
  Si falta esa evidencia, el ejecutor mantiene pendiente la visita e impide
  encadenar desvíos hasta acreditar el sucesor y registrar la omisión.
  El desvío por ocupación mantiene el yaw ya resuelto del sucesor y
  no acredita por sí solo el punto ocupado.
  El servicio real usa por defecto `early_occupied_bypass:=true` junto con
  `experimental_waypoint_occupancy_evidence:=true`. Un valor explícito
  `SALUS_EARLY_OCCUPIED_BYPASS=false` desactiva el salto anticipado.
  El nodo aislado y la simulación mantienen sus valores previos. Ver la
  [guía de campo](../../docs/runbooks/real-mvp.md#continuidad-d-en-el-robot).
- Con ambos parámetros activos, antes de enviar un checkpoint elegible a
  distancia de marcado del LiDAR (`checkpoint_refresh_range_m`, 15 m por
  defecto), se espera un mapa tomado después de la transición de tramo
  para aceptarlo como libre. La ocupación requiere la misma confirmación
  que durante la marcha. Si faltan datos concluyentes durante 4 s de reloj
  monotónico, se solicita el plan original con sus verificaciones habituales.
  Fuera de ese radio solo se espera si ya hay indicios de ocupación.
- Con la evidencia de ocupación activa, el ejecutor también observa el
  siguiente checkpoint real del loop con un acumulador independiente. Si se
  confirma ocupado, publica `ROUTE_LOOKAHEAD_CHECKPOINT_OCCUPIED` y calcula el
  siguiente waypoint candidato para diagnóstico. Esta observación no pide un
  plan a Nav2 ni despacha objetivos; requiere evidencia Gazebo específica antes
  de extenderla a una transición.
- El despacho y la comprobación de llegada comparten las coordenadas
  de mapa preparadas. Para acreditar el terminal, el ejecutor comprueba
  una pose fresca y su cercanía al objetivo, incluso si Nav2 devuelve éxito.
- Las acciones `brake_hold` y `set_navigation_profile` se ejecutan sólo en
  checkpoints originales. Tienen estado explícito y se cancelan ante takeover,
  collision stop o cancelación de misión.
- `navigation_profile_coordinator` aplica `urban`/`rural` como transacción sobre
  filtro de suelo, inflation local/global y controlador. Ante rechazo restaura
  todos los componentes ya modificados.
- API de patrulla: `/route_executor/set_patrol_mission_ll`,
  `/route_executor/cancel_patrol_mission`,
  `/route_executor/get_patrol_mission_state` y
  `/route_executor/request_return_home`. `patrol_mission_coordinator` conserva
  HOME/salida/loop/retorno, convierte toda la misión antes de reemplazar la
  activa, persiste `runtime/patrol/patrol_mission.json` atómicamente y delega
  los tramos a `route_executor`. La guardia válida en
  `/battery_mission_guard` tiene precedencia sobre el fallback de
  `/battery_state`; un retorno iniciado queda enclavado hasta HOME o
  cancelación explícita según ADR 0003.
- El inicio de patrulla devuelve `preparation_id` al encolar la conversión.
  `get_patrol_mission_state` publica el mismo ID y `preparation_status`
  (`preparing`, `accepted`, `rejected` o `cancelled`). Una preparación
  rechazada conserva la misión previa y expone `preparation_rejection`.
  Cockpit recibe estos campos por el WebSocket de `salus_web` y confirma
  el inicio con el nuevo `mission_id`. Actualizar juntos backend y Cockpit.
- Parámetros de batería de patrulla: `battery_guard_topic` (default
  `/battery_mission_guard`), `battery_state_topic` (default `/battery_state`),
  `battery_guard_timeout_s` (3,0 s, finito y positivo) y
  `low_battery_threshold_pct` (25 %, rango 0–100, sólo fallback).
- `patrol_mission_sim.launch.py` requiere que `route_executor` ya esté activo.
  En el checkpoint integrado se habilitan ambos con
  `launch_routes:=true launch_patrol:=true`. En real,
  `navigation_real.launch.py` inicia exactamente una instancia de
  `route_executor_real.launch.py` y `patrol_mission_real.launch.py`, ambas con
  `use_sim_time=false`. El launch conserva `runtime/patrol/` como contrato; el
  servicio final lo apunta a `/ros2_ws/log/runtime/patrol`, persistente en el
  workspace preparado.
- `navigation_real.launch.py` inicia también exactamente una instancia del
  `nav_snapshot_server` mediante `navigation_snapshot_real.launch.py`, con
  `use_sim_time=false` y el mismo `navigation_snapshot.yaml`. Es una capacidad
  auxiliar: no forma parte del lifecycle ni de los gates de readiness y no
  publica TF ni comandos.
- `path_health` conserva el plan mientras siga sano y evalúa hasta 12 m por
  delante con footprint orientado, colisión, inflación sostenida, progreso y
  desviación transversal. Evalúa la pose desde TF en el frame del path y usa
  `EvaluatePathHealth` con contexto explícito; ante costmap o TF vencidos
  produce `STOP_AND_WAIT`. El BT valida el path candidato antes de copiarlo al
  path activo que consume `FollowPath`; no ejecuta `SmoothPath` ni inicia un
  `smoother_server`. `SmacPlannerHybrid` conserva `smooth_path: false`.
  El BT multi-pose añade poda de goals superados y recuperaciones separadas de
  costmaps local/global, sin maniobras `Spin`/`BackUp` incompatibles con
  Ackermann.
- `/path_health/inputs` (`salus_interfaces/msg/PathHealth`, QoS fiable,
  volátil, profundidad 1) lo publica `path_health` a 5 Hz de reloj monotónico
  mientras está activo, incluso entre metas. `route_executor` lo usa para
  comprobar TF hacia el frame del costmap global y la edad del último
  costmap. `KEEP_PATH` con motivo `inputs_fresh` indica datos frescos.
  `STOP_AND_WAIT` distingue TF no disponible de costmap vencido o ausente.
  Si se pierde la señal durante más de 1 s, se conserva la espera de
  reintentos. Este tópico informa frescura y nunca autoriza movimiento.
- Si Nav2 aborta tras un rechazo del candidato por margen o colisión, el
  ejecutor reenvía el tramo pendiente con la evidencia actual de obstáculos.
  Los checkpoints ya acreditados conservan su progreso. La aceptación de la
  meta deja el estado en `RECOVERING` hasta que el nuevo camino pasa
  `PathHealth`. Con TF o costmap vencidos se espera sin descontar intentos.
  Si los rechazos agotan el presupuesto, el ejecutor publica `NEEDS_OPERATOR`.
  El historial operativo conserva las transiciones, el motivo y el número de
  intento de la patrulla o ruta correspondiente.
- `retry_goal_request_timeout_s` (`float`, default 15,0 s, finito y
  mayor que cero) limita la espera monotónica de la respuesta al reintento.
  Al vencer, el ejecutor solicita cancelación y freno y publica
  `NEEDS_OPERATOR` con motivo `NAV_GOAL_REQUEST_TIMEOUT`.
  El servidor rechaza todo despacho que haya vencido. Ver
  [ADR 0018](../../docs/decisions/0018-route-retry-goal-dispatch-deadline.md).
- En simulación, `max_distance_m` (`float`, default de política 12,0 m,
  finito y mayor que `near_horizon_m`) se fija a 18,0 m. El costmap global
  marca `/scan_clean` hasta 19,0 m (el scan llega a 20,0 m). Esto da margen
  para iniciar un rodeo antes de agotar el radio de giro de 4,0 m. El costmap
  local, el stop cercano y la configuración real mantienen sus rangos.
- La política de ocupación progresiva del path activo usa `near_horizon_m`
  (`float`, default 5,35 m, rango abierto `0 < valor < 12`): una marca en ese
  tramo pide replan inmediato. Más lejos, hasta los 12 m inspeccionados,
  `far_persistence_s` (`float`, default 1,0 s, finito y positivo) exige al
  menos dos costmaps con stamps distintos antes de pedir replan. Una marca
  aislada conserva el path y se publica como `far_obstacle_observed`; la marca
  confirmada debe permanecer a menos de 1 m de la primera posición muestreada
  sobre el path. El despeje reinicia la observación. El horizonte inicial corresponde a la zona
  de slowdown más externa del Collision Monitor real, y la persistencia al
  baseline existente de recuperación de ruta; el umbral lejano se redujo tras
  observar en Gazebo que el replan llegaba demasiado cerca del obstáculo. Ambos requieren calibración
  física antes de afirmar distancia segura de frenado. Los paths candidatos
  siguen rechazando cualquier colisión o inflación sostenida dentro de los
  12 m. El BT delega la validez del path activo en `path_health`; la consulta
  global `IsPathValid` de Humble recorría todo el path restante y adelantaba
  un replan por una sola celda letal lejana. RPP y Collision Monitor conservan
  la respuesta de colisión cercana independiente. Una revisión nueva de
  `/zones_manager/projected_keepouts` (`ProjectedKeepoutState`, reliable,
  transient-local; productor `zones_manager`, consumidor `path_health`)
  pide replan inmediato del path activo, sin aplicar la espera de ocupación
  lejana. Si no existe un publicador de zonas, la política usa sólo costmap,
  TF y path como antes.
- `nav_observer` publica eventos de lifecycle, bloqueo local y replanning sin
  modificar Nav2 ni poseer comandos. Cuando un `/plan` con goal activo vuelve
  al menos 6 m por detrás del robot sobre un chunk casi recto y su longitud
  supera 1,5 veces el avance restante, publica `PLAN_U_TURN` (WARN) en
  `/nav_command_server/events` (`salus_interfaces/NavEvent`, reliable/volatile;
  productor `nav_observer`, consumidores Cockpit y diagnósticos). Incluye
  `backward_m`, `path_length_m`, `forward_distance_m` y `detour_ratio`.
  Emite `PLAN_U_TURN_CLEARED` al recibir después un plan sin esa regresión;
  las replans equivalentes no repiten el aviso.
  Usa `/odometry/global` y `/route_executor/active_chunk_path` (reliable,
  transient-local); requiere frames coincidentes y odometría recibida en el
  último segundo. Un chunk curvo o datos ausentes producen silencio, no un
  plan aprobado. El evento es diagnóstico y no cambia la autoridad del plan.
  La decisión sobre el plugin BT delgado y
  `TraceReplan` está registrada en [ADR 0002](../../docs/decisions/0002-nav2-hardening-and-legacy-bt.md).
- `nav2_startup_coordinator` mantiene Nav2 sin activar hasta observar reloj y
  odometría progresivos, TF global reciente, scan válido y la máscara keepout
  cuando está habilitada. Publica la causa y el estado en
  `/navigation_startup/diagnostics`; no altera parámetros de navegación.
- `nav_command_server` mantiene una meta como activa mientras Nav2 procesa su
  cancelación. `CancelNavGoal` espera hasta `cancel_result_timeout_s` (12,0 s
  por defecto, mínimo 0,1 s) para observar un resultado terminal; un reemplazo
  no despacha la meta siguiente antes de esa transición. El takeover manual
  conserva autoridad inmediata de comando y la cancelación termina de forma
  asíncrona y observable.
  Al cancelar, se descartan las muestras automáticas recibidas hasta que
  Nav2 acepte una meta posterior y finalice el freno vigente. Un freno
  temporal por servicio bloquea AUTO durante el intervalo solicitado.
  Ver [arbitraje de cancelación](../../docs/migration-evidence/intent/navigation-cancel-arbitration.md).

Pruebas: `colcon test --packages-select salus_navigation` y
`./tools/smoke_navigation_zones_sim.sh`, `./tools/smoke_navigation_core_sim.sh`
y `./tools/smoke_route_executor_sim.sh`. El retorno integrado se valida con
`./tools/smoke_patrol_battery_sim.sh` usando una guardia sintética aislada.
El snapshot se prueba por separado con `./tools/smoke_navigation_snapshot.sh`.

### Frescura de la observación de safety

Con `obstacle_detection_required=true`, `/scan_clean` habilita comandos
automáticos sólo mientras la edad de su `header.stamp` no supera
`collision_monitor_timeout_s` (existente: 1,0 s). Recibir repetidamente scans
con stamps vencidos no renueva esa autorización. Stamps cero o futuros no
habilitan automático. El adaptador calcula edad en reloj ROS y la proyecta al
reloj monotónico del árbitro para que el watchdog conserve el presupuesto
restante de la observación; no compara directamente ambas bases temporales.

En Nav2 Humble 1.1.20, ignorar una fuente vencida no impone por sí solo una
parada: el árbitro final aplica el stop por frescura. Esta protección no prueba
que Collision Monitor haya podido transformar el scan ni que su callback esté
progresando. La prueba PC de `test_navigation_real_runtime.py` cubre fuente
vencida recibida continuamente, recuperación y ausencia de scans; no acredita
parada física. Ver [evidencia de #277](../../docs/migration-evidence/scan-freshness-277-2026-10-14.md).

## Protección contra retornos del planner (ADR 0016)

Los dos BT validan U/rulos antes de adoptar el candidato y cancelan el follower
anterior ante STOP, incluso mientras planifican. El árbitro existente mantiene
freno automático 100% mientras se buscan alternativas. Un candidato sano sólo
libera ese stop después de aparecer como path activo; la misión no cambia.

La detección usa heading TF, tangentes, retorno longitudinal y giro firmado en
piernas delimitadas por poses pedidas. Una patrulla cerrada intencional con sus
poses no se confunde con un rulo agregado. Ver los fixtures reproducibles en
`test_maneuver_guard.py`; no hay tuning del EKF ni de la dirección.

Parámetros de arranque de `path_health` (no dinámicos):

| Nombre | Tipo/default | Unidad/rango | Significado |
| --- | --- | --- | --- |
| maneuver_wait_s | float, 15.0 | s, finito >0 | Plazo total monotónico; argumento en ambos launches de navigation_core |
| maneuver_return_m | float, 1.17 | m, finito >0 | Retorno mínimo, una longitud del footprint |
| maneuver_opposing_rad | float, 2.3561944902 | rad, (pi/2, pi) | Tangente en cuadrante posterior |
| maneuver_loop_rad | float, 4.7123889804 | rad, (pi, 2pi] | Acumulación firmada dentro de una pierna |

El cursor activo busca 4 m hacia delante, acorde con RPP. Los candidatos se
comprueban completos. El reloj de espera es monotónico aun con use_sim_time;
pausar /clock no concede tiempo extra. Rechazos y datos stale no reinician el
plazo. `PathHealth.wait_remaining_s` proyecta el tiempo en blocked_wait_remaining_s.

Al vencer queda NEEDS_OPERATOR con PLANNER_U_TURN/PLANNER_LOOP y explicación
visible mediante los campos blocked_* existentes de Cockpit. No hay retry,
reanchor ni progreso acreditado como salida de la maniobra. CANCEL y un nuevo
START explícito, después de revisar el recorrido, reinician la admisión; recibir
un path sano después del vencimiento no reanuda nada. Manual, cancelación,
E-stop y Collision Monitor mantienen precedencia. No se incorpora Spin.

EvaluatePathHealth añade goals y RESET; PathHealth añade wait_remaining_s.
Reconstruir salus_interfaces y todos sus consumidores juntos. RESET se confirma
antes de un pedido nuevo y deja stop hasta disponer de path evaluado. No se
solicita desde replans del mismo pedido. El dominio no publica velocidades.

Validación adicional de I/O sin hardware ni movimiento:

```bash
docker compose run --rm -e ROS_DOMAIN_ID=83 ros2 bash -lc \
 'source /opt/ros/humble/setup.bash && source install/setup.bash && python3 tools/smoke_maneuver_guard_runtime.py'
```

Ese probe sólo ejecuta nodos software y estimula cmd_vel_safe en un DDS aislado;
no lanza controller/UART/simulador. El artefacto conserva el payload de ruta que
salus_web entrega a Cockpit. La ejecución física y la distancia de frenado no
están validadas.

### Perfil experimental de patrulla R3

```bash
ros2 launch salus_bringup sim_operational.launch.py patrol_turn_profile:=r3 rviz:=true
```

El selector `patrol_turn_profile` está disponible en los launches de
simulación y en el bringup real. `standard` conserva el archivo Nav2 seleccionado. `r3` carga
`GridBased.minimum_turning_radius=3.0` en Smac al configurar el planificador,
con la velocidad, el límite de dirección y las protecciones de maniobras de
la configuración seleccionada. Se puede verificar el valor efectivo con
`ros2 param get /planner_server GridBased.minimum_turning_radius` después de
activar Nav2. El perfil real se habilita explícitamente y requiere validación
en el vehículo.

Con `r3`, el ejecutor simulado evalúa el primer tramo del bucle de patrulla si su
primer waypoint tiene rumbo automático y está a más de 2,5 m y hasta 8 m.
Primero solicita a Smac un plan con el rumbo habitual. Si el plan falla
o contiene un rulo o giro en U, prueba hasta cuatro rumbos derivados del
arco de entrada y de la dirección del tramo siguiente. Cada prueba
incluye todo el tramo ordenado. La búsqueda tiene un presupuesto de 8 s
de reloj monotónico. Se pausa si no hay candidato admisible, cambia la
pose inicial o se agota el tiempo. El candidato elegido se envía por
el flujo habitual de Nav2 y vuelve a pasar sus protecciones.

### Confirmación de llegada con pose compartida

El arranque real usa `WaypointGoalChecker`. Cuando Path Health admite
una trayectoria candidata en `map`, publica su waypoint terminal original
en `/path_health/terminal_waypoint` (`geometry_msgs/PoseStamped`, fiable,
transient local, cola de ocho). Su cabecera identifica la trayectoria por
la marca del plan. El controlador conserva la asociación al adoptar el
plan y comprueba la llegada con una pose TF en `map` de hasta 0,5 s.

El comprobador publica la adopción y la pose que confirmó la llegada en
`/controller_server/waypoint_arrival` (`salus_interfaces/WaypointArrival`,
fiable, volátil). El ejecutor usa la medida una vez, tras el éxito de la
meta de Nav2, si corresponde a un plan adoptado desde el despacho, coincide
con el waypoint solicitado y sigue dentro de los 2,5 m. La falta de
asociación o de una pose vigente conserva el criterio habitual, la
confirmación con odometría y el reintento validado. La protección de
trayectorias y el despacho secuencial siguen formando parte del flujo.

### Prueba de conexión larga en el perfil real

`SALUS_DIRECT_PATH_PROBE` es un booleano activo por defecto en el perfil real. Al activarlo,
Nav2 intenta primero una variante de Smac con conexión analítica de hasta 45 m
y el mismo radio de giro del perfil activo. El verificador evalúa la candidata
sin publicar cambios de estado ni cambiar la espera de maniobras. Si falla
el cálculo o la evaluación se usa GridBased. La ruta seleccionada pasa
después por la evaluación normal antes de entregarse al controlador.


La capa de continuidad usa `route_preference_layer.detour_continuity` en el
perfil real y `simulation_continuity` en Gazebo. Ambos parámetros son booleanos
sin unidad y parten en false en el YAML base. El lanzamiento real activa el
primero. `optional_prefix_bt` es la ruta del XML para guías prescindibles
(cadena vacía fuera del perfil). Ver [parámetros y reversión](../../docs/runbooks/real-mvp.md)
y [escenario de prueba](../../docs/SIMULACION_PATRULLA_POLO.md).

### Guías de paso y reintento de aproximación

En un desvío ya autorizado por ocupación, acceso bloqueado, margen o bucle de
planificación se comprueba también la huella un metro antes del paso. Se elige
la franja más cercana con acceso, entrada y salida válidos. En el árbol de
prefijo opcional, Nav2 retira las poses intermedias a 1,2 m para conservar
la guía durante la aproximación. Esto también aplica a los demás prefijos
opcionales. Los árboles normales y el radio de llegada de la misión conservan
2,5 m. Un reintento de tránsito al mismo sucesor puede volver a calcular las
guías con datos actuales. Una trayectoria con margen degradado no acredita
ocupación. Tras un aborto sin camino, la comprobación exige evidencia letal
persistente en el acceso y posterior al aborto.

En el primer reintento por margen, si se acaba de acreditar una visita normal
y la siguiente está a más de 18 m, se puede terminar el reintento en un punto
sintético del tramo, a lo sumo a 8 m del robot. Se exige un mapa reciente,
huella libre, misma vuelta y distancia suficiente para volver a comprobar
la visita al llegar. El punto no acredita visitas ni modifica la ruta.
El ejecutor solicita validación normal del camino antes del avance.

### Validación de salida durante el salto anticipado

El ejecutor renueva la autorización de una única retención a 40 Hz mientras
la misión, objetivo, pose, mapa y ocupación siguen siendo válidos. El servidor
de comandos exige esa autorización además del arco validado, odometría,
escaneo, monitor, plan activo y control automático. El temporizador de 10 ms
solo permite usar la última orden segura recibida desde la solicitud del arco
durante menos de 50 ms y con la misma curvatura. Las líneas BYPASS_RESTART
identifican por qué se mantiene la retención. El ejecutor revisa nuevamente
las entradas al recibir COLLISION_HOLD_RELEASED antes de registrar el salto.
Consultar la [auditoría final](../../docs/migration-evidence/intent/polo-bypass-handoff.md).

### Tiempo de búsqueda directa

Con la prueba directa activa, el perfil de campo `nav2_core_real.yaml` asigna
0,5 s a `DirectCandidate.max_planning_time` y conserva 6 s para `GridBased`.
Ambos lanzamientos leen el mismo ajuste. Se admiten segundos finitos positivos
hasta el presupuesto de GridBased inclusive. Un perfil que omite el valor
hereda el de GridBased. El límite guía la búsqueda de Smac. El tiempo total
de la acción puede ser mayor. Los controles de trayectoria, vigencia de datos,
colisión y autorización del desvío se mantienen.

### Preferencia por visitar el punto de tránsito

Para evaluar el desvío de tránsito, el ejecutor busca la primera visita
pendiente de la misión y la vuelta correspondientes. Los puntos acreditados
pueden seguir en la solicitud activa de Nav2. Se conserva ese tramo hasta
validar el reemplazo. Si queda una guía sintética antes de la visita
pendiente, el desvío de tránsito sigue inhibido.

Al validar un desvío por margen insuficiente hacia un destino único,
el ejecutor publica una referencia opcional en `/route_executor/transit_hint`
(`nav_msgs/Path`, marco `map`, metros, fiable, durabilidad local transitoria,
profundidad 1). Sus dos poses son el punto normal pendiente sin ocupación
confirmada y el sucesor. La referencia no es una orden de movimiento.

El árbol `navigation_core_direct.xml` consume la referencia una sola vez,
si tiene menos de 1 s, precede al objetivo y coincide con su destino.
Si el directo ya validado no entra en el radio de 2,5 m del primero, prueba
GridBased una vez. Solo cambia de camino cuando el alternativo pasa por el
radio, llega al mismo destino y supera la consulta de salud. El árbol limita
la espera adicional a 500 ms de reloj monotónico, más la cancelación si hace
falta. El presupuesto interno de GridBased no cambia. Ante fallo o vencimiento
conserva el directo para su validación final. Sin referencia se mantiene la
selección habitual. La visita solo se acredita mediante odometría.

### Mayor separación en GridBased (experimental)

En simulación aislada, `SALUS_PLANNER_CLEARANCE=true` activa el adaptador
[ClearanceAwareSmacPlanner](../salus_navigation_costmap/README.md). La opción
de lanzamiento `planner_clearance_enabled` es falsa por defecto. Para
revertir, relanzar con la opción falsa. Con la prueba directa habilitada,
registrar DirectCandidate antes de GridBased para que pluginlib cargue
la fábrica de Smac antes de cargar el adaptador. El árbol sigue decidiendo
el orden de búsqueda por identificador. No se cambia el verificador.

### Admisión por rumbo GNSS en el perfil real

Con `gnss_guard_mode:=active` en real_mvp, el ejecutor requiere
`require_gnss_route_ready:=true`. Antes de aceptar SetRouteMissionLL y
después de convertir la geometría, requiere el estado `salus/gnss_guard`
de `/localization/gnss_guard/status` en modo active con `route_ready=True`.
El sello ROS y la recepción monotónica deben tener como máximo 0,5 s.
Si falta la confirmación, se rechaza con `localization_not_ready` y no se
reintenta automáticamente. También aplica a rutas abiertas y nuevas fases
delegadas por patrulla. No cancela una ruta en curso al envejecer el rumbo.
El control manual y las pausas por fallo conservan sus reglas. Los modos
off y shadow y el perfil simulado no exigen este permiso.

Tras un fallo, el servidor y el ejecutor esperan que `pause_due` pase a
`false` y que llegue un diagnóstico posterior (reliable, volatile, profundidad
1 en recepción) de hasta 0,5 s en modo activo con `TRACKING`, `route_ready=True`,
`pause_latched=False` y `stationary=True`. El servidor espera además el fin
del objetivo anterior y del control manual. El ejecutor espera que no haya
misión activa ni en preparación. Cada uno libera solo su pausa GNSS. La
misión previa sigue pausada y la marcha automática exige un objetivo nuevo
aceptado. Cockpit puede solicitar otra salida sin desbloqueo manual.

### Recuperación compartida de patrulla

El argumento booleano de lanzamiento `patrol_recovery` de real_mvp acepta
`true` o `false` y por defecto vale `false`. Solo se activa con guarda GNSS
activa, preferencia de ruta, evidencia y evasión temprana de ocupación,
consulta directa, retención y verificación de rearranque habilitadas.
El perfil de campo se selecciona explícitamente con `patrol_recovery:=true`.
No cambia el reloj ni habilita movimiento. Los perfiles usan los mismos
parámetros booleanos del ejecutor para consultar, adoptar y conservar la
referencia, y `short_clearance_retry` para limitar a 0,5 s solo la primera
espera tras rechazo por separación degradada sin colisión. El parámetro
`polo_replan` en el árbitro y en path_health permite invalidar el plan
anterior al bloqueo, una vez al entrar en espera de salida. Ambos parámetros
aceptan true o false y por defecto son false. El árbitro publica la hora ROS
en /polo/slow_replan (builtin_interfaces/Time, fiable, volátil, profundidad
1) durante su ejecución. PathHealth descarta avisos de un segundo o más,
futuros, duplicados o anteriores al plan. No libera el freno.
La física de arranque pertenece únicamente a Gazebo.

En Gazebo, `SALUS_SIM_SUCCESSOR_PROBE=true` habilita una consulta de
diagnóstico al recibir `far_obstacle_persistent` en la aproximación a un
punto de tránsito normal de patrulla. Busca dos alternativas geométricas
hacia el sucesor en tramos largos y registra `SUCCESSOR_PROBE` con el lado,
radio, causa y costo. La consulta aislada está desactivada por defecto. No cancela objetivos ni concede permisos de movimiento.

Con el ensayo anterior y `SALUS_SIM_ADOPT_SUCCESSOR=true` en el launch
simulado, una respuesta favorable reciente puede iniciar el desvío de
tránsito si sigue bloqueada la aproximación final. La curva sirve como
referencia de costo para Nav2. El objetivo sigue siendo el sucesor con
su orientación original. La referencia requiere confirmación del mapa
y el controlador solo recibe el plan de Nav2 por el circuito habitual.
Sin esta segunda opción la consulta sigue siendo de diagnóstico.

### Reloj de Nav2 en Gazebo

Con `use_sim_time:=true`, `navigation_core_sim.launch.py` inicia únicamente
`controller_server` y `planner_server` con las bibliotecas privadas de
`/opt/salus/nav2_sim_clock`. El controlador y ambos mapas usan el reloj ROS
de su nodo. Los valores de `controller_frequency`, `update_frequency` y
`publish_frequency` siguen en el YAML y se expresan por segundo simulado.
En el perfil general el mapa local actualiza a 5 Hz y publica a 1 Hz.
En Polo actualiza y publica a 5 Hz. El mapa global usa 3 Hz y el control 20 Hz.

Al actualizar desde una imagen anterior, reconstruir la imagen de desarrollo
con `docker compose build ros2` antes de preparar el workspace de simulación.
Los perfiles que fijan la imagen por digest deben prepararse de nuevo con la
imagen actualizada. Si faltan las bibliotecas, el launch simulado falla
explícitamente. El launch real y las ejecuciones con `use_sim_time:=false`
conservan las bibliotecas de sistema. No exportar la ruta privada en la shell.

El Dockerfile de desarrollo compila los dos núcleos de Navigation2 1.1.20
a partir del commit fijado en `tools/nav2_sim_clock/build.sh`. Si cambia la
versión de Humble instalada, revisar el parche y la compatibilidad binaria antes
de cambiar la versión y el commit. La compilación ejecuta también las pruebas
del temporizador. Ver [evidencia y límites](../../docs/migration-evidence/intent/nav2-sim-clock.md).

En esta rama de prueba, el launch simulado también sustituye el plugin
`nav2_rate_controller_bt_node` en la lista del navegador por
`salus_sim_rate_bt_node` si el perfil ya incluía el original y usa tiempo
simulado. Conserva el nombre XML RateController y su puerto hz. Sólo se
limita el comienzo de otra evaluación tras un éxito. Las acciones en curso
siguen recibiendo ticks. El árbitro procesa /clock en un grupo separado.
El banco registra la marca de /odometry/local como odom_local además de
la señal odom global. Para compilar con una imagen de desarrollo privada
se puede indicar SALUS_POLO_BUILD_IMAGE al ejecutar build_polo.sh.

## Despacho híbrido en Gazebo

El argumento de lanzamiento `sim_hybrid_dispatch` es booleano, sin unidad y predeterminado en `false`. En `integration_sim.launch.py` con detección de obstáculos y tiempo simulado, `true` selecciona `nav_command_server_hybrid_sim` en lugar del ejecutable habitual. Conserva el nombre ROS `nav_command_server` y la única salida `/cmd_vel_final`. Esta opción de simulación no afecta al perfil real ni a la simulación sin obstáculos.

[El adaptador C++](../salus_navigation_dispatch/README.md) resuelve las entradas con los remapeos del nodo y mantiene estos perfiles volátiles.

| Entrada predeterminada | Tipo | Fiabilidad | Profundidad |
|---|---|---|---:|
| /cmd_vel_safe | geometry_msgs/Twist | fiable | 10 |
| /scan_clean | sensor_msgs/LaserScan | mejor esfuerzo | 5 |
| /gps/fix | sensor_msgs/NavSatFix | mejor esfuerzo | 5 |
| /odometry/local | nav_msgs/Odometry | fiable | 1 |

El reloj de simulación tiene su propio ejecutor. La política Python permanece bajo el bloqueo del árbitro. El watchdog usa un temporizador monótono de 20 ms y conserva la validación de odometría al publicar. Si falla un trabajador se enclava el freno de seguridad al 100 % y se informa el error. [Contrato y verificación](../../docs/migration-evidence/intent/nav-hybrid-dispatch.md).

Para los ensayos aislados, solicitar un turno por corrida en la cola compartida. Con `SMOKE_HYBRID_DISPATCH=true`, los scripts de recuperación y rutas habilitan también la retención por colisión. El primero comprueba el límite de cancelación tras recuperar el tramo pendiente. El segundo verifica el recorrido de reemplazo completo con `SMOKE_ROUTE_SCENARIO=restart`.

## Despacho híbrido en el perfil real

En `navigation_real.launch.py` y `real_mvp.launch.py`, el argumento booleano
`real_hybrid_dispatch` (sin unidad, valores `false` o `true`) se fija al arrancar.
Si se omite, toma el valor de `real_rolling_horizon` (por defecto `true`).
Con `false` se selecciona el ejecutable Python `nav_command_server`.
Con `true` se selecciona exclusivamente `nav_command_server_hybrid_real`. Ambos
publican con el mismo nombre de nodo y usan el mismo árbitro. La única salida
de mando sigue siendo `/cmd_vel_final`.

El híbrido real requiere `real_rolling_horizon:=true`, retención por colisión,
detección de obstáculos y reloj del sistema. Rechaza activar el reloj simulado
durante la ejecución. Conserva los QoS de la tabla anterior y recibe GPS en
`/salus/gps/fix`. Los suscriptores visibles son `salus_dispatch_odom` para la
odometría y `salus_dispatch_inputs` para velocidad segura, scan y GPS. El
temporizador de `salus_dispatch_watch` es monótono. Una avería del despachador
enclava el freno y se propaga al ejecutor. El retorno a Python requiere un nuevo
arranque explícito. Ver [operación y límites](../../docs/runbooks/real-mvp.md#despacho-híbrido-de-navegación).

## Nav Live

El visor de solo lectura puede solicitar [capas independientes](../../docs/decisions/0021-nav-live.md) al mismo servidor. Su indisponibilidad no bloquea la navegación.
