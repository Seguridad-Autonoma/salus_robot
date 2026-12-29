# Runtime real MVP: preparación y rollback

Este runbook instala el servicio final de `salus_robot` sin reemplazar el
servicio legacy. La aceptación física de #168 se ejecuta después del merge y
requiere operador, E-stop y robot inmovilizado; este documento no autoriza por
sí mismo movimiento ni pruebas de hardware.

## Preparación

1. Instalar un checkout limpio en `/opt/salus_robot`, propiedad del usuario
   operativo validado `admin`, y mantenerlo en `main` o en el SHA aprobado. El
   usuario debe tener acceso al grupo `docker` y a los devices mediante
   `dialout`.
2. Ejecutar como `admin` desde el checkout, conservando su `HOME` y UID/GID
   para reutilizar el cache existente, sin crear una cuenta ni un cache
   paralelo:

   ```bash
   ./tools/prepare_real_runtime.sh
   ```

   No usar `--force-*` salvo una decisión operativa explícita. El script
   conserva provenance, imagen, dependencias y workspace en la caché del mismo
   usuario.

3. Crear la configuración NTRIP privada únicamente en:

   ```text
   /opt/salus_robot/src/salus_hardware/config/rtk_sources.local.yaml
   ```

   Ese archivo está ignorado por Git y debe tener permisos `0600`. El servicio
   lo lee desde el montaje de `src`. Se puede compilar sin él. Si una caché
   anterior contiene el YAML privado o un enlace roto, la preparación
   incremental reconstruye `salus_hardware` sin tocar el original.
   No incluir credenciales en la unidad, el archivo de entorno, los argumentos
   de shell, los logs ni los commits.
4. Copiar `deploy/systemd/salus-robot-real.env.example` a
   `/etc/salus/salus-robot-real.env` y ajustar sólo rutas no secretas si cambia
   la instalación. La ruta NTRIP del ejemplo es la ruta ignorada dentro del
   checkout que el runtime ya monta como `/ros2_ws/src`. Los directorios de
   zonas y patrol/HOME del ejemplo quedan en el `log` persistente del workspace
   preparado, montado como `/ros2_ws/log`; patrol usa
   `/ros2_ws/log/runtime/patrol`.
   Para PTZ, configurar `CAMERA_HOST`, `CAMERA_PORT`, `CAMERA_USER` y
   `CAMERA_CHANNEL` en ese EnvironmentFile. Crear el archivo local indicado por
   `SALUS_CAMERA_PASS_FILE`, propiedad de `admin` y con permisos `0600`; la
   credencial no debe entrar en el EnvironmentFile, parámetros ROS, argumentos,
   logs ni commits. Los presets
   se guardan en `/ros2_ws/log/runtime/camera/presets.json`.
   MediaMTX permanece como servicio del host, separado del runtime ROS; su path
   on-demand `cam3` publica el endpoint WHEP en el puerto `8889`. Su caída sólo
   degrada video, no readiness, navegación, safety ni control.
5. Instalar el unit y recargar systemd:

   ```bash
   sudo install -D -m 0644 deploy/systemd/salus-robot-real.service \
     /etc/systemd/system/salus-robot-real.service
   sudo systemctl daemon-reload
   ```

   El checker del servicio exige explícitamente `/dev/ttyACM0` para Pixhawk y
   `/dev/ttyUSB0` para la UART del controlador; si falta cualquiera, falla con
   evidencia en lugar de que systemd salte silenciosamente el servicio. Usa
   devices explícitos y no `--privileged`.

## Rearranque junto a un obstáculo lateral

La preparación habitual compila el monitor de campo en la imagen real y lo
prueba sin red ni dispositivos. La primera vez requiere Git, `flock` y acceso
a Navigation2 en GitHub. Luego usa la copia local verificada de Nav2 1.1.20.
Comprobar `FIELD_ACTION=built` o `FIELD_ACTION=reused` y la salida exitosa de
la preparación antes de activar. No copiar el antiguo directorio `field`.

Conservar `SALUS_FIELD_OUTER_RESTART=true` en el entorno del servicio para
este rover, como en la plantilla. Solo el contenedor `salus-robot-real-runtime`
monta ambos binarios de solo lectura. Los controles previos siguen usando la
imagen original. El monitor puede proponer 1,20 m/s durante hasta 800 ms al
rearrancar en curva con el obstáculo del lado exterior. Se mantienen la
reducción en marcha, los vetos frontales y el arbitraje. Consultar los
[requisitos de telemetría y geometría](../../tools/experiments/outer_slowdown/README.md#prueba-supervisada-de-campo).

Si falta la opción o vale `false`, se usa el monitor original. Si la unidad
ya fija la opción mediante `env` en `ExecStart`, esa asignación prevalece.
Al pasar a la plantilla, conservar un único valor efectivo. Para revertir,
ponerlo en `false` y seguir el procedimiento de activación supervisada.
También se puede omitir la compilación con
`SALUS_FIELD_OUTER_RESTART=false ./tools/prepare_real_runtime.sh`. En ese caso
volver a preparar antes de activar la opción. Una clave incompatible o un
binario dañado bloquea el arranque solicitado con la opción activa.
Repetir la preparación en staging y revisar el resultado antes de activar.

## Arranque fail-closed

`ROS2_SALUS` debe detenerse primero por el procedimiento operativo. El checker
no lo detiene ni corrige owners:

```bash
sudo systemctl stop salus-real-global-v2-wifi.service
/opt/salus_robot/tools/check_real_mvp_authority.py \
  --device /dev/ttyACM0 --device /dev/ttyUSB0
sudo systemctl start salus-robot-real.service
sudo systemctl status --no-pager salus-robot-real.service
/opt/salus_robot/tools/check_real_mvp_readiness.sh
```

El checker debe imprimir `REAL_MVP_AUTHORITY_PASS`. Si detecta legacy,
procesos, publishers ROS o un device ocupado, falla sin matar nada. El unit
repite el checker como `ExecStartPre` y el runtime se ejecuta exclusivamente
por `tools/real_runtime_exec.sh` a través de `tools/start_real_runtime.sh`.
El readiness requiere `navigation_startup` en
`ACTIVE: ALL_NAV2_NODES_ACTIVE`; espera causalmente ese diagnóstico aunque el
tópico todavía no exista al iniciar el post-start. No usa sleeps fijos ni
considera la mera creación del contenedor como disponibilidad.

Si se va a medir la dirección, completar el control posterior a la actualización
con el equipo inmovilizado, parada remota activa y sin otra sesión de mantenimiento.

```bash
docker exec salus-robot-real-runtime bash -ec 'source /ros2_ws/install/setup.bash; ros2 run salus_control steering_maintenance comprobar-pwm'
```

Exigir `pwm_diagnostics` igual a `ready` para dar por disponible la captura.
Verificar por separado la revisión autorizada antes de cualquier cambio de
control. La prueba es explícita y [solo comprueba el diagnóstico](../../src/salus_control/README.md#dirección--compatibilidad-de-diagnóstico-pwm).
Un fallo de esta prueba no dispara reinicios ni decide si se permite el movimiento.

## Parada y rollback

```bash
sudo systemctl stop salus-robot-real.service
sudo systemctl status --no-pager salus-robot-real.service
/opt/salus_robot/tools/check_real_mvp_authority.py \
  --device /dev/ttyACM0 --device /dev/ttyUSB0
docker ps --format '{{.Names}} {{.Image}}'
sudo systemctl start salus-real-global-v2-wifi.service
sudo systemctl status --no-pager salus-real-global-v2-wifi.service
```

Después de la parada, el checker debe confirmar que no quedan publishers ni
owners relevantes y `docker ps` debe mostrar únicamente los servicios
permitidos por el despliegue legacy. Verificar entonces los tópicos/rates
legacy y conservar el servicio `salus-robot-real.service` disponible para una
nueva ventana controlada.

Si un gate físico falla, detener el servicio, capturar evidencia mínima y
restaurar legacy. No añadir reintentos, tuning ni comandos de movimiento al
procedimiento.

## BMS battery adapter

Set `SALUS_BATTERY_SERIAL_PORT` to the Pylontech adapter independently of the
drive adapter. The real profile requires this setting and maps its device into
the container. Verify the host has `ch341` for CH340 adapters. Device enumeration
can change; confirm the mapping before starting the physical profile. A stable
host symlink must be mapped to a device path that also exists inside the container.
No fallback to ESP32 ADC is performed when BMS measurements expire.

## Biblioteca compartida de rutas

`real_runtime_exec.sh` monta `SALUS_ROBOT_STATE_DIR` en `/ros2_ws/state`.
Default del host: `${XDG_DATA_HOME:-$HOME/.local/share}/salus_robot`.
`start_real_runtime.sh` pasa `SALUS_WEB_ROUTES_FILE`, default
`/ros2_ws/state/web/routes.json`, mediante `web_routes_file` al bridge.
No guardar la biblioteca en build/install/log de la caché de imagen.

Antes de actualizar: inspeccionar el servicio y los mounts actuales, elegir un
`SALUS_ROBOT_STATE_DIR` absoluto y escribible por el usuario del runtime,
respaldarlo junto con mapas/datums/configuración y preparar rollback de fuente
y wrapper. Una instalación con wrapper privado debe incorporar el montaje y
el argumento nuevos. Actualizar con la operación detenida; comprobar dos
clientes y reinicio del backend sin ejecutar rutas. Cada PC importa las rutas
seleccionadas desde «Importar rutas de esta PC»; las copias locales se conservan.
Para respaldo consistente usar exportación de ruta o copiar la biblioteca con
el backend detenido. Al hacer rollback conservar el directorio de estado: el
backend anterior no consume este archivo. No migrar ni borrar el archivo único
de waypoints o el estado de patrulla.

## Frenado por colisión prevista en el rover real

El perfil real habilita por defecto `salus_navigation_bt::ObservedRpp`
y el enclavamiento del árbitro. Para desactivar esta función de forma
explícita, iniciar `real_mvp.launch.py experimental_collision_hold:=false`.
Ante colisión prevista se mantiene el freno al 100 %. El perfil permite
reanudar únicamente con plan nuevo admitido, evidencia vigente, arco de
arranque libre en ambos mapas y autorización de al menos 1,2 m/s. Si el
monitor limita a menos, esperar o solicitar intervención. Ninguna opción
de planificación permite aumentar la orden del monitor.

El servicio proporciona estas opciones booleanas (`true` predeterminado,
`false` para desactivar). Revisar también los argumentos de los wrappers
de campo, que pueden sobrescribir el entorno.

| Variable | Efecto |
|---|---|
| `SALUS_DIRECT_PATH_PROBE` | Habilita DirectCandidate, el árbol de guías opcionales y la reducción preventiva durante el desvío con retención activa. |
| `SALUS_ROUTE_PREFERENCE` | Habilita la capa global y la confirmación de referencia. |
| `SALUS_DETOUR_CONTINUITY` | Con la capa activa, habilita la referencia lateral en meseta. |
| `SALUS_COLLISION_RESTART` | Habilita la evaluación del rearranque tras una colisión prevista. |
| `SALUS_WAYPOINT_OCCUPANCY_BYPASS` | Habilita la evidencia de ocupación y las comprobaciones de huella de las guías. |

Comprobar en ejecución `DirectCandidate.minimum_turning_radius` (3 m en R3),
`route_preference_layer.detour_continuity`, `optional_prefix_bt` del árbitro,
`experimental_restart_evidence` del verificador y el servicio
`/route_executor/check_guides`. Ver [ADR 0019](../decisions/0019-polo-navigation-contract.md)
antes de actualizar o volver al workspace anterior. La simulación y el CI
no validan el frenado físico.

La primera verificación se hace con el rover inmovilizado, patrulla
detenida y E-stop accesible. Verificar que Nav2 esté activo, que el
controlador use ObservedRpp y que el árbitro lea el parámetro habilitado.
La orden ROS, la confirmación del controlador de bajo nivel y el
frenado físico son tres observaciones distintas.

## Salto supervisado de un checkpoint ocupado

El servicio real y los lanzadores reales usan
`SALUS_EARLY_OCCUPIED_BYPASS=true` por defecto. Al actualizar una instalación
que no define la variable, el próximo arranque autorizado habilitará el
salto anticipado y la continuidad de la ventana. Un valor persistente
`false` conserva la desactivación. Revisar la configuración antes del
cambio y verificar los parámetros efectivos después del arranque.

`SALUS_WAYPOINT_OCCUPANCY_BYPASS` acepta `true` o `false` y por defecto
es `true`. El cambio se aplica en un reinicio autorizado con Rover detenido,
misión cerrada y E-stop accesible. Esta política de checkpoints ocupados
es independiente del descarte de intermedios generados, que nunca se acreditan.

Verificar que `/route_executor` lea `experimental_waypoint_occupancy_evidence=true`
y que exista `/nav_command_server/hold_for_waypoint_bypass`. El salto requiere
ocupación confirmada y un plan alternativo admitido mientras el Rover sigue
retenido. El historial identifica una omisión completada con
`ROUTE_CHECKPOINT_SKIPPED` y motivo `WAYPOINT_OCCUPIED`. Para revertir,
configurar `false` y reiniciar el servicio con las mismas condiciones.

### Continuidad D en el robot

El mismo ejecutor de rutas implementa la continuidad en simulación y
en el perfil real. No hay un parámetro D. El salto anticipado incluye la
continuidad cuando se confirma la ocupación y quedan sucesores elegibles.
También se requiere evidencia de ocupación habilitada. El perfil de giro R3
es independiente. Para desactivar el salto completo antes del despliegue,
configurar `SALUS_EARLY_OCCUPIED_BYPASS=false` en el entorno persistente
o pasar `early_occupied_bypass:=false` en un lanzamiento manual.
Conservar los ajustes de campo al actualizar.

**Antes de habilitar movimiento.** Registrar el SHA, la imagen, el
workspace y los valores efectivos previos. Preparar un staging separado
con el procedimiento de este runbook. Con autorización para la prueba,
usar `SALUS_EARLY_OCCUPIED_BYPASS=true`,
`SALUS_WAYPOINT_OCCUPANCY_BYPASS=true` y `SALUS_ROUTE_PREFERENCE=true`
en el entorno persistente. Después del reinicio autorizado, con el rover
inmovilizado y sin misión, consultar desde el contenedor del servicio.

```bash
ros2 param get /route_executor early_occupied_bypass
ros2 param get /route_executor experimental_waypoint_occupancy_evidence
ros2 param get /route_executor require_route_preference_ack
ros2 param get /route_executor route_execution_mode
ros2 param get /route_executor nav_goal_horizon_m
ros2 param get /route_executor use_sim_time
ros2 param get /nav_command_server experimental_collision_hold
ros2 service type /nav_command_server/hold_for_early_bypass
ros2 topic info /route_executor/bypass_permit --verbose
```

Para reproducir el perfil se esperan tres booleanos verdaderos,
`adaptive_dense`, 120 m, reloj simulado desactivado y retención activada.
Comprobar servicio `std_srvs/srv/Trigger`, publicador `route_executor` y
suscriptor `nav_command_server`. No invocar el servicio para comprobarlo.
El permiso se publica durante la maniobra. Verificar la preferencia del
costmap según la sección correspondiente, localización, cadena TF,
LiDAR, vigencia de odometría y disponibilidad de los registros de
plan, eventos, barridos y costmaps. Si hay discrepancias, detener la
preparación y revisar el perfil efectivo. Las opciones de recuperación
adicionales de Polo tienen guardas independientes en `navigation_real`.
No habilitarlas automáticamente para este cambio.

**Aceptación pendiente en campo.** Requiere autorización específica para
movimiento, operador con E-stop accesible, zona aislada y obstáculos de
prueba controlados. Verificar primero el frenado bajo supervisión. En una
patrulla en bucle con sucesores intermedios dentro de la misma ventana,
registrar `ROUTE_CHECKPOINT_OCCUPIED`, `WAYPOINT_BYPASS_PREVIEW_STARTED`,
`ROUTE_CHUNK_DISPATCHED` desde el sucesor y la liberación del hold. Exigir
una única omisión `WAYPOINT_OCCUPIED`, progreso por odometría y créditos
ordenados, sin retorno hacia el punto omitido. Correlacionar las órdenes
con telemetría y movimiento físico. Una ventana inicial distinta puede
producir un objetivo único. En ese caso la prueba no acredita D.

Con salida cerrada, exigir detención sin cruce, sin crédito del destino
inaccesible y con pedido de intervención. El cierre dinámico de Gazebo
es sintético. No colocar obstáculos frente al vehículo en marcha.
Abortar ante pérdida de localización, retención o frenado dudosos,
omisión no justificada o trayectoria insegura. Preservar registros y
no reanudar automáticamente.

**Reversión.** Con la misión cancelada, el vehículo asegurado y autorización
para reiniciar, restaurar el workspace y el entorno previos para recuperar
exactamente el comportamiento anterior. Desactivar
`SALUS_EARLY_OCCUPIED_BYPASS` deshabilita todo el salto anticipado,
incluida la continuidad. Verificar nuevamente SHA y parámetros.
Ver [resultados, límites y reproducción](../migration-evidence/wp2-continuity/README.md).

## Radio y velocidad efectivos

`SALUS_PATROL_TURN_PROFILE` acepta `standard` y `r3` (predeterminado).
Cuando el operador autorice el arranque, comprobar el valor efectivo del
servicio y seguir el procedimiento de este runbook. El argumento
`patrol_turn_profile` permite elegir el perfil en un launch manual.

En un runtime ya activo, con el robot inmovilizado y Nav2 configurado,
consultar desde su entorno ROS. Omitir la segunda consulta si la prueba de
conexión directa está desactivada.

```bash
ros2 param get /planner_server GridBased.minimum_turning_radius
ros2 param get /planner_server DirectCandidate.minimum_turning_radius
ros2 param get /controller_server FollowPath.desired_linear_vel
ros2 param get /controller_server FollowPath.regulated_linear_scaling_min_radius
ros2 param get /controller_server FollowPath.regulated_linear_scaling_min_speed
ros2 param get /salus_controller operational_steering_limit_rad
ros2 param get /route_executor preview_patrol_entry
```

Con la configuración predeterminada se esperan 3 m en ambos
planificadores y vista previa activa en `r3`, o 4 m y vista previa inactiva
en `standard`. En ambos se esperan 1,6 m/s de consigna, umbral de regulación
de 4 m, mínimo de regulación de 1,2 m/s y límite autónomo de 0,31416 rad.
Registrar versión, perfil y lecturas junto con la captura. Distinguir la
consigna de la orden de avance en `/cmd_vel_final` y de la velocidad de rueda
en el campo `speed_mps_measured` de `/controller/drive_telemetry`. Ver
[alcance y casos fallidos](../migration-evidence/intent/turn-profile-420.md).

El evento `ROUTE_ENTRY_PLAN_SELECTED` registra el rumbo original y el elegido. El
planificador es compartido por Nav2 y el selector de rumbo actúa solo en el
primer tramo cercano del bucle de patrulla con rumbo automático. La selección
no altera la velocidad, el límite de dirección ni el guard de maniobras.

Si todos los rumbos probados generan un bucle o giro en U, el ejecutor
puede probar una reincorporación que omite el primer checkpoint opcional.
El empalme recto acompaña esa maniobra como referencia de costmap y termina
al cambiar de chunk. Buscar `ROUTE_CHECKPOINT_SKIPPED` con motivo
`PLANNER_FORWARD_REJOIN` y verificar el trazado en
`/route_executor/preference_path`. La visualización cruda de `/plan`
también puede mostrar candidatos de la vista previa.
[Reglas de armado y despacho de la ruta](../../src/salus_navigation/README.md)

Para una comparación con el radio base, seleccionar `standard` en el próximo
arranque autorizado. La aceptación física del margen de R3 queda pendiente.

Para actualizar un rover que ya usa este servicio, anotar el SHA publicado
y el SHA activo antes de tocar el checkout. Verificar árbol limpio y
preservar la configuración local, el estado persistente y los cachés de
ambos SHA. Con el rover inmovilizado y la patrulla cancelada, avanzar el
checkout por fast-forward al SHA aprobado y ejecutar
`./tools/prepare_real_runtime.sh` como el usuario del servicio. El cambio
de contrato de `SetNavGoalLL` requiere recompilar el workspace completo
que consume esa interfaz.

Para la primera puesta en servicio tras actualizar, verificar readiness
con el procedimiento anterior y comprobar los parámetros efectivos antes
de la prueba supervisada. Ante un fallo de readiness, detener el servicio,
recuperar el SHA anterior con su runtime preparado y volver a verificar
readiness antes de reanudar la operación.

## Sincronización de reloj y preparación de rutas

El ejecutor compartido del contenedor real exige que `timedatectl show --property=NTPSynchronized --value`
devuelva `yes` antes de lanzar ROS. Si el reloj todavía no se ha sincronizado,
el servicio vuelve a intentar según su política habitual de systemd. Revisar
el journal de sincronización del host si la condición persiste.

El 4 de diciembre de 2026, la primera sincronización en Jetson ocurrió con
ROS activo. Dos milisegundos después, `navsat_transform` abortó con un error
UTM de GeographicLib y el ejecutor empezó a rechazar rutas porque `fromLL`
no estaba disponible. El registro de ese instante se perdió por rotación,
por lo que la muestra exacta sigue sin identificarse.

El perfil real deshabilita la salida opcional `/gps/filtered` para evitar
la conversión inversa automática de la pose del EKF. Conserva
`/odometry/gps` y `/fromLL`. El parámetro booleano
`require_fresh_route_start_pose` vale `false` en el nodo y se activa en el
launch real. Antes de activar una ruta, exige una posición finita y
reciente según `route_progress_pose_max_age_s`.

## Prueba supervisada de preferencia por el tramo activo

El arranque real activa por defecto la preferencia de ruta y exige la
confirmación del costmap. El perfil predeterminado `r3` habilita la
vista previa del empalme recto. `real_runtime_exec.sh` transmite los valores
efectivos al contenedor, también con un wrapper de campo. Al actualizar una
instalación, revisar el archivo de entorno activo. Una asignación explícita
`SALUS_ROUTE_PREFERENCE=false` o `SALUS_PATROL_TURN_PROFILE=standard`
tiene prioridad sobre los nuevos valores predeterminados.

Con el rover detenido y el servicio iniciado, consultar dentro del contenedor:

```bash
ros2 param get /global_costmap/global_costmap route_preference_layer.enabled
ros2 param get /route_executor require_route_preference_ack
ros2 param get /planner_server GridBased.minimum_turning_radius
```

Las dos primeras consultas deben devolver `true`. La tercera comprueba el radio
seleccionado por el perfil de giro. La capa aplica un costo suave al costmap
global y conserva los costos de obstáculos. Para volver al perfil base, poner
`SALUS_ROUTE_PREFERENCE=false` y reiniciar el servicio siguiendo el procedimiento
habitual de operación real. La primera pasada queda pendiente de validación
supervisada en hardware. El ejecutor, el servicio de metas geográficas y
sus consumidores deben usar el mismo overlay de `salus_interfaces`, ya
que el servicio admite coordenadas de mapa preparadas.

<a id="despacho-híbrido-opcional"></a>

## Despacho híbrido de navegación

El servicio y los dos lanzamientos reales usan por defecto recepción C++ y
arbitraje Python con el horizonte deslizante activo. Si se omite el selector,
su valor sigue al del horizonte. El perfil por tramos conserva Python.

Antes de actualizar, revisar `SALUS_REAL_HYBRID_DISPATCH` en el entorno efectivo.
Un `false` explícito de una instalación anterior mantiene Python. Para elegir
el híbrido, usar `true` con el horizonte activo. Los lanzamientos directos usan
el argumento `real_hybrid_dispatch`. El cambio se aplica al arrancar. No hay que
reemplazar el archivo de campo por el ejemplo.

El híbrido requiere el módulo compilado
`salus_navigation_dispatch`, horizonte deslizante, retención por colisión,
detección de obstáculos y reloj del sistema. Una combinación incompatible
se rechaza. El proceso no cambia de ejecutor si falla un trabajador.

Hasta ahora el perfil se probó en PC con entradas sintéticas. Para una futura
activación autorizada con el robot detenido, comprobar el mensaje
`Hybrid real: rclcpp inputs and steady watchdog`, un único publicador
`nav_command_server` en `/cmd_vel_final`, los [receptores esperados](../../src/salus_navigation/README.md#despacho-híbrido-en-el-perfil-real)
y la frescura de la odometría y la percepción. Conservar el resto del perfil de
campo. Para volver a Python, dejar la variable en `false` en el siguiente
arranque autorizado. No desactivar el horizonte para cambiar de ejecutor.

## Horizonte deslizante de patrulla

El servicio activa el horizonte en rutas compatibles si se omite
`SALUS_REAL_ROLLING_HORIZON` o vale `true`. Una configuración de campo
que ya indique `false` conserva el modo por tramos al actualizar. El
lanzamiento directo también lo activa por defecto y permite desactivarlo
con `real_rolling_horizon:=false`. El ajuste de Gazebo es independiente. Requiere actualizar
juntos el ejecutor, el árbitro, el árbol y el plugin de Nav2.

La opción está pendiente de validación en hardware. Antes de una prueba de
movimiento, verificar en reposo los datos de localización, odometría y obstáculos,
la prioridad manual y la disponibilidad del E-stop. En una ventana de operación
autorizada, con el vehículo detenido y la patrulla cancelada, volver a `false`
en el siguiente arranque recupera el perfil por tramos. La unión de rectas
cortas pertenece al ejecutor común y se conserva.
Ver [alcance y evidencia](../migration-evidence/intent/rolling-horizon-sim.md).
