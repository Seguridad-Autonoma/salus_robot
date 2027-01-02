# salus_control

- Responsabilidad: arbitraje final, actuación, telemetría y estimación de batería.
- No contiene: decisiones de misión, UI ni drivers de sensores.
- Interfaces migradas: `/cmd_vel_final`, `/controller/status`,
  `/controller/telemetry`, `/controller/drive_telemetry`, `/battery_state`,
  `/battery_mission_guard`, la observación `/vehicle/command_shadow` y servicios
  `/sim_battery/*`.
- Compatibilidad de salida: `legacy_vehicle_command_adapter` consume cada
  `/cmd_vel_final` como `interfaces/msg/CmdVelFinal` y lo traduce a
  `salus_interfaces/msg/VehicleCommand` en unidades Ackermann SI. La salida
  `*_shadow` es observacional por defecto; sólo adquiere autoridad sobre Gazebo
  cuando se selecciona explícitamente el modo canónico de simulación. Nunca
  tiene conexión habilitada hacia UART o hardware.
  Usa timestamp de recepción, vigencia de `0.7 s` y conserva explícitamente la
  semántica histórica `brake_pct > 0 -> emergency_stop`.
- `input_wire_type=salus_interfaces` es el default para los productores de
  simulación. La coexistencia con `ROS2_SALUS` fija explícitamente
  `input_wire_type=interfaces` en el perfil real read-only; cada nodo crea una
  sola suscripción del tipo elegido y rechaza cualquier otro valor.
- Comparación shadow: `vehicle_command_shadow_comparison` correlaciona por FIFO
  la entrada legacy `interfaces/msg/CmdVelFinal` y el shadow canónico con
  timeout monotónico, tolerancias explícitas y colas acotadas.
  Publica únicamente `DiagnosticArray` en
  `/vehicle/command_shadow/diagnostics`; sus divergencias quedan latched en
  contadores y no bloquean ni modifican el comando autoritativo.
- Consumidor canónico `dry_run`: valida rangos, finitud, enum, timestamp,
  vigencia y monotonía; limita `valid_for` a `0.7 s` y aplica un watchdog de
  recepción monotónico. E-stop, disable y freno inhiben movimiento efectivo.
  Publica sólo `/vehicle/command_dry_run/diagnostics`, con
  `authoritative=false`; no tiene conexión a ningún backend.
- Entrada canónica simulada: `command_input_mode=canonical_vehicle_command`
  conecta la misma política validada al único backend `sim_gazebo`. El default
  continúa siendo `legacy_cmd_vel`; el modo canónico con UART se rechaza al
  iniciar. El ángulo se cuantiza al porcentaje entero del backend existente;
  aceleración, jerk y velocidad de giro de dirección aún no son aplicados por
  el plugin simulado.
- Batería 48 V: la ESP32 entrega una muestra calibrada y estabilizada. SALUS no
  aplica filtros EMA de la batería de plomo anterior: `53.5 V` es referencia
  superior, `47.0 V` LOW, `45.0 V` CRITICAL y `44.5 V` el mínimo. El porcentaje
  es sólo orientación de operador; la guardia de misión se enclava tras `30 s`
  continuos a `<=46.5 V` y se limpia tras `30 s` a `>=48.0 V`.
- Perfil físico MVP: `control_real_uart.launch.py` contiene un único
  `controller_server_node`, con `transport_backend=uart` y
  `command_input_mode=legacy_cmd_vel`. Es una autoridad física deliberada y no
  debe combinarse con perfiles read-only/shadow ni usarse antes del cutover.
- Estado: primer corte funcional en simulación. El perfil UART está especificado
  y probado estructuralmente, pero no fue conectado ni validado en hardware.
- Prueba: `colcon test --packages-select salus_control`.
- Launches parciales: `ros2 launch salus_control control_sim.launch.py` y,
  sólo para el cutover físico autorizado, `ros2 launch salus_control
  control_real_uart.launch.py`.
- Signo simulado: `sim_invert_actuation_steer_sign` es booleano, default `false`;
  sólo invierte el ángulo enviado al plugin de Gazebo. El perfil canónico lo
  mantiene desactivado para preservar `angular.z > 0 -> yaw > 0`.
- Presets: `full`, `under_load`, `watching`, `return_home_rest`,
  `return_home_load`, `stale`, `suspect` y `unavailable`.


### Diagnóstico de recepción de `/cmd_vel_final`

En modo `legacy_cmd_vel`, `salus_controller` registra `cmd_vel_final rx` en INFO
cuando cambia la fuente, el sentido de marcha (incluida la parada), la
habilitación, el freno, la parada de emergencia o la limitación de velocidad
o dirección. También registra la reanudación después de superar
`auto_timeout_s`. Las advertencias de saturación mantienen su nivel.

Cada recepción aceptada actualiza el mando y su marca de tiempo, aunque
sólo cambien la velocidad o el ángulo. Para ver la conversión de cada muestra,
usar `--ros-args --log-level salus_controller:=debug` en el proceso de control.
Esto aumenta el tráfico de `/rosout`. Para contar órdenes de entrada, observar
el tópico `/cmd_vel_final` directamente.

### Low-speed command invariant

`vx_min_effective_mps` is not an output speed floor. Positive commands above
the deadband preserve the upstream requested speed (subject only to the configured
maximum). The value is retained only as a virtual steering-reference speed when
linear velocity is effectively zero, so a downstream adapter never increases a
Nav2 or safety slowdown command.

### Ackermann turning authority

`/cmd_vel_final.angular.z` is converted to requested curvature using the
command's linear speed (or the documented near-zero steering reference), then
to steering with the wheelbase. The applied steering is limited by the smaller
of the physical `steering_limit_rad` and the source-specific operational
limit. This saturation remains observable as requested/applied curvature and
steering plus `steer_saturated`. There is intentionally no fixed
`max_abs_angular_z`: such a yaw-rate cap would impose a speed-dependent second
curvature authority rather than a fixed Ackermann steering limit.

## Independent battery source

`battery_source` (string, default `transport`, enum `transport|external`) selects
simulation/legacy transport samples or the generic measured BMS input.
`control_real_uart.launch.py` defaults to `external`; simulation retains transport.
`battery_backend_state_topic` (string, default `/battery/backend_state`) is the
reliable/volatile depth-10 BatteryState input. The controller remains the only
publisher of `/battery_state` and `/battery_mission_guard` (depth 10).
External mode never reads or falls back to ESP32 battery measurements. It preserves
BMS voltage, SOC, current, capacities and cell measurements. Invalid/absent,
duplicate, old and future-stamped input does not refresh availability. The existing
`battery_telemetry_stale_timeout_s` (3 s) expires measurements; stale state publishes
unknown percentage/voltage/current with present=false. Missing data resets voltage
persistence timers but never clears a latched HOME recommendation. The existing
46.5 V / 30 s latch and 48 V / 30 s clear use BMS voltage; changing the mission
policy to SOC would require a separate reviewed change.

### Contrato Fortress corregido (#328 / ADR0017)

El plugin Ackermann recibe Twist.angular.z en rad/s. El backend sim convierte
el ángulo aplicado desde porcentaje de dirección mediante `v*tan(delta)/L`;
antes se enviaba el ángulo en radianes y el radio dependía artificialmente de
la velocidad. Freno, E-stop, signos y límites de actuador se conservan.
El cambio es sólo simulado; no modifica UART ni firmware. `/odom_raw` del plugin
integra articulaciones y no es una referencia física independiente.

### Parada remota en simulación

Con el backend `sim_gazebo`, `~/activate_remote_stop` (servicio ROS
`std_srvs/srv/Trigger` con QoS de servicios por defecto) pide freno al
100 %, inhibe tracción y activa el indicador E‑STOP del comando. El
controlador vuelve a aplicar la orden en cada ciclo, con prioridad sobre
ambos modos de entrada. La respuesta confirma que el controlador procesó
la orden. La confirmación de detención requiere telemetría de velocidad.

El puente de simulación usa `~/rearm_remote_stop` (servicio ROS
`std_srvs/srv/Trigger`, QoS por defecto) tras comprobar que la navegación
y el mando están en reposo. El controlador exige telemetría vigente con
E‑STOP y velocidad dentro de 0,02 m/s. Al rearmar descarta consignas
almacenadas y aplica reposo. Estos servicios están disponibles únicamente
en simulación.

`remote_stop_state_file` es una ruta de archivo, de tipo string. Su valor
por defecto es vacío en el launch aislado y
`runtime/control/sim-remote-stop.state` en la simulación integrada. Un
valor vacío usa memoria. Una ruta configurada guarda el enclavamiento y
el rearme con reemplazo atómico y sincronización a disco. El puente
consulta `~/get_remote_stop` (`std_srvs/srv/Trigger`, QoS de servicios
por defecto) para recuperar la parada tras su propio reinicio.

El perfil de banco UART puede habilitar los mismos servicios con
`enable_uart_remote_stop` (booleano, por defecto false). Exige una ruta
persistente. Si el archivo aún no existe, arranca a velocidad cero con
tracción inhibida y el freno liberado. Su uso
requiere un firmware que retenga E‑STOP durante una pérdida de UART.

`remote_link_monitor` acepta `operator_health_url` (string HTTP(S)
sin credenciales). Exige HTTP 204 y comprueba cada 5 s con timeout de 2 s. Publica
`/salus/remote_link_connected` y `/salus/remote_link_pause_due` con tipo
`std_msgs/msg/Bool`, fiable y transient local. El perfil real lo inicia
solo con `enable_remote_link_monitor` (booleano, por defecto false).
`enable_remote_link_motion_hold` (booleano, por defecto false) permite
probar la retención de consignas en el controlador. La retención queda
enclavada durante la vida del nodo. La pausa de misión y su continuación
todavía requieren integración con navegación.


`/salus_remote_link_monitor/set_paused` (`std_srvs/srv/SetBool`, QoS
de servicios por defecto) se usa desde el puente web para autorizar
la recuperación o volver a enclavar la pausa ante un fallo. La
recuperación exige una nueva respuesta HTTP 204 del endpoint.

El [diagnóstico de fricción](../../docs/runbooks/steering-maintenance.md)
reutiliza SteeringMaintenance y el único propietario de UART. Permanece
inactivo al arrancar. La extensión v4 permite compensación explícita con ensayo de hasta 60 s (modo 4) o patrulla renovable (modo 5).

## Recepción UART

El receptor espera un byte al quedar inactivo y procesa hasta 128 bytes
disponibles por lectura. Conserva los fragmentos entre lecturas y el timeout
de 50 ms. La publicación ROS mantiene su frecuencia. El contador
`rx_parse_drops` contabiliza bytes descartados durante la resincronización.
Ver [ensayos y límites de la recepción UART](../../docs/migration-evidence/intent/uart-bounded-rx.md).

## Muestras de ruedas

El parámetro booleano `enable_wheel_samples` vale `false` por defecto.
El perfil integrado `real_mvp.launch.py` lo activa para el transporte UART.
El controlador publica `salus_interfaces/msg/DriveTelemetry` en
`/controller/wheel_samples` para el único adaptador Ackermann. El publicador
usa QoS fiable, volátil, profundidad 1 durante la vida del nodo. Cada 50 ms
toma la última recepción nueva. Una lectura repetida no renueva el movimiento.
Al vencer la frescura sigue enviando el indicador `fresh=false` para que el
adaptador publique velocidad cero. La telemetría general continúa a 10 Hz.
Ver [pruebas y límites](../../docs/migration-evidence/intent/wheel-samples-20hz.md).

En Gazebo, el perfil integrado de Ackermann admite `sim_wheel_hz:=20`
para muestrear las ruedas cada 50 ms de simulación y conservar la
telemetría general a 10 Hz. La frecuencia predeterminada sigue en 10 Hz.
Ver [mediciones y relojes](../../docs/migration-evidence/intent/wheel-samples-20hz.md).

## Diagnóstico pasivo ESP32 y vigencia del control UART

La extensión opcional 0xF3 está definida en ESP32_SALUS/ESP32_UART_PROTOCOL.md
(f16fd14). El consumidor debe actualizarse primero. El proceso de control es
el único propietario del puerto. Para consultar desde un entorno ROS de la
Jetson sin abrir otro descriptor ni enviar órdenes al controlador, usar

```bash
ros2 service call /controller/sensor_history std_srvs/srv/Trigger '{}'
```

El JSON de `message` contiene `fresh`, `active`, `boot`, `latest_seen`,
`missing_in_window` y `events`. Cada evento identifica arranque, secuencia,
tiempo desde arranque en ms, hora Unix estimada en segundos según la recepción,
fallos activados y despejados, patrón Hall y motivo de bloqueo si existe.
La hora depende del reloj de la Jetson y de la demora del transporte.
La edad se calcula módulo 2^32 ms (ambigua tras unos 49,7 días).
`success` indica datos recientes o historial disponible. Para conocer el
estado actual verificar siempre `fresh`. En simulación, con firmware anterior
o tras más de 2 s sin detalle, `active` es null. Una lista vacía indica que
no se observaron las alertas cubiertas, sin garantizar integridad física.
El resumen se publica también en `/controller/telemetry` como `sensor_health`.

La ESP32 conserva 32 transiciones en RAM y repite hasta dos registros/s
(86 B/s) con prioridad para control y mantenimiento. Tras reconexión dejar
completar una vuelta de unos 16 s en condiciones estables. Los huecos se
calculan sobre las últimas 32 secuencias del arranque observado hasta la
mayor recibida. El proceso ROS retiene 64 eventos únicos y registra cada
novedad como `ESP32_SENSOR` a nivel INFO fuera del hilo serie. El historial
anterior a un reinicio depende de los eventos ya recibidos y de la retención
del log. Con firmware previo el bit de alerta por sí solo carece de validez.

La actualización atómica del backend UART de ROS vence a los 700 ms.
El hilo serie entonces deshabilita la tracción y envía velocidad y dirección
cero, conservando freno y parada de emergencia. Este plazo local es adicional
al de arbitraje y al de pérdida de enlace del firmware. No cubre las órdenes
individuales de la CLI de banco. Pendiente validar temporización y carga en hardware.

## Registro de tracción y Hall

La extensión pasiva 0xF4 de ESP32_SALUS 7b04185 publica lotes de hasta cuatro
muestras nuevas en `traction_samples` de /controller/telemetry. Con firmware
anterior se omite ese campo. /controller/sensor_history incluye `traction`
con frescura propia de 3 s, última muestra, descartes de la cola local y hasta
32 ventanas con rechazos. Los eventos 0xF3 mantienen su semántica anterior.
El [procedimiento de medición](../../docs/runbooks/traction-capture.md)
describe los campos, las limitaciones y la comparación con GNSS.

### Dirección · Compatibilidad de diagnóstico PWM

La telemetría ordinaria y la adquisición pasiva del AS5600 (0xF5) siguen
su propio contrato. Para la captura detallada por el servicio de mantenimiento
del controlador, antes de salir y fuera de otro ensayo, ejecutar
`ros2 run salus_control steering_maintenance comprobar-pwm`. Consulta la
revisión, el estado, el perfil guardado y el activo, la disponibilidad del
búfer y el estado del observador. Sale con error si la extensión no se confirma
o si hay una sesión en curso. Esta comprobación no dispara la captura.
La validación del reloj y las parejas de muestras DT se hace durante la descarga.

Si la revisión no coincide con `steering_firmware_revision`, la respuesta
v1 a la operación 11 debe identificar la imagen con ocho dígitos hexadecimales
en minúscula distintos del identificador nulo. El cliente consulta el perfil
guardado con la operación 5 y la carga NV. Una respuesta con resultado cero
y marca N acredita la extensión de diagnóstico del 18/12. Una respuesta que
simplemente devuelve el perfil activo no sirve. Se mantienen versión, CRC,
ticket y plazo. Ante reinicio detectado, otro firmware o transacción fallida
se debe verificar otra vez. No se persiste ni se sustituye el SHA de control.

El permiso adicional cubre únicamente el registro en RAM (1, 2, 3, 4) y las
lecturas de perfil y estado (5, 10, 13) con los formatos conocidos. Armar y
liberar cambian la memoria de captura. Preservar el registro anterior y
trabajar con un solo operador. `tools/capture_steering_pwm.py` fija la revisión
de la primera consulta para toda la serie y permite exigir otra con
`--revision`. Las operaciones de ajuste, persistencia y compensación siguen
requiriendo la revisión exacta. OTA y freno conservan sus verificaciones
independientes. Una versión futura que cambie el contrato debe cambiar el
identificador del protocolo o de la extensión antes de reutilizar las operaciones.

### ESP32 #39 · Compatibilidad del mantenimiento OTA por UART

El controlador sigue siendo el único dueño del puerto. Con el servicio
`steering_maintenance_enabled` activo, `ros2 run salus_control ota_window probe`
consulta solo la revisión (11) sin encender la radio. Es compatible con el
firmware de campo `bdb10b82`. El estado clásico (0) sigue disponible.
La lectura de revisión invalida el testigo de sesión del observador, por lo
que se debe hacer fuera de un ensayo de dirección.

El parámetro de arranque `ota_firmware_revision` es un string sin unidades,
vacío por defecto (radio deshabilitada desde el controlador) o los ocho
primeros dígitos hexadecimales en minúscula del commit de firmware autorizado.
El modo opcional `managed` exige parada UART persistente y lee `ota-revisions`
junto al archivo de parada en cada consulta de revisión. Admite una revisión
o dos separadas por un espacio y terminadas en LF. La herramienta sustituye
el archivo de forma atómica antes de actualizar y conserva el par para la
recuperación. Si falta o es inválido se deniega la radio. No se consulta el
disco desde los hilos UART ni se cambia la autorización para dirección.

Se propaga desde `SALUS_OTA_FIRMWARE_REVISION` en el perfil real. En campo
se configuró `f1cad313` para la versión permanente el 27/12/2026. El valor
`74f5e235` corresponde al ensayo temporal de reversión. Este permiso es independiente de
`steering_firmware_revision` y no permite modificar la dirección. La revisión
configurada para dirección en campo, `f16f7d09`, difiere de la observada.
Los permisos de escritura de dirección siguen sujetos a su comprobación actual.

Las acciones `status`, `open` y `close` leen primero la revisión. Solo una
coincidencia reciente (8 s, para cubrir los 5 s de sondeo y el transporte)
permite emitir los comandos 32–34. Una nueva consulta, el cambio de arranque
detectado por F3 o un ticket vencido invalidan el permiso. Durante el ensayo
puede no haber F3. La apertura exige parada remota mantenida y las condiciones
locales del firmware. Abrir el AP no acredita que sea posible flashear.
En el ensayo temporal se indica `upload=blocked`. El cliente nunca transfiere
firmware ni se ejecuta automáticamente al iniciar el servicio.

Con el robot inmovilizado, la Jetson en `b649229` verificó el ciclo de apertura
y cierre, la autenticación OTA sin imagen y la consulta de estado después de
validar `f1cad313`. El estado final fue `AP=off`. La prueba de campo cubrió
el controlador de esa versión y la parada mantenida. El cliente indica
`upload=unverified` cuando se requiere comprobar la autenticación por separado.
Ver el [registro de campo](https://github.com/Seguridad-Autonoma/ESP32_SALUS/issues/39#issuecomment-8125993581).

### Freno momentáneo de Cockpit en UART

En [mando manual](../../docs/decisions/0022-manual-service-brake.md), soltar
el freno y dejar el acelerador en reposo permite pedir marcha de nuevo.
El controlador espera una muestra reciente de la ESP32 posterior al envío,
con freno 100 %, fuente NONE, velocidad válida y sin fallos ni E-STOP.
No reproduce una orden retenida. Un mando vencido durante la retención,
pérdida de permiso o pausa de enlace escala a emergencia.

La consulta UART de revisión se ejecuta también con el freno de trayectoria
desactivado. Verificar `manual_service_brake_available` en `/controller/status`.
Solo se admiten `a84e7e5b` y `b4b86cb3`. Sin confirmación se mantiene E-STOP.
El botón de parada remota sigue requiriendo rearme explícito.
[Pruebas de software y límites del banco](../../docs/migration-evidence/intent/manual-service-brake.md).

### Prototipo local de freno por margen de ruta

El perfil completo real solicita `experimental_path_brake` en ambos nodos
por defecto con horizonte deslizante y retención por colisión. El servicio
acepta `SALUS_EXPERIMENTAL_PATH_BRAKE=false` para desactivarlo. Los nodos
aislados y la simulación siguen desactivados por defecto.

El controlador consulta una vez la revisión por UART al arrancar, con la
operación de lectura 11 y el presupuesto de transmisión existente. Solo
las revisiones `a84e7e5b` y `b4b86cb3` habilitan esta trayectoria.
La consulta interna no concede permisos
OTA ni de dirección. Sin confirmación, ante una revisión distinta o al detectar
un cambio de arranque de la placa se usa la parada de emergencia.
Un nuevo identificador válido de arranque en 0xF3, 0xF4 o 0xF5 invalida
los permisos y la respuesta pendiente. 0xF4 y 0xF5 no acreditan la vigencia
de 0xF3 ni autorizan el freno por sí solas. Verificar
`path_brake_available` en el estado automático además de los parámetros.
Antes de patrullar se requiere verificar el comportamiento físico con
tracción aislada, incluida pérdida de UART y retorno de RC.
La trama UART v2 conserva sus siete bytes.

Con horizonte real, meta activa y movimiento autorizado, el árbitro puede
marcar el freno por `REPLAN/clearance_degraded` como
`CmdVelFinal.SOURCE_PATH_BRAKE` (4). El único formato admitido tiene Twist
cero y freno 100. La publicación conserva tópico, QoS y ciclo de vida. El
controlador UART aplica tracción deshabilitada, velocidad y dirección cero,
freno 100 sin solicitar el enclavamiento E-STOP. Con la opción desactivada
o el formato inválido, la fuente 4 se trata como emergencia. El adaptador
canónico de sombra trata la fuente nueva como inválida con parada completa.
Revisar también consumidores externos que supongan fuentes de 0 a 3.

El árbitro mantiene el bloqueo hasta KEEP_PATH. El controlador descarta
avance previo a observar telemetría reciente posterior a la entrega del
freno al transporte, con freno 100, fuente NONE, enlace vigente y sin
E-STOP ni failsafe. Solo una orden automática positiva posterior puede
reanudar. No se inserta neutro y no se concede marcha por tiempo. El
vencimiento del mando durante la retención escala a emergencia. El sello
de recepción de telemetría no es un acuse numerado de la trama UART.
El límite de odometría de 250 ms y la parada remota siguen vigentes.
Ver la [evaluación local](../../docs/FRENO_TRAYECTORIA_438.md).

La [revisión del rearme](../../docs/decisions/0020-path-brake-release.md)
exige en ambos receptores del perfil real una publicación DDS de
`/cmd_vel_safe` posterior al permiso efectivo. El instante de recepción
del callback no acredita que la orden sea nueva. Una salida automática
que puede reanudar el freno de trayectoria transmite en `CmdVelFinal`
la referencia del último freno y el instante de publicación de la muestra.
El controlador rechaza muestras sin marca, anteriores o simultáneas a la
recepción del freno, futuras, repetidas tras rechazo por telemetría o de
más de 250 ms. El formato nuevo exige recompilar productores y consumidores
juntos. La colisión prevista conserva el enclavamiento de emergencia.

## Diagnóstico opcional del AS5600 en la ESP32 clásica

El receptor reconoce 0xF5 v1 según `ESP32_SALUS/ESP32_UART_PROTOCOL.md`.
Funciona con firmware anterior. La Jetson no solicita datos ni abre otro
puerto. El diagnóstico no actualiza la telemetría de control ni la frescura
de la rueda. Un CRC incorrecto suma un error de recepción. Las versiones
desconocidas con el mismo tamaño se ignoran.

`/controller/telemetry` incluye `steering_samples` solo si hay observaciones
nuevas, hasta cuatro por publicación. La cola conserva como máximo 16 y
descarta muestras con más de un segundo desde su recepción. El JSON del
servicio `/controller/sensor_history` incluye `steering` tras recibir datos.
Contiene `latest`, `rx_fresh` y `overruns` por saturación o vencimiento en
la cola. Al vencer el segundo, latest pasa a null. El éxito del servicio
sigue indicando disponibilidad del historial 0xF3.

- Comparar `boot`, `seq` y `tx` para identificar arranque, emisión de
  diagnóstico y ciclo de control. El receptor no empareja por proximidad.
- `angle_cdeg` copia el ángulo centrado de ese ciclo o null. No reconstruye
  el ángulo de otros ciclos. `end_us`, `read_us` y `age_us` son tiempos en la
  ESP32. La edad se mide al iniciar la codificación y puede ser null.
  `rx_unix_s` registra la hora del receptor. Son relojes distintos.
- `attempts` cuenta lecturas y `faults` rechazos de AngleGuard. Los incrementos
  `new_attempts` y `new_faults` y el número de diagnósticos faltantes `missing`
  son null en la primera observación, tras cambio de arranque o tras una pausa
  superior a un segundo. Una emisión pospuesta no crea un salto de secuencia.
- Una observación recién recibida puede contener una lectura repetida.
  Revisar `new_attempts` y `age_us` antes de interpretar un ángulo constante.
  Las muestras son parciales y no permiten certificar todos los plazos del PID.
