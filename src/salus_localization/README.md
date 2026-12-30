# salus_localization

## Responsabilidad

Localización de SALUS: odometría Ackermann, perfiles explícitos de IMU,
orientación global, GPS/datum y EKF local/global en simulación.

## Interfaces vigentes

`ackermann_odometry` conserva la ruta de compatibilidad desde
`/controller/drive_telemetry` hacia `/wheel/odometry` y `/vehicle/twist`.
Es la autoridad seleccionada por defecto en el perfil `legacy`.
En el perfil real puede recibir `/controller/wheel_samples`. Como la
velocidad carece de dirección física, estima el signo por la solicitud
inicial y la de salida tras observar ≤ 0,03 m/s durante al menos 0,10 s.
Los cambios de mando en movimiento no invierten el signo. Un hueco superior
a `max_dt_s` o una muestra inválida descartan la confirmación de reposo.
Si no se observa el reposo entre sentidos, el signo puede ser incorrecto.
El [estudio de curvatura](../../docs/migration-evidence/intent/wheel-curvature-459.md)
compara el giro de rueda con IMU y GNSS sin modificar la odometría en ejecución.

`kinematic_ackermann_odometry` es la ruta canónica seleccionable en simulación:
consume `TractionMeasurement` y `SteeringMeasurement` desde
`/vehicle/kinematic_inputs/traction` y `/vehicle/kinematic_inputs/steering`.
Selecciona por defecto `rear_drive_wheel_equivalent` y
`virtual_center_wheel`, exige muestras `OK`, con procedencia válida y un skew
máximo de 0.05 s. Publica las mismas salidas con QoS reliable/volatile depth
10 y nunca TF; el EKF sigue siendo la única autoridad de
`odom -> base_footprint`. La primera pareja y los saltos temporales hacia
adelante publican twist válido sin integrar distancia; timestamps repetidos o
regresivos nunca producen odometría no monótona.

`integration_sim.launch.py vehicle_io_profile:=canonical` compone el adaptador
legacy, la conversión con calibración exclusiva del simulador y esta
odometría. El default `legacy` conserva la ruta histórica. Sólo una de ellas
publica `/wheel/odometry`; la comparación opcional
`compare_legacy_odometry:=true` envía la salida histórica a
`/comparison/legacy/*` y no la conecta al EKF.
En simulación `/odom_raw` alimenta `/hardware/imu_primary/data_raw`, que se
normaliza como `/hardware/imu_primary/data`. `imu_selector` publica la fuente
elegida (`imu_primary` o `imu_secondary`) como `/imu/data`; sólo la primaria
existe en el fixture actual. Elegir la secundaria no fabrica datos ni conmuta
de vuelta. El EKF publica `/odometry/local` y es la única autoridad de
`odom -> base_footprint`.

`gnss_selector` aplica la misma regla de identidad explícita a
`gnss_primary|gnss_secondary`: se suscribe sólo a la elegida, exige frame y
timestamps crecientes y no hace fallback. Conserva muestras `NO_FIX` para que
la ausencia real de posición no se confunda con silencio o con un fix válido.

## Local EKF físico en shadow

`localization_real_shadow.launch.py` arranca **exactamente un**
`robot_localization/ekf_node` llamado `salus_local_ekf_shadow` con el perfil
`config/localization_local_real_shadow.yaml`. Está pensado para correr junto al
stack `ROS2_SALUS` sin desplazarlo:

- consume `/wheel/odometry` legacy y `/salus/imu/data` (la IMU lógica del
  perfil de observación), no la odometría canónica que aún espera calibración;
- publica sólo `/salus/localization_shadow/odometry/local` y
  `/salus/localization_shadow/diagnostics`;
- fija `publish_tf: false`, `use_control: false` y
  `publish_acceleration: false` en el YAML **y** como override explícito del
  nodo, porque `robot_localization` publica TF por defecto;
- no declara ningún launch argument, así que no puede convertirse en autoridad
  desde la línea de comandos;
- no arranca robot, TF, global EKF, `navsat_transform`, heading, Nav2,
  Collision Monitor ni hardware.

Parámetros del perfil (todos heredados de `localization_local_sim.yaml`; no se
inventó tuning):

| Parámetro | Tipo | Valor | Unidad | Sentido operativo |
| --- | --- | --- | --- | --- |
| `frequency` | float | `30.0` | Hz | cadencia de publicación del shadow |
| `sensor_timeout` | float | `0.2` | s | silencio que invalida una fuente |
| `two_d_mode` | bool | `true` | — | restricción plano/yaw del vehicle |
| `publish_tf` | bool | `false` | — | nunca escribe `odom -> base_footprint` |
| `use_control` | bool | `false` | — | no consume `/cmd_vel` como entrada |
| `publish_acceleration` | bool | `false` | — | no publica `OdometryWithCovariance` |
| `odom0` / `imu0` | string | `/wheel/odometry`, `/salus/imu/data` | — | fuentes físicas usadas |
| `odom0_config` | bool[15] | pos x,y,yaw + vel x,y,yaw | — | máscara del modelo local |
| `imu0_config` | bool[15] | sólo `angular_velocity.z` | — | heading rate sin orientación |
| `odom0_queue_size` / `imu0_queue_size` | int | `10` / `20` | muestras | buffering por fuente |

Matiz importante: `robot_localization` construye su `TransformBroadcaster`
siempre, por lo que el nodo anuncia un *endpoint* `/tf` incluso con
`publish_tf=false`. La garantía es de payload — nunca emite transforms — y así
lo comprueba `test/test_localization_real_shadow_runtime.py`, que levanta el
`ekf_node` real con entradas sintéticas tipadas y exige stream `/tf` vacío y
ausencia total de publisher en `/odometry/local`.

```bash
ros2 launch salus_localization localization_real_shadow.launch.py
python3 tools/observe_localization_shadow.py --duration 60
```

`tools/observe_localization_shadow.py` es el recolector de evidencia: sólo se
suscribe, nunca publica, y reporta tasa, frames, monotonía, valores no finitos,
antigüedad de la última muestra, deltas legacy/shadow y publishers de `/tf`.

Validado en hardware de forma estacionaria y en shadow el 2026-09-02 junto al
`ROS2_SALUS` en vivo: salida continua con los frames y stamps esperados, cero
transforms aportados a `/tf` (medido por payload), cero publishers Salus en
`/odometry/local`, deltas nulos frente al estimador legacy sin retuneo y 2.3 %
de un núcleo con 22.9 MiB de RSS. Ver
`docs/migration-evidence/intent/physical-local-localization-shadow-hardware-2026-09-02.md`.
Esta validación no afirma paridad en movimiento ni localización global.

## Perfil local real autoritativo

`localization_local_real.launch.py` es el corte software autoritativo de #179.
Arranca exactamente `ackermann_odometry` y `robot_localization/ekf_node`
(`salus_local_ekf`):

- El adaptador Ackermann consume una sola entrada `DriveTelemetry` con QoS
  fiable, volátil y profundidad 10. Por separado usa `/controller/drive_telemetry`.
  En `real_mvp.launch.py`, el argumento `wheel_input_topic` remapea esa entrada
  a `/controller/wheel_samples` a 20 Hz. Se mantienen `/wheel/odometry` y
  `/vehicle/twist` como salidas.
- el EKF consume `/wheel/odometry` y `/salus/imu/data`, publica
  `/odometry/local` y es la única autoridad de `odom → base_footprint`;
- el perfil fija el wheelbase legacy `0.94`, la inversión de signo medida y
  las covarianzas reales caracterizadas; no usa `kinematic_ackermann_odometry`;
- no arranca GNSS/NTRIP, heading, perception, Nav2, UART ni owners de
  hardware. `use_sim_time=false`, `publish_tf=true`, `use_control=false` y
  `publish_acceleration=false` están fijados en el YAML y en el launch.

El test runtime sintético publica `DriveTelemetry` + IMU y verifica muestras
frescas, finitas y monótonas en ambas odometrías, además de la autoridad TF y
el rechazo de datos stale/invalidos. Este perfil es evidencia de software; no
declara validación física ni habilita movimiento del robot.

## Prueba

```bash
ros2 launch salus_localization localization_local_real.launch.py
ros2 launch salus_localization localization_sim.launch.py
./tools/smoke_localization_sim.sh
VEHICLE_IO_PROFILE=canonical ./tools/smoke_localization_sim.sh
```

## Perfil global real software-only

`global_localization_real.launch.py` compone exactamente `global_stationary_gates`,
`gps_course_heading`, `orientation_source_selector`, `navsat_transform_node` y el
EKF global. Usa el datum seleccionado de `config/datums.yaml`, con el fallback y
los overrides explícitos compatibles con legacy. El selector usa `course_over_ground`. El rumbo exige un
`GnssRtkStatus` reciente con FIXED o, en el perfil protegido, FLOAT verificado.

El EKF global es la única autoridad de `map -> odom` y publica `/odometry/global`;
`navsat_transform_node` consume esa odometría y publica `/odometry/gps` y
`/fromLL`. Este perfil no inicia hardware, Nav2 ni el EKF local, y su validación
es sintética/software-only; no declara validación en Jetson o robot.

`global_localization_sim.launch.py` añade GPS global simulado y el segundo
EKF. El NavSat raw procede de Gazebo en `/gps/fix_raw`, se normaliza a
`/gps/fix` con perfiles `ideal`, `f9p_rtk` o `m8n`, y conserva un datum fijo.
La misma autoridad de datum expone `/fromLL` para convertir coordenadas
geográficas al frame `map` de simulación.
La orientación global se selecciona exclusivamente entre
`course_over_ground` y `external_heading`. Ambos terminan en
`/localization/orientation`, consumido por el EKF global y `navsat_transform`.
El pseudo-yaw estacionario no alimenta el filtro global y la pérdida de la
fuente elegida no activa la otra. El perfil externo usa un fixture ground-truth
de simulación; no modela todavía un receptor dual-GNSS.

La IMU actual se deriva de la odometría de Gazebo para pruebas reproducibles;
no representa un modelo físico de ruido ni se usa con hardware real.

- Responsabilidad: odometría Ackermann, EKF local/global, datum y heading.
- No contiene: drivers, costmaps, planners ni modelo físico.
- Interfaces previstas: `map -> odom -> base_footprint` y odometrías tipadas.
- Estado: perfiles de simulación portados; el EKF local físico en shadow quedó validado en hardware de forma estacionaria, sin autoridad TF ni de control; odometría canónica calibrada, localización global y drivers siguen pendientes.
- Prueba: `colcon test --packages-select salus_localization`.
- Migración: caracterizar primero TF, datum fijo y gating de heading.

### Course GPS durante maniobras

`gps_course_heading` clasifica `NORMAL → STRONG_TURN → REACQUIRE` con política
pura timestamped. Usa yaw-rate **fusionado de `/odometry/local`**, velocidad y
steering medido fresco; ese EKF conserva sus fuentes IMU/ruedas y covarianzas.
No introduce otra integración de orientación publicada ni modifica GPS posición,
TF o safety. La integral relativa interna sólo verifica excursión de la ventana.

En STRONG_TURN no publica ni guarda heading GPS. Invalida una vez la ventana al
entrar y una vez al salir; REACQUIRE reúne exclusivamente fixes posteriores a
la salida confirmada. Acepta la primera ventana fiable de al menos 2 m, sin
cooldown adicional. Señales ausentes, atrasadas, futuras o no monotónicas son
incertidumbre. Un intervalo de movimiento inválido rompe la cobertura temporal.
Pequeñas oscilaciones no reinician la ventana: se verifica el rango de la
integral relativa, no la suma de magnitudes de yaw-rate. Curvas suaves pueden
invalidar geometría GPS sin ser clasificadas como STRONG_TURN.

Parámetros ROS compartidos por sim/real (todos `double`, finitos, rango > 0):

| Parámetro | Default | Unidad | Significado |
| --- | ---: | --- | --- |
| `enter_rate_rps` | 0.18 | rad/s | Magnitud sostenida de entrada |
| `exit_rate_rps` | 0.08 | rad/s | Salida; debe ser menor que entrada |
| `enter_duration_s` | 0.25 | s | Confirmación temporal de entrada |
| `exit_duration_s` | 0.35 | s | Confirmación temporal de salida |
| `turn_min_speed_mps` | 0.3 | m/s | Movimiento mínimo para clasificar giro |
| `min_steer_deg` | 5.0 | grados | Dirección que corrobora giro |
| `max_motion_age_s` | 0.5 | s | Edad máxima y hueco de cobertura |
| `max_window_excursion_rad` | 0.0872665 | rad | Excursión máxima de ventana GPS (5°) |

**La velocidad para heading** sigue siendo `min_speed_mps=0.8` del estimador.
El umbral de movimiento del detector se llama `turn_min_speed_mps` en ROS
para distinguirlo. Estos valores son candidatos de simulación, no calibración
validada de hardware. `max_abs_steer_deg`, `max_abs_yaw_rate_rps` e
`invalid_hold_s` se conservan por compatibilidad de parámetros, sin efecto en
la nueva política; ningún rumbo retenido es publicable.

Debug JSON conserva los campos existentes y añade `turn_state`, `turn_reason`
y `window_generation`; canal `/gps/course_heading/debug`, `std_msgs/String`,
productor `gps_course_heading`, consumidores observadores, QoS reliable depth 10.
El tópico IMU GPS y sus stamps originales/covarianza de yaw 0.05 rad² se conservan.

Ensayos open-loop: `python3 tools/run_heading_queue.py "$PWD" <prefijo>`;
`--jobs 2` sólo después de `tools/nav_eval.sh isolation <salida>`. La cola usa
el mismo asignador y locks de dominios que la matriz Nav2 y preserva la secuencia
recta/curva/recta/stop; `--scenarios right left gentle oscillations` selecciona
controles. Los bundles están en `artifacts/`, ignorados por Git.

### Posición GNSS: antena → base en simulación

`map_gps_absolute_measurement` publica la **posición de base_footprint**, no la
posición de la antena. Obtiene base→frame del fix mediante TF (montaje de la
URDF), rota ese desplazamiento con yaw de `/odometry/global` en frame `map`
alineado al stamp GPS y lo resta a la proyección geográfica. No usa yaw de
`odom` como si fuese yaw de `map`, ni ground truth como entrada.

La primera orientación válida de `/localization/orientation` confirma la
inicialización absoluta. Antes de ella omite GPS posición; después, la orientación
map sigue la estimación EKF durante STRONG_TURN aunque no haya heading GPS nuevo.
No publica orientación fusionable ni TF, y conserva las máscaras EKF.
`/fromLL` transforma un punto geográfico: **no** aplica el montaje de antena.
El cambio sólo está compuesto en simulación; el camino real no se modifica.

La covarianza horizontal GNSS se rota según datum, conserva el piso existente
0.05 m² e incorpora incertidumbre de yaw con `J var(yaw) Jᵀ`, donde
`J=(offset_y,-offset_x)`, más varianza del montaje. La interpolación usa el
máximo de varianza de sus extremos correlacionados; no inventa precisión por
promediar muestras de un mismo filtro. El modelo de compensación es planar.

| Parámetro | Tipo | Default | Unidad / rango | Significado |
| --- | --- | --- | --- | --- |
| `map_odom_topic` | string | `/odometry/global` | tópico no vacío | Orientación/covarianza en map |
| `map_frame` | string | `map` | frame no vacío | Marco de salida y orientación requerida |
| `base_frame` | string | `base_footprint` | frame no vacío | Base destino del montaje TF |
| `orientation_topic` | string | `/localization/orientation` | tópico no vacío | Confirmación de inicialización absoluta |
| `max_fix_age_s` | double | 0.5 | s, >0 | Edad máxima antes de omitir posición |
| `max_odom_age_s` | double | 0.5 | s, >0 | Edad máxima del heading map disponible |
| `max_heading_gap_s` | double | 0.2 | s, >0 | Hueco máximo para interpolar yaw; sin extrapolación |
| `future_tolerance_s` | double | 0.05 | s, ≥0 | Margen de orden de entrega clock/sensores |
| `mount_variance_m2` | double | 0.0 | m², ≥0 | Varianza isotrópica XY del montaje; URDF sim exacta |
| `covariance_xy` | double | 0.05 | m², >0 | Piso XY y fallback explícito para covarianza GNSS desconocida |
| `debug_topic` | string | `/gps/odometry_map/debug` | tópico no vacío | Motivo, yaw map, montaje y covarianza efectivos |

Contratos: entradas `/gps/fix` (`NavSatFix`, reliable10), `/odometry/global`
(`Odometry`, reliable10), orientación (`Imu`, sensor-data) y TF de montaje.
Salida `/gps/odometry_map` (`Odometry`, reliable10), header `map`, child
`base_footprint`, stamp original; consumidor EKF global. Debug (`String`,
reliable10) es observacional. Una cola acotada a 20 fixes espera cobertura/TF,
con timer 0.05 s y expiración según max_fix_age_s. Fix/frames/covarianzas
inválidos no producen posición; un retroceso del reloj borra historial,
inicialización y pendientes. No hay dato retenido publicado con stamp nuevo.
Un reinicio de la autoridad global requiere reinitializar también el adaptador;
la política general de reset/loss de orientación permanece en #272.

La investigación previa con `--shadows` se reproduce sobre el snapshot
`f062c15`, anterior a esta compensación. El harness/helper rechazan compensar
una medición cuyo child frame ya declara la base para impedir aplicar dos veces
el montaje. Para validar producto se usa la cola normal sin shadows.

### Alcance de la referencia de giros (#328)

Las comparaciones del14/10 contra `/odom_raw` miden acuerdo con la odometría
cinemática del plugin, no error frente a pose física independiente. La campaña
posterior incorpora `/simulation/ground_truth` sólo como observador y conserva
las dos referencias separadas. Véase ADR0017 y `docs/migration-evidence/ekf-turns-20261018/`.
IMU simulada sigue derivando de odometría cinemática; sus errores comunes con
rueda no prueban deriva de una IMU real ni justifican reabrir máscaras #60/#266
o duplicar yaw-rate global #61/#268. No se cambian defaults EKF en esta campaña.

Simulation diagnostic only: `map_gps_absolute_measurement` parameter
`compensate_antenna_position` (bool, default true) permits a paired mean-position
control with compensation disabled. False retains covariance propagation,
heading, sensor transport and mount geometry; it never changes the real navsat
path. Use only an explicit experimental wrapper, preserve its readback/debug
`compensation_enabled`, and never promote false as a product configuration.

### Protección GNSS experimental en el perfil global real

El argumento de bringup `gnss_guard_mode` es string, default `off`, valores
`off`, `shadow` o `active`. `off` conserva exactamente las entradas originales
del EKF; `shadow` evalúa el guard con esas entradas directas y no solicita
pausas; `active` conecta `/localization/gnss_guarded` y
`/localization/heading_guarded` al EKF. Son herramientas de desarrollo:
la protección nueva no está validada en hardware. Shadow observa decisiones
contra el EKF directo y no representa por sí solo la trayectoria que tendría
un EKF protegido.

La política espera tres posiciones válidas, la confirmación de posición a
0,5 m y tres pares de posición y rumbo distintos y recientes a 0,5 m y 5°.

Durante la adquisición, tanto la posición como el rumbo pueden completar el
par. Se compara el sello de medición, no la hora de llegada a ROS. El rumbo
puede ser hasta 0,60 s anterior o 0,15 s posterior a la posición. Cada señal
conserva a lo sumo una muestra pendiente. Una confirmación consume las dos
y exige sellos posteriores para el siguiente par. Así, el último rumbo de
un avance corto puede completar la alineación aunque llegue después de su
posición. Cada tópico sigue exigiendo sellos crecientes.

La reversa y la pérdida de calidad, de predicción o de confirmación de la IMU
descartan la evidencia pendiente. El cambio no espera mensajes en una cola
ni retrasa la publicación al EKF. La autorización de ruta mantiene además
las comprobaciones de frescura, calidad y pausa.

Antes de esa confirmación no aplica los rechazos de 1 m y 15°. Para el guard,
el estado RTK admisible y el fix deben ser recientes y cada covarianza horizontal debe estar en
(0, 0,25] m². Tras seguimiento, una posición a 1 m o más de la predicción se rechaza; diez
posiciones discrepantes consecutivas y coherentes (intervalo ≤ 1 s, velocidad
≤ 5 m/s más 0,3 m de tolerancia) producen `FAULT`. La pérdida de EKF durante
seguimiento también produce `FAULT`. Un salto aislado no autoriza recuperar.

En `active`, `/localization/gnss_guard/pause_due` (`std_msgs/Bool`, reliable,
transient-local, profundidad 1) solicita detener y cancelar navegación; el
servidor y el ejecutor mantienen la pausa durante la recuperación. La
relocalización se puede solicitar con `/localization/gnss_guard/relocalize` (`Trigger`)
y exige fallo, RTK reciente y diez fixes coherentes con telemetría reciente de
velocidad ≤ 0,03 m/s. Después de la alineación, navegación libera automáticamente
la pausa de localización con un diagnóstico nuevo de seguimiento apto para
ruta y detención confirmada. El campo `stationary` exige telemetría válida
de hasta 0,5 s y velocidad medida en módulo ≤ 0,03 m/s. La misión sigue
pausada hasta una nueva orden. Se conservan los servicios de mantenimiento
`/nav_command_server/release_localization_pause` y
`/route_executor/release_localization_pause` (`Trigger`).

`/localization/gnss_guard/status` (`diagnostic_msgs/DiagnosticArray`, reliable
profundidad 10) es producido por el guard y observado por navegación y el grabador de
incidentes. Contiene estado, errores, calidad, covarianzas, contadores, motivo,
edad de corrección, duración de adquisición, transiciones y pausa. Los datos
protegidos son `nav_msgs/Odometry` e `sensor_msgs/Imu`, reliable profundidad 10;
sólo los consume el EKF en `active`. Se conservan los stamps y covarianzas
originales incluso en las correcciones limitadas: ese tratamiento aún requiere
comparación cuantitativa con una alternativa que modele la incertidumbre.

### Recuperación sin servicio manual

En modo activo con RTK canónico, tras discrepancia persistente de posición
o rumbo, el guard espera diez posiciones distintas en tiempo y estables
(diámetro ≤ 0,20 m, intervalos ≤ 1 s). Requiere RTK admisible, IMU y EKF
vigentes, detención, sin reversa ni objetivo activo. Observa
`/nav_command_server/telemetry` (salus_interfaces/NavTelemetry, reliable,
volatile, profundidad 1, recepción de hasta 0,5 s). Si falta telemetría
no inicia la recuperación automática. Los errores de reloj o la pérdida
del estimador no autorizan este procedimiento.

El diagnóstico `auto_alignment=True` indica recuperación. En WAIT_POSITION
el robot debe permanecer detenido hasta confirmar la convergencia del EKF.
En WAIT_HEADING se espera avance manual recto (Cockpit con fuente PI o RC),
velocidad ≥ 0,8 m/s, dirección medida en módulo ≤ 3° y velocidad angular
en módulo ≤ 0,05 rad/s, además del curso GPS válido. No se prescribe un
tiempo fijo. La alineación exige tres pares distintos dentro de 0,5 m
y 5°. La pérdida de calidad o una salida prematura mantienen la pausa y
exigen nueva evidencia de reposo para reintentar. Tras la confirmación
hay que detenerse y salir del modo manual para pedir una ruta en Cockpit.
La recuperación no envía comandos ni reanuda patrullas.

### Confirmación de rumbo para una ruta real

Ver [decisiones sobre arranque, antena y giro](../../docs/migration-evidence/intent/gnss-restart-evidence.md)
y los límites de las pruebas de campo.

En el perfil real experimental, el diagnóstico de GNSS añade
`heading_age_s` (edad del último rumbo aceptado, o `None`) y `route_ready`.
El error angular se conserva entre mediciones, por lo que se debe consultar
también su antigüedad. La admisión requiere TRACKING, posición y rumbo
confirmados, calidad vigente, estimación disponible y tres rumbos aceptados
con discrepancia de hasta 5°. La edad del rumbo es informativa. Una parada
larga conserva la confirmación mientras el seguimiento siga sano. Se comprueba
la frescura del EKF y de la IMU (0,5 s). El guard escucha /salus/imu/data
(sensor_msgs/Imu, QoS de sensores, /imu/data en simulación). Un hueco de
más de 1 s entre muestras de IMU o un giro inválido del sensor exige nuevas
confirmaciones. También se mantienen las invalidaciones por pérdida de
calidad, discrepancias, fallos y reinicio. La continuidad de mensajes por
sí sola no permite detectar todos los sesgos del giróscopo.

Durante reversa se suspende la admisión hasta observar telemetría fresca
sin solicitud de reversa y velocidad medida de hasta 0,03 m/s en módulo.
El diagnóstico waiting_for_reverse_stop identifica la espera al soltar el mando.
La maniobra por sí sola conserva la confirmación adquirida.

A 2 Hz, el temporizador de salud admite hasta 1 s entre fixes en seguimiento
normal. La fusión, la admisión y la relocalización conservan 0,6 s. La
pérdida de calidad RTK sigue invalidando el seguimiento. El nuevo diagnóstico
no habilita movimientos ni reemplaza la pausa de localización.

### Orientación al retroceder

El curso de desplazamiento y la orientación del chasis difieren en π al
retroceder en línea recta. El estimador de curso descarta la ventana al
cambiar de sentido y exige acuerdo entre la solicitud de reversa y la
velocidad longitudinal firmada de odometría. Cuando ambas confirman la
reversa invierte el vector de desplazamiento antes de calcular el rumbo.
Los criterios de distancia, velocidad, giro y RTK siguen vigentes. Este
cálculo está aguas arriba del guard y también afecta al perfil directo.

Con el guard en seguimiento o recuperación, una solicitud de reversa fresca
selecciona una referencia temporal en /localization/heading_guarded. Se toma
el rumbo de mapa al entrar y se añade el cambio angular de
/odometry/local_global. Se excluye el curso GNSS durante esa maniobra.
La referencia local no confirma rumbo GNSS para otra misión. Solo active
alimenta el EKF con esta salida. Shadow permite observarla.

El propagador deja de emitir después de 15 s, discontinuidades angulares
o huecos mayores a 0,5 s. Requiere telemetría y odometría recientes.
Los umbrales y la varianza de 0,01 rad² son experimentales. El giro local
está correlacionado con la velocidad angular que ya recibe el EKF. Verificar
la consistencia de la covarianza y el comportamiento de salida de reversa
antes de habilitar active por defecto.

En el perfil integrado de Gazebo con `vehicle_io_profile:=legacy`,
`sim_wheel_hz:=20` conecta Ackermann exclusivamente a
`/controller/wheel_samples`. El valor predeterminado de 10 Hz usa
`/controller/drive_telemetry`. El perfil canónico y los EKF no cambian.

### Rumbo tras pérdida de RTK

El curso para fusión reconstruye la ventana tras perder FIXED. El guard
activo puede informar `visual_course_deg` (grados ENU) en FLOAT manual y
`heading_confirmed` en el diagnóstico existente. El curso visual carece
de salida hacia el selector y el EKF. Ver [pruebas y límites](../../docs/migration-evidence/intent/rtk-course-recovery.md).
La referencia FLOAT puede prolongarse con IMU y odometría local durante
un máximo de 2 s. El indicador `visual_propagated` distingue esa fase
después de 0,6 s sin curso nuevo. La referencia visual caduca al perder
datos locales o al cambiar de calidad.

### Ensayo de posición FLOAT

[Comparación de confianza gradual](../../docs/migration-evidence/intent/float-position-shadow.md)
describe el ensayo aislado con dos EKF. En ese ensayo solo el filtro secundario recibió posiciones FLOAT.
El perfil activo de #436 se describe a continuación.

### Observación de continuidad FLOAT

El ejecutable opcional `float_observer` evalúa una posible corrección y el
límite de marcha por predicción. Se inicia por separado y escribe JSONL a
stdout. No se incluye en los launches. No tiene salida al EKF, a TF, a la
admisión de rutas ni a la pausa de navegación. El [procedimiento de replay
y sus límites](../../docs/migration-evidence/intent/float-position-shadow.md#observador-pasivo-de-continuidad)
describe las entradas y la evidencia necesaria para interpretar el registro.

### Navegación experimental con RTK FLOAT · #436

El argumento de launch `allow_float_navigation` es un string sin unidades.
El valor por defecto `auto` habilita FLOAT verificado solo en el perfil real
`gnss_guard_mode:=active`. Se puede forzar `false` para exigir FIXED.
`true` exige guard activo. El guard y el estimador de curso reciben el mismo
booleano, deshabilitado por defecto en nodos sueltos. La calidad publicada sigue siendo FLOAT. El curso
visual anterior permanece independiente de la fusión.

El criterio, el ensayo aislado y las limitaciones están en la
[ficha de navegación FLOAT](../../docs/migration-evidence/intent/float-navigation.md).
Requiere validación supervisada de posición absoluta y rumbo antes de operar.
