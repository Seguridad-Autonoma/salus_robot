# salus_bringup

Propietario de las composiciones completas y perfiles operativos. No contiene
algoritmos, drivers ni contratos.

## Navegación en FLOAT con el guard activo

En `real_mvp.launch.py`, `allow_float_navigation:=auto` habilita la validación
de FLOAT si `gnss_guard_mode:=active`. `false` conserva la exigencia de FIXED
y `true` requiere el guard activo. Se conserva el valor general `off` del
guard. Ver [condiciones y auditoría](../../docs/migration-evidence/intent/float-navigation.md).

## Observación RTK/GNSS en coexistencia

`rtk_gnss_observation.launch.py` observa el estado RTK/GNSS del stack legado y
lo expone bajo `/salus/hardware/...` sin intervenir en su cadena activa:

```bash
ros2 launch salus_bringup rtk_gnss_observation.launch.py
```

El perfil predeterminado es `delivery_backend:=disabled` y
`delivery_enabled:=false`. `pixhawk_mavros` añade observación `GPSRAW` y deja al
adaptador como única autoridad del estado canónico; con `delivery_enabled=false`
no crea un publicador RTCM hacia MAVROS. La combinación `pixhawk_mavros` +
`true` está reservada para una validación aislada después de detener el bridge
legado. `direct_usb` falla explícitamente como no implementado. El launch no
inicia NTRIP, MAVROS/FCU, UART, TF ni nodos de movimiento.

El perfil se puede desactivar por completo con `enabled:=false`. En el perfil
predeterminado, el único receptor de correcciones es un contador dry-run. Los
parámetros declaran un solo tipo legado de RTCM
(`uint8_multi_array`), las entradas legacy, las salidas canónicas y el timeout
de frescura (`stale_timeout_s:=5.0`). Este launch no abre clientes de
correcciones, conexiones de receptor ni rutas de actuación; tampoco inicia TF
global ni nodos de movimiento.

## Entradas Pixhawk en coexistencia

`pixhawk_sensor_inputs.launch.py` adapta IMU y GNSS del MAVROS ya operativo sin
iniciar hardware ni actuación:

```bash
ros2 launch salus_bringup pixhawk_sensor_inputs.launch.py
```

Mientras `ROS2_SALUS` es propietario del robot, las salidas lógicas usan
`/salus/imu/data` y `/salus/gps/fix` para no competir con `/imu/data` ni
`/gps/fix`. El launch sólo contiene el adaptador y selectores read-only; no
publica TF, abre UART, llama servicios ni envía comandos.

## Perfil real de observación/coexistencia

`real_observation.launch.py` compone exclusivamente adaptadores que consumen
los tópicos ya publicados por `ROS2_SALUS`; no inicia ni toma propiedad de
hardware. Es el primer perfil que se puede ejecutar junto al servicio legacy:

```bash
ros2 launch salus_bringup real_observation.launch.py
```

Incluye las entradas Pixhawk read-only, la observación RTK/GNSS, telemetría
legacy a mediciones canónicas, la traducción `/cmd_vel_final` a
`/vehicle/command_shadow` y su comparación diagnóstica. La entrega RTCM queda
fijada internamente en `delivery_backend:=disabled` y
`delivery_enabled:=false`; el launch no expone argumentos para cambiarlo.

No contiene UART/serial, MAVROS nuevo, NTRIP, RS16, TF, EKF/navsat, Nav2,
Collision Monitor, arbitraje de comandos, Web/Cockpit ni cámara. Por ello la
ausencia de Pixhawk/GNSS o LiDAR deja sólo datos ausentes/stale según cada
adaptador, sin abrir drivers ni cambiar fuentes. La validación física posterior
será estrictamente read-only y estacionaria.

## Perfil real de shadow de localización

`real_localization_shadow.launch.py` compone el perfil de observación ya
validado más **un solo** EKF local sin autoridad:

```bash
ros2 launch salus_bringup real_localization_shadow.launch.py
python3 tools/observe_localization_shadow.py --duration 60
```

Equivaldría a lanzar por separado `real_observation.launch.py` y
`localization_real_shadow.launch.py`; el wrapper no añade nodos propios ni
capacidad nueva. Su salida es únicamente
`/salus/localization_shadow/odometry/local`, y `ROS2_SALUS` conserva la
autoridad de `/odometry/local`, `odom -> base_footprint`, el resto del TF, el
hardware y el control.

El wrapper **no declara ningún launch argument**: no hay forma de habilitar
entrega RTCM, TF, `use_control`, UART, Nav2 ni propiedad de hardware desde él, y
hereda sin cambios las restricciones demostradas para `real_observation.launch.py`.
Tampoco mueve el robot ni implementa localización global.

Se ejecutó de forma estacionaria junto al `ROS2_SALUS` en vivo el 2026-09-02:
los nueve nodos compusieron correctamente, el shadow publicó de forma continua,
`/odometry/local` y `/tf` conservaron exactamente la autoridad legacy y el
cierre dejó el contenedor en `Exited (0)` sin procesos huérfanos. La evidencia
completa está en
`docs/migration-evidence/intent/physical-local-localization-shadow-hardware-2026-09-02.md`.

## Checkpoint integrado de simulación

El launch actual reúne movimiento Ackermann, controlador simulado, localización
local/global, LiDAR, seguridad y Nav2. Rutas, patrulla, snapshots y Cockpit se
habilitan explícitamente para mantener el diagnóstico básico más liviano. Sigue
siendo un checkpoint de migración, no un bringup operativo final.

```bash
ros2 launch salus_bringup integration_sim.launch.py
```

Para validar la entrada canónica de actuación en simulación:

```bash
ros2 launch salus_bringup integration_sim.launch.py \
  command_input_mode:=canonical_vehicle_command
```

El valor predeterminado continúa siendo `legacy_cmd_vel`. Este selector es
independiente de `vehicle_io_profile`, que elige mediciones y odometría.
El escenario `tools/smoke_navigation_canonical_sim.sh` valida que una meta Nav2
atraviesa el arbitraje único de `nav_command_server`, la traducción temporal a
`VehicleCommand`, el consumidor canónico y el backend Gazebo. No publica
directamente en `/cmd_vel_final`.

## Perfil explícito sin detección local

Para robots donde la detección local de obstáculos no está instalada ni forma
parte del alcance operativo:

```bash
ros2 launch salus_bringup integration_sim.launch.py \
  capability_profile:=no_obstacle_detection
```

El default `obstacle_detection` conserva LiDAR, obstacle layers y collision
monitor. El perfil degradado no inicia la tubería LiDAR ni fabrica scans vacíos;
mantiene keepout, PathHealth, watchdogs, arbitraje, freno y E-stop. Un relay
declarado conserva la frontera `/cmd_vel_safe`, pero no afirma protección
anticolisión. La selección sólo ocurre al arrancar y jamás como fallback ante
una avería.

## Perfiles explícitos de IMU y orientación

Los ejes de sensores se seleccionan por separado y nunca hacen fallback:

```bash
ros2 launch salus_bringup sim_operational.launch.py \
  imu_source:=imu_primary \
  orientation_source:=course_over_ground
```

También se aceptan `imu_secondary` y `external_heading`. En la simulación
actual no existe productor para la IMU secundaria, de modo que elegirla deja
la entrada lógica ausente. El heading externo sí dispone de un fixture de
ground truth para probar el cableado; no representa hardware dual-GNSS.

Con Gazebo y RViz visibles:

```bash
./tools/sim.sh
```

El helper también carga automáticamente ROS dentro del contenedor. Para CI o
depuración sin ventanas se puede usar `./tools/sim.sh --headless`.

El LiDAR ligero se mantiene por defecto. Para probar el barrido RS16 en el
mismo mundo, usar `./tools/sim.sh --rs16`, también con `--headless` o
`--cockpit`. La opción equivalente de ROS es `sim_lidar_profile:=rs16`.
En Polo y en la cola de obstáculos, anteponer `SALUS_SIM_LIDAR_PROFILE=rs16`
al comando habitual con una compilación que incluya el perfil.
Ver [perfiles de simulación](../salus_simulation/README.md).

En Linux x86_64, los lanzadores `sim.sh`, `sim_operational.sh` y Polo prefieren
NVIDIA si la imagen abre un contexto OpenGL mediante EGL. Si la comprobación
falla, usan llvmpipe con dos hilos. Para comparar, anteponer
`SALUS_POLO_RENDERER=cpu` o `SALUS_POLO_RENDERER=nvidia` al comando. Esta última
opción exige que la comprobación tenga éxito. Con ventana también se requiere
un servidor X compatible con NVIDIA. Confirmar el dispositivo efectivo en
`GL_RENDERER` del registro de OGRE. Los comandos directos de ROS no montan
dispositivos del host.

El clasificador radial de suelo usa C++ en ambos perfiles de renderizado,
igual que en el lanzamiento real del RS16. En Gazebo la GPU genera la nube
simulada. En el robot la nube viene del sensor.

Para control manual desde el host: `./tools/cmd_vel_sim.sh straight`, `left`,
`right` o `brake`. La shell de diagnóstico `./tools/shell.sh` usa el mismo
contenedor que la simulación.

## Cockpit en simulación

```bash
./tools/sim.sh --cockpit
cd ../cockpit && npm run dev
```

Usar el preset **Simulation** con `localhost:8766`. El flag activa el bridge
WebSocket y los subsistemas de ruta, patrulla y snapshot que consume Cockpit.
No inicia una cámara ni permite validar hardware real.

Los launches `*_skeleton.launch.py` se conservan como marcadores de los futuros
bringups finales `sim.launch.py` y `real.launch.py`.

## Perfil operacional de simulación remota

`sim_operational.launch.py` es la composición completa destinada a Cockpit y a
la validación end-to-end sin hardware:

```bash
ros2 launch salus_bringup sim_operational.launch.py
```

El perfil operacional acepta el mismo `command_input_mode`. La ruta canónica
continúa limitada a Gazebo y no habilita UART ni hardware.

El helper operativo construye el workspace y expone Cockpit:

```bash
./tools/sim_operational.sh
./tools/sim_operational.sh --headless
```

Activa por defecto navegación, keepout, rutas, patrulla/HOME, snapshots,
WebSocket compacto en el puerto `8766` y cámara PTZ simulada. La persistencia se
agrupa bajo `runtime/sim_operational`; puede cambiarse con `runtime_dir:=...`.
La ejecución de rutas usa por defecto `adaptive_dense`, con piernas densas de
hasta `20 m` y un horizonte ordenado de `60 m`; `legacy_pair` continúa siendo
un override explícito para comparación o rollback. Los mismos defaults se
propagan al perfil real.
Cuando existe `artifacts/PatrullaSencillaPolo.private.json`, el helper la usa de
forma local como perfil georreferenciado: el waypoint 1 es el datum y el spawn,
y el yaw inicial apunta hacia el waypoint 2. Usar `--generic` para omitir ese
perfil privado y volver al mundo genérico. El archivo y los artefactos derivados
no se versionan.
Usar `headless:=true` en automatización y `rviz:=true` sólo para diagnóstico
local. El sufijo `wifi` describe el perfil remoto compacto: no selecciona una
interfaz de red ni configura DDS.

El perfil está listo para validación operacional, pero no sustituye al futuro
bringup real ni demuestra capacidad de mover el robot físico.

### Reproducción georreferenciada privada de una patrulla Cockpit

Para inspeccionar una patrulla guardada sobre su ubicación satelital real sin
versionar coordenadas, exportar manualmente el valor de localStorage
`cockpit.navigation.routes.v1` a un archivo privado bajo `artifacts/`, y preparar
un run aislado:

```bash
python3 tools/prepare_georeferenced_patrol_sim.py \
  --routes-file artifacts/cockpit-routes-private.json \
  --route-name PatrullaSencillaPolo \
  --source-world src/salus_simulation/worlds/free.world \
  --output-dir artifacts/georeferenced-patrol/polo
```

Para una patrulla formal, el preparador toma HOME como datum temporal. Para una
ruta genérica sin perfil de patrulla, toma el primer waypoint como datum/spawn y
orienta el robot hacia el segundo. Configura Gazebo, `/fromLL` y
`navsat_transform`, y genera un world/mission/argumentos privados con permisos
restrictivos. También deja un fixture sólo relativo al datum para diagnóstico.
Los defaults de los launches no cambian. Ejecutar el
`launch_simulation.sh` generado para abrir Gazebo, RViz y el bridge de Cockpit;
después cargar la ruta guardada en el Cockpit usando el preset **Simulation**.

Para trazabilidad de la migración, este launch reemplaza en simulación a
`navegacion_gps/sim_global_v2_wifi.launch.py`: conserva la composición
operativa remota, pero no sus configuraciones DDS/WiFi ni `/scan_wifi_debug`.

### Real MVP battery selection

`real_mvp.launch.py` composes the isolated hardware battery adapter and an external-
battery controller. Required `battery_serial_port` identifies the battery USB
adapter independently of drive `serial_port`; optional `battery_backend`
(default `pylontech_us2000`), `battery_baud` (115200) and `battery_address` (2)
select adapter settings. `tools/start_real_runtime.sh` requires
`SALUS_BATTERY_SERIAL_PORT` and maps that device into the runtime container.
Simulation launches are unchanged. This composition has not been deployed on
hardware as part of the battery backend change.

## Selección del RS16

El argumento de inicio `lidar_profile` en `real_mvp.launch.py` se reenvía a
hardware y percepción. `tools/start_real_runtime.sh` acepta la variable
`SALUS_LIDAR_PROFILE` con los mismos valores. El predeterminado `legacy`
usa XYZI sin compensación. `enhanced` activa XYZIRT, compensación por punto
y respaldo de anillos. El cambio requiere un nuevo arranque autorizado.
Para revertir se selecciona `legacy` en el mismo punto de entrada.
Los scripts de campo personalizados requieren verificar que reenvíen el
argumento. No se cambia el perfil en caliente.

En la simulación con obstáculos, `integration_sim.launch.py sim_hybrid_dispatch:=true` selecciona el [despacho híbrido de navegación](../salus_navigation/README.md#despacho-híbrido-en-gazebo). El valor predeterminado es `false`. La opción no modifica el lanzamiento real.

En `real_mvp.launch.py`, `real_hybrid_dispatch` es independiente del selector
simulado. Si se omite, toma el valor de `real_rolling_horizon` (por defecto
`true`). Con `false` se conserva Python. El híbrido exige horizonte deslizante
y retención por colisión antes de iniciar los procesos. Ver [requisitos y
reversión](../../docs/runbooks/real-mvp.md#despacho-híbrido-de-navegación).
