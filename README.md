# salus_robot

[Simular Patrulla Sencilla Polo con Gazebo y RViz](docs/SIMULACION_PATRULLA_POLO.md)

[Batería de 23 escenarios de obstáculos en Gazebo](tools/obstacles/README.md) · instalación, cola compartida e informes visuales

[Optimización de la Jetson · decisiones, mediciones y validación](docs/OPTIMIZACIONES_JETSON.md)

[Despliegue real y selección del monitor de rearranque lateral](docs/runbooks/real-mvp.md#rearranque-junto-a-un-obstáculo-lateral)

Monorepo ROS 2 del robot terrestre autónomo SALUS.

> **Estado:** migración incremental. El corte de control/batería funciona en
> simulación. También existe un robot Ackermann mínimo en Gazebo Fortress y
> localización local simulada;
> el sistema completo todavía no es operativo ni debe usarse para mover el
> vehículo.

## Gazebo con Cyclone DDS

La imagen de desarrollo y Docker Compose usan `rmw_cyclonedds_cpp` por
defecto para las simulaciones, igual que la Jetson. Desde la raíz del
repositorio, actualizá la imagen y verificá el transporte antes de iniciar
Gazebo. Usá un entorno de simulación separado del rover.

```bash
./tools/up.sh
docker compose exec ros2 bash -lc 'source /opt/ros/humble/setup.bash && python3 -c "from rclpy.utilities import get_rmw_implementation_identifier as rmw; print(rmw())"'
./tools/sim.sh --headless
```

El resultado esperado es `rmw_cyclonedds_cpp`. En instalaciones nativas
de Ubuntu 22.04 con Humble, instalá `ros-humble-rmw-cyclonedds-cpp` y
ejecutá `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` en cada terminal
antes de iniciar ROS, RViz y los observadores. Al cambiar de transporte
reiniciá el daemon de la CLI con `ros2 daemon stop` y volvé a lanzar los
procesos de simulación. Para una comparación explícita con Fast DDS en
Compose, usá `RMW_IMPLEMENTATION=rmw_fastrtps_cpp ./tools/sim.sh --headless`.
Los perfiles de red aislada y la velocidad ×2 se explican en la
[guía de Polo](docs/SIMULACION_PATRULLA_POLO.md#transporte-en-el-contenedor-aislado-de-polo).

## Objetivo

Reconstruir el stack de SALUS con límites claros entre hardware, localización,
percepción, navegación, control, operación web y simulación. Este repositorio
reemplazará gradualmente a `ROS2_SALUS`; el repositorio anterior es referencia,
no una fuente para copiar carpetas completas.

## Paquetes

| Paquete | Responsabilidad |
| --- | --- |
| `salus_interfaces` | Mensajes, servicios y acciones compartidos |
| `salus_description` | Xacro/URDF, frames físicos y RViz |
| `salus_hardware` | Adaptadores MAVROS, GNSS, LiDAR, cámara y UART |
| `salus_localization` | Odometría Ackermann, EKF, datum y heading |
| `salus_perception` | Conversión y filtrado de datos LiDAR |
| `salus_control` | Arbitraje final, actuación, telemetría y batería |
| `salus_navigation` | Nav2, rutas, patrulla, zonas y observabilidad |
| `salus_navigation_bt` | Plugins Behavior Tree propios |
| [`salus_evaluation`](src/salus_evaluation/README.md) | Matrices y campañas de evaluación de navegación |
| `salus_web` | Puente ROS/WebSocket y herramientas del operador |
| `salus_simulation` | Gazebo, mundos y sensores simulados |
| `salus_bringup` | Únicos launches completos del sistema |

Las dependencias permitidas están en [docs/architecture.md](docs/architecture.md)
y en [docs/package-map.yaml](docs/package-map.yaml).

## Requisitos

- Docker Engine con el plugin Compose.
- Linux con acceso a Docker.
- Para GUI: servidor X11 disponible.
- Opcional para instalación nativa: Ubuntu 22.04, ROS 2 Humble, `colcon` y
  `rosdep`.

## Instalación con Docker

```bash
git clone <URL_DEL_REPOSITORIO> salus_robot
cd salus_robot
./tools/up.sh
./tools/build.sh
./tools/test.sh
```

Abrir una shell ROS:

```bash
./tools/shell.sh
```

Los directorios `build/`, `install/` y `log/` se crean localmente y no se
versionan.

## Imagen física ARM64

El runtime físico de la Jetson usa una receta separada, sin dependencias de
simulación ni GUI:

```bash
./tools/build_real_image.sh
```

El helper construye `salus-robot:humble-real` desde `Dockerfile.real`, pasando
el UID/GID local al usuario `ros`. La imagen incluye MAVROS/MAVROS extras,
GeographicLib, CycloneDDS, `robot_localization`, `robot_state_publisher`,
pointcloud-to-laserscan y Nav2. No copia el workspace ni crea un deployment
persistente; la composición física, systemd y el cutover se harán en cortes
posteriores.

Smoke test del primer corte migrado:

```bash
./tools/smoke_control_sim.sh
./tools/smoke_motion_sim.sh
./tools/smoke_localization_sim.sh
./tools/smoke_navigation_snapshot.sh
./tools/smoke_integration_sim.sh
```

## Instalación nativa opcional

```bash
source /opt/ros/humble/setup.bash
vcs import < dependencies.repos
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
```

`dependencies.repos` importa los paquetes upstream fijados para el owner RS16.
El SDK incluye el submódulo `rs_driver` en el commit fijado por el SDK; para
repetir la preparación dentro de la imagen de desarrollo usa
`./tools/import_dependencies.sh`. Las fuentes externas no se versionan bajo
`src`; sólo se conserva su procedencia en `dependencies.repos`.

## Launches del esqueleto

```bash
ros2 launch salus_bringup real_skeleton.launch.py
ros2 launch salus_bringup sim_skeleton.launch.py
```

Solo muestran una advertencia y terminan. No son bringups funcionales.

## Checkpoint integrado de simulación

Después del build, el stack migrado hasta ahora se inicia con:

```bash
ros2 launch salus_bringup integration_sim.launch.py
```

Para abrir Gazebo y RViz:

```bash
./tools/sim.sh
```

El helper construye incrementalmente, levanta Docker, carga ROS y ejecuta el
bringup. Para ejecutarlo sin ventanas: `./tools/sim.sh --headless`.

Para probar el bridge completo de Cockpit en simulación:

```bash
./tools/sim.sh --cockpit
cd ../cockpit
git switch migration/salus-robot-cockpit
npm run dev
```

La rama dedicada evita modificar el Cockpit usado por `ROS2_SALUS`. Elegir
**Simulation** y conectar a `localhost:8766`. Este modo activa rutas,
patrulla, snapshots y el bridge WebSocket; no representa un bringup final ni
habilita hardware real.

En otra terminal, los comandos manuales usan el mismo contenedor:

```bash
./tools/cmd_vel_sim.sh straight  # mantener activo; Ctrl+C para detener
./tools/cmd_vel_sim.sh left
./tools/cmd_vel_sim.sh right
./tools/cmd_vel_sim.sh brake
```

`./tools/shell.sh` abre una shell ROS en ese mismo contenedor para inspección
manual de tópicos y TF.

## Observación pasiva de contratos de hardware

Con la prueba del robot en curso, se puede inventariar tópicos sin publicar ni
alterar el grafo ROS. La herramienta usa solamente consultas `ros2 topic` y
genera JSON; las muestras opcionales conservan únicamente headers, estados y
covarianzas numéricas (nunca posición, RTCM ni payloads).

```bash
python3 tools/observe_hardware_contracts.py --output /tmp/salus-contracts.json
python3 tools/observe_hardware_contracts.py --output /tmp/imu-contract.json \
  --topic /imu/data --sample-metadata --timeout 2
```

`--topic` se puede repetir. Sin él se inspeccionan todos los tópicos
descubiertos. Las muestras están desactivadas por defecto, requieren tópicos
explícitos y sólo se permiten para tipos seguros predefinidos; RTCM, imágenes,
nubes y mensajes genéricos nunca se consultan con `echo`.

Incluye movimiento, control simulado, localización local/global y LiDAR. Es un
bringup de depuración; todavía no contiene Nav2, misiones ni Cockpit.

## Simulación parcial de movimiento

```bash
ros2 launch salus_simulation motion_sim.launch.py
ros2 launch salus_control control_sim.launch.py
```

Estos launches aislados conectan `/cmd_vel_final` con un vehículo Ackermann
simulado mediante `/cmd_vel_gazebo`, `/odom_raw` y `/joint_states`. No incluyen
localización global, sensores, Nav2 ni un bringup operativo.

## Localización local parcial

```bash
ros2 launch salus_localization localization_sim.launch.py
```

Compone la telemetría del controlador, odometría Ackermann, una IMU simulada
normalizada y el EKF local. Publica `/wheel/odometry`, `/imu/data` y
`/odometry/local`; el EKF es la única autoridad de `odom -> base_footprint`.
No incluye GPS, datum, `map -> odom`, LiDAR ni Nav2.

## Localización GPS global parcial

```bash
ros2 launch salus_localization global_localization_sim.launch.py
```

Con los launches de movimiento, control y localización local ya activos, añade
NavSat de Gazebo, perfiles GPS reproducibles, `/gps/odometry_map`,
`/odometry/gps`, `/odometry/global` y la autoridad `map -> odom`. Usa un datum
fijo de simulación; no incluye brújula, datum dinámico, LiDAR ni GNSS real.

## Probar un parche

Revisá la rama y el diff, compilá el paquete afectado y ejecutá la prueba
relacionada. Podés subir la rama de prueba sin abrir un PR ni esperar la
suite completa. Para preparar una versión en la Jetson, pedí «prepará este
commit en staging». El servicio sigue activo con su versión actual hasta
que pidas el cambio. Ver [pruebas rápidas](docs/agent-development-workflow.md#pruebas-rápidas).

## Flujo de desarrollo

1. Elegir una unidad del [mapa de migración](docs/migration-map.md).
2. Registrar cambios arquitectónicos en `docs/decisions/`.
3. Implementar dentro del paquete propietario, sin dependencias circulares.
4. Documentar interfaces públicas y agregar tests.
5. Ejecutar `./tools/test.sh` antes de integrar.

Para orientación rápida de agentes y colaboradores, leer [AGENTS.md](AGENTS.md).
El flujo obligatorio de investigación histórica, diseño, implementación,
handoff SOL/Terra, branches, PR, CI y merge está documentado en la
[guía de desarrollo para agentes](docs/agent-development-workflow.md).

## Licencia

MIT. Consultar [LICENSE](LICENSE).
