# salus_simulation

Los cuatro mundos incluidos solicitan 2× con paso DART de 3 ms. El factor
efectivo depende de los recursos disponibles. Se respetan los mundos externos
y los factores explícitos. Ver [velocidad de Polo y de la batería](../../tools/obstacles/README.md#velocidad-y-reloj).

- Responsabilidad: Gazebo, mundos, bridges y normalizadores simulados.
- No contiene: algoritmos que también necesita el robot real.
- Interfaces vigentes: `/cmd_vel_gazebo`, `/odom_raw`, `/joint_states`,
  `/clock`, `/gps/fix_raw` y `/scan_3d_raw`.
- El `gpu_lidar` de Gazebo publica internamente la nube en `/lidar/points`;
  el perfil seleccionado la entrega en `/scan_3d_raw` (`sensor_msgs/PointCloud2`). La
  nube cruda puede incluir un frame con ámbito interno de Gazebo; el
  normalizador publica la API canónica `/scan_3d` en `lidar_link`.
- Estado: mundo Fortress mínimo, ejecutable con
  `ros2 launch salus_simulation motion_sim.launch.py`, con GPS y LiDAR 3D
  configurables para pruebas.
- Prueba: `colcon test --packages-select salus_simulation` y
  `./tools/smoke_motion_sim.sh`.
- Migración: los normalizadores y sensores simulados se migrarán junto con sus
  consumidores de localización y percepción.

## LiDAR de Gazebo (#442)

`sim_lidar_profile` se selecciona al arrancar `motion_sim.launch.py`,
`integration_sim.launch.py` o `sim_operational.launch.py`. Es independiente del
ruido de localización y de la selección del driver en hardware.

| Perfil | Muestras horizontales × verticales | Vertical | Captura | Salida |
| --- | --- | --- | --- | --- |
| `light` por defecto | 360 × 8 | ±10° | 10 Hz | Directa a 10 Hz |
| `rs16` | 901 × 16 | ±15° | 40 Hz | XYZIRT a 10 Hz |

Los dos usan un único sensor frontal de ±90°, alcance de 0,4 a 20 m y la
misma pose. El sensor de Fortress observa la geometría visual de la escena.
Las zonas de software sin representación visual no generan retornos.

Con `rs16` el bridge entrega las capturas en `/simulation/rs16_frames`.
El nodo `rs16_sweep` selecciona columnas en sentido horario desde el frente
hasta −90° y desde +90° hasta el frente. Usa los instantes nominales 0, 25,
75 y 100 ms de cada vuelta. A los 50 ms el sensor mira hacia atrás, fuera
del campo simulado. Dos vueltas consecutivas usan columnas disjuntas de la
captura de frontera. El encabezado indica el inicio de la vuelta. Cada
retorno finito conserva el anillo y lleva en `timestamp` los segundos ROS de
su captura, en el formato de 26 bytes de XYZIRT. La publicación usa QoS de
sensores. Ante un cambio de frame, retroceso de reloj o desvío de más de 5 ms
respecto de la cadencia de captura, se descarta la vuelta incompleta.

Así se ejercita la compensación durante el movimiento sin usar la pose de
referencia. El tiempo tiene resolución de sector. No se simulan los disparos
individuales del SDK, calibración de fábrica, reflectividad real ni red UDP.
Ver [mediciones y límites](../../docs/migration-evidence/intent/rs16-gazebo.md).

## Perfiles de sensores de simulación (#64)

`config/sensor_profiles/{clean,independent_nominal,degraded}.yaml` son archivos
ROS 2 de parámetros y la única fuente de los valores simulation-only de ruido,
bias, latencia/jitter, dropout y calidad GNSS. El seed no vive en el YAML: las
composiciones de simulación aceptan `sim_sensor_profile` (default `clean`) y
`sim_sensor_seed` (default `6400`) para que cada ejecución sea reproducible.
La ausencia de mensajes y los timeouts existentes representan la falta de
freshness; no hay un umbral `stale_after_s` adicional. `/odom_raw` sigue siendo
sólo ground truth del evaluador.

### Referencia física independiente (#328 / ADR0017)

`/odom_raw` es odometría cinemática del plugin Ackermann, integrada a partir de
articulaciones; no es pose física independiente. `/simulation/ground_truth`
(`nav_msgs/Odometry`, map→base_footprint, 50 Hz, reliable/volatile/depth10)
observa worldPose mediante OdometryPublisher y el bridge. Se usa sólo para
evaluación; no alimenta sensores, EKF, compensación, control ni `/tf`.
La pose es referencia primaria; su twist se deriva y filtra en el plugin.
El modelo conserva L0.94/track0.75 y usa claves Fortress wheel_base/kingpin_width.
