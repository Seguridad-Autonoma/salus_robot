# salus_perception

Estado: filtro radial histórico migrado; falta validación de comportamiento en Jetson.

La ruta operativa conserva la nube 3D localmente:
`/scan_3d_raw -> /scan_3d -> /obstacles_cloud -> /scan -> /scan_clean`.
`/scan_clean` es la única entrada de `collision_monitor`. El nodo
`scan_preview` genera `/scan_preview` desde ese scan a 2 Hz, con FOV ±90°,
stride 4 y alcance máximo 12 m. Es una salida diagnóstica remota: nunca será
entrada de seguridad, Nav2 ni evidencia 3D.

`/scan_3d_raw` conserva la nube de entrada para diagnóstico y rosbag. El
perfil simulado `rs16` ensambla el barrido XYZIRT antes de publicarla. En
Gazebo Fortress puede llevar un frame interno no resoluble por RViz; por eso el
display `Raw 3D` queda apagado por defecto. `/scan_3d` normaliza ese frame a
`lidar_link` y es la primera nube visible y canónica.

Ejecutar: `ros2 launch salus_perception lidar_sim.launch.py`.
Para registrar un bag externo: `python3 tools/replay_lidar_report.py /ruta/al/bag`.

## Diagnóstico visual en RViz

`lidar_diagnostics.rviz` usa `odom` como `Fixed Frame` y conserva las nubes,
el scan, TF, odometrías y costmaps. Es una elección de visualización para
percepción local: durante un giro, la localización global puede corregir
`map -> odom`; anclar RViz en `map` hace que esas correcciones desplacen o roten
en pantalla datos que son estables en `odom`. El perfil en `odom` evita que ese
efecto se confunda con una estela del LiDAR o una celda adherida al robot.

Esto no cambia los frames de Nav2 ni sustituye `map` para rutas, GPS u objetivos
globales. Si se necesita investigar la localización global, se puede seleccionar
`map` temporalmente desde RViz y observar explícitamente el transformador
`map -> odom`.

El perfil real aislado se ejecuta con
`ros2 launch salus_perception perception_real.launch.py`. Consume la nube
`/scan_3d` del owner RS16 en `lidar_link` y compone exactamente
`scan_ground_filter -> pointcloud_to_laserscan_node -> scan_noise_filter`,
produciendo `/obstacles_cloud`, `/scan` y `/scan_clean`. No inicia el driver,
TF, percepción adicional, safety ni Nav2; el TF debe pertenecer a la
composición externa.

- Responsabilidad: conversión, filtrado y validación de percepción LiDAR.
- No contiene: drivers RS16, costmaps, planners ni la UI remota.
- Interfaces previstas: nube normalizada, scan de navegación y diagnóstico.
- Estado: pipeline 3D y segmentación radial del filtro histórico portados; falta validación de comportamiento en Jetson.
- Prueba: `colcon test --packages-select salus_perception`.
- Migración: la clasificación agrupa puntos por azimut y radio y evalúa pendientes local/global; perfiles urban/rural 10°/13°/0,20 m y 15°/18°/0,25 m. El cambio no modifica el stop por nube vencida.

La conversión XYZ conserva la matriz de `read_points` y utiliza campos por
nombre y float64, evitando la conversión por punto a tuplas Python. Conserva
clasificación, orden, stamp, frame y QoS de entrada depth=1. La evidencia de
rendimiento estacionario y sus límites se documentan en
[`radial-throughput-320-2026-10-14.md`](../../docs/migration-evidence/intent/radial-throughput-320-2026-10-14.md).
La [medición estacionaria en Jetson](../../docs/migration-evidence/radial-throughput-320-2026-10-14.md)
sostuvo 10 Hz durante diez minutos con nubes de unas 7800 puntos, sin stamps
perdidos dentro de la ventana común comparada. La edad p99 de `/scan_clean`
bajó de 355 a 246 ms frente a una baseline nueva de tamaño similar.
El perfil desconectado y las pruebas de equivalencia no demuestran por sí solos
la tasa del pipeline bajo navegación completa.

The Gazebo and real perception launches enable the native C++ radial classifier. The ROS
adapter still owns cloud decoding, TF, topic QoS and profile parameters.
The standalone node keeps the Python default for reference comparisons.
See the [offline timing and parity results](../../docs/migration-evidence/lidar-benchmark/README.md).

### Tiempo del RS16

El perfil real declara en el proyector `scan_time` de 0,1 s (período nominal
positivo para 10 Hz). Revisarlo si cambia la velocidad de rotación. Se conserva
el sello de la nube en el filtro y la proyección. `time_increment` queda en cero
porque los sectores proyectados no siguen el orden de adquisición. Este ajuste
describe la cadencia y no compensa movimiento ni latencia.

### Compensación experimental por punto

El proyector de Gazebo también declara 0,1 s a 10 Hz. En simulación y en el perfil real
`enhanced` el filtro de suelo habilita `point_deskew` (booleano de inicio,
sin unidad, por defecto false en el nodo independiente). Para comparar,
usar false al iniciar el filtro. La versión XYZI instalada no tiene tiempos
individuales y continúa sin corrección. No basta con cambiar este parámetro
para convertir el SDK a XYZIRT.

Se consume la transformación dinámica odom → base_footprint de /tf
(tf2_msgs/TFMessage, best effort volátil, profundidad 5, mientras vive el
nodo). Se guardan hasta 64 poses. La nube en lidar_link debe proporcionar
timestamp FLOAT64 en segundos del mismo reloj que el sello ROS del primer
disparo. No usar directamente el reloj absoluto del equipo sin sincronizar.
El cálculo XY en C++ se ejecuta después del montaje rígido y antes de
clasificar suelo, con la pose al sello como referencia y sin modificar Z.

Para este banco se admiten barridos de hasta 105 ms y solapamientos de
hasta 2 ms entre puntos. Se interpola en odom con intervalos de hasta
85 ms y se descartan saltos superiores a 4 m/s o 1,5 rad/s. Si falta la
última pose se limita la corrección al desplazamiento conocido, sin esperar
ni extrapolar, con al menos 25 ms de cobertura o el barrido completo si
es más corto. Si faltan tiempos válidos, poses suficientes o movimiento
medible se conserva la geometría original. Sin cambios de alcance o
umbrales de detección. Estos límites son experimentales para el RS16.

### Sectores aislados del RS16

`ring_support` es un booleano de inicio, desactivado por defecto en
`scan_ground_filter` y `scan_noise_filter`. Lo habilitan simulación y el perfil
real `enhanced`. El perfil real predeterminado `legacy` lo desactiva. Requiere clasificación nativa, compensación total o parcial
y un campo `ring` UINT16 de 0 a 15 alineado con los puntos. Se presupone
el orden de elevación creciente del perfil RS16. Con otro orden hay que
verificar de nuevo el perfil antes de usarlo.

Para un sector sin vecinos compatibles en ±2 sectores y hasta 12 m, se
exigen tres posiciones distintas dentro de 15 cm de la distancia más
corta. El retorno más cercano debe tener otro de un anillo adyacente,
con al menos 5 cm de diferencia vertical en el sentido esperado.
La proyección de referencia es la frontal de 360 sectores de 0,5°.

El filtro de suelo publica antes de la nube, solo cuando hay evidencia,
`/perception/rs16_ring_support` (sensor_msgs/LaserScan, QoS sensor_data,
best effort volátil, profundidad 5). Los infinitos indican ausencia de
evidencia. No usar este tópico como fuente de obstáculos o de limpieza.
El filtro de ruido guarda hasta cuatro mensajes durante la vida del nodo.
Consume una coincidencia por sello, marco y geometría del escaneo. Solo
restituye la distancia original de /scan si coincide dentro de 0,1 mm.
Si la evidencia falta o llega tarde, publica el filtrado habitual sin
esperar. Los parámetros de limpieza personalizados deshabilitan el apoyo.

### Validación del RS16

Ver las [decisiones de perfil y cobertura](../../docs/migration-evidence/intent/rs16-profiles.md#cierre-de-la-etapa-rs16),
el [informe de patrulla](../../tools/rs16_validation/PATRULLA.md) y las
[herramientas de diagnóstico manual](../../tools/rs16_validation/README.md).
Las herramientas se ejecutan por separado y no se instalan en los nodos ROS.
