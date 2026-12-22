# Piso experimental de rearranque para la zona lenta de Polo

Solo para la batería de obstáculos de Gazebo. La copia privada de
`nav2_collision_monitor` exige `use_sim_time` y no se instala en ROS, en la
imagen ni en el espacio de trabajo de producción. El lanzador únicamente
monta el ejecutable y la biblioteca para `--obstacles` con `SALUS_POLO_OUTER_DIR` explícito.
Sin esa variable se conserva la biblioteca de la imagen.

## Regla

El monitor mantiene la reducción normal del 25 % en marcha. Solo en
`slow_zone` con relación 0,75 puede proponer 1,20 m/s si se cumplen todas
estas condiciones. El resto de los polígonos y el árbitro conservan el veto.

- Se registró avance y ahora la velocidad longitudinal medida es de hasta
  0,05 m/s en valor absoluto. Se observa `/odometry/local` (nav_msgs/Odometry,
  fiable, profundidad 1), con edad ROS entre 0 y 100 ms. Una discontinuidad
  mayor, una muestra inválida o un retroceso del reloj anula el historial.
- La orden de avance es de al menos 1,20 m/s y la reducción normal daría
  menos de 1,20 m/s. Se conserva la curvatura. El primer arranque y las
  maniobras de reversa no activan la excepción.

El piso depende del estado de movimiento. Con el vehículo detenido tras
avanzar, también puede proponerse ante un obstáculo frontal si solo se
activa la zona exterior. El experimento conserva las demás zonas y los
permisos de navegación. No certifica el despeje ni la capacidad de frenado.
No habilitar en hardware.

La marca `POLO_OUTER_RESTART` identifica una propuesta antes del arbitraje.
Para confirmar el movimiento, contrastar la orden final y la velocidad medida.
La biblioteca y su ejecutable se compilan juntos porque el observador de
odometría modifica la clase de Nav2. No cargar la biblioteca con el ejecutable
original. El montaje solo existe dentro del contenedor aislado de la batería.

La comparación entre polígonos sigue en Nav2. La zona crítica, APPROACH
y STOP pueden requerir velocidades menores, incluso cero. El ensayo no eleva órdenes después
del monitor ni cambia el árbitro, los permisos o la resistencia de Polo.
En Humble 1.1.20, SLOWDOWN usa más de `max_points` (3 por defecto)
y APPROACH recibe la huella publicada por el mapa local. La prueba en
proceso proporciona la huella del perfil con los 5 cm de margen.

## Reproducción

Desde la raíz del checkout limpio, con una imagen de desarrollo de Humble
que incluya el reloj ROS de Polo y un espejo Git de Navigation2 que contenga
`a097086719c88f781aa59788eca29ac6ca5e56db`, usar directorios nuevos fuera
del repositorio. Los comandos esperan el entorno de análisis de la
[batería](../../obstacles/README.md), el modelo de permisos de la imagen
de desarrollo y acceso de lectura al espejo.

```bash
set -eo pipefail
: "${SALUS_POLO_BUILD_IMAGE:?imagen de desarrollo}" "${NAV2_GIT_DIR:?ruta absoluta al directorio Git}" "${OUT:?directorio nuevo absoluto}"
mkdir -p "$OUT/outer"
unset SALUS_TEST_RTF SALUS_POLO_SPEED
trial=tools/experiments/outer_slowdown
docker run --rm --network none -v "$PWD:/ros2_ws:ro" -v "$NAV2_GIT_DIR:/upstream:ro" \
  -v "$OUT/outer:/out" "$SALUS_POLO_BUILD_IMAGE" bash "/ros2_ws/$trial/build.sh" /out file:///upstream
docker run --rm --network none -v "$PWD:/ros2_ws:ro" -v "$OUT/outer:/out:ro" \
  "$SALUS_POLO_BUILD_IMAGE" bash "/ros2_ws/$trial/check.sh"
bash tools/experiments/curved_restart/build_polo.sh "$OUT/build"
SALUS_POLO_OUTER_DIR="$OUT/outer" bash tools/nav_eval.sh obstacles "$OUT/build" "$OUT/frontal" cierre
```

`cierre` es una prueba pública con barrera fija. Los recortes privados de
patrulla y la barrera insertada en marcha requieren su banco y sus datos
locales. Registrar la versión del banco, el perfil efectivo, la suma
`outer.sha256`, las marcas `Polo trial: slow_zone restart only 1.20` y
`dedicated /clock executor`, RTF efectivo y eventos `SIM_ODOM_STOP`.
Comprobar todas las visitas, frenado, separación de la envolvente y
asistencia. No extrapolar los márgenes del simulador al vehículo.
