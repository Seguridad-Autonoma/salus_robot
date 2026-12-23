# Piso experimental de rearranque para la zona lenta de Polo

La variante de Polo es exclusiva de la batería de obstáculos de Gazebo.
La copia de simulación de
`nav2_collision_monitor` exige `use_sim_time` y no se instala en ROS, en la
imagen ni en el espacio de trabajo de producción. El lanzador únicamente
monta el ejecutable y la biblioteca para `--obstacles` con `SALUS_POLO_OUTER_DIR` explícito.
Sin esa variable se conserva la biblioteca de la imagen.

Para la variante independiente de campo ver la sección final.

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
- Se pide un giro y el LiDAR muestra más de tres puntos fuera del ancho
  del robot, del lado opuesto al giro. Se usa el mismo límite de puntos
  de la zona exterior. Dentro de esa zona, un solo retorno en la franja
  central de ±5 cm, hacia el giro o dentro de la envolvente prevista
  impide aplicar el piso. En recta se conserva siempre la reducción.

La prueba usa la geometría de Polo. La caja exterior abarca de −0,30 a
5,35 m y ±1,18 m. Se toma la envolvente de ruedas de
`tools/obstacles/metrics.py` (semiancho de 0,565 m y frente de 1,194 m)
más 5 cm. Para estimar el borde exterior se prolonga la recta 2,05 m
(alcance frontal configurado para stop_zone) y luego se usa el radio pedido
con un mínimo de 4 m. Son hipótesis del ensayo sobre el inicio del giro.
El cálculo compara distancias al centro de giro sin raíces ni divisiones por
la velocidad angular. Solo recorre los puntos cuando se cumplen los demás
requisitos del piso y la caja exterior ya exige reducir.

La trayectoria se estima a partir del pedido. El experimento no mide la
dirección real, no certifica el despeje y no añade una orden de frenado.
Si cambia la geometría del perfil hay que revisar estos valores.
Mantenerlo fuera del hardware.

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

## Prueba supervisada de campo

La variante de campo se compila por separado a partir de Nav2 Humble 1.1.20.
Conserva la selección de los cuatro polígonos y los requisitos de Polo. El
ejecutable de campo rechaza el reloj simulado. Para el ensayo, el contenedor
real monta el ejecutable y la biblioteca juntos y en solo lectura cuando
`SALUS_FIELD_OUTER_RESTART=true`. Es una opción booleana del proceso de
arranque, desactivada por defecto. La opción falsa conserva el monitor de la
imagen. Una pareja de archivos incompleta o incompatible impide el arranque.

La prueba requiere además `/controller/drive_telemetry` de tipo
`salus_interfaces/msg/DriveTelemetry`, fiable, profundidad 1, con señal
válida y reciente (150 ms), control PI, avance previo mayor que 0,20 m/s,
reposo medido de hasta 0,05 m/s, sin reversa, freno ni E-stop. Se comprueba el
giro medido con la convención de la odometría real y batalla de 0,94 m. Se
exige despeje tanto para la orden como para el ángulo medido. La excepción
vence a los 800 ms de la primera propuesta y requiere nuevo avance medido
para volver a habilitarse. El límite se aplica a la propuesta, no al tiempo
físico de frenado. La telemetría y la odometría pueden compartir sensores.
La marca `SALUS_FIELD_OUTER_RESTART` es previa al arbitraje.

Para reproducir el build, generar con Git el archivo de fuentes fijado,
dentro del checkout de Navigation2 sin cambios de atributos locales.

```bash
git archive --format=tar.gz -o /tmp/nav2.tar.gz a097086719c88f781aa59788eca29ac6ca5e56db nav2_collision_monitor LICENSE
```

En un contenedor aislado de la imagen de campo, con Humble y salus_interfaces
cargados, montar el directorio nuevo de salida como /out y el archivo como
/nav2.tar.gz. Ejecutar desde el checkout de SALUS.

```bash
bash tools/experiments/outer_slowdown/build_field.sh /nav2.tar.gz /out
bash tools/experiments/outer_slowdown/check_field.sh
```

Tras verificar el resultado en el equipo destino, conservar la salida como
`field` dentro de la caché independiente de la prueba y registrar el ID
inmutable de la imagen usada en `field/image`. Usar únicamente bajo el
procedimiento de activación del servicio real, con el operador presente.
