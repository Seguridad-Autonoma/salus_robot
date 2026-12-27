# Banco de despacho C++ de nav_command_server

Experimento de [#439](https://github.com/Seguridad-Autonoma/salus_robot/issues/439) sobre 3760786. PC x86, ROS 2 Humble, Cyclone DDS local. El directorio queda fuera de colcon. No se instala ni se selecciona en ningún launch.

## Qué se mide

A ejecuta el servidor Python. B usa el mismo servidor y reemplaza el despacho de cuatro suscripciones y del temporizador de vigilancia por rclcpp en el mismo proceso. Hay un ejecutor para odometría, otro para escaneo, GPS y velocidad segura y un tercero para el temporizador monótono de 20 ms. El resto sigue en el ejecutor Python habitual de tres trabajadores. Se libera el GIL durante la espera y se entrega cada mensaje serializado al callback original. Se preservan los campos del mensaje, la profundidad y la fiabilidad de estos cuatro tópicos de prueba.

Python sigue gestionando las misiones, el arbitraje, el reloj de las decisiones y el control de odometría al publicar. La salida final se intercepta en memoria. La extensión carece de publicador de mando. Los lanzadores del banco exigen una red que sólo incluya loopback. No ejecutar contra un grafo operativo.

El emisor externo usa odometría a 30 Hz, Twist a 20 Hz y GPS y escaneo despejado de 720 valores a 10 Hz. Perfil rolling con protección de movimiento y retención por colisión. Cada proceso nuevo recibe 2 s de preparación, 10 s medidos y 400 ms sin entradas. CPU es el tiempo de todos los hilos del proceso servidor dividido por el tiempo monótono de la ventana. El emisor queda excluido. Las demoras de odometría van del sello del emisor a la entrada del callback. El intervalo de vigilancia se mide entre entradas del callback. Los percentiles agrupan muestras.

## Mediciones del 27/12/2026

| Medida | A · Python | B · híbrido |
|---|---:|---:|
| Media ABBA, % de un núcleo | 18,680 | 5,444 |
| Media BAAB, % de un núcleo | 19,115 | 5,739 |
| Media total, % de un núcleo | 18,897 | 5,591 |
| Entrega de odometría p99, ms | 2,636 | 1,437 |
| Intervalo del watchdog p99, ms | 21,760 | 21,067 |
| Intervalo máximo observado, ms | 23,005 | 22,993 |
| Órdenes automáticas correctas en régimen | 800/800 | 800/800 |
| Cortes con freno de seguridad al 100 % | 4/4 | 4/4 |

Reducción relativa del 70,41 % en esta carga. Las dos series invirtieron el orden y dieron 70,86 % y 69,97 %. El primer emisor leía también contadores por hilo en los extremos de las ventanas. La versión incluida usa el contador de proceso común a ambas series. Hubo pruebas focalizadas concurrentes en parte de A2. La segunda serie fue independiente. Las ocho pasadas registraron 50 Hz y no perdieron entradas. La edad al activar el freno estuvo entre 262,41 y 267,56 ms. El umbral se mantiene en 250 ms y la vigilancia es periódica. Se verificaron ocho casos de borde con DDS y reloj de decisión fijo, incluidos 250 ms válidos y 250 ms + 1 ns inválidos.

Esta medición no incluye Nav2, rutas, tráfico de incidentes, publicación DDS de la salida, reloj simulado ni carga de patrulla. Al cambiar de ejecutor, el orden relativo de Twist frente a salud de ruta, pausas y cancelaciones puede cambiar. Los ensayos anteriores del observador sincronizado no validan ese orden para este prototipo. Antes de integrar se requiere probar esas transiciones con la nueva recepción, fallos de trabajadores, cierre y equivalencia en ARM. El banco aborta si un trabajador falla. No implementa recuperación operativa. La medición no determina la causalidad de Docker ni predice el ahorro en la Jetson.

## Repetición local

Usar una imagen local Humble con rclcpp, pybind11-dev, Python 3.10 de desarrollo, compilador C++17 y un workspace compatible ya compilado en /ros2_ws. Desde la raíz del workspace, con Docker local y la variable IMAGE apuntando a esa imagen, ejecutar en un directorio temporal nuevo. Ajustar la afinidad al host si corresponde.

```bash
out=$(mktemp -d)
cp tools/nav_dispatch_bench/{*.py,*.cpp,CMakeLists.txt,run.sh} "$out/"
docker run --rm --pull never --network none --cpuset-cpus 0,2,4,6,8,10 \
  -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=92 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1 \
  -e CYCLONEDDS_URI=file:///ros2_ws/tools/cyclone_localhost.xml \
  -v "$PWD:/ros2_ws:ro" -v "$out:/trial" --entrypoint bash "${IMAGE:?}" \
  -ec 'source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && bash /trial/run.sh'
```

Para revisar solamente las capturas, desde el directorio de resultados ejecutar `python3 report.py A1 B1 B2 A2 B3 A3 A4 B4`. Cada carpeta contiene meta.json, full.dat y full.err.
