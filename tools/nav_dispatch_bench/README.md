# Banco de despacho C++ de nav_command_server

Experimento de [#439](https://github.com/Seguridad-Autonoma/salus_robot/issues/439) sobre 3760786. PC x86, ROS 2 Humble, Cyclone DDS local. El banco queda fuera de colcon y usa la extensión instalada de salus_navigation_dispatch. No se instala ni se selecciona en ningún launch.

## Qué se mide

A ejecuta el servidor Python. B usa el mismo servidor y reemplaza el despacho de cuatro suscripciones y del temporizador de vigilancia por rclcpp en el mismo proceso. Hay un ejecutor para odometría, otro para escaneo, GPS y velocidad segura y un tercero para el temporizador monótono de 20 ms. El resto sigue en el ejecutor Python habitual de tres trabajadores. Se libera el GIL durante la espera y se entrega cada mensaje serializado al callback original. Se preservan los campos del mensaje, la profundidad y la fiabilidad de estos cuatro tópicos de prueba.

Python sigue gestionando las misiones, el arbitraje, el reloj de las decisiones y el control de odometría al publicar. La salida final se intercepta en memoria. La extensión carece de publicador de mando. Los lanzadores del banco exigen una red que sólo incluya loopback. No ejecutar contra un grafo operativo.

El emisor externo usa odometría a 30 Hz, Twist a 20 Hz y GPS y escaneo despejado de 720 valores a 10 Hz. Perfil rolling con protección de movimiento y retención por colisión. Cada proceso nuevo recibe 2 s de preparación, 10 s medidos y 400 ms sin entradas. CPU es el tiempo de todos los hilos del proceso servidor dividido por el tiempo monótono de la ventana. El emisor queda excluido. Las demoras de odometría van del sello del emisor a la entrada del callback. El intervalo de vigilancia se mide entre entradas del callback. Los percentiles agrupan muestras.

## Mediciones en PC del 27/12/2026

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

Esta medición no incluye Nav2, rutas, tráfico de incidentes, publicación DDS de la salida, reloj simulado ni carga de patrulla. Al cambiar de ejecutor, el orden relativo de Twist frente a salud de ruta, pausas y cancelaciones puede cambiar. Los ensayos anteriores del observador sincronizado no validan ese orden para este prototipo. Antes de integrar se requiere probar esas transiciones con la nueva recepción, fallos de trabajadores, cierre y equivalencia en navegación sobre ARM. El banco aborta si un trabajador falla. No implementa recuperación operativa. La medición no determina la causalidad de Docker ni predice el ahorro en la Jetson.

## Validación aislada en Jetson Orin, 27/12/2026

El banco aa6f50a se compiló para aarch64 con GCC 11.4, ROS 2 Humble, rclcpp 16.0.19 y rmw_cyclonedds_cpp 1.3.4. Ambas variantes usaron las fuentes del árbitro de 3760786. El servicio operativo siguió en 96f1ae3 y sólo compartió con el banco los recursos físicos y la imagen base. Los árboles de salus_interfaces coincidían en Git (de4e7573). El banco usó copias independientes de los binarios de esas interfaces. Se verificaron las sumas de las fuentes del banco y del servidor. La primera preparación requirió completar el índice de paquetes ament y el XML de navegación en el directorio temporal antes de medir.

El contenedor runc se ejecutó sin red externa, con IPC privado, raíz de sólo lectura, sin dispositivos de hardware, sin socket de Docker y con el directorio de prueba como único montaje de datos. Se usaron los seis núcleos disponibles, prioridad nice 8, peso relativo de CPU de Docker 128 y memoria limitada a 1536 MiB. Compilación con un solo trabajo. Las dos variantes mantuvieron los mismos límites. La baja prioridad hace que las latencias incluyan la competencia con el sistema en reposo. Ninguna orden salió del proceso de ensayo.

| Medida | A · Python | B · híbrido |
|---|---:|---:|
| CPU media ABBA, % de un núcleo | 28,734 | 10,596 |
| CPU media BAAB, % de un núcleo | 28,422 | 10,922 |
| CPU media de las cuatro ventanas por versión, % de un núcleo | 28,578 | 10,759 |
| Entrega de odometría p99, ms | 7,716 | 7,316 |
| Entrega de odometría máxima, ms | 15,694 | 13,648 |
| Intervalo del watchdog p99, ms | 26,587 | 23,088 |
| Intervalo máximo del watchdog, ms | 31,295 | 28,698 |
| Edad al frenar por pérdida, ms | 265,25–268,94 | 250,97–261,34 |
| Órdenes automáticas correctas en régimen | 800/800 | 800/800 |
| Cortes con freno de seguridad al 100 % | 4/4 | 4/4 |

El proceso ahorró 17,82 puntos de un núcleo, un 62,35 % relativo. La reducción se repitió al invertir el orden (63,12 % y 61,57 %). El beneficio en la latencia de odometría no fue uniforme. En la segunda serie el p99 pasó de 7,97 a 8,38 ms. No atribuir al cambio una solución a las frenadas por odometría atrasada.

Las ocho ventanas de 10 s registraron 500 controles cada una, sin pérdida de entradas ni frenos inesperados. Pasaron los ocho casos de borde. Se comprobaron las 24 capturas por suma SHA-256 al copiarlas a la PC y allí se repitió el análisis. El servicio y el contenedor operativos conservaron PID, identidad, inicio y cero reinicios. Las muestras de telemetría antes y después indicaron velocidad cero y tracción deshabilitada.

La medición ARM cubre carga sintética con el robot estacionado. No cuantifica la CPU total en patrulla. Ver las [transiciones de la versión integrada en Gazebo](../../docs/migration-evidence/intent/nav-hybrid-dispatch.md). Sigue pendiente la causalidad de Docker en #439. Sin activación ni despliegue.

## Repetición local

Usar una imagen local Humble con rclcpp, pybind11-dev, Python 3.10 de desarrollo, compilador C++17 y un workspace con salus_navigation_dispatch y salus_navigation ya compilado en /ros2_ws. Desde la raíz del workspace, con Docker local y la variable IMAGE apuntando a esa imagen, ejecutar en un directorio temporal nuevo. Ajustar la afinidad al host si corresponde.

```bash
out=$(mktemp -d)
cp tools/nav_dispatch_bench/{*.py,run.sh} "$out/"
docker run --rm --pull never --network none --cpuset-cpus 0,2,4,6,8,10 \
  -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=92 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1 \
  -e CYCLONEDDS_URI=file:///ros2_ws/tools/cyclone_localhost.xml \
  -v "$PWD:/ros2_ws:ro" -v "$out:/trial" --entrypoint bash "${IMAGE:?}" \
  -ec 'source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && bash /trial/run.sh'
```

Para revisar solamente las capturas, desde el directorio de resultados ejecutar `python3 report.py A1 B1 B2 A2 B3 A3 A4 B4`. Cada carpeta contiene meta.json, full.dat y full.err.
