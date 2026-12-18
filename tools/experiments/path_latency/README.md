# Latencia de /path_health/evaluate en Gazebo

Solo para un contenedor aislado de simulación Humble con Fast DDS, con
`--network none` y sin acceso a dispositivos. No instalar en el rover.
No cambia los mensajes ni el árbol de navegación.

En el contenedor, con el repositorio como directorio de trabajo y un
directorio de ensayo vacío montado en /trial, preparar los archivos antes
del lanzamiento.

```bash
dir=tools/experiments/path_latency
bash "$dir/build.sh" /trial/trace.so
python3 "$dir/instrument.py" src/salus_navigation/salus_navigation/path_health.py /trial/timed.py
```

Montar timed.py de solo lectura sobre la copia instalada de path_health.py
en el contenedor de prueba. Para repetir un banco con grabación de mapas,
generar timed.py a partir de la misma versión grabadora en ambos perfiles.
En el script de entrada del simulador, antes de arrancar ROS, usar
`export LD_PRELOAD=/trial/trace.so SALUS_TRACE_FILE=/trial/events`.
Guardar stdout y stderr del lanzamiento como `log` en el mismo directorio
de ensayo. Usar uno distinto por ejecución. Mantener el mundo, sensores,
protecciones, grabadores y velocidad constantes. Alternar fastdds_udp.xml y
fastdds_udp4m.xml de tools/polo. Guardar también los eventos de la misión,
velocidad de Gazebo y contadores UDP. Comprobar que hubo avance real.

```bash
python3 tools/experiments/path_latency/report.py --limit 120 "$ORIGINAL" "$AMPLIADO"
```

Para simular una retención del servidor, generar otra copia con
`--simulate-stall`. Retiene 1,78 s la primera evaluación posterior al
segundo RESET. Buscar TEST_DELAY, los avisos de Nav2 y ROUTE_BLOCKED
en la traza de misión. Excluir esta ejecución de las estadísticas UDP.

## Lectura de las mediciones

Los tiempos usan el reloj de pared del mismo host. El cliente se identifica
por proceso, dirección y secuencia. Para asociar la petición recibida se
exige que su marca de origen DDS esté dentro del envío de la misma secuencia.
El informe falla si la asociación es ambigua. Se espera un servidor con
callbacks de evaluación serializados.

- sent → taken incluye envío, transporte, espera y extracción RMW. En este
  Humble la marca de recepción de solicitudes repite la de origen.
- taken → begin incluye la conversión a objetos Python y el despacho.
- begin → stop mide el cuerpo de la evaluación.
- stop → reply incluye preparación de respuesta y registro del callback.
- reply → arrived → read separa envío de respuesta, recepción DDS y lectura
  RMW del cliente. Una respuesta tardía puede quedar sin leer.
- sent → read termina al tomar la respuesta. El veredicto de Nav2 se
  contrasta con SALUS_PLAN y sus propios avisos de vencimiento.

Los percentiles se calculan por tramo sobre observaciones disponibles.
Revisar los faltantes y recortar el cierre del contenedor. No sumar percentiles
ni equiparar un hueco en la traza con pérdida de un datagrama.

## Prueba de cola del 18 de diciembre de 2026

En Polo a velocidad normal, después del segundo RESET, la demora artificial
produjo tres vencimientos de 500 ms. Las respuestas terminaron leyéndose
tarde. Los tiempos siguientes están en ms de pared.

| Consulta | Envío a extracción | Extracción a inicio | Cálculo | Envío a lectura |
|---|---:|---:|---:|---:|
| Activa con pausa inducida | 3,8 | 1794,2 | 9,4 | 1890,7 |
| DirectCandidate | 1210,9 | 27,3 | 2,9 | 1420,4 |
| GridBased | 677,8 | 12,5 | 3,7 | 897,1 |

En el tramo inicial el árbol limpió el mapa global y aceptó la siguiente
ruta directa unos 420 ms después del rechazo de GridBased. En las capturas
históricas de WP44 y WP32 el objetivo se abortó inmediatamente después
de ese rechazo y el ejecutor esperó 5 s desde ROUTE_BLOCKED_WAITING hasta
ROUTE_BLOCKED_RETRYING. Revisar la selección de árbol en _send_map_goals.
El árbol de prefijo opcional tiene cero reintentos internos de planificación
y el normal de múltiples poses tiene uno. Los registros históricos no
identifican de manera explícita el árbol seleccionado.

La inyección prueba que una sola demora puede acumular consultas en el
servidor. Las capturas históricas carecen de marcas RMW para atribuir a esa
misma causa los vencimientos espontáneos.

Unos 11 s después de la única pausa inyectada se observó un cuarto
vencimiento, fuera de la pausa y en el mismo ensayo. La secuencia 111
de un cliente tardó 0,14 ms en salir y 715,7 ms desde el envío hasta
su extracción por el servidor. Otros dos clientes enviaron después y
el mismo servidor extrajo ambas solicitudes antes que la 111. El cálculo
de la 111 duró 6,5 ms. El cliente leyó la respuesta a los 1290,5 ms,
al volver a utilizar ese cliente. La espera previa a la extracción ya
superaba el límite. No se puede distinguir una retransmisión de otras
esperas DDS con estas marcas. No sumar este caso a la comparación limpia.

## Comparación sin inyección

Primeras 120 solicitudes de cada arranque, incluidas las de inicialización.
Los tres ensayos finalizaron con las 120 respuestas leídas y sin vencimientos.
Tiempos de ida y vuelta en ms.

| Perfil | Mediana | p95 | Máximo | Puntos alcanzados | Entradas en stale_odometry |
|---|---:|---:|---:|---:|---:|
| Original | 9,99 | 17,55 | 29,92 | 5 | 0 |
| 4 MiB | 11,25 | 19,93 | 24,35 | 0 | 54 |
| 4 MiB repetición | 37,48 | 130,59 | 164,04 | 3 | 0 |

La primera ejecución de 4 MiB permaneció detenida, con 8 avisos de falta
de progreso y una espera del ejecutor. Las 54 transiciones no equivalen a
54 paradas físicas. En la repetición el p95 de extracción a inicio fue
79,63 ms y el de cálculo 29,24 ms. La variación de avance, carga y mezcla
de solicitudes impide atribuir por sí sola la diferencia al tamaño del búfer.

## Transporte UDP y recuperación de muestras perdidas

Ensayo de simulación del 18 de diciembre de 2026, Humble con Fast DDS
2.6.12. El perfil de control es tools/polo/fastdds_udp.xml. El experimental
solo modifica el período HEARTBEAT del escritor rq/path_health/evaluateRequest.
Se conserva el búfer original, QoS fiable, costmap global a 3 Hz y plazo de
500 ms. No se activa por defecto.

Generar el perfil temporal para B dentro del contenedor y compilar el
observador para ambos ensayos.

```bash
dir=tools/experiments/path_latency
python3 "$dir/heartbeat_profile.py" /trial/heartbeat.xml
gcc -Wall -Werror -O2 -shared -fPIC "$dir/rtps.c" -o /trial/rtps.so -ldl
export SALUS_RTPS_FILE=/trial/rtps
export LD_PRELOAD=/trial/trace.so:/trial/rtps.so
python3 "$dir/queues.py" > /trial/queues &
# Solo en B
export FASTRTPS_DEFAULT_PROFILES_FILE=/trial/heartbeat.xml
```

Conservar también SALUS_TRACE_FILE y la instrumentación del callback.
Después de detener cada simulación, ejecutar
`python3 tools/experiments/path_latency/transport.py "$A" "$B"`.
El observador guarda metadatos de sendto y recvfrom en los dos procesos.
Para esta prueba, las solicitudes grandes se identifican por el par de
procesos, puerto y DATA de más de 1024 bytes. Confirmar las secuencias con
events. Los identificadores de escritor son locales al participante. El
informe supone un solo verificador, sin reinicios, y tráfico RTPS little
endian con secuencias inferiores a 2³². El muestreo de /proc/net/udp cada
50 ms puede omitir picos breves. Los descartes acumulados incluyen todo
el tráfico del socket. No se puede asignar cada descarte a una consulta.

| Polo a ×1 sin pérdidas inducidas | Original | HEARTBEAT 100 ms |
|---|---:|---:|
| Mediana de las primeras 120 llamadas (ms) | 10,17 | 10,02 |
| p95 (ms) | 38,62 | 36,85 |
| Máximo (ms) | 59,91 | 90,30 |
| Puntos alcanzados | 5 | 5 |
| Vencimientos / entradas en stale_odometry | 0 / 0 | 0 / 0 |
| Descartes en el socket durante las consultas de Nav2 | 1043 | 716 |
| Reenvíos de DATA grandes de Nav2 detectados | 0 | 0 |

Los mapas global y local comparten el puerto con las solicitudes. Los
tamaños observados por secuencia fragmentada rondan 1,44 MB y 90 kB.
El ajuste incrementó el número de avisos del escritor activo de 18 a 102
en esas ventanas. El objetivo es detectar antes una pérdida, sin prometer
menos descartes o menor latencia normal.

En un banco de eco aislado, dos series por perfil en orden B-A-A-B con
16 solicitudes PROBE de 210 poses por serie, se omitió el primer envío
de las secuencias 4, 8, 12 y 16 mediante un inyector temporal exclusivo
del banco. Se observó HEARTBEAT, ACKNACK negativo y reenvío de DATA.
Mediana de recuperación completa de 2274,8 ms a 123,8 ms. Antes del
plazo llegaron 0/8 y 8/8 respectivamente. El banco espera hasta 4 s
para medir respuestas tardías. El plazo real de Nav2 se mantuvo intacto.

En Gazebo se omitió una vez el envío inicial de la solicitud activa 4
del escritor 23299 identificado en estos ensayos. Con el perfil original
se leyó a los 1449 ms. Nav2 agotó el plazo y replanificó. La 5 llegó al
socket en 0,04 ms y tardó 342 ms en ser tomada por el servidor, justo
después de recuperar la 4. Con el perfil de prueba se leyeron las
respuestas en 120 y 124 ms en dos arranques. En el primero el rover quedó
inmóvil por odometría atrasada y en el segundo circuló. Este caso inducido
no demuestra la causa de los episodios históricos sin captura de RTPS.

El ajuste XML solo corresponde al banco Fast DDS. En la inspección del
18 de diciembre ambos procesos reales usaban rmw_cyclonedds_cpp. Para
evaluar la transferencia al rover, repetir con Cyclone DDS en simulación.

## Comparación de Cyclone DDS y Fast DDS

Prueba local de Polo, sin RViz, en contenedores independientes con
`--network none`. La Jetson usa rmw_cyclonedds_cpp y libddsc 0.10.5.
El banco usa esa implementación y versión para x86_64. La CPU, la red y
los sensores simulados difieren del rover. No aplicar el XML de loopback
al robot.

La imagen de desarrollo usada el 18/12/2026 carecía de Cyclone DDS.
Para reproducir la prueba en el mismo host, extraer las bibliotecas y el
índice ament desde la imagen real **local de la misma arquitectura y
distribución**. Esta operación no inicia ningún servicio del robot.

```bash
set -o pipefail
overlay=$(mktemp -d)
docker run --rm --network none --entrypoint bash salus-robot:humble-real -c '
  set -eo pipefail
  dpkg -L ros-humble-{cyclonedds,rmw-cyclonedds-cpp,iceoryx-binding-c,iceoryx-hoofs,iceoryx-posh} |
    grep -E "/lib/.*\\.so|/resource_index/(packages|rmw_typesupport)/" |
    tar -cf - -T -
' | tar -xf - -C "$overlay"
cp tools/polo/cyclone_loopback.xml "$overlay/opt/ros/humble/sim.xml"
```

Solo para la variante Cyclone, sustituir la variable del perfil Fast DDS
en el lanzamiento de ensayo por los siguientes argumentos de Docker.

```bash
-v "$overlay/opt/ros/humble:/cy:ro" \
-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
-e CYCLONEDDS_URI=file:///cy/sim.xml
```

Después de cargar los entornos de ROS y del workspace, antes de arrancar
cualquier nodo u observador, usar en esa variante

```bash
export LD_LIBRARY_PATH=/cy/lib:/cy/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH
export AMENT_PREFIX_PATH=/cy:$AMENT_PREFIX_PATH
```

El XML habilita multicast de descubrimiento SPDP en la interfaz local del
contenedor aislado. Se descartó el primer arranque sin XML porque Cyclone
agotó los índices de participantes y varios nodos no iniciaron. Confirmar
la biblioteca RMW cargada en /proc/PID/maps de bt_navigator y path_health.
El observador RTPS de Fast DDS no se usa en esta comparación.

Usar `report.py --limit 120` con cada directorio de ensayo. Los tiempos
se recortan a las primeras 120 consultas y los eventos de la patrulla
cubren el ensayo completo. Cyclone entrega una marca de recepción cero
en esta plataforma. Se compara el tiempo del envío hasta la lectura y se
omite la separación por recepción DDS cuando la marca no está disponible.

### Resultados del tramo inicial de Polo a ×1

Dos arranques válidos por implementación, 120 llamadas por arranque. Se
reutilizó el primer control con Fast DDS original del mismo día, después de
comparar mundo, misión, observadores, configuración Nav2 e instrumentación.
Le siguieron Cyclone, Fast DDS y Cyclone. Sin inyección de fallos. Los tiempos
agrupan las 240 observaciones por implementación (mediana convencional y
p95 por rango superior). Se mantuvieron los límites de seguridad y la
actualización y publicación del mapa global configuradas a 3 Hz.

| Indicador | Fast DDS original | Cyclone DDS |
|---|---:|---:|
| Mediana envío a lectura (ms) | 10,01 | 9,97 |
| p95 (ms) | 19,89 | 17,69 |
| Máximo (ms) | 41,20 | 39,96 |
| Respuestas leídas | 240/240 | 240/240 |
| Vencimientos, abortos, bloqueos, entradas en stale_odometry | 0 | 0 |
| Puntos alcanzados por arranque | 5 y 5 | 5 y 5 |
| RcvbufErrors por contenedor, incluido arranque | 682777 y 722314 | 0 y 0 |
| Incremento desde la muestra 30 hasta el cierre | 3282 y 3126 | 0 y 0 |

Los contadores UDP agregan todos los flujos de cada contenedor. El
observador fiable de mapas registró 128 y 127 mensajes con Fast DDS y
127 y 122 con Cyclone. El observador best effort vio 45 y 38 frente a
124 y 119 en sus últimos informes. Estas mediciones no indican pérdidas
equivalentes del verificador. El tramo corto no valida una vuelta completa.

### Banco de eco separado

La misma solicitud PROBE de 210 poses y las mismas secuencias 4, 8, 12 y
16 en dos ejecuciones por transporte. Se omitió una vez el primer datagrama
de cada una. Se reutilizaron las dos ejecuciones del perfil original Fast DDS.
El mensaje de Fast DDS cabía en un datagrama. Cyclone emitió DATA_FRAG y
pudo recibir otros fragmentos. Es una comparación ante la pérdida de un
datagrama, sin equivalencia de bytes descartados. La mediana hasta la
respuesta fue 2274,8 ms con Fast DDS y 12,9 ms con Cyclone. Con Cyclone
el máximo fue 18,56 ms y se recuperaron 8/8 dentro de 500 ms, frente a
0/8 con Fast DDS original. Es un banco de eco sin carga de circulación,
sin procesamiento geométrico y sin autorización de movimiento.
