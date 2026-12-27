# Optimización de la Jetson de SALUS

## Alcance del 27 de diciembre de 2026

En [#439](https://github.com/Seguridad-Autonoma/salus_robot/issues/439)
se midieron dos costes distintos. Las consultas de Docker consumen CPU en
el host. El renderizado y la distribución de registros también ocupan CPU
dentro del contenedor de SALUS. Las mejoras medidas por separado no se suman.

| Cambio | Evidencia | Alcance |
|---|---|---|
| [Recepción híbrida de navegación](runbooks/real-mvp.md#despacho-híbrido-de-navegación) | [Banco ARM sintético](../tools/nav_dispatch_bench/README.md) | Predeterminada en el perfil real con horizonte deslizante. Un `SALUS_REAL_HYBRID_DISPATCH=false` explícito conserva Python. Falta medir el ahorro en patrulla. |
| [Colector de Docker](../deploy/netdata/README.md) | 20 → 5 ráfagas en cinco minutos | El 26/12 se pasó de 15 a 60 s. El 27/12 se desactivó el módulo en la Jetson. La configuración versionada no instala ni reinicia Netdata. |
| [Nav Live](#coste-de-las-instantáneas-en-pc) | 40,08 → 18,72 ms de CPU por imagen en la escena completa, mismo PNG | PC, sin cambiar la frecuencia ni las capas. |
| [Registros de control](#recepción-de-comandos) | 1.024 → 12 líneas de recepción en cuatro pasadas | Gazebo. Se actualizan el mando y su vigencia en cada recepción aceptada. |
| [Análisis de odometría](../tools/experiments/odometry_latency/README.md) | 6 de 15 huecos con sellos intermedios en otro tópico | Lectura de segmentos cerrados sin reproducción ni conexión al robot. |

Sigue pendiente identificar la causa de la frenada de campo. Se conservan
el límite de odometría de 250 ms, el reloj de vigilancia, las protecciones
y la grabación. No se validó el ahorro conjunto en ARM.

### Verificación de la consolidación

Sobre `main` en `7c7161c`, con ROS 2 Humble y Cyclone DDS en PC x86,
se ejecutaron `./tools/build.sh` y `./tools/test.sh` sin red externa.
Compilaron 15 paquetes. Colcon informó 2.396 pruebas, 13 omitidas y
ningún error ni fallo. Pasaron 39 pruebas focalizadas, incluidas las del
lector SQLite. Los conteos se superponen. También pasaron las pruebas de
control, instantáneas, seguridad, integración y ruta abierta en simulación.
El ensayo comparativo de la segunda vuelta se detalla en
[temporizadores de rutas](#temporizadores-de-rutas-fuera-de-esta-integración).

## Decisión del 18 de diciembre de 2026

Conservar la odometría de ruedas a 20 Hz y la telemetría general a 10 Hz.
Los temporizadores de evasión y reanudación mantienen la cadencia rápida
solo cuando hay una maniobra que la necesita. Con el robot quieto, la CPU
total pasó de 76,62 % a 67,40 % tras instalar ambos temporizadores bajo
demanda. Queda pendiente comprobar la respuesta en movimiento antes de
decidir si conviene subir la frecuencia de la IMU.

## Qué cambió y por qué

| PR | Problema observado | Cambio y condición de uso |
|---|---|---|
| #386 · mapas | Cada parche reconstruía la lista completa de celdas. | `nav_snapshot_server` actualiza la copia del mapa directamente. Se conserva el original. |
| #387 · Netdata | Las consultas frecuentes al motor Docker consumían CPU. | El [colector Docker](../deploy/netdata/README.md) pasó a 15 s y después a 60 s en #439. El 27/12 se desactivó el módulo de inventario y salud. Se configura por separado y el arranque de SALUS no lo instala. |
| #388 · Cockpit | El puente copiaba telemetría sin clientes y repetía la codificación del LiDAR. | [Web Bridge](../src/salus_web/README.md) evita copias sin oyentes y comparte la vista previa del escáner. Conserva permisos y estado por cliente. |
| #395 · rutas | El permiso de evasión despertaba al ejecutor cada 25 ms en reposo. | Con evasión anticipada habilitada, `route_executor` activa los 40 Hz para esa maniobra y cancela la renovación al terminar o revocar el permiso. |
| #396 · comandos | La comprobación de reanudación se ejecutaba cada 10 ms sin solicitud pendiente. | `nav_command_server` activa los 100 Hz ante una validación elegible. Vuelve a comprobar objetivo, cancelación y mando manual antes de liberar la espera. |
| #397 · serie | La lectura de 128 bytes solía esperar hasta 50 ms y agrupar tramas de 8 bytes. | El [receptor UART](migration-evidence/intent/uart-bounded-rx.md) espera un byte en reposo y procesa hasta 128 disponibles. Conserva el analizador, CRC y transmisión. |
| #398 · ruedas | El ESP32 entregaba unas 100 tramas/s y la odometría quedaba limitada por la telemetría a 10 Hz. | El [perfil real integrado](migration-evidence/intent/wheel-samples-20hz.md) toma la última recepción nueva cada 50 ms. Ackermann consume una sola entrada. El controlador independiente deja esta opción apagada. |

Los cambios de GNSS #389 y #390 y el arbitraje de cancelaciones #394 se
conservaron en las tres mediciones. No se les atribuye ahorro. El #391 de
`incident_recorder` quedó fuera del despliegue. Las pruebas con Cyclone DDS
no demostraron que causara la irregularidad de comandos y tampoco descartaron
los picos infrecuentes. No reducir la evidencia registrada para obtener una
mejor cifra de CPU sin validar antes la reconstrucción de incidentes.

## Comparación con el robot detenido

Los identificadores de columna son revisiones de campo. Preservan los ajustes
locales de dirección y PID. El orden de instalación difiere del orden de
integración en Git. La última columna reúne los cambios de las anteriores.

| Indicador | Base `ccbd57cd` | + #397 y #398 `40cac7e8` | + #395 y #396 `edf3f258` |
|---|---:|---:|---:|
| CPU total de la Jetson | 70,77 % | 76,62 % | 67,40 % |
| RAM usada (MiB) | 3222 | 3059 | 3060 |
| CPU de route_executor (% de un núcleo) | 34,81 | 35,80 | 28,06 |
| CPU de nav_command_server (% de un núcleo) | 33,57 | 33,62 | 13,18 |
| CPU del observador (% de un núcleo) | 17,59 | 21,39 | 19,01 |
| Ruedas (Hz) | 10,00 | 19,99 | 20,00 |
| Telemetría general / IMU (Hz) | 10 / 10 | 10 / 10 | 10 / 10 |
| Intervalo p95 entre llegadas de ruedas (ms) | 110,25 | 60,42 | 55,39 |
| TF local / global (Hz) | 19,96 / 19,96 | 23,45 / 23,28 | 20,65 / 20,64 |
| Antigüedad p95 de TF local (ms) | 33,51 | 48,09 | 45,73 |
| Antigüedad p95 de TF global (ms) | 75,78 | 67,70 | 82,69 |
| Desde decodificación UART hasta observar el JSON, p95 (ms) | 50,39 | 18,41 | 17,18 |

La reducción conjunta de los dos nodos de navegación equivale a 28,18
puntos de un núcleo, unos 4,70 puntos sobre seis núcleos. La diferencia
total también incluye el observador, otros procesos y el efecto del reinicio.
Cada etapa agrupó dos cambios. Estas capturas no aíslan el coste de cada PR.

El p95 es el valor que no supera el 95 % de las muestras. Una TF más
frecuente puede llegar con datos más antiguos. La edad de la TF global
subió a 82,69 ms en la última ventana. El tiempo del JSON empieza después
de decodificar la trama y excluye la espera de lectura. El sello de ruedas
ahora aproxima el instante de recepción UART, antes reflejaba la publicación.

## Cómo verificar y repetir la comparación

1. Registrar fecha, commit de campo, perfil de arranque, imagen, middleware,
   clientes de Cockpit y carga externa. Distinguir lo fusionado en Git de lo
   montado en el contenedor. No compilar ni ejecutar simulaciones al medir.
2. Con Cyclone DDS, observar en lectura durante 300 s tras 3 s de descubrimiento.
   Usar el mismo observador en las dos ventanas y conservar los archivos por
   separado. Confirmar velocidad cero, tracción deshabilitada, datos frescos
   y ausencia de comandos de movimiento. Hubo 3000 muestras válidas por ventana.
3. Cada 5 s tomar del host los deltas de CPU de /proc/stat y la memoria total
   menos la disponible. Medir los procesos por tiempo de CPU dividido por
   tiempo transcurrido. Incluir y declarar el coste del observador.
4. Comparar frecuencia, intervalos entre llegadas y edad de los sellos de
   `/wheel/odometry`, `/salus/imu/data` y `/tf`. Revisar también
   `/controller/drive_telemetry`, `/controller/telemetry` y los contadores UART.
   Las tres ventanas registraron cero errores CRC y TX nuevos y 30 incrementos
   de 72 bytes descartados. El origen de esos bytes sigue sin identificar.
5. Fuera de la ventana, verificar el estado activo de Nav2 y Collision Monitor,
   la recepción de telemetría por WebSocket y una respuesta PNG del servicio
   de mapas. Tras el último cambio se recibió una imagen de 384 × 384.
   Esto no cubre la inspección visual de Cockpit ni la conducción.

## Persistencia y validación pendiente

El servicio de campo quedó habilitado con una configuración persistente de
systemd. Verificar la fuente y la caché efectivas después de cada actualización.
Los archivos temporales de /run no sobreviven al reinicio. Netdata usa su
propio volumen. No se ensayó un reinicio completo de la Jetson en esta serie.

En una patrulla autorizada y con E-stop accesible, comparar CPU, precisión de
trayectoria, cadencia de comandos antes y después de Collision Monitor,
cancelaciones, recuperación de permisos y distancia de parada. Conservar
las protecciones de frescura, RC y frenado. Si aparece una regresión, detener
el robot y volver al perfil previo verificado bajo supervisión.

Para cada nueva entrada registrar hipótesis, PR, configuración efectiva,
evidencia antes y después, efectos adversos, criterio de reversión y pruebas
pendientes. Separar resultados de simulación, banco, reposo y patrulla.

## Picos de Docker y odometría del 26 de diciembre de 2026

Investigación [#439](https://github.com/Seguridad-Autonoma/salus_robot/issues/439).
La cadencia de las ráfagas siguió al intervalo del colector Docker de
Netdata. Sigue abierta la causa de la frenada. La optimización local del
renderizador de instantáneas no se instaló en la Jetson.

### Colector Docker a 60 s en patrulla

El 26/12 se instaló el [intervalo de 60 s](../deploy/netdata/README.md) en el
volumen persistente de Netdata. Con el robot detenido se cambió solo
`update_every` y se reinició solo Netdata. La API confirmó 60 s para
Docker y 1 s para CPU del equipo y del contenedor SALUS. El estado de los
contenedores puede demorar un ciclo o perder eventos breves. Si afecta
las alertas, revisar la reversión a 15 s en una parada autorizada.

[Mediciones del 26/12](https://github.com/Seguridad-Autonoma/salus_robot/issues/439#issuecomment-8107908437)
con el mismo servicio `96f1ae3`, sin reinicio de SALUS ni cambios de
watchdog. Ventanas de 21:33:19 a 21:38:19 y 21:44:13 a 21:49:13 UTC−3.

| Indicador en 300 s | 15 s | 60 s |
|---|---:|---:|
| Ráfagas de dockerd y containerd | 20 | 5 |
| CPU media de ambos, % de un núcleo | 5,85 | 1,84 |
| CPU total del equipo, incluida espera de E/S | 85,14 % | 83,79 % |
| CPU del contenedor SALUS, % de un núcleo | 418,90 | 419,68 |
| Avisos de ciclo incumplido del controlador Nav2 a 20 Hz | 47 | 13 |
| Segundos interiores con hueco de sellos locales superior a 100 ms | 37/298 | 11/298 |
| Edad de odometría en el grabador, p99 en ms | 251,85 | 130,96 |
| Segundos con orden de avance automático | 257 | 300 |
| Avisos `ROLLING_ODOM_STOP` | 0 | 0 |

Se agruparon segundos consecutivos con más del 20 % de un núcleo entre
ambos procesos Docker. Los resultados se mantienen entre 15 y 25 %.
Los tramos difieren en carga y conducción. La edad vista por el grabador
no mide la que vio el árbitro. Para evaluar frenadas hacen falta episodios
identificados por causa y horas de avance automático.

### Dónde medir el siguiente ahorro

Para los procesos seleccionados se compararon los últimos 250 s de cada
ventana con las diferencias de tiempo de usuario y sistema en `/proc/PID/stat`.
Se dividió por seis para expresar el peso sobre el equipo. Las cifras
incluyen todo el proceso y no estiman el ahorro posible.

| Proceso | 15 s, % de un núcleo | 60 s, % de un núcleo | 60 s, % del equipo |
|---|---:|---:|---:|
| `nav_command_server` | 46,79 | 49,96 | 8,33 |
| `incident_recorder` | 32,78 | 35,65 | 5,94 |
| `route_executor` | 28,49 | 31,32 | 5,22 |
| `web_bridge` | 29,63 | 28,53 | 4,75 |
| Controlador UART | 22,50 | 22,70 | 3,78 |
| `nav_snapshot_server` | 21,68 | 21,66 | 3,61 |

### Receptor del grabador de incidentes

El [banco de #452](../tools/incident_dispatch_bench/README.md) compara las dos
opciones de [incident_recorder](../src/salus_incident/README.md#receptor-configurable)
en PC. La carga sintética permite verificar las filas contra lo publicado.
En el banco aislado de ARM el híbrido usó un 36,53 % menos de CPU del proceso
durante 300 s. Faltaron dos muestras de IMU y el manifiesto indicó disponible.
El mismo ensayo con Python perdió 31 mensajes. Con carga elevada faltaron
201 muestras de IMU en el híbrido. Se eligió el híbrido como receptor inicial
por el menor consumo y las menores pérdidas observadas en la pareja de 300 s.
Para seleccionar Python usar `incident_hybrid_dispatch:=false` en bringup
o `hybrid_dispatch:=false` como parámetro del grabador. La grabación sigue
siendo opcional e independiente del árbitro. Falta validar en patrulla.

### Supervisión con Nav Live

En [dos patrullas de cinco minutos](https://github.com/Seguridad-Autonoma/salus_robot/issues/439#issuecomment-8108373706)
con Netdata a 60 s, la CPU del servidor de imágenes pasó de 27,81 a 23,40 %
de un núcleo al cerrar la vista. El puente y el servidor juntos pasaron
de 9,50 a 8,91 % del equipo. La CPU total pasó de 84,87 a 85,08 %.
La segunda ventana tuvo 21 s con órdenes manuales y más transiciones de
movimiento. Conservar la vista para supervisión. Estos datos son anteriores
a la optimización del renderizador.

### Recepción de comandos

El [controlador](../src/salus_control/README.md#diagnóstico-de-recepción-de-cmd_vel_final)
registra en INFO las transiciones y la reanudación tras superar el plazo de
vigencia. DEBUG permite reconstruir la conversión de cada orden. Para contar
las entradas, usar `/cmd_vel_final`. El grabador recibe ese tópico directamente.
Si hace falta diagnosticar una conversión individual, activar DEBUG en un
ensayo aislado. Ese nivel vuelve a generar tráfico por muestra.

En Humble x86 con Cyclone DDS, cuatro ventanas de 5 s por versión, alternadas,
procesaron 80 órdenes a 16 Hz por ventana. Se compararon los mandos calculados
y se comprobó el avance de la marca de recepción. El resultado fue idéntico
para los mandos. Con INFO se emitieron cuatro líneas en vez de 80. Con DEBUG
se recuperaron las 80 líneas originales. Sin misión y con vigilancia activa,
la mediana de CPU del árbitro pasó de 10,84 a 8,32 % de un núcleo.

En Gazebo se alternaron las versiones en orden anterior, nueva, nueva, anterior.
Las cuatro rutas de 46 m completaron tres tramos con grabador activo. Entre
las muestras interiores a la navegación se contaron 508 y 516 líneas
`cmd_vel_final rx` antes del cambio, y 7 y 5 después. La frecuencia recibida
de `/clock` varió de 196 a 318 Hz. No hubo una baja concluyente de CPU
conjunta del árbitro, el controlador y el grabador. Una ejecución anterior
registró odometría adelantada 15 ms respecto del reloj de simulación.

### Temporizadores de rutas fuera de esta integración

La [prueba anterior](https://github.com/Seguridad-Autonoma/salus_robot/issues/439#issuecomment-8108596447)
redujo las consultas de preparación, acciones, vista previa y confirmación
en reposo. Durante el segundo ensayo, la mediana de CPU de un núcleo pasó
de 3,81 a 1,20 % con los parámetros iniciales y de 5,75 a 1,33 % con ambas
opciones habilitadas. La continuidad de patrulla quedó pendiente.

El 27/12 se volvió a probar sobre `7c7161c`, que incluye los cambios de
aproximación y salida de [#441](https://github.com/Seguridad-Autonoma/salus_robot/pull/441).
En una copia de prueba, se rearmó la vista previa desde `_start_entry_preview`
para cubrir las variantes obligatoria y opcional. Pasaron las siete pruebas
focalizadas, incluida la vuelta a la solicitud original al vencer la opción.

Se comparó el mismo escenario `loop` en Gazebo con y sin los cuatro
temporizadores bajo demanda. Se usó un identificador de patrulla, rumbo
tangente, perfil R3, confirmación de preferencias y el receptor de reloj de
Polo. La sonda contó las órdenes en los dos segundos de pared posteriores
al primer despacho de la segunda vuelta.

| Ejecutor de rutas | Avance | Freno de seguridad | Evidencia en la transición |
|---|---:|---:|---|
| Sin el parche | 43 | 0 | Selección del plan de entrada y camino válido. |
| Con el parche adaptado | 0 | 27 | Confirmación de preferencias y espera por `PLANNER_U_TURN`. |

No hubo avisos `SIM_ODOM_STOP` en esta pareja. Los eventos anteriores al
despacho difieren. Una pareja no demuestra que los temporizadores causen el
giro. El fallo impide recomendar el parche. Para retomarlo, comparar la pose,
el rumbo seleccionado y el plan en la última acreditación y en el siguiente
despacho. Conservar la protección contra giros y el freno entre ensayos.

### Ensayos sin cambios en el árbitro

En PC se comparó el ejecutor habitual con otro que atendía por separado
la vigilancia de 50 Hz. Se conservó el receptor dedicado de odometría.
En banco sin misión bajó la CPU del proceso de 13,28 a 8,77 % de un núcleo.
Al retirar las entradas, las 16 pruebas produjeron freno al 100 % en memoria.
En Gazebo, con ocho CPU lógicas fijas, el p99 desde publicación DDS hasta
entrada al receptor pasó de 8,01 a 10,65 ms. Las dos comparaciones con
trazas de entrega dieron un p99 mayor con el prototipo. Se conserva el
ejecutor actual.

También se probaron el filtrado de registros antes del bloqueo y un ejecutor
auxiliar para registros y GPS de telemetría. A tres registros por segundo
la CPU mediana en banco fue 12,21 % de un núcleo en la base, 12,41 % con
filtro y 11,84 % con ejecutor auxiliar. Las 24 pérdidas inyectadas produjeron
freno al 100 %. En Gazebo pasaron cinco de seis rutas. Con el filtro hubo un
freno antes del primer cambio de tramo por odometría adelantada 3 ms.
La versión original también registró edades negativas en otros tramos.
No se pudo atribuir el fallo al filtro ni justificar la complejidad adicional.
Se conservan la telemetría de 5 Hz y los diagnósticos del planificador.

### Qué se puede reconstruir

En campo con `96f1ae3`, a las 20:53:35 UTC−3 el árbitro registró
`ROLLING_ODOM_STOP watchdog=True age_ns=258445351`. La edad superaba el
límite de 250 ms en 8,45 ms. Hubo dos órdenes de freno al 100 %, dos
consultas de diagnóstico recientes y una instantánea de 938 ms. El tiempo
de pared de una instantánea incluye esperas. El aviso tiene supresión de
repeticiones de 0,5 s y no cuenta órdenes. Se excluyen la colisión de ruta
de las 20:56:23 y la alerta Nav2 de las 21:00:51.

Los [cambios #378 y #384](migration-evidence/intent/polo-odometry-freshness.md)
aislaron el receptor del ejecutor y del bloqueo del árbitro. El perfil de
horizonte móvil de #409 sigue usando un ejecutor dedicado, cola fiable de
profundidad uno y sello de la fuente. El temporizador de 20 ms usa reloj
monótono y comprueba la edad en tiempo ROS. El receptor aún comparte CPU
y proceso. En 90 s de campo el hilo principal acumuló 441 ms/s listo en
cola según schedstat. Ese dato no mide una espera continua ni la del hilo
receptor. El aviso por sí solo no separa retraso del EKF, transporte, espera
del callback y tiempo desde el último callback. No hay prueba de regresión
del aislamiento.

### Cómo identificar la ráfaga

En las dos capturas de 600 s del 17/12, sumar por segundo Unix las series
`app.dockerd_cpu_utilization` y `app.containerd_cpu_utilization`. Contar
segundos por encima de 35 % de **un núcleo** y agrupar por resto de la
división del segundo por 15. No mezclar fases entre arranques.

| Captura | Segundos sobre 35 % en la fase pico | Resto | Media global |
|---|---:|---:|---:|
| 17/12 antes de #387, consulta cada segundo | 40/40 en cada fase | — | 62,83 % |
| 17/12 después, cada 15 s | 40/40 en fase 7, mediana 65,2 % | 0/560 | 4,83 % |
| 26/12, según #439 | 41/41 en fase 5, mediana 63,6 % | 0/570 | — |

El [ajuste de #387](../deploy/netdata/README.md) redujo la frecuencia.
Con la configuración versionada, Netdata 2.10.2 en PC sin red y con socket
Unix simulado pidió `/info`, `/images/json` y cuatro listas de contenedores
por salud (healthy, unhealthy, starting, none). Tras el arranque se midieron
15,001 y 14,999 s entre consultas de información. El
[código de 2.10.3](https://github.com/netdata/netdata/blob/v2.10.3/src/go/plugin/go.d/collector/docker/collect.go)
también enumera imágenes aunque se desactive el tamaño de contenedores.
Esto identifica al cliente en banco. Falta una traza del cliente en campo.

En los 19 segmentos de #439, el máximo de huecos de sello superó 100 ms en
30/38 segundos de fase 5 frente a 90/533 en el resto (78,9 % frente a
16,9 %). Dos ficheros disponibles en PC permiten contrastar el sello de
`/odometry/local` con el timestamp SQLite tomado en el callback de
`incident_recorder`. Ordenar por timestamp dentro de cada segmento, sin
unir extremos. Percentiles de rango más próximo en ms.

| Inicio Unix | Muestras | Hueco máximo entre sellos | Edad al grabar p50 / p95 / p99 / máx. |
|---|---:|---:|---|
| 1798329358 | 650 | 179,92 | 46,75 / 83,40 / 143,16 / 266,54 |
| 1798329628 | 639 | 240,78 | 45,88 / 140,79 / 287,95 / 381,57 |

Los cuatro máximos por segundo de fase 5 superaron 100 ms. El mayor
intervalo entre callbacks del grabador fue 336,55 ms en fase 2. Ninguno
de estos segmentos contiene las 20:53:35. El grabador puede omitir muestras.

### Coste de las instantáneas en PC

Base `a385ae3`. El árbol de salus_navigation coincide con `96f1ae3`.
#386 abarató la aplicación de parches al mapa. En el perfil local de
renderizado seguían pesando la conversión a gris y la mezcla de zonas.
Aplicar el gris de desconocido antes de apilar canales evita dos copias
por índice. Acotar la mezcla al rectángulo de la máscara rasterizada
conserva los bordes suavizados y los huecos.

Repetir en Humble con un hilo OpenCV y la escena de
[test_snapshot_benchmark](../src/salus_navigation/test/test_snapshot_benchmark.py).
Alternar el orden de las dos versiones de `render` durante 40 pares por
escena, medir CPU de proceso incluyendo PNG a 384 px y compresión 6.
Comparar bytes y capas también a 256, 384 y 512 px con niveles 1, 3, 6 y 9.
Todas las comparaciones coincidieron.

| Escena | Mediana anterior → nueva (ms CPU) | p95 anterior → nuevo (ms CPU) |
|---|---:|---:|
| Completa | 40,08 → 18,72 | 44,02 → 20,71 |
| Solo zonas vectoriales, sin máscaras de grilla | 38,08 → 16,91 | 41,01 → 17,55 |
| Sin zonas | 24,08 → 16,68 | 25,54 → 17,93 |

### Contención controlada

En un contenedor Humble sin red ni dispositivos, fijar a la misma CPU el
proceso de render y el árbitro con ejecutor de tres trabajadores y receptor
dedicado. Publicar odometría sintética a 30 Hz, armar la vigilancia en el
banco e interceptar la salida en memoria. Alternar en orden aleatorio con
semilla 439 las tres condiciones en cada una de 40 rondas de 0,8 s por
condición. La carga consiste en siete renders vectoriales consecutivos.
Tomar diferencias de schedstat por hilo. Las siguientes edades en ms son
p50 / p95 / p99 / máximo. La espera está en ms acumulados por segundo.

| Carga | Espera ejecutor / receptor | Edad en callback | Edad al decidir | Ciclos / frenos |
|---|---:|---|---|---:|
| Sin render | 32,90 / 5,52 | 0,61 / 1,43 / 2,65 / 4,63 | 18,45 / 32,02 / 33,27 / 35,05 | 1604 / 0 |
| Anterior | 51,64 / 9,18 | 0,61 / 2,87 / 4,13 / 5,21 | 18,48 / 32,50 / 34,71 / 36,39 | 1600 / 0 |
| Nuevo | 44,10 / 8,23 | 0,62 / 2,35 / 4,03 / 5,87 | 18,42 / 32,33 / 33,99 / 37,62 | 1602 / 0 |

Se recibieron las 2883 muestras de las ventanas. El intervalo p99 entre
controles pasó de 23,87 a 23,62 ms. El máximo de edad al decidir subió.
Al retirar el publicador hubo 12 órdenes de seguridad al 100 % en la
observación final, la primera con edad de 251,018 ms. Cyclone DDS devolvió
cero en received_timestamp. La extracción RMW incluye transporte y espera.
La fuente sintética reemplaza al sensor y al EKF. Esta carga acelerada
no reproduce la patrulla ni demuestra una reducción de frenadas.

### Consultas de Docker concurrentes con el receptor

En la PC con Docker 29.5.1 y otros clientes activos, usar el mismo banco DDS
sin renders. Desde el host alternar las tres condiciones al azar en cada
bloque (40 bloques de 3,1 s, semilla 439). Ventanas de 0,8 s con separación
entre inicios de aproximadamente un segundo. GET por socket local, API
1.47. Sumar los incrementos de CPU de docker.service y containerd.service.
La consulta más larga acabó en 739,28 ms. Ningún socket del motor se
montó en el contenedor ROS.

| Condición | Mediana de pared GET (ms) | Media CPU de ambos servicios (ms por ventana) | Edad al recibir p95 (ms) | Edad al decidir p50 / p95 / p99 / máx. (ms) |
|---|---:|---:|---:|---|
| Sin consulta añadida | — | 637 | 2,38 | 18,26 / 32,59 / 34,29 / 37,74 |
| info | 17,47 | 540 | 2,54 | 18,17 / 32,47 / 34,02 / 40,70 |
| info + images/json | 388,26 | 1125 | 2,84 | 18,38 / 32,65 / 34,69 / 38,67 |

En las ventanas se recibieron 2884/2884 muestras, con 4800 comprobaciones
y cero órdenes de freno. Al cortar la fuente al final, primer freno al
100 % con edad de 258,227 ms. Obtener casi la misma edad que en campo
mediante pérdida deliberada ilustra por qué ese número no identifica la
causa.

La CPU incluye actividad ajena. Dos series previas de 40 pares sin el
receptor dieron diferencias medias de −95 y +256 ms al añadir el inventario
(ventanas de 1 s con separación fija y 1,1 s con inicio variable). La
latencia de consulta aumentó en ambas. No extrapolar el incremento de CPU
a la Jetson. La PC tiene cientos de contenedores y actividad de fondo.
Se aisló la consulta de inventario, sin reproducir las cuatro listas de
salud, los diagnósticos de campo ni el ciclo de 15 s a escala real.

### Verificación y siguiente ensayo

Compilar hasta salus_navigation en Humble. Pasaron 47 pruebas focalizadas,
675 pruebas del paquete con Fast DDS y las mismas 675 con Cyclone DDS
y [perfil local](../tools/cyclone_localhost.xml), además de la validación
del repositorio. Sin ese perfil se agotaron índices de participantes en
loopback durante el arranque de la prueba de zonas. No se cambiaron plazos.
Otros 60 lienzos de 128 a 1024 px con polígonos aleatorios coincidieron
píxel por píxel y en sus indicadores de capas.

Falta un banco ARM comparable, con el mismo inventario y perfil de carga
incluido RS16. Repetir al menos 40 ciclos de 15 s por condición, primero
sin consultas añadidas. Identificar el cliente y el inicio real de sus
peticiones, separar el inventario del estado de salud y alternar una
variable por vez. Conservar las alertas y la grabación de incidentes.
Correlacionar sellos de sensor, salida del EKF, toma DDS, callback y
decisión con esperas por hilo. Registrar la salida efectiva por causa y
repetir la inyección de pérdida. La validación de campo requiere una autorización independiente.

### Testigos del EKF y ensayo con ARM64 emulado

El [lector de segmentos y el protocolo de comparación](../tools/experiments/odometry_latency/README.md)
permiten verificar el efecto de la carga al detener el robot. El reposo
sirve de referencia. Para la comparación causal se necesita la misma carga
de patrulla en ambas condiciones.

En las dos copias del 26/12 se contaron 15 huecos de sello local mayores
de 100 ms. En seis había evidencia intermedia de otro tópico. En el de
179,92 ms, segundo Unix 1798329365, aparecieron dos sellos intermedios
del retransmisor y otros dos de TF. El EKF sí produjo odometría dentro de
ese intervalo. En el de 240,78 ms, segundo 1798329650, ninguno de los dos
aportó sellos intermedios. Las dos entradas IMU grabadas dentro de ese
hueco no demuestran cuándo las procesó el EKF. Los tres tópicos comparten
grabador. No interpretar un hueco común como prueba de silencio del EKF.

En la PC, QEMU user ejecutó el binario ARM64 de robot_localization 3.5.5
con el YAML local de campo, entradas sintéticas de ruedas a 20 Hz y de
IMU a 10 Hz. Árbitro y lector testigo en x86 con ejecutores separados,
Cyclone DDS en loopback sin red externa, salida de mando interceptada.

Se hicieron 40 bloques con cuatro condiciones, primero en orden fijo y
después barajado con semilla 439. Ventanas de 1 s sin consultas añadidas o
con GET de info e inventario de imágenes al Docker de la PC. En las otras
dos ventanas se pausó 340 ms únicamente el proceso de prueba del EKF o el
hilo que recibe odometría en el árbitro. Se dejaron 300 ms de recuperación
después de cada ventana.

| Condición | Ventanas con freno | Órdenes al 100 % dentro de las ventanas | Testigo más reciente que el árbitro al primer fallo |
|---|---:|---:|---:|
| Sin GET añadido | 0/40 | 0 | — |
| Con GET | 0/40 | 0 | — |
| EKF pausado | 40/40 | 253 | 0/40 |
| Receptor pausado | 40/40 | 180 | 40/40 |

La mediana de edad al primer fallo fue de 263,61 ms al pausar el EKF y
263,15 ms al pausar el receptor. La edad mediana de la última muestra
del testigo en esos instantes fue de 263,63 y 63,01 ms respectivamente.
La distinción depende de observar lo que ya había recibido el testigo
**antes** de cada decisión. Un sello anterior registrado después no basta.

| Medida en ms (p50 / p95 / p99 / máximo) | Sin GET añadido | Con GET |
|---|---|---|
| Sello de entrada → publicación DDS del EKF | 19,49 / 36,13 / 36,82 / 38,92 | 19,43 / 36,16 / 36,71 / 37,21 |
| Publicación → toma RMW | 0,92 / 2,09 / 3,15 / 4,73 | 0,93 / 2,09 / 3,12 / 4,49 |
| Toma → callback | 0,03 / 0,06 / 0,07 / 0,49 | 0,03 / 0,06 / 0,07 / 0,55 |
| Edad al decidir | 43,13 / 64,43 / 65,58 / 75,02 | 43,15 / 64,49 / 65,62 / 74,58 |

Se emparejaron con entradas sintéticas los 1017 y 989 sellos recibidos.
La recepción DDS no aportó timestamp. Las 40 peticiones terminaron en
su ventana (mediana 97,49 ms). La mediana de espera del hilo del ejecutor
fue de 0,79 y 1,03 ms/s, muy inferior a la observada en patrulla. Los
hilos, la carga, la cadencia y la plataforma no son equivalentes a campo.
Las pausas comprueban la capacidad de distinguir fallos. La atribución del
evento del 26/12 a Docker sigue abierta.

### Docker e IMU en reposo el 27 de diciembre de 2026

Seguimiento de [#439](https://github.com/Seguridad-Autonoma/salus_robot/issues/439)
en `53f0243`. Se mantuvieron el servicio, Netdata a 60 s y el watchdog.
La Jetson sólo aportó historial, contadores de procesos y segmentos cerrados.
La inyección de pausas y las consultas de prueba se hicieron en PC.

**Docker.** En 3000 segundos de Netdata (Unix 1798406401 a 1798409400),
sumar usuario y sistema de `app.dockerd_cpu_utilization` y
`app.containerd_cpu_utilization`. Los segundos 19 y 20 de cada minuto
concentraron el 91,8 % de ese tiempo de CPU. Media de 31,92 % de un núcleo
en esos 100 segundos, frente a 0,10 % en los otros 2900. La mediana de
duración del colector fue 418 ms en 49 muestras válidas.

En PC, dos instancias aisladas de Netdata 2.10.2 usaron el mismo
[perfil de 60 s](../deploy/netdata/go.d/docker.conf) y sockets Unix simulados.
Sólo varió `modules.docker` en `go.d.conf`. Con el módulo habilitado
se observaron dos tandas de seis solicitudes de inventario y salud en 78 s.
Al deshabilitarlo desaparecieron ambas. Persistieron dos consultas de
descubrimiento a `/containers/json` sin filtros en cada instancia.
Acelerando el intervalo a 1 s durante 46 s se observaron 44 tandas frente
a cero. `system.cpu` siguió a 1 s. Faltaron las series `docker_local` en
la variante sin módulo. El socket simulado permite contar consultas, sin
medir ahorro de CPU del motor ni verificar la cobertura de alertas reales.

La consulta más lenta en cuatro rondas completas contra Docker 29.5.1
de la PC fue el filtro de salud `none` con `all=1` (mediana 959 ms frente
a 112 ms del inventario de imágenes). Se cortó la exploración por el coste
de enumerar cientos de contenedores locales. En una comprobación se
devolvieron 601 con ese filtro y 3 al omitir los detenidos. Netdata en
la Jetson contó dos en ejecución y cuatro detenidos. Falta aislar el coste
por petición en ARM. No extrapolar qué consulta domina ni borrar datos.

**Grabaciones reales en reposo.** Se cruzaron nueve segmentos cerrados,
en lectura inmutable, con 235 s de muestreo de `/proc` cada 250 ms desde
Unix 1798409285,654. Se aplicó el umbral del banco previo de #455, al menos
25 % de un núcleo entre ambos procesos. Cuatro ráfagas ocuparon ocho
intervalos, con máximo de 1,49 núcleos. La espera acumulada media del hilo
principal del grabador por intervalo pasó de 9,7 ms fuera de pico a 51,4 ms
en pico. No equivale a una pausa continua.

Edad del sello al entrar al grabador en ms, agrupando por instante de
recepción. Percentiles por rango más próximo.

| Tópico | Total | En pico | p50 / p95 en pico | p50 / p95 fuera | Máximo global |
|---|---:|---:|---:|---:|---:|
| `/imu/data` | 2350 | 18 | 2,12 / 62,60 | 1,14 / 6,25 | 62,60 |
| `/salus/imu/data` | 2350 | 16 | 27,69 / 62,72 | 5,68 / 15,50 | 70,01 |
| `/imu/data_global` | 2350 | 16 | 44,01 / 109,73 | 7,40 / 19,39 | 109,73 |
| `/odometry/local` | 4704 | 40 | 42,67 / 85,55 | 39,25 / 46,01 | 95,84 |

Los tres tópicos IMU tuvieron los mismos 2350 sellos distintos a 10 Hz,
con hueco máximo de 122,38 ms. No hay contador independiente del sensor.
Dos huecos de odometría local de unos 150 ms cayeron fuera de los picos.
En el segundo, los sellos 1798409519302751106 y 1798409519348347819 ns
están en `/odometry/local_global` y faltan en `/odometry/local`.
[GlobalStationaryGates](../src/salus_localization/salus_localization/global_stationary_gates.py)
recibe la salida local y conserva su sello. Esas dos muestras se publicaron.
El otro hueco afecta a las dos series y sigue sin localizarse. La grabación
no permite inferir qué recibió el árbitro ni explicar la frenada de #439.

**Desborde controlado en PC.** ROS 2 Humble con Cyclone DDS sobre loopback
sin red exterior. Un mismo ejecutor C++ leyó suscripciones best effort
volátiles con profundidades 10, 32 y 64. Se dejó publicar sin atender el
ejecutor 40 veces por duración, vaciando entre ciclos. A 10 Hz y 240 ms
las tres profundidades conservaron 120/120 por tópico. A 200 Hz y 240 ms
retuvieron 400, 1280 y 1920 de 1920, respectivamente. Cada lector conservó
los últimos mensajes hasta su capacidad.

En otra prueba de 11 s con el [banco mixto](../tools/incident_dispatch_bench/README.md),
se usaron las frecuencias elevadas de 200 y 100 Hz, 25 tópicos y 40 pausas
de 120 ms en el receptor, desde 400 ms cada 250 ms. Dos lectores por IMU
compartieron ejecutor, con orden de alta inverso entre tópicos. Se midió el
tiempo monótono antes y después de publicar y al entrar en cada callback.
Con profundidad 10 faltaron 561/2200 y 119/1100, todas publicadas durante
las pausas. Con 64 llegaron las 3300 y el verificador cotejó los 6860
originales, cuatro segmentos y 5567 filas de reproducción. El máximo de
publicación a callback alcanzó 128,62 ms con 64. Más historial permite
recuperar muestras atrasadas y no acelera la recepción.

**Propuesta previa al cambio de Netdata.** Probar primero en un banco
ARM aislado la profundidad 64 sólo en los lectores IMU del grabador a alta
frecuencia, incluyendo latencia y memoria. Para Docker, evaluar en una ventana
autorizada el módulo de inventario con y sin consultas, conservando vigilancia
independiente de la salud del servicio. Ampliar el período reduciría la
frecuencia y dejaría intacto el trabajo de cada consulta.

## Colector Docker desactivado en la Jetson · 27/12/2026

A las 19:23 UTC−3, con velocidad cero y tracción deshabilitada, se creó únicamente /etc/netdata/go.d.conf en el volumen persistente de Netdata 2.10.3 con `modules.docker` en `no`. No existía el archivo local. Se preservó el perfil de 60 s en go.d/docker.conf, verificado por SHA-256. Se reinició sólo netdata_salus.

A las 19:24:35 Netdata estaba healthy. La API confirmó datos nuevos cada segundo de CPU, RAM, disco, red, temperatura del NVMe y CPU y memoria del contenedor SALUS. También siguieron actualizándose las métricas de procesos Docker y los trabajos de systemd y logind. Los únicos contextos ausentes respecto de la lectura anterior corresponden a Docker. Se dejaron de actualizar las series docker_local de inventario, estado y salud. Los datos históricos siguen consultables.

En 334 intervalos de 250 ms (83,5 s), dockerd y containerd sumaron 0,18 % de un núcleo en promedio y 20 % máximo. No se repitieron las ráfagas de al menos 25 % en los dos pasos por el segundo 19. Verificación breve en reposo. Queda pendiente la atribución causal de la frenada en patrulla.

El servicio salus-robot-real en 53f0243 mantuvo PID 509354, hora de inicio y cero reinicios. El contenedor del robot conservó ID, PID 509551 y hora de inicio. Sin cambios de control ni watchdog. Para revertir con autorización, retirar sólo la opción añadida, preservar otras personalizaciones, reiniciar Netdata y verificar el perfil de 60 s.
