# Banco local del grabador de incidentes · #452

Se prueban los dos modos del [grabador instalado](../../src/salus_incident/README.md)
con el mismo escritor SQLite. La opción híbrida usa un ejecutor de
[salus_navigation_dispatch](../../src/salus_navigation_dispatch/README.md).
El generador y el verificador se ejecutan exclusivamente en el banco.

## Reproducción en PC

Usar el checkout de prueba en un workspace aislado, montado en
`/ros2_ws` dentro de la imagen local de desarrollo Humble. Compilar allí los
paquetes con `colcon build --symlink-install --packages-up-to salus_incident salus_navigation_dispatch --cmake-args -DCMAKE_BUILD_TYPE=Release`.
La imagen debe incluir Cyclone DDS, rosbag2 y los tipos de mensaje de la
composición de navegación. No se requiere hardware.

Desde la raíz en el host, elegir un directorio de salida nuevo, fuera del
checkout, con más de 10 GiB libres. Reservar una ventana de CPU sin simulaciones
simultáneas. Se puede fijar `BENCH_CPUS` a una lista de CPU lógicas disponibles.

```bash
tools/incident_dispatch_bench/bench.sh "$IMAGEN_LOCAL" "$SALIDA"
python3 tools/incident_dispatch_bench/compare.py "$SALIDA"
```

Para verificar la integridad durante cinco minutos por modo, usar otro
directorio y ejecutar

```bash
INCIDENT_BENCH_SECONDS=300 tools/incident_dispatch_bench/bench.sh "$IMAGEN_LOCAL" "$SALIDA_LARGA" python hybrid
python3 tools/incident_dispatch_bench/compare.py "$SALIDA_LARGA"
```

Para elevar la carga del híbrido durante diez minutos en otro directorio

```bash
INCIDENT_BENCH_SECONDS=600 tools/incident_dispatch_bench/bench.sh "$IMAGEN_LOCAL" "$SALIDA_ESTRES" hybrid
```

`INCIDENT_BENCH_SECONDS` admite 11 (predeterminado), 300 o 600 segundos enteros.
Los ensayos de 300 y 600 s usan segmentos de 30 s, respectivamente 176 y 476 s
previos, y 120 posteriores. Los dos disparos ocurren un segundo después del
intervalo previo y 300 ms más tarde. El perfil de 600 s duplica sólo las
frecuencias de `/salus/imu/data` y `/imu/data` a 200 y 100 Hz. Publica
373 807 mensajes en 25 tópicos, unos 623 por segundo frente a 473 en el de
300 s. Comparar CPU únicamente entre corridas de la misma carga y duración.
El margen final permite sellar el
incidente antes del cierre. Se conservan los datos de referencia en memoria
sólo para el cotejo en el banco. No usar estas cifras para dimensionar RAM.

El script usa una imagen existente, red desactivada, ROS limitado a localhost,
workspace de sólo lectura y un único directorio de salida. No monta dispositivos
del robot. Rechaza la ejecución si detecta interfaces distintas de loopback o
aserciones deshabilitadas. Los tópicos sintéticos incluyen órdenes de movimiento.
Ejecutar exclusivamente en el contenedor aislado. El script no reserva la cola.

Para comprobar el verificador, dentro del mismo tipo de contenedor, montar
la salida en `/results` y cargar los entornos de Humble y del workspace.
Ejecutar `INCIDENT_VERIFIED_TRIAL=/results/2-hybrid python3 -m pytest -q tools/incident_dispatch_bench/test_bench.py`.
Las pruebas de corrupción trabajan sobre copias en directorios temporales.

## Ritmo de publicación y atrasos · #439

La duración de entrada es nominal. El generador usa un reloj monótono y
conserva el programa original mientras cada publicación termine con menos
de 5 ms de atraso, un período de la IMU más rápida. Al alcanzar ese límite
desplaza el resto del programa y el final por el atraso acumulado en ese
instante. Así evita enviar de golpe los mensajes pendientes tras un bloqueo.
Conserva los mensajes, sus sellos sintéticos, el orden y las coincidencias
programadas. El grabador sigue recibiendo hasta que termina el publicador y
da hasta un segundo adicional para recibir faltantes. Se mantiene el límite
externo de `bench.sh` y el control estricto de integridad de `verify.py`.

`pacing.json` y la sección `pacing` de `timing.json` informan cuántas veces
se desplazó el programa (`shifts`), la extensión total (`shift_ns`), el peor
atraso al terminar un envío (`max_lag_ns`), su tópico y su posición en el
programa (`max_lag_topic`, `max_lag_at_ms`). Comparar también esos datos y
`elapsed_s` antes de interpretar la CPU de dos corridas.

En el entorno local de Humble, sin iniciar el banco, ejecutar
`python3 -m pytest -q tools/incident_dispatch_bench/test_pacing.py`.
Estas pruebas usan un reloj simulado sin enviar tráfico ROS.

## Qué cambia

- Python usa el descubrimiento y las suscripciones originales. El híbrido usa
  el mismo descubrimiento y entrega a un solo ejecutor rclcpp las suscripciones
  crudas de una lista explícita de tópicos pasivos, volátiles y best effort.
  El propietario del ejecutor incorpora las altas entre esperas. Las entradas
  nativas entregan los bytes CDR al callback original sin tubería intermedia.
- Los mapas, disparadores, suscripciones fiables y datos transitorios siguen en
  Python. Se serializan la toma del sello y el encolado para evitar inversiones
  entre los dos receptores. El orden de llegada entre tópicos puede variar.
  La comparación exige el mismo orden por tópico y el orden global de cada
  recepción hasta su archivo.
- Sin consultas activas y con reloj del sistema. Se conservan los límites de
  cola y espacio, los contadores de pérdida, los filtros y el escritor de
  producción. Una excepción del receptor invalida la corrida. Se espera su
  cierre antes de vaciar la cola y cerrar el escritor.
- En el modo corto, un publicador separado repite la misma secuencia de 5210 mensajes en 25
  tópicos durante 11 s. Incluye IMU a 100 y 50 Hz, odometrías y TF a 50 Hz,
  mandos a 20 Hz, escaneos de 1440 haces, GNSS, telemetría, planes,
  estados y dos mapas de 1200 × 1200 y 160 × 160 celdas con 43 parches
  cada uno. El híbrido recibe 13 de los 25 tópicos en C++.
- La prueba corta reduce la duración de segmento a 3 s y la ventana a 6 s previos
  y 2 s posteriores. Dispara una colisión predicha y un fallo de planificación
  que deben quedar en el mismo incidente. La configuración de producción no cambia.

## Criterios

Se alternan A, B, B, A con A Python y B híbrido. Se mide la CPU de todos los
hilos del proceso mediante `time.process_time()` desde la señal de inicio tras
descubrimiento hasta el cierre del escritor. Se incluye la instrumentación de
la cola en ambos casos. Se excluyen el publicador, el arranque y la verificación
posterior. El porcentaje de un núcleo es CPU / tiempo transcurrido × 100.
El ahorro relativo usa las medias de segundos de CPU para el mismo trabajo.

`verify.py` abre las bases en modo de lectura, comprueba la integridad SQLite,
compara los campos contra el generador y coteja tópico, tipo, sello, secuencia
y SHA-256 del CDR entre la cola y cada fila original. Verifica aparte los
registros de inicio de segmento, incluida la reconstrucción independiente de
los mapas. Comprueba el manifiesto y vuelve a ensamblar y leer el bag sin
publicarlo. La exportación se recorta por tiempo de recepción. Puede variar una
muestra en el límite incluso cuando la captura completa es idéntica.
`compare.py` contrasta los hashes de entrada por tópico entre las corridas.

## Prototipo anterior a la integración · 27/12/2026

Base `2511418` en PC x86_64, ROS 2 Humble, Cyclone DDS. Contenedor Docker
sin red, CPU lógicas 14, 16, 18 y 19. Un turno con dos verificaciones de
inactividad y sin simulaciones simultáneas. Se comprobó nice 10 en todos
los hilos del grabador después del descubrimiento. Imagen local
`sha256:3a64a94f5f2439bbe3be62d1690d800c57e1c9b619b4a1c3e94a78008f3de307`.

| Orden | Receptor | CPU del proceso (s) | % de un núcleo | Originales verificados | Filas al reabrir el incidente |
|---|---|---:|---:|---:|---:|
| 1 | Python | 6,098 | 53,01 | 5210 | 4275 |
| 2 | Híbrido | 3,191 | 27,73 | 5210 | 4275 |
| 3 | Híbrido | 3,387 | 29,45 | 5210 | 4275 |
| 4 | Python | 6,082 | 52,87 | 5210 | 4274 |

La media pasó de 6,090 a 3,289 s de CPU, un **45,99 % menos** para esta
carga. El consumo medio pasó de 52,94 a 28,59 % de un núcleo. Se excluyó
del cálculo una exploración previa (44,14 %) porque aplicaba la prioridad
después de crear los hilos y coincidía con otra carga de la PC.

Se conservaron 10 420 originales por variante con idéntica secuencia de
hashes por tópico en las cuatro pruebas. En cada corrida se validaron cuatro
segmentos, 15 registros adicionales de arranque, 86 parches, los dos disparos
y el manifiesto disponible sin huecos ni descartes. La última ventana de
incidente terminó 0,29 ms antes de una muestra de /salus/imu/data que entró
en las otras tres ventanas. La muestra sí figura en la captura completa. En
todos los casos el bag reabierto coincidió con el corte por sello de recepción.

Pasaron 33 pruebas del paquete y cinco del banco. Los controles negativos
detectaron una fila eliminada, la sustitución de un mensaje y una marca
temporal alterada en copias de prueba. Se verificaron el rechazo de un
entorno no aislado y la propagación de un error de recepción con cierre de hilos.

## Grabador instalado · cinco minutos por modo · 27/12/2026

Código `15f120e`, misma imagen Humble x86_64 y Cyclone DDS que en la prueba
corta. Dos contenedores simultáneos, cada uno con su propio loopback y cuatro
núcleos lógicos distintos de la misma clase. Python usó 12, 13, 15 y 17.
El híbrido usó 14, 16, 18 y 19. Se ejecutaron otras tareas en la PC. El
objetivo fue verificar integridad bajo carga. Para estimar CPU con menor
interferencia, usar el orden alternado en una ventana tranquila.

| Receptor | CPU del proceso (s) | % de un núcleo | Publicados | Originales en SQLite | Segmentos |
|---|---:|---:|---:|---:|---:|
| Python | 135,108 | 44,92 | 141 907 | 141 907 | 11 |
| Híbrido | 65,194 | 21,66 | 141 907 | 141 907 | 11 |

Se observó **51,75 % menos tiempo de CPU del grabador** en esta pareja.
La prioridad fue nice 10. Cada modo conservó las 15 000 muestras de cada
una de las tres odometrías, 15 000 de TF y 6000 de cada flujo de comandos.
Las 50 filas adicionales por modo corresponden a cinco datos de inicio en
cada una de las diez rotaciones. Se verificaron los 1199 parches de cada
mapa. Ambos incidentes agruparon los dos disparos y terminaron disponibles,
sin huecos, pérdidas declaradas, tópicos críticos ausentes ni problemas de
mapas. No quedaron segmentos activos.

La secuencia de hashes CDR por tópico coincidió en las dos variantes. Los
22 archivos SQLite pasaron `PRAGMA integrity_check`. En cada captura se
reabrieron exactamente 140 533 filas correspondientes al incidente. La
reproducción incluye las bases de segmento y termina al segundo 297. El
resto de la carga quedó en el anillo y se verificó por separado.

La sesión de terminal exterior se interrumpió antes del cierre. Los dos
contenedores completaron el ensayo y la verificación de forma independiente.
Se cotejaron `timing.json`, `queue.jsonl`, `verified.json` y los archivos SQLite
persistentes. No se combinaron tramos de ejecuciones distintas.

También se comprobó el cierre por señal durante la captura, la conservación de
ambos mensajes de prueba en un incidente parcial y el reinicio sobre el mismo
directorio en los dos modos. La prueba aparte de 17 minutos de sellos sintéticos
usó inyección directa en Python. El ensayo actual comprueba además el modo
predeterminado y cierra ambos hilos. No mide tráfico DDS durante 17 minutos.

El ensayo largo usa 25 tópicos, reloj del sistema y consultas desactivadas.
No demuestra que DDS entregue todas las muestras bajo cualquier carga, que
se reduzcan las frenadas ni que el ahorro sea el mismo en ARM.

## Jetson Orin estacionada · #455 · 27/12/2026

Se fijaron como criterios un ahorro de al menos 25 % de CPU del proceso,
cero mensajes perdidos, disparadores correctos, SQLite íntegro, reproducción,
cierre y reinicio. Ambos modos incumplieron el criterio de cero pérdidas.
Tras revisar los resultados, el operador eligió el híbrido por defecto por su
menor consumo y las menores pérdidas en la comparación de 300 s. Python
sigue disponible mediante [selección explícita](../../src/salus_incident/README.md#receptor-configurable).
La decisión no implica que se hayan resuelto los huecos de IMU.

### Método

- Grabador de `e911223` y generador de 300 s de esa revisión. El perfil de
  600 s en `8e18a85` cambia sólo el banco. La extensión se compiló en ARM
  con un trabajo, en Release. Se reutilizó una copia independiente de las
  interfaces del banco de #439 con árbol Git `de4e7573`.
- Humble, Cyclone DDS, dominio 92, red externa desactivada, IPC privado,
  sin dispositivos físicos ni socket Docker. Imagen `3601eeb4be47`, prioridad
  de E/S ociosa, seis CPU disponibles, peso Docker 128, 1536 MiB de memoria.
  Todos los hilos del grabador corrieron con nice 10. El servicio real siguió
  activo en `ce29f60` sin reiniciarse. Se compartieron recursos físicos.
- Se tomaron los archivos sellados del banco y se reabrieron en la PC. El
  verificador estricto rechaza diferencias entre lo programado y lo recibido.
  En el diagnóstico de las capturas rechazadas se compararon además el
  sello, tópico, tipo, secuencia y SHA-256 de cada entrada de la cola con
  las filas originales, separando las bases de rotación. Se contrastaron los
  manifiestos y se ensambló y releyó cada incidente hasta su corte temporal.
  Un recuento correcto desde la cola no garantiza entrega completa por DDS.

### Resultados

| Modo | CPU del proceso (s) | % de un núcleo | Recibidos / publicados | Faltantes | Estado del incidente |
|---|---:|---:|---:|---:|---|
| Python, 300 s | 141,439 | 46,99 | 141 876 / 141 907 | 31 | parcial |
| Híbrido, 300 s | 89,777 | 29,80 | 141 905 / 141 907 | 2 | disponible |
| Híbrido, 600 s a 623 mensajes/s | 210,343 | 34,98 | 373 606 / 373 807 | 201 | disponible |

Con el mismo tráfico programado durante 300 s, el híbrido consumió
**36,53 % menos tiempo de CPU** del proceso. Fue una pareja secuencial
Python e híbrido con distintas pérdidas y carga de fondo variable. El valor
es orientativo. No equivale a una comparación de dos capturas completas
ni a un ahorro equivalente en la CPU de toda la Jetson.

- Python perdió el mapa local inicial, 24 muestras de `/salus/imu/data` y
  una de cada uno de los siguientes tópicos, `/imu/data`, las tres
  odometrías, `/tf` y `/cmd_vel`. Los 1199 parches locales se recibieron,
  pero quedaron sin base. De ellos 1187 pertenecían a la ventana archivada.
- En los 300 s del híbrido faltaron dos mensajes de `/salus/imu/data`,
  programados a los 65,930 y 65,940 s. Se conservaron las tres odometrías
  completas. El manifiesto figuró disponible. Su cobertura y sus contadores
  de cola no detectan todos los huecos anteriores a la recepción.
- En los 600 s del híbrido faltaron 177 mensajes de `/salus/imu/data` y
  24 de `/imu/data`. Llegaron las 30 000 muestras de cada odometría y de
  TF. El mayor intervalo entre recepciones de odometría local fue 121,5 ms,
  aunque sus sellos sintéticos avanzaban en pasos de 20 ms.

Los 43 archivos SQLite pasaron `PRAGMA integrity_check`. En ninguna variante
hubo descartes de cola ni diferencias entre las entradas recibidas y las
filas originales de SQLite. Se recuperaron 140 497, 140 533 y 371 837 filas
respectivamente en las ventanas de incidente, con sus bases adicionales.
Los tres manifiestos agruparon `PREDICTED_COLLISION` y `NO_VALID_PATH`. Los
tres fallaron el control estricto contra las publicaciones programadas.
Ambos receptores pasaron en ARM la interrupción por señal, recuperación de
los datos del incidente parcial y reinicio sobre el mismo directorio aislado.

### Coincidencia temporal con #439

Tras observar pérdidas de IMU alrededor del segundo 19 en ambas pruebas
de 300 s, se muestreó CPU por PID cada 250 ms durante parte de la prueba
elevada. Se usó la suma de tiempo de usuario y sistema de los procesos
`dockerd` y `containerd`, excluyendo `containerd-shim`. Entre 19:22:27,745 y
19:31:18,492 UTC hubo ocho picos separados por un minuto, con un máximo
combinado de 1,48 núcleos. Se observaron también esperas del planificador
mediante `schedstat` en los hilos del banco cada 200 ms.

Para alinear el tráfico se sumó el desplazamiento programado de cada muestra
al instante de creación de la señal de inicio del banco. Es una aproximación
al horario de emisión, sin medición individual de la llamada a DDS.

| Intervalos por CPU conjunta | Duración observada | IMU programadas | Faltantes |
|---|---:|---:|---:|
| Al menos 25 % de un núcleo | 4,00 s | 1202 | 159 |
| Resto del cruce con el tráfico | 521,63 s aprox. | 156 487 | 20 |

El umbral se eligió para describir los picos observados. Las primeras 22
pérdidas quedaron fuera de la medición por PID. Al desplazar la alineación
10 ms en ambos sentidos se mantienen las 159 coincidencias. En las ventanas
del segundo 18,8 al 19,6, la espera media acumulada del hilo de mayor TID
del grabador pasó de 39 a 66 ms por muestra de 200 ms. La medida suma todos
los intervalos en que ese hilo estuvo listo y esperando CPU. En la corrida larga,
`RcvbufErrors` de UDP permaneció en 21 tras el arranque. Los errores de
datagrama no cuentan mensajes ROS perdidos.

El ensayo no aísla la causa. Compiten también el publicador, los hilos de
recepción y escritura y la carga ordinaria de la Jetson. No se reprodujo
una frenada. El siguiente paso es cruzar el instante efectivo de publicación
con la llegada al callback y la espera de CPU, y contrastar la misma carga
con y sin el pico en un entorno controlado. Conservar el watchdog y los
criterios de integridad.

### Historial de IMU en ARM tras desactivar el colector Docker · #439

El 27/12/2026 se comparó la profundidad DDS de los tres lectores de IMU
del híbrido en una copia de banco. Base `f7a2d70`, mismo código de ejecución
que `53f0243`. La Jetson estaba estacionada. Contenedor independiente con
red deshabilitada, Cyclone DDS en loopback, IPC privado, sin dispositivos,
socket de Docker ni volúmenes del robot. Se conservó la prioridad del
grabador (`nice 10`), la participación relativa de CPU del banco anterior
y el mismo escritor. El perfil del servicio real mantuvo profundidad 10.

**Método.** Se programaron cuatro pasadas de 60 s en orden 10, 64, 64, 10.
Se completaron las tres primeras. En cada una se
publicaron 35 187 mensajes sintéticos en 26 tópicos. Se comprobó la profundidad
solicitada al ejecutor nativo. Sólo cambió la de `/salus/imu/data`,
`/imu/data` e `/imu/data_global`. Todos los lectores de IMU conservaron
`KEEP_LAST`, `BEST_EFFORT` y durabilidad volátil.

- Durante 10 s se usaron 10 Hz por IMU. Durante los 50 s restantes se usaron
  200, 100 y 10 Hz, respectivamente. Las tres odometrías se enviaron a 50 Hz.
- A partir del segundo 48 se inyectaron 20 pausas de 120 ms por pasada,
  separadas por 500 ms de programa, sólo en el hilo receptor del banco.
  Se registraron el comienzo y el fin de la llamada de publicación, la
  entrada al callback y las pausas con reloj monótono.
- Se midió el tiempo de CPU del proceso grabador en los 60 s de entrada,
  separando publicador, espera de cierre y verificación. El máximo residente
  incluye la instrumentación y las referencias de mensajes en memoria.
  La comprobación de SQLite y la reproducción se hicieron en PC.

| Profundidad y pasada | IMU faltantes / 15 800 | CPU del grabador en un núcleo | Máximo residente | Odometrías faltantes | TF faltantes |
|---|---:|---:|---:|---:|---:|
| 10, primera | 448 | 33,09 % | 116,05 MiB | 11 | 3 |
| 64, segunda | 0 | 33,52 % | 116,89 MiB | 2 | 1 |
| 64, tercera | 0 | 33,95 % | 116,08 MiB | 4 | 1 |

La variante 64 consumió en promedio 33,74 % de un núcleo, 0,64 puntos
porcentuales más que la única referencia completa con 10. El máximo
residente promedio subió 0,43 MiB. Esto describe el ensayo con trazas.
Falta la segunda referencia para estimar el efecto del orden.

Con 10 faltaron tres IMU al inicio, 78 durante la carga elevada previa a
las pausas y 367 en la fase con pausas. Faltó también la base del mapa
local y el incidente quedó parcial. Con 64 se cotejaron las 31 600 IMU,
incluidos sus campos y sellos, hasta SQLite sin pérdidas ni duplicados.
En la carga elevada previa a las pausas, el p95 de publicación a entrada
al callback fue de 11,26 ms con 10 y 11,56 ms con 64. En la fase de pausas
con 64, el p95 fue 117,13 ms y el máximo 144,31 ms. Las latencias se miden
sobre mensajes recibidos. La mayor capacidad recupera muestras tardías.

Los 15 segmentos pasaron la comprobación de integridad de SQLite. Se
cotejaron orden, sellos y contenido con las entradas al escritor y las
filas de reproducción de cada incidente. En las dos corridas de 64
se reconstruyeron 64 068 filas en las ventanas de incidente. Los dos
manifiestos indicaron `available`, pero el control estricto contra la
fuente falló en las tres corridas. Faltaron mensajes de odometría y TF
antes del escritor. En las tres, la llamada a publicar la odometría local
para el filtro global programada a 39,663 s duró entre 224 y 237 ms.
Los huecos de odometría con 64 cayeron cerca de 39,7 s, antes de las
pausas inducidas. Queda por investigar la demora del publicador sintético.

**Interrupción del banco.** La Jetson se reinició durante el último control
de 10. La causa quedó sin determinar. El último control registrado por
el banco indicó 63,03 °C y unos 4 GiB de memoria disponible. No permite
descartar fallas posteriores. Se excluyó la corrida incompleta y se
suspendió la carga. El servicio del robot se recuperó automáticamente tras
tres reintentos, con `REAL_MVP_READINESS_ACTIVE` a las 19:36:37 UTC−3.
No se ordenaron reinicios ni se modificaron el servicio o sus protecciones.
No se desplegó la variante del banco.

### Comprobación local del cambio de ritmo

Se usaron los tiempos de las llamadas a publicar IMU y odometría de las
tres corridas completas del ensayo anterior. En la ventana de 39,600 a
40,000 s hubo 184 envíos registrados por corrida. Durante los 20 ms
posteriores a la llamada lenta a `/odometry/local_global` se habían iniciado
116, 116 y 113 envíos, respectivamente. Aplicando las duraciones registradas
al programador nuevo con reloj simulado se iniciaron 8 en cada caso.
Se preservaron los 184 eventos de cada ventana en orden. El cálculo no
incluye las llamadas sin traza ni reproduce DDS. Quedan sin determinar la
causa del bloqueo del publicador y la entrega real tras esta corrección.
