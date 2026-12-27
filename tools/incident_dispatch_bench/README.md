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
usa Python e inyección directa. No mide tráfico DDS durante 17 minutos.

El ensayo largo usa 25 tópicos, reloj del sistema y consultas desactivadas.
No demuestra que DDS entregue todas las muestras bajo cualquier carga, que
se reduzcan las frenadas ni que el ahorro sea el mismo en ARM.
