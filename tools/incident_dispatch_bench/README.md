# Banco local del grabador de incidentes · #452

Se compara el grabador de [salus_incident](../../src/salus_incident/README.md)
con un prototipo que usa el receptor C++ ya instalado por
[salus_navigation_dispatch](../../src/salus_navigation_dispatch/README.md).
El experimento sólo vive en tools. No instala ejecutables ni añade un modo
al servicio real o a Gazebo.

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
- Un publicador separado repite la misma secuencia de 5210 mensajes en 25
  tópicos durante 11 s. Incluye IMU a 100 y 50 Hz, odometrías y TF a 50 Hz,
  mandos a 20 Hz, escaneos de 1440 haces, GNSS, telemetría, planes,
  estados y dos mapas de 1200 × 1200 y 160 × 160 celdas con 43 parches
  cada uno. El híbrido recibe 13 de los 25 tópicos en C++.
- La prueba acorta la duración de segmento a 3 s y la ventana a 6 s previos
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

## Resultado local · 27/12/2026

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

### Límites y continuación

El resultado mide este proceso con entradas sintéticas y pruebas cortas.
No permite pronosticar la CPU de la Jetson ni inferir que desaparezcan
las frenadas. Antes de integrar, probar una carga más larga con todos los
tópicos, descubrimiento tardío, presión sobre el disco, saturación de cola,
saltos del reloj, reinicio y consultas de planificación. Validar la
correlación temporal entre tópicos y los plazos de control. El prototipo
reutiliza una extensión privada de navegación sólo dentro del banco. Una
integración debe resolver su propiedad y dependencia sin acoplar los paquetes.
