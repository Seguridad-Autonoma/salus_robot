# Captura de incidentes de navegación

El 27 de noviembre de 2026, a las 21:30 hora de Córdoba, el controlador recibió
un cambio de velocidad angular de -0,028 a -0,361 rad/s con avance de 1,6 m/s.
La colisión prevista llegó unos 2,5 s después. El journal y el video permiten
ordenar ambos hechos. La trayectoria activa y la pose estimada no se archivaron.

El grabador es un observador independiente. Conserva mensajes ROS serializados,
contexto seleccionado de Nav2 y un vínculo temporal al video existente. El
historial identifica el incidente sin almacenar el bag en la base operativa.
La herramienta offline preserva las marcas de origen y remapea las órdenes.
Esto permite comparar planes, localización y control durante la reproducción.

El caso sintético conserva los dos comandos medidos y su separación de 31,87 ms.
La trayectoria, las poses y el entorno de ese caso son sintéticos. La
validación inicial corresponde a simulación y reproducción offline.

## Evidencia de simulación

- El caso sintético conserva 1020 segundos y permite leer un único bag SQLite3
  con las órdenes remapeadas. El smoke estructural y el de ruta completaron.
- El primer ensayo sin limitar los costmaps excedió el objetivo de intervalo
  entre comandos. Tras limitar los mapas completos a 0,5 Hz, el percentil 99
  pasó de 72,2 a 75,5 ms al activar la captura. El grabador usó 0,67 núcleos
  en el percentil 95 y 89,4 MiB de RSS máximo. Ambos recorridos terminaron sin
  avisos de incumplimiento del lazo de control.
- La comparación corresponde a una misión simulada de laboratorio. La carga
  sostenida y la cobertura funcionan como criterios de aceptación para una
  ventana física posterior.

## Continuidad y atribución de pérdidas · 17/12/2026

La reproducción de dos parches en segmentos sucesivos perdía el primero
porque al rotar se volvía a insertar la cuadrícula original. El control de
regresión falló para ambos mapas antes de la corrección. La nueva prueba
SQLite verifica dos rotaciones y la lectura del bag ensamblado. Los tests
también separan los parches conservados pero inutilizables de los mensajes
descartados, y agregan segmentos con y sin diagnóstico de causas.

- [Rotación y reproducción](../../../src/salus_incident/test/test_map_continuity.py)
- [Pérdidas y manifiestos mixtos](../../../src/salus_incident/test/test_losses.py)
- [Semántica y límites](../../../src/salus_incident/README.md)

La validación local incluye la ventana sintética de 17 minutos y el smoke
de ruta con y sin grabación en contenedores aislados. No modifica las
autoridades de movimiento ni acredita la carga sostenida en la Jetson.

### Coste del ejecutor en Humble

Con 45 lectores crudos, dos corridas de 2000 ciclos de espera sin datos
por variante (orden ABBA, reloj CPU del hilo) dieron 502 y 495 µs antes,
273 y 299 µs después. El ejecutor pasó de 47 a 7 entidades de espera
adicionales. Se omite únicamente el aviso automático de QoS incompatible
para lectores best-effort volátiles con los demás requisitos por defecto.
Los lectores fiables y transitorios conservan los avisos. Se mantienen
tópicos, profundidad, políticas de entrega y diagnóstico del archivo.

Este ensayo mide preparación de la espera. No determina por sí solo la
causa del p99 de comandos ni acredita rendimiento de la misión o del robot.

### Recepción tardía de la grilla global en la Jetson

El 18/12/2026, con el robot detenido, los 11 segmentos que intersectaban
la ventana de cinco minutos incluyeron 589 parches globales sin base.
Nav2 ofrecía la grilla con entrega fiable y durabilidad transitoria local.
El lector volátil podía perder la publicación inicial. Un lector tardío
fiable con durabilidad transitoria local recuperó la grilla de 1200 × 1200
con una marca de origen de unos 437 segundos antes. Los parches observados
tenían marca cero. El perfil estricto nuevo se limita al mapa global
completo, con profundidad 1. Los resultados anteriores sobre el número de
entidades del ejecutor corresponden a la revisión previa.

Una copia temporal del grabador, limitada a los dos tópicos globales y sin
consultas activas, escribió cuatro segmentos en la Jetson con Cyclone DDS.
Se verificaron las tres bases derivadas contra una reconstrucción independiente
de las celdas. Se aplicaron 66 parches sin marca. Otro llegó antes de la base
y se conservó con diagnóstico `missing_base`. Los tópicos no comparten una
garantía de orden de llegada. El grabador evita reordenar esos mensajes sin
evidencia de que el parche sea posterior a la grilla.

La copia corrió con prioridad nice 10. Se conserva la llamada del ejecutable
y se retira el incremento extra de los lanzamientos. Esta prueba no mide
el consumo del grabador completo ni la cadencia de comandos en movimiento.
