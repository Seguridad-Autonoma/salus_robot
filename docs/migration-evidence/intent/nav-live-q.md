# Nav Live Q · Seguridad-Autonoma/salus_robot#469

Antecedentes de la captura legacy 0338ea4 y f4f1e4e, ADR 0004, Cockpit #11,
#235, #257 y #446. El PNG compuesto oculta el cuadrante del minimapa y no
permite aislar observaciones de costes. Conservar esa API, la política de
retención de planes y el rechazo de mapas o TF no válidos. Añadir una
representación independiente solo para el visor. Ver ADR 0021.

La prueba test_live_scene cubre proyección, capas ausentes, ráster y revisión.
test_live_scene_gateway comprueba correlación. smoke_navigation_snapshot
ejercita ambos servicios. Las mediciones estacionarias no validan patrulla,
tracción, latencia de red móvil ni el control de la unidad.

## Banco estacionario · 29 de diciembre de 2026

Servicio activo 50bb909a, mismo árbol Git que f3f428c. Compilación de banco
fed0e69 (mismas fuentes que fe94f97) en una copia independiente de la caché,
con prepare_real_runtime.sh incremental. No se activó ni se modificó el servicio.
Sin órdenes de conducción, rutas o patrullas. El observador de prueba leyó ROS
y se retiró al terminar. El estado del monitor y los polígonos de reducción no
estaban disponibles en las muestras estacionarias. El mapa global fue intermitente
por la exigencia de vigencia. Ausencia de datos no significa ausencia de riesgo.

Medir con un hilo OpenCV y una muestra por segundo. En cada ciclo congelar
la misma copia de caché para los tres adaptadores, alternar el orden,
descartar dos calentamientos y registrar 30 grupos. Incluir la proyección,
la respuesta y la codificación JSON en el hilo de la solicitud. El tiempo
de CPU de hilo no incluye los callbacks de recepción ni toda la Jetson.
El tiempo de pared no incluye la red. Los bytes de respuesta excluyen la
solicitud y los encabezados del transporte. No extrapolar a escenas densas.

| Variante | CPU media / p95 (ms) | Tiempo medio / p95 (ms) | Bytes medios / p95 |
| --- | --- | --- | --- |
| PNG anterior | 26,42 / 28,39 | 34,44 / 46,84 | 5729 / 6127 |
| Capas Q | 10,69 / 13,16 | 14,04 / 19,06 | 4592 / 5354 |
| PNG clásico con paleta nueva | 25,64 / 29,35 | 32,96 / 46,49 | 6118 / 6667 |

La primera variante por capas (db8ca08) usó 9,84 ms y 7449 bytes medios.
PNG nivel 6 y máscara de un bit redujeron los bytes. El PNG clásico sigue
disponible bajo demanda. En esta muestra creció un 6,8 %.

El navegador solicitó 17 capturas por el túnel local de prueba a 1 Hz, todas
correctas. Se utilizó el transporte WebSocket y la operación de captura con el
cliente ROS de GetNavScene remapeado a un nombre de banco. El adaptador del
banco solo admite get_nav_snapshot, sin publicar en tópicos de mando. Durante
los tres intervalos completos de 5 s con Q abierto el proceso observador usó
20,92 %, 21,55 % y 21,59 % de un núcleo. En los cuatro intervalos sin
solicitudes usó 19,98 %, 20,05 %, 19,58 % y 20,02 %. No es una medición
de CPU total ni de 4G. No se ensayaron las maniobras ni la intervención de
Collision Monitor. Faltan integración y decisión de activación del operador.
