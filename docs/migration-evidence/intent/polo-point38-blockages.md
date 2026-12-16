# Bloqueos de patrulla en el tramo del punto 38

Análisis de capturas reales del 15 y 16 de diciembre de 2026, hora de Córdoba.
Fuente instalada d336754. Las capturas privadas contienen coordenadas y no se
incluyen en el repositorio. Se guardaron copias locales de los dos segmentos
fuera del repositorio antes de su rotación.

## Evidencia

En el primer incidente, el 15 a las 23:17:44, la captura de planificación
contenía tres objetivos. La odometría global más cercana a la solicitud,
separada 60 ms, ubica el primero 47,3 m detrás y 5,9 m a la izquierda del
robot. A las 23:17:48 se reportó PLANNER_U_TURN y NEEDS_OPERATOR.

En el segundo, el 16 a las 00:27:23 se confirmó ocupado el checkpoint 38.
El intento de planear hasta el siguiente punto tenía un objetivo 99,2 m
adelante y 5,1 m a la izquierda. La ruta directa y GridBased fueron
rechazadas por clearance_degraded. A las 00:27:24 se canceló esa evaluación.
El plan posterior volvió a tener dos objetivos. El primero estaba 14,8 m
detrás y 0,6 m a la derecha, según odometría separada 20 ms. Los intentos
directos y GridBased fueron rechazados por PLANNER_U_TURN. A las 00:27:42
se pausó la patrulla con ROUTE_WAYPOINT_BYPASS_FAILED.

La secuencia de restauración del chunk en route_executor_node.py vuelve a
enviar el tramo original cuando desaparece la confirmación de ocupación.
Esa es una vía compatible con la transición observada. Se debe comprobar
con la prueba reproducible cuál rama exacta se tomó y por qué el primer
objetivo seguía presente. El caso de las 23:17 requiere investigar su
propia secuencia de recuperación. No asumir que ambos tienen la misma
causa de origen solo porque muestran el mismo objetivo detrás.

## Corrección y comprobación offline

El reintento ya eliminaba los puntos acreditados, pero solo evaluaba el
segmento inmediatamente siguiente a la primera guía. Cuando el vehículo
había recorrido dos segmentos, quedaba fuera de la tolerancia del primero.
La restauración tras un desvío reenviaba directamente el tramo guardado.

En ambas vías el ejecutor usa la pose fresca para proyectar sobre la recta
desde la primera guía hasta el primer checkpoint. Solo recorta guías
anteriores a la proyección, ordenadas, normales y sin acción ni rumbo
explícito. La desviación de cada guía respecto de la recta debe ser de
5 cm como máximo. La distancia lateral del vehículo usa la tolerancia
existente de inicio de segmento. Se conservan el destino, la vuelta y los
controles de liberación, maniobra y colisión. No se acredita ningún punto.
El reintento conserva también la resolución previa por cercanía.

Se reprodujeron dos solicitudes del primer bloqueo y siete del segundo
con la pose global más cercana a la recepción, el mapa de PlannerSnapshot,
la transformación de costos de prepare_reference.py y el reproductor Smac
Humble con inflación. Se compararon los objetivos originales con el sufijo
devuelto por passed_guide_count, conservando el rumbo de ruta y evaluando
ambas alternativas en el mapa original mediante analyze_corridors.evaluate.

| Caso | Antes | Después |
| --- | --- | --- |
| Reintento al 39 | 2 giros en U | 2 rutas saludables |
| Restauración al 38 | 7 giros en U | 7 rutas saludables |

Son solicitudes repetidas de dos incidentes. La primera vista del desvío al
39 quedó registrada tras el rechazo por clearance_degraded. Con el mapa
guardado se obtuvo path_healthy (máximo 96), por lo que el motivo físico
del rechazo inicial sigue sin determinarse. No se autoriza ese desvío
por el resultado offline. Se mantiene la parada si el plan vigente falla.
La ejecución en campo con esta corrección queda pendiente.

En Humble se compilaron 15 paquetes. La suite registró 1727 pruebas,
5 omitidas y cero fallos. Pasaron los smokes route_executor y
navigation_profiles en mundo libre. Tras retirar una asignación redundante
se repitieron las 161 pruebas de dominio de rutas y desvíos, todas correctas.
