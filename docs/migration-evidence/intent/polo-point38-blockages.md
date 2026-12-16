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

## Los seis rechazos por separación durante la patrulla de las 23:26

Corte del 15/12 23:26:22 al 16/12 00:27:43, hora de Córdoba.
Se filtraron los eventos de GridBased con motivo
`candidate_invalid:clearance_degraded`. Son cuatro episodios, seis solicitudes.

| Hora | Evidencia conservada |
| --- | --- |
| 23:34:25,838 | Rechazo en el journal, sin bolsa coincidente recuperada. Se aceptó una ruta directa en la solicitud siguiente. |
| 23:39:56,149 / ,519 / ,967 | Tres rechazos sucesivos. El segmento disponible comienza a las 23:39:57,811 y conserva un plan previo sin el par de mapas necesario. |
| 23:56:38,705 | Costo 146, muestra 44, edad 828 ms. Plan de 116 poses. |
| 00:27:23,819 | Costo 111, muestra 19, edad 909 ms. Plan de 178 poses hacia el sucesor. |

Se emparejó la cabecera de /plan con la traza FINISHED de cada una de
las últimas dos solicitudes. Se evaluó la ruta publicada sin recalcularla,
con la odometría global más cercana al informe y PathHealthPolicy en modo
CANDIDATE, horizonte de 12 m. En los cuatro mapas crudos obtenidos mediante
GetCostmap al solicitar y terminar ambos planes, el máximo fue 96 en 49
muestras. La consulta del grabador es asíncrona. Su recepción posterior al
rechazo no determina cuándo se calculó la grilla.

Para las 00:27, con la misma pose y ruta, una OccupancyGrid de 2,026 s
antes del sello del plan reproduce clearance_degraded en la muestra 21.
Al invertir la cuantización de Nav2 por los extremos inferior y superior
se obtienen máximos de 110 y 112. Es un contraste histórico, jamás un mapa
habilitado para conducir. Esa grilla es anterior a la usada en servicio.
El ensayo demuestra sensibilidad al mapa, sin aislar causalidad en vivo.
En las 23:56 las grillas vecinas tampoco reproducen el pico de 146.
Faltan los bytes exactos del costmap_raw y la pose TF usados al decidir.

En d336754 el mapa global se actualizaba a 3 Hz y se publicaba a 1 Hz. Para comprobar la
hipótesis, registrar por solicitud la pose de evaluación y la región exacta
consultada en el mapa original, con sello y origen. Ensayar en simulación
una consulta acotada de mapa actualizado tras rechazo por separación,
manteniendo el vehículo detenido y validando de nuevo la ruta completa
con pose vigente, objetivo invariable y todas las protecciones. Ante falta
de datos, obstáculo persistente o nuevo rechazo conservar la parada.
No relajar el umbral 100 ni las tres muestras consecutivas.

## Publicación del mapa global a 3 Hz

Los perfiles de navegación real y simulada pasan a solicitar 3 Hz de
publicación global, con actualización a 3 Hz. El mapa local conserva 5 Hz
de actualización y 1 Hz de publicación. No cambian los umbrales, los
intentos ni la respuesta ante un rechazo.

En Gazebo, cuatro recorridos cortos de WP49 en orden 1, 3, 3, 1 Hz
completaron la misión. En cada uno se rechazó la conexión directa por
separación y se aceptó la alternativa de GridBased. Las medianas de edad
del mapa en seguimiento fueron 594, 237, 309 y 572 ms respectivamente.

En la Jetson se aislaron planner_server y path_health de los actuadores
y del dominio ROS operativo. Se ensayó el mismo orden con la instalación
d336754, pose fija actualizada a 10 Hz, escaneo sintético con obstáculo
lateral y destino a 10 m. Cada corrida incluyó 60 solicitudes de GridBased
en 27 s tras 3 s de calentamiento. Se excluyó un ensayo preliminar con
TF vencida. La frecuencia observada proviene de los sellos de costmap_raw
en un suscriptor fiable adicional. La edad es la informada por path_health.

| Medición en Jetson | 1 Hz | 3 Hz |
| --- | ---: | ---: |
| Publicación observada media | 0,82 Hz | 1,94 Hz |
| Edad mediana | 738 ms | 383 ms |
| Edad P95 | 1353 ms | 790 ms |
| Planificación P95 | 56,1 ms | 65,2 ms |
| CPU media del contenedor en núcleos | 0,275 | 0,307 |
| Candidatos aceptados | 120/120 | 120/120 |

La frecuencia solicitada no garantiza la frecuencia observada. Los ensayos
muestran un mapa más reciente. Queda pendiente comprobar los seis rechazos
con datos sincronizados en movimiento y medir la carga del controlador.
