# salus_navigation_costmap

`VectorKeepoutLayer` is an opt-in Nav2 Humble `CostmapLayer` that consumes the
revisioned map-frame polygons published by `zones_manager`. A revision describes
one producer lifetime only: after a producer restart, a lower revision replaces
the prior state safely. It allocates only a
requested costmap update patch and uses polygon bounding boxes before testing
cells; it never creates or publishes a world-sized raster.

The source topic is `/zones_manager/projected_keepouts` (`ProjectedKeepoutState`,
reliable + transient-local). `map_frame` defaults to `map`. For a global map
costmap no transform is required. For an `odom` local costmap, the layer looks
up `odom <- map` during updates so map-fixed zones follow localization
corrections rather than robot motion.

Cost is max-merged into the Nav2 master grid: core cells are lethal (254) and
the optional halo follows the legacy exponential profile. It does not lower
costs from obstacle or inflation layers. On a revision it expands bounds for
both prior and new polygons so Nav2 can recompute old cells.

It is deliberately disabled by default. #145 does not alter the production
Nav2 plugin lists or retire the legacy `KeepoutFilter`; #146 owns activation and
long-range validation.

Parameters: `enabled` (bool, `false`), `source_topic` (string), `map_frame`
(string, `map`), `halo_radius_m` (double, `1.5 m`), `halo_edge_cost` (integer
1..99, `12`) and `halo_min_cost` (integer 1..edge, `1`).

## Preferencia experimental por el tramo activo

`RoutePreferenceLayer` se agrega únicamente al costmap global en el YAML de
prueba. Consume `/route_executor/preference_path` (`nav_msgs/Path`, frame
`map`, QoS fiable y volátil, profundidad 1). El ejecutor lo publica a 4 Hz
con el tramo activo y su predecesor. Una ruta inactiva publica un path vacío.
La capa ignora referencias vencidas de más de 2 s, y combina su costo con el
costmap mediante máximo, sin borrar costos de obstáculos ni zonas de exclusión.
Después de aplicar los costos, la capa activa publica el mismo
`nav_msgs/Path` en `/route_executor/preference_applied` (fiable, volátil,
profundidad 1). El ejecutor lo consume para liberar el primer plan del
tramo. Una capa deshabilitada o una referencia sin al menos dos poses
no produce confirmación.
[Configuración y evidencia](../../docs/migration-evidence/intent/polo-route-preference-recovery.md).

### Elección del lado de desvío

Con la continuidad activa, se prueba primero el lado sugerido por la posición
lateral del robot respecto del frente detectado. Antes de fijarlo se muestrea
el eje del paso paralelo, desde 3 m antes hasta 5 m después del centro del
frente, con un paso máximo de media celda. Un costo superior al máximo de
la preferencia (96), una celda desconocida o una salida del mapa descartan
ese lado. Solo entonces se prueba el opuesto con su propio desplazamiento.

Si ambos fallan, la preferencia es neutra en la zona del obstáculo
(`side 0` en el registro). Se mantiene la continuidad de la decisión hasta
que caduque la detección o cambie el rumbo de la ruta. Esta comprobación
usa la inflación del mapa global y solo orienta la planificación. La
validación de la trayectoria y las protecciones de colisión siguen activas.

## Planificación experimental con separación adicional

Los lanzamientos de navegación real y de simulación mantienen Smac oficial
por defecto. En simulación aislada, `SALUS_PLANNER_CLEARANCE=true` selecciona
`salus_navigation_costmap::ClearanceAwareSmacPlanner` para GridBased.
DirectCandidate conserva el plugin original. No se recomienda activarlo en
hardware sin la validación pendiente.

El adaptador configura un Costmap2DROS privado inactivo con InflationLayer
para reproducir el umbral de Smac. No ejecuta la actualización de capas.
Añade un listener TF y anuncia endpoints ROS. Captura costos y geometría
bajo el mutex del maestro y libera ese mutex antes de transformar o buscar.
No admite cambios dinámicos de huella ni resolución sin reconfiguración.
Está destinado a la huella fija de Polo con semiancho acolchado de 0,43 m.

La preferencia exponencial usa `GridBased.planner_inflation_radius_m` (2 m)
y `GridBased.planner_cost_scaling_factor` (0,9 por metro). Para no penalizar
ambos bordes de un pasillo estrecho, conserva la inflación base en barreras
cuya extensión por eje alcance el diámetro de giro. En el mapa derivado
descuenta el costo no reservado del destino de las preferencias, siempre
con el costo original como límite inferior. Los valores 253–255 se conservan.
El verificador sigue usando el maestro. Ver las
[pruebas y limitaciones](../../docs/migration-evidence/intent/planner-clearance-costs.md).

### Preferencia de separación en las esquinas

En la copia privada, después del ajuste del destino, GridBased extiende el
costo original de las celdas de 100 a 252 cercanas a obstáculos compactos.
Usa el radio de la esquina delantera de Polo, √(1,05² + 0,38²) ≈ 1,12 m.
Para cada componente letal con extensión inferior al diámetro de giro más
dos radios de esquina, considera las celdas situadas hasta un radio redondeado
hacia arriba por eje. Cada costo se proyecta sobre un disco de un radio.
Se conserva el máximo, sin propagar costos derivados ni alterar el destino.
Es una aproximación independiente del rumbo. La admisión de la ruta sigue
a cargo del verificador sobre el mapa original.

Validación offline del 17/12/2026 con Smac Hybrid de Humble, radio de giro
de 3 m y 64 orientaciones. Las diez solicitudes de WP36 proceden de cinco
ensayos. Las orientaciones se reconstruyeron en los sectores 28 y 24.
La referencia reprodujo las diez trayectorias XY y mapas privados originales.
Con penalización 6,90 pasaron de 4 a 10 rutas válidas. Con 3,50 también
pasaron las diez tras el cambio. Las 17 capturas históricas de WP36 siguieron
siendo válidas con ambas penalizaciones.

| Penalización | Históricos (30) | Pasillos (24) | Variaciones (576) | Rutas antes válidas perdidas |
|---|---:|---:|---:|---:|
| 3,50 | 26 | 11 | 244 | 0 |
| 6,90 | 26 | 11 | 252 | 0 |

Las cifras cuentan rutas aceptadas con la misma penalización antes y después.
La prueba no mide tiempos de arranque, latencia en la Jetson ni desplazamiento
dinámico. Los archivos de campo se mantienen fuera del repositorio.
