# Costos de separación para el planificador: investigación inicial

Fecha: 2026-12-15. Base: `1e4a1e5` (`main`). El PR #378 seguía abierto
con cabecera `60b788a`; su compatibilidad conjunta está pendiente.

## Intención y punto de parada

Se busca dar preferencia a caminos más alejados de obstáculos únicamente en
GridBased, sin modificar el costmap que consulta el verificador ni cambiar
DirectCandidate, seguridad, límites de odometría o recuperación. El plan exige
verificar primero que la composición sea posible con interfaces públicas de
Nav2 Humble; si no lo es, detener la implementación antes de depender de
internals o modificar Smac.

## Hallazgo sobre la API de Humble

La imagen local `salus-robot:humble-dev` contiene `ros-humble-nav2-costmap-2d`
y `ros-humble-nav2-smac-planner` 1.1.20. `nav2_core::GlobalPlanner::configure`
recibe un `shared_ptr<Costmap2DROS>`, no un `Costmap2D` inyectable.
`SmacPlannerHybrid::configure` obtiene y retiene el puntero devuelto por
`costmap_ros->getCostmap()` y también conserva el propio wrapper. El método
`Costmap2DROS::getCostmap()` no es virtual y devuelve el mapa maestro de su
`LayeredCostmap`; no hay setter público para reemplazarlo. Una subclase que
instale `layered_costmap_` o cambie `_costmap` en Smac dependería de estado
protegido interno. Crear y configurar otro `Costmap2DROS` es posible, como hace
el ejecutable offline, pero su lifecycle configura infraestructura ROS/TF y no
cumple sin más la restricción de no crear otra cadena TF; requiere análisis
adicional, incluyendo huella, cambios de geometría, ciclo de vida y vigencia.
No se ha demostrado una composición que cumpla simultáneamente todas las
restricciones. Se detiene el plugin propuesto; no se modificó Nav2 ni la
navegación operativa.

Fuentes: [Smac Humble](https://github.com/ros-navigation/navigation2/blob/humble/nav2_smac_planner/src/smac_planner_hybrid.cpp),
[Costmap2DROS Humble](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/include/nav2_costmap_2d/costmap_2d_ros.hpp),
[implementación del lifecycle](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/src/costmap_2d_ros.cpp).

## Caracterización pendiente

La referencia offline compara planes reconstruidos sobre capturas históricas,
no acredita trayectorias ejecutadas. `validate.py` asocia cada captura a la pose
global más cercana con un máximo de 0,25 s; `analyze.py` asocia el plan a la
captura de tiempo más cercano sin imponer un umbral. Esto no demuestra que el
plan publicado haya usado ese costmap. Hace falta una auditoría temporal por
caso, comparar rutas publicadas y reconstruidas y evitar publicar coordenadas.
Los 24 casos no son 24 patrullas independientes.

El perfil de Nav2 declara una huella rectangular no centrada
`[[1.05,0.38],[1.05,-0.38],[-0.12,-0.38],[-0.12,0.38]]` con padding
0,05 m. El 0,43 m experimental corresponde al semiancho con padding; no es
el radio inscrito de esta huella desplazada respecto a `base_footprint`.
No debe sustituirse uno por otro sin verificar el cálculo de Nav2 y el efecto
en los escenarios.

El commit de campo `aa0621c` no es antecesor de `main`; expone el argumento
`early_occupied_bypass` en los tres niveles del launch real con valor por
defecto `false`. Su incorporación es un cambio independiente y no habilita
la función por sí solo: requiere además la evidencia de ocupación y la
configuración efectiva de despliegue. No se ha consultado el servicio activo.

Pendientes: tabla reproducida y auditada, fixtures anónimos, prueba de
integración, regresiones, tiempos y Gazebo. No hay evidencia nueva de hardware
ni debe interpretarse esta investigación como autorización de despliegue.

## Reproducción aislada del 15/12/2026

Se copió el directorio local de investigación a `/tmp/salus-clearance-replay`,
se compiló `salus_interfaces` de la base indicada en un contenedor sin red y se
ejecutó `validate.py` con la implementación de validación de esa base. El
script histórico reconstruye rutas con el plugin Smac real y evalúa cada ruta
sobre el mapa original. Resultado: base 16/24, inflación exclusiva (radio 2 m,
factor 1) 23/24, sin pérdida de ninguna de las 16 aceptadas por la base. La
variante de buffer a 0,5 m y costo 150 también dio 23/24, pero rechazó un caso
anteriormente aceptado, por lo que incumple el criterio de no regresión.

En la última captura WP49, la ruta reconstruida base mide 30,40 m y recibe
`clearance_degraded`, costo máximo 111. La ruta con inflación exclusiva mide
30,58 m y recibe `path_healthy`, costo máximo 96 en el mapa original. No es
una prueba del plugin integrado ni una medición de separación al borde de
celdas. Los pasillos sintéticos rectos de 2 a 3 m se rechazan tanto en base
como en la variante; 3,5 a 5 m pasan en ambas. Estas pruebas aisladas no cubren
los pasillos curvos, perturbaciones, rendimiento estadístico ni Gazebo.
Los tiempos de una sola ejecución no satisfacen el protocolo de 30 repeticiones
alternadas y no se presentan como evidencia de rendimiento.

## Auditoría temporal y comparación con los planes publicados

Ejecutar `python3 tools/audit_planner_replay.py <directorio-de-capturas>`
con `a.json`, `val.json`, `valout.json` y los mapas locales producidos por la
reproducción. El programa comprueba la correspondencia de archivos y orden,
identifica cada caso por incidente, timestamp y SHA-256 del costmap, y omite
poses, objetivos y coordenadas. No debe añadirse el directorio privado al
repositorio. Con la copia aislada de esta sesión se seleccionaron 24 casos:
la edad absoluta máxima de la pose asociada fue 0,125 s; el plan publicado
más cercano quedó entre 0,022 y 0,169 s después de la marca de la captura
(mediana 0,054 s). Ninguna de las 24 rutas reconstruidas en la base coincide
punto por punto con el plan publicado más cercano, usando tolerancia 1e-6 y
exigiendo el mismo número de puntos. Esto no demuestra por sí solo una
regresión: los puntos, la pose usada y el momento real de la planificación
pueden diferir. La cercanía temporal tampoco demuestra causalidad ni identidad
del costmap. Los 16/24 y 23/24 son resultados reconstruidos, separados de
los planes efectivamente publicados.

## Alternativas a evaluar antes de cambiar la integración

1. **Interfaz pública adicional en Nav2:** permitir inyectar un `Costmap2D` y
   una fuente de huella a Smac, manteniendo su plugin original. Es la opción
   más cercana al diseño deseado, pero requiere un cambio compatible y
   disponible de Nav2; modificar su código localmente o mantener un fork no
   está autorizado por el plan. No existe evidencia de que esa API esté
   disponible en la versión instalada.
2. **Ensamblar las clases instaladas de Smac en un plugin SALUS:** los headers
   de Humble exponen `AStarAlgorithm<NodeHybrid>` y `GridCollisionChecker`
   con un `Costmap2D` propio. No exige copiar código ni modificar el mapa
   compartido, pero ya no delega en `SmacPlannerHybrid` como plugin: SALUS
   tendría que mantener la traducción de parámetros, huella, conversiones,
   manejo de lifecycle, errores y reconfiguración. Hay que demostrar paridad
   con el plugin original, incluida expansión analítica, límites de tiempo,
   comportamiento de colisiones y cambios de resolución. La estabilidad de
   estas API de bajo nivel entre releases no está garantizada. No se ha
   demostrado esa paridad; no se propone habilitarlo en el Rover todavía.
3. **Wrapper `Costmap2DROS` adicional configurado sin capas:** permite llamar
   al plugin original con API pública, como hace la reproducción offline.
   Aunque no crea una autoridad TF nueva, el `on_configure` de Humble crea
   otro buffer y listener TF, un nodo y endpoints de costmap/huella. Sin
   activar el wrapper sus publicadores lifecycle no son operativos, pero esa
   infraestructura adicional entra en tensión con la restricción de una
   representación exclusivamente en memoria y con la interpretación estricta
   de no tener una segunda cadena TF. Tampoco basta para demostrar que el
   cálculo de huella y el umbral de colisión sean equivalentes. No se adopta
   como implementación operativa sin resolver explícitamente esas condiciones.

Se prioriza una prueba aislada de paridad de la segunda opción para determinar
si es mantenible; esa prueba no modifica Nav2 ni el runtime y no constituye
una implementación de producto. Cualquier cambio de arquitectura debe
conservar las restricciones obligatorias y registrar su evidencia antes de
proponerse para integración.

## Lectura de campo del 15/12/2026

Consulta de solo lectura: servicio `salus-robot-real.service` activo, contenedor
real en ejecución, checkout observado `c7e4f66`; `/route_executor` informó
`early_occupied_bypass=true` y `experimental_waypoint_occupancy_evidence=true`.
El SHA del checkout no demuestra por sí solo el contenido efectivo montado en
el runtime. Un futuro despliegue debe preservar esa habilitación explícita,
comprobar commit y configuración efectivos y seguir el procedimiento de
seguridad. No se cambió el servicio ni se inició movimiento.

## Transformación independiente

Se implementó `PlannerClearanceCosts` sin conectar a ningún launch, plugin o
costmap operativo. Rechaza geometría/parámetros inválidos y buffers alias,
conserva los costos reservados y nunca reduce un costo. Reutiliza el núcleo
para iguales dimensiones y parámetros; cada transformación parte de la
captura suministrada, sin acumular el resultado anterior. La sincronización,
frescura, instantánea de huella y tratamiento de fallos siguen siendo
responsabilidad de una integración futura.

En las 24 capturas locales, la salida con radio 2 m, factor 1 y referencia
0,43 m coincidió celda por celda con `layer.cpp` del prototipo (cero celdas
diferentes). El paquete compiló en Humble y sus 18 pruebas pasaron; cuatro
pruebas nuevas cubren el núcleo, valores reservados, cambio de entrada y
parámetros inválidos. Esta comparación no acredita seguridad del plan ni
rendimiento del plugin aún inexistente.

Una comprobación con `padFootprint` y `calculateMinAndMaxDistances` de Nav2
sobre la huella configurada dio radio inscrito **0,17 m**, radio circunscrito
aproximado **1,181 m** y semiancho lateral **0,43 m**. El último es la
referencia experimental, no el radio inscrito.

La [prueba sintética de API](../../../tools/experiments/smac_hybrid_api_probe/README.md)
compiló y enlazó contra las librerías instaladas de Humble y generó un camino
sobre una cuadrícula libre en memoria (`45` puntos, `49` iteraciones), sin
instanciar `Costmap2DROS` ni suscripciones TF. Esto demuestra factibilidad de
uso de las clases de búsqueda de bajo nivel; **no** demuestra equivalencia
con `SmacPlannerHybrid` ni justifica todavía usarlas operativamente.

El 15/12 se amplió el experimento para ejecutar la API de búsqueda de bajo
nivel sobre el mismo `val.json` que el reproductor del plugin original. En las
90 entradas —24 capturas históricas en tres variantes y seis pasillos rectos
en tres variantes— coincidieron tanto éxito/fallo como todos los puntos de
las rutas, con tolerancia absoluta de 1e-5. El ejecutable y el procedimiento
están en `tools/experiments/smac_hybrid_api_probe/`. Ambos lados usan un
comprobador sin capa de inflación y la misma huella; la comparación no cubre
la capa real, reconfiguración, lifecycle, concurrencia ni las garantías de
seguridad de un plugin operativo. La evidencia favorece investigar el uso
de la API de bajo nivel, sin demostrar aún que sea un reemplazo mantenible
para todas las funciones de Smac.

## Separación respecto al borde de las celdas

Para la última captura de WP49, `tools/measure_replay_clearance.py` reproduce la
métrica histórica con la carrocería sin padding y orientación de cada
segmento, muestreando a intervalos de hasta 0,04 m. Además calcula la distancia
a los cuadrados completos de las celdas letales de 0,25 m, no solo a sus
centros. Resultados para las dos rutas reconstruidas sobre el mapa original:

| Ruta offline | Centro de celda | Borde de celda |
| --- | ---: | ---: |
| Base | 0,824 m | 0,687 m |
| Inflación exclusiva | 1,332 m | 1,176 m |

Son distancias mínimas de las posiciones muestreadas, no una comprobación
continua del volumen barrido ni una medición física. Las trayectorias son
calculadas offline. El script no escribe las coordenadas y las pruebas
sintéticas comprueban tanto la distancia a un cuadrado como el caso de
superposición. Para repetirlo en el directorio privado de capturas:

```bash
docker run --rm --network none -v "$PWD:/work:ro" \
  -v /ruta/privada/de/capturas:/trial:ro --entrypoint bash \
  salus-robot:humble-dev -lc \
  'python3 /work/tools/measure_replay_clearance.py /trial'
```

## Condiciones pendientes de la captura

En Humble, el mutex de `Costmap2D` protege la copia de la cuadrícula frente a
las actualizaciones y redimensiones de `LayeredCostmap`, pero el setter de
huella escribe `padded_footprint_` sin adquirir ese mutex y el getter devuelve
una copia sin una protección visible equivalente. Por tanto, tomar el mutex
de la cuadrícula no demuestra por sí solo una captura atómica de cuadrícula y
huella frente a una modificación concurrente. Antes de integrar la alternativa
hay que establecer y probar un mecanismo coherente para cambios de huella,
sin asumir que el bloqueo del mapa basta.

`isCurrent()` comprueba el estado de las capas, no proporciona por sí mismo
una marca temporal de captura del mapa maestro; la integración debe conservar
las garantías de vigencia existentes y definir cómo descartar resultados
caducados. Además, la interfaz Humble de `GlobalPlanner::createPlan` y la API
de `AStarAlgorithm::createPath` no reciben un callback de cancelación; no se
puede prometer interrupción inmediata de una búsqueda con estas APIs. Se debe
verificar el comportamiento observable del servidor y respetar los límites de
tiempo y las transiciones lifecycle existentes.

## Rendimiento preliminar de la API de bajo nivel

En la computadora de desarrollo, con la imagen Humble y el binario del
experimento compilado sin `CMAKE_BUILD_TYPE` explícito (también es el valor
predeterminado del build de este paquete), se ejecutaron 32 rondas alternadas
sobre cada una de las 24 capturas. Tras descartar dos rondas de calentamiento,
quedaron 720 muestras por variante. La transformación se calculó de nuevo
para cada solicitud y las rutas coincidieron con la referencia offline.

| Medida | Base | Inflación exclusiva | Incremento |
| --- | ---: | ---: | ---: |
| Mediana | 1,302 ms | 5,105 ms | 292 % |
| Percentil 95 | 3,545 ms | 7,968 ms | 125 % |
| Máximo | 6,014 ms | 12,109 ms | — |

La mediana de la transformación, incluyendo las copias del experimento, fue
3,232 ms y su percentil 95, 3,781 ms. Se suman a la búsqueda de bajo nivel;
no incluyen captura del costmap compartido ni overhead del plugin. Estos
valores no representan a la Jetson ni validan el tiempo del sistema integrado.
Incumplen los límites iniciales del plan (25 % y 30 %) y no justifican activar
la solución. Se inició una comparación con compilación `Release`; el cambio de
compilación no es una optimización adoptada ni sustituye una medición bajo las
mismas opciones que el runtime que se pretenda evaluar.

La repetición de la misma matriz con el experimento compilado en `Release`
dio mediana base 1,323 ms y con inflación 2,752 ms (+108 %); percentil 95
3,489 ms frente a 5,536 ms (+59 %). El máximo fue 4,705 y 9,856 ms,
respectivamente. La mediana de transformación y copias fue 0,977 ms y la de
la búsqueda con inflación 1,823 ms. Se conservaron los mismos puntos en las
1.536 ejecuciones, incluidas las de calentamiento. También incumple ambos
límites y no es representativa de un despliegue en Jetson. La mayor separación
no debe habilitarse hasta resolver la regresión o revisar sus criterios con
evidencia.

La transformación cuenta además con un ensayo determinista de 120 cuadrículas
sintéticas y parámetros variados contra una implementación de referencia por
fuerza bruta, incluidas celdas reservadas y reutilización de memoria.

`tools/visualize_replay_clearance.py` genera dos imágenes sin coordenadas
absolutas para una captura local: comparación de las rutas sobre el mapa
original y comparación del mapa original con los costos derivados. Se emplean
el mismo encuadre, orientación y escala, y las rutas están rotuladas como
calculadas offline. Los artefactos se conservan fuera del repositorio junto a
la información privada y no prueban ejecución en Gazebo.

## Exploración de penalización junto con inflación

Una exploración preliminar usó el plugin original de Humble sobre la inflación
exclusiva y varió únicamente `cost_penalty`. Con valores 1,0, 1,5, 2,0 y 2,5
apareció al menos una regresión de las rutas previamente aceptadas. Los
valores 3,0, 3,5, 4,0 y 5,0 conservaron 23/24 y ninguna regresión en esa
pasada; todos aceptaron la última captura WP49. Esto combina inflación y
penalización, y no contradice la conclusión anterior de que subir solo la
penalización no resolvía el bloqueo. Es un cribado, no una evaluación
estadística de rendimiento ni una propuesta de configuración aprobada. El
valor 3,0 se está midiendo en una segunda matriz de 30 repeticiones por caso,
frente a la base con 3,5; deberá comprobarse también cada ruta nueva con el
verificador original y todos los escenarios exigidos antes de tomar decisiones.

Las dos pruebas de odometría de la cabecera `60b788a` del PR #378 pasaron por
separado. Como aún no hay plugin de planificación integrado, esto no demuestra
compatibilidad conjunta, frenado durante búsquedas, ni frescura en ejecución.

## Regresión reproducible: pasillo curvo sintético

En `corridor_fixtures.json` / `generate_corridors.py`, el caso `curved-3.5`
usa resolución 0,25 m, paredes sintéticas de una celda y ancho nominal 3,5 m
medido aproximadamente en la normal local de la curva. La línea central es
`y = 20 + 4 sin(pi (x-4)/32)`; las poses inicial y final tienen el rumbo de la
tangente: +21,321° y −21,368°. La huella de búsqueda es la configurada con
padding (1,10 m por delante, 0,17 m por detrás y semiancho 0,43 m). El
verificador y la medición se aplican al mapa original; la métrica geométrica
de borde usa la carrocería sin padding, igual que el análisis WP49.

| Ruta | Longitud | Verificador / costo máximo | Separación muestreada al borde |
| --- | ---: | --- | ---: |
| Base 3,5 | 31,128 m | `path_healthy` / 90 | 0,813 m |
| Inflación, penalización 3,5 | 31,181 m | `clearance_degraded` / 111 | 0,597 m |
| Inflación, penalización 3,0 | 31,191 m | `clearance_degraded` / 111 | 0,597 m |
| Inflación, penalización 4,0 | 31,214 m | `clearance_degraded` / 111 | 0,597 m |
| Inflación, penalización 5,0 | 31,191 m | `clearance_degraded` / 111 | 0,597 m |

Las distancias son muestreadas, no una prueba de volumen barrido. De los 24
pasillos originales, la variante 3,5 tuvo una regresión, la 3,0 una, la 4,0
dos y la 5,0 una. Las cuatro fallaron `curved-3.5`; no son aceptables con el
criterio de cero regresiones, aunque las cuatro lograron 23/24 en las capturas
históricas. Los anchos nominales y la conectividad de paredes discretizadas
se deben verificar antes de extrapolar a calles físicas. Ningún resultado es
una ejecución Gazebo ni habilita cambiar parámetros de campo.

El ensayo alternado de penalización 3,0 frente a base 3,5, con compilación
`Release`, dio 1,328 ms vs 2,631 ms de mediana (+98 %) y 3,292 ms vs 4,496 ms
en p95 (+37 %), 720 muestras por variante después de calentamiento. Las
rutas de cada configuración fueron estables entre repeticiones y la evaluación
contra el mapa original dio 16/24 base y 23/24 con inflación, sin regresiones
históricas. La referencia experimental para 3,0 proviene de la primera
repetición de la API de bajo nivel, no del plugin oficial con 3,0; falta esa
comparación y siguen sin cumplirse ambos límites de rendimiento.

## Plugin oficial con costmap privado y capa de inflación

La prueba aislada `private_costmap_probe.cpp` configura dos `Costmap2DROS`
con solo la capa `InflationLayer`, sin capas de percepción, y usa el plugin
original `SmacPlannerHybrid` con R3 y 64 ángulos sobre el segundo. La captura
de una cuadrícula de 1200 × 1200 celdas se copió con el mutex de la fuente;
en una ejecución el bloqueo duró 63 µs. Durante la búsqueda otro hilo
adquirió repetidamente el mutex del mapa original, que conservó sus bytes. La
huella con padding coincidió y ambos cálculos de costo circunscrito devolvieron
61 con radio 1,5 m y factor 1,4. Tras desplazar el origen, otra copia conservó
origen y bytes. Ambas instancias hicieron la transición lifecycle de
configuración a inactivo y limpieza; el mapa privado permaneció inactivo y un
suscriptor no recibió mensajes de su costmap durante una observación de 250 ms.

El segundo wrapper añadió dos hilos en esa ejecución, un listener de `/tf` y
un endpoint publicador de costmap anunciado. Se observaron dos suscriptores a
`/tf` y cero publicadores: el listener adicional replica datos del mismo
árbol, no constituye por sí mismo una autoridad TF nueva. La presencia del
endpoint, aun inactivo, debe valorarse frente al requisito de representación
solo en memoria; la prueba no autoriza una excepción. Una observación breve no
prueba que jamás pueda publicar. No se activó el costmap privado ni se añadieron
sensores. No se probó todavía una modificación concurrente de huella, cambios
de resolución, cancelación ni transiciones bajo carga. En Humble Smac calcula
el radio en celdas al configurarse; cambiar la resolución exige reconfiguración
verificada, no basta con redimensionar el mapa privado. Estos límites impiden
integrar todavía el prototipo.

La repetición offline del plugin oficial cargando `InflationLayer` en lugar de
omitirla cambia la referencia: el umbral de colisión calculado fue 61 y, con
las mismas capturas, la base pasó de 16/24 a 12/24; la variante ampliada dio
23/24 en ambos casos, sin perder casos aceptados por su propia base. Los
cuatro cambios de base pertenecen al grupo de capturas 5. Esto usa una capa
configurada offline con los parámetros reales de inflación, no demuestra que
reproduzca íntegramente el runtime del Rover ni que las rutas publicadas sean
idénticas. La comparación previa de 90 rutas sin capa no demuestra paridad
operativa. `enable_replay_inflation.py` prepara una copia temporal del
reproductor SALUS para repetir este contraste sin editar Nav2.

La comparación adicional con el plugin oficial y `InflationLayer` configuró
la base con penalización 3,5 y la variante ampliada con 3,0. El verificador
original aceptó 12/24 y 23/24, respectivamente, con cero regresiones respecto
a esa base y WP49 recuperado. Ninguna de las 24 rutas de la variante 3,0
coincidió punto por punto (tolerancia 1e-5) con la ruta correspondiente de la
API de bajo nivel sin capa. Esta comparación separa calidad al variar el
parámetro de la paridad con parámetros iguales; no sustituye los ensayos del
plugin privado con la capa real ni descarta la regresión del pasillo curvo.

## Revisión del 15/12 — resolución y regresiones

Se corrige la referencia anterior de 12/24. Inicializar la resolución de
Costmap2DROS a 0,25 m antes de configurar InflationLayer, en vez de cambiar
solo la grilla después, eliminó 1024 diferencias en 1536 comparaciones. Se
probó primero la pareja del caso 0. La base corregida acepta 16/24, con
intercambio de los casos 21 y 22 respecto de la base sin capa (índices desde
cero). La variante 2 m y factor 0,9 acepta 23/24, salvo el índice 10, y
conserva ambos conjuntos originales. El pasillo curvo nominal de 3,5 m
pasa de costo máximo 105 a 90 y borde 0,750 a 0,813 m. Pero al desplazar
el inicio longitudinal y transversalmente ±0,25/0,50 m y girarlo ±5/10°
por separado pierde 14 de los 121 casos sintéticos antes aceptados entre
288 parejas. Recupera siete. Se descarta. Ninguna de ocho combinaciones
de radio y factor conserva los 14 casos.

Hipótesis posterior experimental: limitar la preferencia adicional a
componentes letales 8-conexas cuya extensión máxima por eje entre centros
sea menor al diámetro de giro R3 (6 m). Se mantiene la inflación original
en todas las celdas. No se consultan identificadores de misión o escenario.
Riesgos: fragmentación LiDAR, dependencia de orientación de la caja y
discontinuidad al cruzar el umbral. La prueba independiente sobre 24 mapas
sintéticos obtiene mapas idénticos a la base, por lo que las perturbaciones
no reciben costos nuevos. Eso no prueba robustez ante muros discontinuos.

Banco privado en /tmp/salus-clearance-replay, imagen humble-dev sin red,
compilación Release. Archivo compact-ref.json (referencia independiente
con plugin oficial y mapas derivados por layer.so), compactbench.json
(transformación C++ y dos instancias oficiales). Cero diferencias en 1536
rutas, 720 tiempos por opción tras descartar dos rondas, orden alternado.
Tiempos de desarrollo en ms, mediana / p95 / máximo:

| Etapa | Mediana | p95 | Máximo |
| --- | ---: | ---: | ---: |
| Base total | 4,165 | 5,756 | 8,521 |
| Captura | 0,078 | 0,122 | 0,223 |
| Transformación y origen | 0,305 | 0,583 | 0,864 |
| Búsqueda | 4,134 | 5,565 | 8,879 |
| Total candidato | 4,550 | 6,082 | 9,811 |

Incrementos +9,25 % y +5,66 %. No son tiempos de Jetson ni del adaptador
integrado. WP49 final (índice 7): 30,445 a 30,517 m, métrica histórica
0,824 a 1,370 m, borde 0,687 a 1,241 m, costo máximo 111 a 96.

### Normalización e integración experimental

La selección de componentes compactas sola pierde dos variaciones del caso
10 (avance −0,25 m y desplazamiento lateral +0,50 m). Cambiar penalizaciones
no resolvió ambas. Para evitar imponer una preferencia que ya es imposible
en el destino, se descuenta de la grilla derivada el costo del objetivo si
está entre 1 y 252 y se vuelve a tomar el máximo con la fuente. Solo cambia
dos mapas nominales (9 y 10). No hay ajuste por identificador, otro intento
ni modificación del verificador. Resultado independiente con las 288
perturbaciones históricas: conserva 217, recupera 51 y rechaza 20 en común.
Las 24 nominales mantienen 23 aceptadas. No se fuerza el caso 10.

Con el plugin de SALUS cargado por pluginlib sobre el maestro, un solo Smac
por solicitud y comprobación posterior de los bytes del maestro, 1536/1536
rutas coinciden con la referencia corregida. En desarrollo (Release,
pluginbench.json frente a normalized-ref.json), la base dio 4,145 / 5,729 /
7,441 ms y el adaptador 4,549 / 6,051 / 9,766 ms (mediana / p95 / máximo).
Incrementos 9,76 % y 5,61 %. La medición dentro de createPlan incluye todas
las etapas del adaptador. El desglose anterior corresponde al banco separado.

Ambos launches seleccionan el plugin solo por opción explícita, desactivada
por defecto. Ciclo de vida privado inactivo desde configure hasta cleanup,
un listener adicional, sin segunda autoridad TF. La comprobación de huella
detecta discrepancias observables y rechaza el plan. El API de Humble no
garantiza atomicidad con escrituras concurrentes de huella. Se requiere el
perfil de huella estática. La interfaz createPlan de Humble no expone token
de cancelación. Este adaptador no introduce tareas asíncronas de búsqueda.

### Gazebo aislado con el cambio de odometría

Se montó únicamente nav_command_server.py de 60b788a (PR #378) en el build
de simulación sobre 1e4a1e5 y cambios locales. Compilación Release 14 paquetes.
Perfil georreferenciado de Polo, red Docker desactivada, sin RViz. Contenedor
salus-clearance-polo-1215, archivos en /tmp/salus-clearance-polo-1215. Tres
cajas confirmadas por Gazebo. Sin intervención sobre la Jetson.

Reconstrucción dirigida: se trasladan las celdas 254 de la última captura
usando la correspondencia de la meta expandida 74 con el índice de entrada
48 del archivo local, corroborada por los desplazamientos de los vecinos.
Se modelaron 165 cajas de 0,25 × 0,25 × 2 m con visual y colisión en Gazebo,
sin enviar coordenadas a Nav2. Es una aproximación con altura supuesta y
muestras discretas, no la geometría completa de paredes ocultas. El escenario
approach parte del índice 46 y solicita 47–49, sin repetir la misión.

En /tmp/salus-directed-approach se acreditaron 3/3 puntos y COMPLETED.
Dos rechazos directos por clearance_degraded seguidos de dos aceptaciones
GridBased. Se observaron 520 scans, 18 mapas y cero mensajes privados durante
la ventana instrumentada. En POLO_MOTION hubo un stale_odometry con edad
−3 ms seguido de obstacle_slowdown con +60 ms. No se cambió la política
temporal. No se puede inferir ausencia de frenadas ni atribuir el desfase al
planificador. Se ejecutaban simultáneamente simulación y compilación.

### Estado para relevo

- Gazebo con 60b788a: stopped 2/2 (52 transiciones stale_odometry bajo
  carga), early 5/5 con caja adicional durante seguimiento (0 stale), inicio
  desplazado 0,25 m y 5° 2/2 (0 stale). Directorios privados en /tmp:
  salus-directed-B6nfOQV1, salus-directed-Ac9drlkN, salus-directed-MvSvn7ex.
- La patrulla larga registró NO_VALID_PATH en WP22. La caja original y la
  huella estimada estaban desplazadas. Tras recolocar la caja en Gazebo
  se confirmó ocupación en 572,277 s y salto del índice 20 en 575,001 s.
  Índices 21 y 22 acreditados. Es una prueba intervenida. Falta otra vuelta
  sin intervención desde el inicio y a 2×. Usar run_polo.sh con perfil,
  workspace de simulación, directorio privado de capturas y factor.
- /tmp/salus-clearance-suite: 1707 pruebas, cinco omitidas, sin fallos antes
  de agregar el test de lifecycle. Control, seguridad, integración y navegación
  pasaron con runtime escribible. En la secuencia de rutas true/false/true
  hubo freno de seguridad entre chunks con el adaptador las dos veces.
  Nav2 comunicó éxito antes de que el ejecutor confirmara la pose terminal.
  No modificar tolerancias. Diagnóstico en smokes/routes*/route_probe.json.
- El nuevo test aislado reveló salida 139 durante destrucción con un cargador
  anidado. La composición directa de la clase pública SmacPlannerHybrid
  oficial lo corrigió (24 pruebas del paquete sin fallos). Las simulaciones
  anteriores usaron la composición previa. Revalidar el binario final.
  Prueba de rutas con binario actualizado en direct-smac.log y direct-smac.status.
  Sin PR hasta cerrar estas regresiones.

### Separación de bibliotecas y reproducción del freno

En la prueba de ruta corta con el adaptador desactivado también se detectó
`route braked between contiguous chunks` con 60b788a. La prueba no habilita
experimental_collision_hold ni la lógica POLO_MOTION. En los registros con
fallo, Nav2 informa éxito pero el ejecutor no confirma aún la posición del
primer punto. La prueba alternada anterior no permite concluir equivalencia
temporal. No se modificaron la recuperación ni el radio de llegada.

La variante que enlazaba Smac en la misma biblioteca que las capas del
costmap impedía ocasionalmente cargar el plugin original por pluginlib.
Se descartó. La biblioteca separada salus_clearance_planner utiliza la clase
pública oficial. Cuando la opción está activa y se usa DirectCandidate, se
registra este último primero para que su fábrica esté disponible. No cambia
el árbol. Prueba de ciclo de vida, limpieza con descarga antes de destruir
el nodo, dimensiones y origen móviles, cambio de resolución rechazado y
maestro intacto: 24 pruebas del paquete sin fallo.

Última medición del adaptador separado: split-smac.json contra
normalized-ref.json. Cero diferencias en 1536 rutas. Base 7,509 / 11,084 /
14,493 ms y candidato 8,411 / 12,464 / 15,889 ms (mediana / p95 / máximo).
Cambios +12,01 % y +12,46 % bajo carga local. No comparar tiempos absolutos
entre corridas distintas. Se mantienen los límites originales 25 % / 30 %.

### Relevo de validación — 99a45f1

En /tmp/salus-clearance-final se recompilaron en Release salus_navigation
y salus_navigation_costmap, montando el nav_command_server.py de 60b788a en
la copia de simulación. Resultado conjunto 520 pruebas sin errores, fallos
ni omisiones. La suite de 1707 pruebas anterior precede a la separación
de bibliotecas. El caso aislado check_obstacles.py sobre Smac oficial y
mapas del oráculo devolvió path_healthy en ambas configuraciones para
recta, obstáculo central, ambos laterales y obstáculo cercano a meta.
El muro transversal completo dio no_path en ambas.

En /tmp/salus-clearance-suite/split-{false,true}.log ambos perfiles cargan
sus plugins. Sigue fallando el smoke de rutas cortas en ambos, con frenada
entre tramos y mensaje Route target was not reached despite Nav2 success.
La primera meta está a 3 m, con tolerancia terminal 2,5 m. No se acredita
por esta prueba ausencia de regresión. Repetir aislado con los dos scripts
split-false.sh y split-true.sh cuando no haya simulaciones concurrentes,
y contrastar first_checkpoint_progress_trace de route_probe.json antes
de proponer cambios. No relajar el criterio.

Contenedor salus-full-AivzMxen en /tmp/salus-full-AivzMxen: factor solicitado
2, 51 puntos, cuatro cajas aceptadas por Gazebo, celdas WP49 en el world,
RViz y biblioteca separada. Evaluar factor real con los sellos de trace.jsonl.
La primera prueba 1× siguió tras la corrección manual de WP22. La ejecución
normal sin intervención se encadena al cambio de vuelta de la primera en
/tmp/salus-clearance-final/normal-after-first.sh; consultar full1.log.
No contabilizar el cambio de iteración como éxito sin revisar eventos.
Para el salto consultar bypass.log y los índices 20/21/22. No hay despliegue.

### Frenada entre tramos y pérdida de scan, 15/12

Los casos 140942 y 141038 de /tmp/salus-clearance-suite corresponden a
Smac original y adaptador con el cambio de odometría 60b788a. En ambos
Nav2 notificó éxito antes de que el ejecutor pudiera confirmar la pose.
Las advertencias de pose aparecieron 0,956 y 0,976 s después del inicio.
El freno al 100 % comenzó a los 2,512 y 2,557 s respectivamente. El
estado PENDING de la recuperación dura 1,5 s y no admitía nueva evidencia
hasta después del freno. No se atribuye este fallo al tiempo de búsqueda.

La corrección permite la misma confirmación terminal durante PENDING.
Mantiene la validación de sello posterior al rechazo, la identidad del
tramo, la frescura de pose, mapa y TF, la condición de salud de ruta y
la ausencia de colisión. Sin evidencia válida persiste CANCEL_AND_BRAKE.
El caso positivo falló antes del cambio. Tras el cambio, los seis casos
pasaron, incluidos sello repetido, distancia excesiva, pose vencida,
colisión y mapa vencido. En dos ensayos aislados checkpending-true y
checkpending-false con la corrección temporal y PR #378, route_executor
y navigation_profiles pasaron. El primer ensayo pasó de PENDING a CLEAR
antes de los 2 s sin freno entre tramos. Se recompilaron navegación y
percepción en /tmp/salus-clearance-final, acumulado de 571 pruebas locales
incluyendo costmap, sin errores ni omisiones.

La antigua simulación salus-clearance-polo-1215 perdió scan después de
42 puntos acreditados. En cinco segundos se recibieron 37 nubes crudas y
cero mensajes de scan_3d, obstacles_cloud, scan y scan_clean. Hubo eventos
SAFETY_SCAN_STALE. Más tarde reapareció el scan pero el servicio de misión
seguía sin responder. Se conservan runtime.log e incident-summary.log en
la carpeta de esa simulación. No se sustituyó ni reprodujo el scan vencido.

Se observaron errores de bloqueo de puertos Fast DDS. En la imagen Humble
con ROS_LOCALHOST_ONLY=1 la prueba mínima siguió creando cuatro objetos
de memoria compartida incluso con perfil UDP explícito. Con el XML de Polo,
interfaz limitada a 127.0.0.1, ROS_LOCALHOST_ONLY=0 y Docker --network none
se verificó envío y recepción entre procesos con cero objetos fastrtps en
/dev/shm. Pasó smoke_lidar_sim en este entorno. El cambio solo aplica a
contenedores aislados de Polo, nunca a la Jetson. Mitiga una fuente de
fallos de transporte, no demuestra causalidad del incidente de larga duración.
La corrida AivzMxen mantuvo su configuración inicial y registró la omisión
del índice 20 a 467,499 s sin recolocar la caja durante la ejecución.

Validación UDP a velocidad configurada 1× en salus-full-eizBgG3v, sin
otra ventana de RViz. Carpeta /tmp/salus-full-eizBgG3v. Se verificaron
cero objetos fastrtps, cuatro cajas confirmadas, navegación activa, flujo
de scans y mapas y comienzo de la misión. No equivale a una vuelta validada.
La prueba anterior 1zhW57YQ no despachó la misión por timeout del lifecycle
y el interruptor de entorno solo no eliminó los objetos de memoria compartida.
Se archivaron y cerraron las dos simulaciones sin progreso. La patrulla
activa AivzMxen se mantuvo en ejecución.
