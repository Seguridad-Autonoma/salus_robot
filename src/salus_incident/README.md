# Captura de incidentes de navegación

El grabador observa el grafo ROS y escribe segmentos SQLite3 de 30 segundos.
Conserva hasta 15 minutos previos y 2 posteriores al primer disparo. Los
disparos siguientes se agrupan durante el mismo intervalo posterior. El
manifiesto identifica el tramo disponible, las pérdidas de cola, los huecos,
los tópicos críticos ausentes y la versión y configuración capturadas.

## Simulación

```bash
ros2 launch salus_bringup sim_operational.launch.py headless:=true incident_recording:=true
```

El directorio de trabajo predeterminado es `runtime/incidents`. El lanzamiento
`integration_sim.launch.py` y el perfil `real_mvp.launch.py` aceptan
`incident_root` para elegir otro directorio y `incident_context_json` para
informar explícitamente `profile` y `datum` como `[latitud, longitud, yaw]`.
Use `SOURCE_SHA` para fijar el SHA cuando no hay checkout accesible.
Por defecto el grabador escucha los mensajes publicados sin consultar servicios
de navegación ni de localización. Los lanzamientos le asignan menor prioridad
de E/S con `ionice -c 3`. El proceso aplica `os.nice(10)` una sola vez. Comparte recursos y transporte DDS con otros nodos. Si se llena
la cola, descarta la copia y contabiliza la pérdida sin esperar al disco.
El contexto registra `active_queries` para distinguir la ausencia intencional
de consultas de una falla de captura.
Las rutas planificadas y la misión activa se conservan como mensajes ROS.

El directorio debe estar en almacenamiento persistente local y compartirse con
el gateway. Para descargar desde Cockpit, configure el proxy privado de
grabaciones mediante `recordings_config`. El enlace caduca a los cinco minutos.
El archivo TAR incluye el manifiesto y los bags. El video se referencia mediante
la cámara y el intervalo UTC del grabador existente, sujeto a su propia retención.

| Parámetro del grabador | Valor inicial | Unidad y rango |
|---|---:|---|
| `active_queries` | false | booleano, consultas adicionales al iniciar el nodo |
| `segment_s` | 30 | segundos, entero positivo |
| `pre_s` y `post_s` | 900 y 120 | segundos, enteros positivos |
| `ring_bytes` | 2147483648 | bytes, entero positivo |
| `archive_bytes` | 10737418240 | bytes, entero positivo |
| `minimum_free_bytes` | 10737418240 | bytes, entero positivo |
| `steering_jump_per_m` | 0,18 | m⁻¹, real positivo finito |
| `costmap_max_hz` | 0,5 | Hz de mapas completos por tópico, 0 registra todos |
| `root` | `runtime/incidents` | directorio local escribible |
| `context_json` | vacío | archivo JSON opcional |

El grabador limita la cola a 2048 mensajes y 32 MiB de datos serializados, con
un máximo de 64 MiB de mensajes por segmento. En rotación se evalúan las cuotas y
el espacio libre. El descarte por cola se declara como captura parcial. Como
la entrega DDS ocurre antes de la cola, las pérdidas DDS detectables por huecos
siguen siendo relevantes al analizar la captura. La nube 3D y el video quedan
fuera de los bags.

## Reproducción y evaluación

Extraiga el TAR y ejecute lo siguiente con el entorno Humble y el workspace
cargados. La carpeta de salida debe ser nueva. El replay configura dominio 197
y transporte local. RViz muestra plan, tramo, escaneo, costmap y odometría. Los
comandos se observan en `/incident_replay/cmd_vel_final`.

```bash
ros2 run salus_incident incident_replay ruta/al/incidente ruta/al/bag --rviz
```

Sin `--rviz` se genera el bag. `--play` inicia la reproducción sin visor.
Para una prueba sin hardware, `tools/incident_sim_fixture.py` genera y verifica
una ventana de 17 minutos de tiempo ROS con el salto angular observado.

Ejecute el smoke de ruta dos veces, con el mismo escenario y semilla. Use
`SMOKE_INCIDENT_MEASURE=true` en ambas y `SMOKE_INCIDENT_RECORDING=true` en
la segunda. El comparador toma ambos archivos `incident_load.json`.

```bash
python3 tools/incident_load_probe.py --compare baseline.json con-grabador.json
```

Antes de habilitar el grabador durante una patrulla real, repetir la medición
de carga y confirmar que se conservan los tópicos y el intervalo esperados.

### Capturas asociadas a planificación

`/planner_server/trace` registra las metas ordenadas que recibe cada
solicitud de los árboles de navegación y de la vista previa de entrada.
También registra el resultado del planificador, incluso si falla o se
cancela. Una marca de solicitud une esas dos etapas. La adopción queda registrada en los eventos del controlador.

El modo pasivo conserva mapas y parches publicados. Para obtener también los
parámetros efectivos cada 30 segundos y las copias de costos internos, usar
`incident_active_queries:=true` al lanzar. Esto genera trabajo en los nodos
consultados. En ese modo, para la adopción,
el grabador cruza la cabecera del plan con `PLAN_RECEIVED` del controlador.

Al observar cualquiera de las tres etapas, el grabador solicita el mapa
global de costos original por `/global_costmap/get_costmap` y escribe un
`salus_interfaces/msg/PlannerSnapshot` en
`/salus/incident/planner_snapshot` dentro de la bolsa. El mapa conserva los
bytes de costo de Nav2, incluida la distinción entre celdas desconocidas,
inscritas y letales. La captura contiene la hora del evento, la cabecera
del mapa y la hora de recepción. Es una consulta asíncrona posterior al
evento. Esas marcas permiten medir la diferencia con el ciclo del
planificador. La marca del plan permite recuperar las metas en la bolsa
si la adopción se recibió antes del resultado de planificación.

El grabador limita a tres las consultas pendientes y aplica su mismo
presupuesto de cola y disco. Una consulta sin servicio, vencida o fuera
del presupuesto se registra como descarte. El árbol de navegación no
espera la captura ni depende de que el grabador esté activo.

### Cómo interpretar los mapas entre segmentos

Nav2 puede publicar la grilla global completa antes del descubrimiento y
luego enviar solo parches. Para `/global_costmap/costmap` se solicita
`RELIABLE`, `TRANSIENT_LOCAL` y profundidad 1, también en la bolsa.
El publicador debe ofrecer esas políticas. Los parches siguen siendo
volátiles para evitar aplicar actualizaciones históricas a una base nueva.
El mapa retenido no recupera los parches perdidos antes de conectarse.
Una reconstrucción describe lo observado desde esa base, sin garantizar
que coincida con el estado interno de Nav2.

Cada segmento puede comenzar con una base de cada mapa disponible. El
escritor aplica los rectángulos válidos sobre una copia privada y conserva
la última marca temporal válida. Si Nav2 deja la marca del parche en cero,
se aplica en orden de recepción sin modificar la marca de la base ni los
bytes originales. Una marca explícita anterior se rechaza como `older_patch`. Al rotar escribe ese estado antes de los nuevos
parches. Si el primer mensaje ya es un mapa completo de ese tópico, tiene
prioridad. Un mapa completo reemplaza la geometría, el origen y las celdas
anteriores, incluso cuando el límite de frecuencia difiere su escritura.
Si llega un parche que lo necesita, se escribe la última base diferida
inmediatamente antes del parche. Por eso `costmap_max_hz` limita las muestras
periódicas y puede superarse para mantener una secuencia reproducible.

En `segment.json`, `map_bases` agrupa por tópico las bases insertadas. Cada
entrada indica cuándo se escribió (`written_ns`), cuándo llegó el mapa
completo (`full_received_ns`), si se reconstruyó (`derived`) y cuántos
parches incorpora (`applied_patches`). Una base insertada **no es una nueva
medición**. Las capturas del planificador conservan su formato original.

### Diagnóstico de capturas parciales

Consultar `manifest.json` para el total de la ventana y `segment.json` para
el detalle por segmento. Los campos nuevos son opcionales en archivos previos.

| Campo | Interpretación |
|---|---|
| `drops` | Totales de descartes por tópico, compatibles con el formato anterior. |
| `drop_reasons` | Desglose de esos totales por tópico y causa. `unspecified` identifica un segmento anterior sin desglose. |
| `map_issues` | Parches registrados que no permiten reconstruir con confianza el mapa. El incidente queda parcial aunque `drops` esté vacío. |
| `gaps_ns`, `missing_topics` | Huecos temporales y tópicos requeridos ausentes, independientes de los contadores. |

Las consultas al planificador distinguen `service_unavailable`, `inflight_limit`,
`request_error`, `response_error`, `timeout` y `shutdown`. El sufijo identifica
la fase, por ejemplo `timeout:adopted`. Las solicitudes sin respuesta se
revisan al pedir otro mapa y periódicamente durante el descubrimiento. El
resto de los descartes distingue límites por mensajes (`queue_items`), bytes
(`queue_bytes`), cola de disparadores (`trigger_queue_full`) y espacio
disponible (`disk_floor`). Los contadores se recogen al cerrar un segmento.
Una interrupción antes del cierre puede impedir su persistencia.

El grabador conserva el mensaje original cuando detecta una base ausente,
geometría inválida, error de decodificación, marco incompatible o sello
anterior. Descarta la base para futuras reconstrucciones hasta recibir un
mapa completo. Si falta un parche en la cola, invalida solo el mapa afectado.
Un reinicio del reloj borra ambas bases. Estas comprobaciones no detectan
todas las pérdidas anteriores a la recepción DDS. Las grabaciones antiguas
no se modifican ni se reparan retroactivamente.
