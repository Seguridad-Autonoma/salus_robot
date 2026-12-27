# Patrulla Sencilla Polo en Gazebo y RViz

Guía actualizada el 27/12/2026. Desde una terminal del escritorio de SALUS, iniciá la ruta guardada de 51 puntos con un Rover virtual. La simulación corre aislada con Docker, red deshabilitada, ROS 2 Humble en dominio 118 y reloj simulado. La Jetson puede estar apagada.

## Qué monitor usa cada simulación

La patrulla de esta guía usa el monitor de colisión de la imagen. La
[batería de obstáculos](../tools/obstacles/README.md#monitor-de-colisión-y-rearranque)
también lo usa por defecto. Solo esa batería admite seleccionar el ensayo
de rearranque lateral de Polo con `SALUS_POLO_OUTER_DIR`. Usá la variable
en la orden concreta del ensayo. El lanzador de la patrulla habitual rechaza
esa opción. El factor de reloj es independiente del monitor elegido.

Para investigar un bloqueo en `slow_zone`, seguí la comparación de la batería
y guardá las marcas de carga, la orden final y la velocidad medida. La
[variante de campo](../tools/experiments/outer_slowdown/README.md#prueba-supervisada-de-campo)
requiere señales adicionales y se prepara por separado.

## Cómo verificar el horizonte de patrulla

Elegí el objetivo antes de comparar resultados. La cola estándar de obstáculos
sirve para repetir la referencia de 23 escenarios. El caso `polo` aproxima
WP35–37. Para evaluar el cierre de vuelta usá un tramo que cruce del último
índice al cero de la siguiente iteración. El caso `cierre` prueba una calle
bloqueada. Los dos casos son distintos de la patrulla completa de 51 puntos.

**Una ruta en bucle con alcance de 120 m puede ejecutarse sin horizonte
deslizante.** La simulación lo desactiva por defecto. El perfil real lo
activa por defecto y admite cambios locales. En el lanzador consolidado,
`SALUS_SIM_CONTINUITY=true` no selecciona el árbol deslizante.
[run_polo.sh](../tools/experiments/smac_hybrid_api_probe/run_polo.sh)
no reenvía `SALUS_SIM_ROLLING_HORIZON` desde la terminal al contenedor.
Tampoco alcanza con exportarla en la terminal que llama a la cola.

### Activación para un ensayo dirigido

Si el banco ya pasa `-e SALUS_SIM_ROLLING_HORIZON=true` al crear el contenedor
de simulación, verificá los registros de abajo. Para usar la cola estándar
sin cambiar sus valores predeterminados, podés crear una imagen local que
añada esa variable a la imagen de referencia. Usá la misma base local y otra
carpeta de compilación. Desde la raíz del checkout limpio, después de
[preparar la campaña](../tools/obstacles/README.md#crear-una-campaña) y
conservar `out` y el entorno Python en la misma terminal, ejecutá lo siguiente.

```bash
(
  set -eu
  docker image inspect salus-robot:humble-dev --format '{{.Id}}' > "${out:?}/base-horizonte.id"
  imagen=$(docker build --pull=false --network=none -q - <<'IMAGE'
FROM salus-robot:humble-dev
ENV SALUS_SIM_ROLLING_HORIZON=true
IMAGE
  )
  SALUS_POLO_BUILD_IMAGE="$imagen" bash tools/experiments/curved_restart/build_polo.sh "$out/build-horizonte"
)
```

Guardá `base-horizonte.id`, `build-horizonte/polo.image` y
`build-horizonte/polo.commit`. El lanzador usa la imagen fijada al compilar.
En las [órdenes de la cola](../tools/obstacles/README.md#compilar-y-lanzar)
usá `"$out/build-horizonte"` y `"$out/runs-horizonte"` en lugar de las
carpetas del control. Conservá el mismo mundo, misión, sensor, monitor,
dinámica y reloj. Usá la cola compartida y su visor habitual. Para la patrulla consolidada usá ese build con la receta
de 51 puntos. Guardá los resultados por separado de la batería estándar.

### Comprobación de cada intento

Asigná a `intento` la carpeta que contiene `params` y `archive` de la
prueba terminada. El archivo `queue.txt` del primer caso de una cola con
visor enumera las carpetas de esa invocación.

```bash
grep -E 'route_execution_mode:|nav_goal_horizon_m:|sim_rolling_horizon:|sim_rolling_bt:' "${intento:?}/params"
grep -F '"ROUTE_CHUNK_DISPATCHED"' "$intento/archive/signals.jsonl" | grep -F '"rolling": "True"'
```

1. **Configuración.** En `/route_executor` buscá `adaptive_dense`,
   `nav_goal_horizon_m: 120.0` y `sim_rolling_horizon: true`. En
   `/nav_command_server`, `sim_rolling_bt` debe terminar en
   `navigation_rolling.xml`. Un `false` con árbol vacío identifica el
   control convencional. Datos ausentes o contradictorios dejan el
   perfil sin confirmar.
2. **Uso efectivo.** Identificá el despacho con `rolling=True` del tramo
   estudiado. Si el segundo comando no muestra filas, revisá la
   [elegibilidad del tramo](migration-evidence/intent/rolling-horizon-sim.md).
   Una opción activa no garantiza una extensión. Para validar un reintento,
   contrastá los despachos antes y después de `ROUTE_BLOCKED_RETRYING`.
   Compará misión, iteración e índice para descartar visitas duplicadas.
3. **Alcance.** La patrulla consolidada sin `--obstacles` no genera el
   archivo de señales de la cola. En ese caso guardá los parámetros de ambos
   nodos y los eventos de `/nav_command_server/events` durante la ejecución. Sin la traza
   de despacho, dejá el uso efectivo sin verificar.

## Referencia consolidada de Polo del 18/12/2026

Para repetir la patrulla con el escenario de WP36, usar esta receta desde
la raíz del checkout. El lanzador habitual con el mundo libre y el ensayo
histórico de WP49 usan escenarios distintos. El directorio privado
`artifacts/polo-etapa1` contiene los cuatro archivos originales enumerados
en [polo.sha256](../tools/experiments/curved_restart/polo.sha256). Conservarlo
fuera de Git y copiarlo por un canal privado al cambiar de equipo. Incluye
la misión de 51 puntos, el arranque y las 116 cajas de la captura en WP36.
Durante el arranque se crean las otras cuatro cajas, incluida la de WP22.

```bash
docker compose build ros2
build="$HOME/.cache/salus-polo-$(git rev-parse --short HEAD)"
bash tools/experiments/curved_restart/build_polo.sh "$build"
```

La compilación requiere un directorio nuevo. Reutilizarlo en ejecuciones
posteriores del mismo commit. Para iniciar la patrulla en bucle de forma
explícita, ejecutar en la misma terminal

```bash
SALUS_TRIAL_RVIZ=false SALUS_POLO_DDS=cyclone \
  bash tools/experiments/smac_hybrid_api_probe/run_polo.sh \
  artifacts/polo-etapa1 "$build" --consolidated 2
```

El lanzador valida el commit y los cuatro archivos privados, utiliza el ID
de imagen de la compilación y muestra el directorio de registros y el ID
del contenedor. Consultar `r3.log`, `bypass.log`, `decisions.log` y
`runtime/nav2_polo.yaml`. Detener con `docker stop ID_DEL_CONTENEDOR`.
La carpeta temporal solo guarda salidas y copias de la ejecución.

Se conserva el perfil R3 con DirectCandidate y GridBased, penalización 3,50,
publicación global a 3 Hz y local a 5 Hz, alcance global de 19 m, velocidad
solicitada de 1,333 m/s y arranque de 1,2 m/s. Se conserva la espera de
confirmación predeterminada de Humble (20 ms) y el verificador de 500 ms.
Quedan fuera la variante de 100 ms, el búfer UDP ampliado, la inyección de
pérdidas, las trazas con LD_PRELOAD y las copias de mapas por solicitud.

El perfil consolidado compila el commit sin parches ni sustituciones de módulos.
Usa odometría de ruedas a 20 Hz, DirectCandidate con 0,5 s y GridBased con 6 s.
Habilita búsqueda, adopción y retención del desvío validado. Solo el primer
reintento por separación degradada sin colisión reduce su espera a 0,5 s.
Cuando una orden segura resulta insuficiente para arrancar, la transición
al estado de espera solicita un plan nuevo sin levantar el freno.
Nav2 mantiene las cuatro zonas, incluida la zona lenta rectangular. La zona
curva y el aumento temporal de velocidad del ensayo anterior quedan fuera.
El modelo de resistencia de 0,35 s solo se usa en el backend de Gazebo de
este perfil. No instalar la compilación de pruebas en el rover.

## Qué corregimos y cómo detectar una regresión

| Problema observado | Corrección | Qué revisar en una corrida nueva |
|---|---|---|
| La primera simulación enviaba solo los 51 puntos originales. El tramo 32 → 33, de unos 125 m, excedía el horizonte de 120 m. | `tools/polo/mission.py` arma la solicitud con el mismo constructor que Cockpit. El ejecutor interpola cada 35 m. | En `r3.log`, `spacing=35.0 span=120.0 max=5`. En `paths.log`, `mission map 76`. Comprobar que después de los auxiliares se acredita el 33. |
| Nav2 veía 0° al inicio y propuso una vuelta en U. | Se toma el rumbo externo del simulador y la orientación tangente de la ruta. | Al arrancar, rumbo de unos −118,6°. Investigar la pose si aparece `PLANNER_U_TURN`. |
| El radio del YAML base es 4 m. | El perfil R3 aplica 3 m a ambos planificadores durante el lanzamiento. | Consultar los parámetros en ejecución. Se conservan 64 divisiones. |
| En rectas aparecían oscilaciones. | Smac prueba primero una conexión larga y recurre a GridBased si falla o se rechaza. | En `decisions.log`, identificar el plan aceptado por solicitud. Una conexión larga puede incluir curvas. |
| Al rodear el segundo obstáculo podía volver a apuntar hacia él. | La preferencia de continuidad favorece mantener el lado de paso. La penalización añadida tiene un tope de 96 y la referencia sigue una meseta junto a la caja. | Mirar la trayectoria de ida y vuelta en RViz. La capa conserva los costes mayores del mapa. |
| De regreso, un auxiliar bloqueado antes del 40 disparaba ocho rondas de planificación. | Se comprueba la huella antes del despacho. Si el bloqueo aparece después, queda una ronda de planificación del auxiliar y la recuperación hacia el real. | Buscar `GUIDE_PRECHECK`, el objetivo enviado a Nav2 y la llegada al 40. |

**Por qué agregar intermedios y después permitir saltearlos.** Los 25 puntos auxiliares mantienen los objetivos dentro del alcance del planificador. En el tramo largo se generan a 35, 70 y 105 m. Si la ventana termina antes del 33, se conserva el último auxiliar alcanzable y el 33 sigue pendiente para el siguiente envío. El filtro de ocupación solo retira auxiliares iniciales bloqueados cuando ya hay un punto real dentro de la misma ventana. Así se evita volver a pedir un objetivo fuera del horizonte. El total a acreditar sigue siendo 51.

## Iniciar una prueba

Primero revisá si ya hay una sesión. Si figura como activa, pasá directamente a **Ver el progreso**. Si figura como detenida, usá el apartado de cierre antes de arrancar otra.

```bash
docker ps -a --filter name=salus-polo-sim
```

Usá el escritorio gráfico local con Docker, la imagen `salus-robot:humble-dev` y acceso a X11. Ejecutá los comandos desde la raíz de la versión de salus_robot que querés probar. Para repetir la prueba con tres obstáculos, continuidad y vista cenital, ejecutá el bloque completo. Para una referencia en terreno libre quitá únicamente `--obstacles`. Elegí un solo modo por corrida.

```bash
docker compose build ros2
PERFIL="$HOME/Desktop/SALUS/salus_robot/artifacts/georeferenced-patrulla-sencilla-polo-default"
./tools/polo/start.sh "$PERFIL" --obstacles
```

El comando imprime la carpeta privada de la corrida y el identificador de Docker. Primero compila, después abre RViz y espera a que Nav2 esté activo. El simulador arranca en el primer waypoint. La ruta se envía una vez por `SetRouteMissionLL` en modo circular con orientación tangente. El archivo de Polo tiene vacías las listas de la misión con HOME. Por eso el estado de patrulla puede decir `IDLE` mientras la ruta dice `ACTIVE`.

El lanzador usa la solicitud de Cockpit con espaciado de 35 m, ventana de 120 m y máximo configurado de 5 puntos. Verificá en `r3.log` la línea `spacing=35.0 span=120.0 max=5`. La ruta actual de 51 puntos se expande a 76 poses. Entre los índices originales 32 y 33 se crean tres objetivos auxiliares a 35, 70 y 105 m. Estos no suman puntos de control. Un espaciado de cero desactiva esa expansión y puede provocar `ROUTE_GOAL_HORIZON_UNREACHABLE`.

**La ruta se repite** hasta que detengas el contenedor. Para evaluar una vuelta, revisá el cambio de iteración junto con los puntos acreditados y los bloqueos registrados. La iteración por sí sola no acredita los 51 puntos.

### Verificar el arranque con obstáculos

`tools/polo/obstacles.sh` agrega tres cajas estáticas de 1,6 × 2 × 2 m al mundo de Gazebo. Sus posiciones solo se pasan a Gazebo. El Rover las descubre mediante el LiDAR y el costmap dinámico. El lanzador espera las tres confirmaciones y seis segundos adicionales antes de iniciar el cliente de la ruta. Si falla la creación, consultar `spawn.log` antes de volver a lanzar.

```bash
docker exec salus-polo-sim grep '^polo_' /trial/spawn.log
docker exec salus-polo-sim head -n 5 /trial/r3.log
docker exec salus-polo-sim grep -m1 'mission map' /trial/paths.log
docker logs salus-polo-sim 2>&1 | grep -E 'GUIDE_PRECHECK|Begin navigating|Goal succeeded' | tail -20
```

Esperá `data: true` para `polo_a`, `polo_b` y `polo_c`. Eso confirma que existen. Para comprobar la detección, observá el escaneo y el costmap al aproximarse a cada caja. La prueba completa arranca en el origen del escenario. Una repetición parcial con dos poses pendientes antes del 40 sirve para medir ese bloqueo, pero no valida una vuelta.

## Ver el progreso

```bash
docker exec salus-polo-sim tail -f /trial/r3.log
```

La línea con `accepted` indica si se aceptó la preparación. Después se muestran hora del contenedor, fase y estado de patrulla, estado de ruta, iteración, índice de checkpoint, cantidad acreditada, total y motivo de bloqueo. El índice arranca en cero. El monitor escribe solo cuando cambia algún valor. Ctrl+C cierra la consulta y deja la simulación andando.

| En RViz | Qué representa |
|---|---|
| Naranja | Ruta expandida de Polo, 51 puntos originales |
| Celeste | Último plan global publicado por Nav2. Puede incluir una candidata descartada |
| Verde | Tramo del plan que está utilizando el controlador |
| Blanco | Contorno del Rover |

En **Views** elegí **Seguir al Rover** para centrarlo o **Mapa libre** para explorar. Con **Move Camera**, arrastrá con la rueda apretada para desplazar, girá la rueda para acercar y arrastrá con el botón izquierdo para rotar. La cuadrícula queda fija en el mapa. Si las líneas coinciden, acercá la vista o desactivá una capa en **Displays**.

## Conexión larga y planificación convencional

Para ver los totales de la corrida y los motivos de rechazo, ejecutá el primer comando. Para seguir las decisiones en vivo, usá el segundo.

```bash
docker exec salus-polo-sim python3 /ros2_ws/tools/polo/decisions.py /trial/decisions.log
docker exec salus-polo-sim tail -f /trial/decisions.log
```

Cada `request` agrupa los intentos de una planificación. Puede abarcar varios puntos. `DirectCandidate` intenta la configuración de 45 m. `probe_ok` indica que pasó la evaluación previa. `probe_rejected` incluye el motivo que llevó a probar `GridBased`. Un fallo de cálculo aparece como `failed`. Contá solo `accepted` para saber qué plan superó la validación final. `rejected` identifica un rechazo final. Una cancelación puede dejar un intento abierto.

El contador mide qué configuración de Smac pasó el verificador. Smac puede combinar búsqueda y curvas de conexión dentro del mismo plan. Para saber cuántos metros cubrió cada método interno haría falta instrumentar Smac. Para analizar obstáculos consultá el motivo de rechazo junto con el costmap de ese instante.

## Diagnóstico rápido

- **Parece quieto.** Consultá `docker exec salus-polo-sim tail -12 /trial/paths.log`. Si cambian las coordenadas `xy`, el vehículo avanza. En tramos largos puede tardar en acreditar otro punto.
- **Falta una línea.** En ese mismo registro buscá `mission map 76`, `plan map` y `controller base_footprint`. El plan global se actualiza al planificar. El puente de visualización conserva la última publicación de cada ruta para RViz.
- **Se cerró RViz.** Con la simulación activa, volvé a abrir solo la ventana con el comando siguiente.

```bash
docker exec -d salus-polo-sim bash -c 'source /opt/ros/humble/setup.bash; rviz2 -d /ros2_ws/tools/polo/top.rviz --ros-args -r __node:=polo_viewer -p use_sim_time:=true'
```

- **PLANNER_U_TURN al salir.** Compará el rumbo inicial de Nav2 con el del escenario. Para esta ruta, antes de moverse, se espera aproximadamente −118,6°. En la primera prueba Nav2 veía 0°. Revisá `orientation_source:=external_heading` si vuelve a ocurrir.
- **No inicia.** Mirá `docker logs --tail 60 salus-polo-sim` y los archivos `build.txt`, `viewer.log` y `r3.log` en la carpeta que imprimió el arranque. Si Docker ya terminó, los archivos siguen en el host hasta que se limpie /tmp.

## Comprobar la configuración

```bash
docker exec salus-polo-sim bash -c 'source /opt/ros/humble/setup.bash; source /trial/install/setup.bash; python3 /ros2_ws/tools/polo/verify.py'
docker exec salus-polo-sim bash -c 'source /opt/ros/humble/setup.bash; timeout 5 ros2 run tf2_ros tf2_echo map base_footprint'
```

El primer comando muestra los parámetros activos. El segundo imprime la pose durante cinco segundos.

- Ambos planificadores usan radio R3 de 3 m y 64 divisiones. DirectCandidate permite conexiones de hasta 45 m. Si falla el cálculo o la evaluación previa, se intenta GridBased. La candidata elegida pasa por la validación habitual.
- Controlador ObservedRpp con WaypointGoalChecker y velocidad deseada de 1,6 m/s. Costmap global de 0,25 m, obstáculos hasta 15 m y preferencia de ruta activa.
- Ejecución `adaptive_dense`, confirmación de preferencia, vista previa de entrada, verificación de pose reciente y evidencia de ocupación activas.
- El escenario es un terreno libre georreferenciado. El rumbo externo proviene de Gazebo. Este recorrido sirve para evaluar navegación y continuidad de la ruta. Las cajas del modo opcional permiten probar evasión en Gazebo. Quedan fuera de esta prueba el ruido GNSS de campo, las latencias reales y los actuadores físicos.

## Cerrar y volver a empezar

```bash
docker stop salus-polo-sim
docker rm salus-polo-sim
```

Para empezar de cero repetí el bloque de inicio. Conservá los registros que quieras comparar fuera de /tmp. Los datos geográficos son privados.

## Recuperar los archivos

Si faltan los archivos del escenario, regenerá el perfil desde la copia privada original. Ejecutá esto desde el repositorio principal, con el archivo privado presente.

```bash
cd $HOME/Desktop/SALUS/salus_robot
/usr/bin/python3 tools/prepare_georeferenced_patrol_sim.py \
  --routes-file artifacts/PatrullaSencillaPolo.private.json \
  --route-name PatrullaSencillaPolo \
  --source-world src/salus_simulation/worlds/free.world \
  --output-dir artifacts/georeferenced-patrulla-sencilla-polo-default
```

El lanzador y la vista están en `tools/polo/`. El perfil de navegación se genera con `tools/polo_navigation_sim.sh` a partir del YAML real, con reloj de simulación. Para trasladar el ensayo a otra computadora conservá también la rama Git y la copia privada de la ruta por separado.

## Ensayo de continuidad en Gazebo

El parámetro booleano `route_preference_layer.simulation_continuity` está desactivado por defecto y requiere reloj simulado. La opción `--obstacles` activa `SALUS_SIM_CONTINUITY=true` dentro del contenedor. El script `tools/polo_navigation_sim.sh` genera el YAML de la prueba. El lanzador coordina también la creación de las cajas.

La capa toma la tangente de la ruta cercana al vehículo. Busca al menos tres celdas letales a entre 3 y 15 m por delante y hasta 2,5 m del eje de ruta. Si la referencia empieza delante del Rover, se prolonga su primer segmento hasta 15 m hacia atrás para poder orientar el desvío antes de llegar al primer punto. Conserva el lado del vehículo respecto al frente detectado.

La referencia en meseta reemplaza el desplazamiento fijo de 3,2 m. El centro preferido para el Rover queda a 1,50 m del borde lateral estimado de las celdas del frente, o sobre el eje original si ya está más apartado por ese lado. La entrada y la salida varían progresivamente durante 8 m cada una. El tramo paralelo de referencia va desde 3 m antes del frente hasta 5 m después. La capa únicamente añade preferencia sobre el costmap existente. El verificador sigue evaluando cada plan. La memoria se libera al avanzar 10 m más allá del frente, perderlo durante 7 s, reiniciar la capa o cambiar sustancialmente de dirección.

Es una heurística experimental para obstáculos aislados. Puede agrupar objetos próximos, incluir zonas prohibidas entre las celdas letales o elegir un lado con poco espacio. La trayectoria ejecutada puede apartarse de la referencia. Para evaluar un pasillo angosto hay que simular sus dos límites y medir la huella completa durante el giro.

### Intermedios opcionales al inicio de un tramo

En la simulación Polo con SALUS_DIRECT_PATH_PROBE=true, SetNavGoalLL.optional_prefix
identifica un tramo que empieza con puntos generados y contiene un waypoint real.
Recompilar salus_interfaces y sus consumidores juntos al cambiar el contrato.
El árbol navigation_optional_prefix.xml prueba DirectCandidate y GridBased una
vez. Ante NO_VALID_PATH o rechazo por margen, con pose y datos vigentes y sin
parada por colisión, el ejecutor retira los puntos generados iniciales y conserva
desde el primer waypoint real en adelante. No concede crédito por el salteo.
El primer envío sin intermedios deja disponibles los tres reintentos.

Prueba puntual en Gazebo del 13/12/2026 con los tres obstáculos y los dos
objetivos pendientes del regreso al waypoint 40. Desde la primera solicitud
hasta el envío sin intermedio transcurrieron 11,58 s. La velocidad simulada
superó 0,1 m/s a los 11,76 s (antes 107,21 s). Nav2 confirmó éxito a los
27,03 s. El costmap se reconstruyó con LiDAR. Es una medición de un tramo.

### Comprobación antes de enviar la ruta a Nav2

Con experimental_waypoint_occupancy_evidence activo, el ejecutor guarda el último
costmap global recibido en map. Antes del despacho comprueba los intermedios
iniciales consecutivos mientras quede un objetivo real dentro del tramo.
Usa la huella orientada con margen de 0,35 m. Exige una celda letal (254)
dentro de la huella ampliada, sin celdas desconocidas, pose vigente, sin parada
por colisión y menos de un segundo desde la generación y recepción del mapa.
Si faltan datos, conserva el plan normal y su recuperación. Nunca acredita
un checkpoint mediante este filtro.

Para medirlo, buscar GUIDE_PRECHECK y confirmar que el primer Begin navigating
tiene solo el objetivo real en el caso del retorno al 40. Restar el campo
started (reloj del host) al primer registro de velocidad superior a 0,1 m/s
en Gazebo. Este intervalo excluye el arranque del simulador y la conversión
de la misión. Comparar también el resultado final de Nav2 y del ejecutor.


### Resultados de referencia del retorno al 40

| Versión en el mismo punto de Gazebo | Tiempo hasta superar 0,1 m/s |
|---|---:|
| Reintentos anidados, desde la primera solicitud | 107,21 s |
| Una ronda sobre el auxiliar, desde la primera solicitud | 11,76 s |
| Comprobación de huella, desde el inicio de esa comprobación | 0,42 s y 0,46 s |

En las dos últimas repeticiones Nav2 recibió únicamente el 40, rechazó la primera candidata por margen y aceptó GridBased. La duración depende del mapa y de la carga de la computadora. Son mediciones puntuales del 13/12/2026. Para repetir la medición exacta, registrar previamente la velocidad de `/simulation/ground_truth` con la hora del host. El lanzador normal guarda las decisiones y trayectorias de visualización, pero no la serie de velocidades ni el historial completo de costmaps.

### Salteo anticipado de checkpoints reales ocupados

El ejecutor puede confirmar un checkpoint real normal ocupado usando el costmap
global y comenzar el bypass antes del fallo de Nav2. La función requiere
observaciones letales distintas durante al menos 1 s, un mapa reciente sin
celdas desconocidas en la huella ampliada, localización vigente y un sucesor
dentro del horizonte de navegación. Los checkpoints con acciones, rol especial
o yaw explícito quedan excluidos. El ejecutor cancela la navegación actual,
solicita la retención de colisión, cambia al sucesor y espera la admisión del
trayecto antes de liberar el movimiento. El punto ocupado no se acredita; el
sucesor conserva su yaw resuelto en la ruta.

Para la prueba, verificar `early_occupied_bypass=true` en el ejecutor simulado
y habilitar `experimental_waypoint_occupancy_evidence` solamente
en el perfil de simulación usado. Confirmar en los eventos
`ROUTE_CHECKPOINT_OCCUPIED`, `WAYPOINT_BYPASS_PREVIEW_STARTED`,
`WAYPOINT_BYPASS_PREVIEW_ACCEPTED` y `ROUTE_CHECKPOINT_SKIPPED` que el mismo
mission ID, iteración y waypoint aparecen en la transición. Si el bypass falla,
buscar `WAYPOINT_BYPASS_PREVIEW_REJECTED` y comprobar que la misión queda
retenida para recuperación. Medir desde la confirmación de ocupación hasta el
inicio de la transición y hasta la liberación del hold. Registrar también yaw
original/seleccionado, resultado de path health, costmap y margen de huella.

La comparación estadística offline V0–V4 y una transición acotada 21→23 en
Gazebo quedaron registradas en
`docs/migration-evidence/intent/early-occupied-waypoint-bypass.md`. La
repetición ROS auditada confirmó yaw, ACK y llegada a WP23/WP24; una vuelta
completa con obstáculos estáticos también terminó. Sus registros separados
están en
`docs/migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-followup.md`.
La comparación privada V1/V2 incluye huellas proyectadas y márgenes mínimos;
puede regenerarse con `tools/offline_smac_replay/render_footprint_margin.py`
usando el análisis privado de `analisis-polo-22`. Las dos poses de incidente ya
tienen reproducciones locales hasta WP24. Sigue pendiente probar la invalidación
desde las dos poses exactas de incidente. Una repetición controlada a 4 m sí
retiró la caja mediante el sensor, despejó la costmap y revalidó WP22 bajo hold;
la ruta avanzó a WP23 y WP24 sin saltear el punto. Los intentos anteriores
omitían `Entity.type=MODEL` y no probaban el retiro. La comparación V0–V4 ya tuvo
diez repeticiones por escenario offline; no se exige repetirla diez veces en
Gazebo. La nueva captura LiDAR/costmap y los tiempos de perturbación están en
[`evidencia de perturbaciones`](migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-pose-perturbations-2026-12-14.md).
Una de cuatro superó 2 s. No activar el parámetro en un launch real ni usar este
resultado como validación de hardware. Ver el
[`seguimiento Gazebo de invalidación`](migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-invalidation-followup-2026-12-14.md).
La aparición dinámica del obstáculo se reprodujo también desde las dos poses
exactas y ambas rutas avanzaron hasta WP24. La transición completa tardó
3,069–3,522 s y no alcanzó el objetivo inicial de 2 s. Una auditoría repetida
desde ambas poses observó 8 y 6 celdas 254 en el costmap bruto a 0,631–0,642 s
de la inserción; esa transición también duró 2,967–3,023 s. Ver
[`obstáculo dinámico desde ambas poses`](migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-exact-dynamic-2026-12-14.md).
Una corrida adicional del build actual, con el ACK obligatorio, confirmó
anclaje exacto, yaw −4,378067° despachado, 8 celdas 254 y avance por WP23/WP24;
la transición tomó 3,574 s y no hubo timeout del ACK. Ver
[`build actual y obstáculo dinámico`](migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-current-build-dynamic-2026-12-14.md).
Los resultados de la auditoría están en
[`muestras de costmap exactas`](migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-exact-dynamic-costmap-2026-12-14.md).
El retiro tipado del obstáculo se probó desde las dos poses exactas: LiDAR y
costmap confirmaron el despeje, el bypass provisional se invalidó, WP22 volvió
a validarse y se alcanzaron WP22/WP23/WP24 sin acreditar un skip. Ver
[`restauración exacta`](migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-exact-clear-2026-12-14.md).
El seguimiento de reloj monotónico confirmó que los ACK actuales se aplicaron
en menos de 0,25 s; el timeout histórico no se reprodujo. Una corrida con el
costmap habitual de 1 Hz observó WP2 bloqueado mientras WP1 seguía activo y
emitió el evento diagnóstico de lookahead, sin adelantar el despacho ni
acreditar puntos. La candidata sigue sin ejecución anticipada y no se cuenta
como bypass aceptado. Ver
[`auditoría del ACK`](migration-evidence/intent/early-occupied-waypoint-bypass-ack-timing-followup-2026-12-14.md)
y [`lookahead dinámico inconcluso`](migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-lookahead-dynamic-followup-2026-12-14.md)
y [`lookahead a 1 Hz`](migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-lookahead-default-costmap-2026-12-14.md).
Una corrida E2E adicional canceló la misión al comenzar la previsualización del
bypass: Nav2 confirmó la cancelación, se solicitó freno completo y no se aceptó
ni acreditó ningún checkpoint. Sustitución de misión, pérdida de localización y
resultado tardío siguen pendientes de E2E. Ver
[`cancelación durante preview`](migration-evidence/intent/early-occupied-waypoint-bypass-gazebo-cancel-preview-2026-12-14.md).

### Cierre de la evaluación

Guardá el commit (`git rev-parse --short HEAD`), el modo elegido, la salida de `verify.py`, los archivos de la corrida y `docker logs salus-polo-sim` antes de eliminar el contenedor. Para comparar vueltas comprobá los 51 puntos acreditados, el tramo 32 → 33, los tres obstáculos en ambos sentidos y cualquier bloqueo o intervención. Si necesitás reconstruir una detención, registrá también el costmap, la pose y los objetivos de ese instante. Conservá esos datos en almacenamiento privado.

### Obstáculo descubierto con el Rover en marcha

En el perfil Polo simulado, el árbol de objetivos auxiliares consulta
`/route_executor/check_guides` antes de cada nuevo cálculo. El ejecutor compara
las poses que quedan en Nav2 con el final de su ventana de misión. Si coinciden,
aplica la misma comprobación de huella del despacho inicial. Buscar
`GUIDE_REPLAN` para identificar el descarte durante el trayecto. La ruta original
y los créditos de los waypoints reales se mantienen. Compilar salus_interfaces,
salus_navigation_bt y salus_navigation juntos.

Con un obstáculo observado sobre el camino, el perfil limita el avance a
0,65 m/s mientras el vehículo se mueve y conserva la curvatura. El límite
puede activarse más de una vez si cambia la observación. La salida del
monitor conserva prioridad. Con velocidad medida de hasta 0,05 m/s se
considera detenido. Una orden inferior a 1,2 m/s no sirve para arrancar.
Tras una colisión prevista se mantiene el freno hasta que las comprobaciones
de rearranque y el monitor permitan la maniobra. Buscar en los registros
`POLO_MOTION`, `obstacle_slowdown` y `restart_below_minimum`.

Para repetir el incidente, distinguir dos pruebas con el auxiliar anterior
al 40 y el 40 como objetivo real. Empezar unos 28 m antes de la caja A para
que el LiDAR la descubra después del primer plan. Medir la velocidad en
`/simulation/ground_truth` desde la detección hasta dejar atrás la caja.
En la segunda prueba restaurar la pose detenida y la retención de freno.
Arrancar Gazebo desde esa pose sin restaurar el freno cambia el ensayo.
Comparar `/cmd_vel_safe` y `/cmd_vel_final`. En la prueba del 13/12/2026,
el monitor limitó la marcha a unos 0,55 m/s con la caja presente. El primer
comando de 1,2 m/s llegó únicamente después de retirarla en un control
separado. No contabilizar ese control como evasión desde parado.

En dos aproximaciones al obstáculo A de regreso al 40, el rango lateral del
punto de referencia del Rover en los 6 m centrados en la caja bajó de 0,65 y
1,32 m a 0,19 y 0,17 m. Las dos pasadas terminaron sin parada durante el
esquive. Se midió la trayectoria de Gazebo, sin paredes laterales. El rango
lateral mide la forma de la maniobra y no equivale al espacio libre del chasis.

### Perfiles con proyección WGS84

Al pasar de la escala fija de 111320 m por grado a la proyección WGS84,
regenerá el perfil con el preparador del mismo checkout en una carpeta
nueva para actualizar la geometría relativa y el rumbo de aparición.
Conservá el original para comparar. Las tres cajas se especifican en metros
de Gazebo y permanecen fijas. Los tramos más próximos a sus centros siguen
siendo 39→40, 17→18 y 18→19. La separación lateral cambia, por lo que
hay que repetir la prueba de obstáculos para evaluar su comportamiento.

### Renderizado de Gazebo en Polo

Los lanzadores start.sh, run_polo.sh y run_directed.sh usan
`SALUS_POLO_RENDERER=auto`. En Linux x86_64 se comprueba NVIDIA EGL con
la imagen de la prueba y las bibliotecas del controlador local montadas
para lectura. La detección actual usa nvidia0 y el primer nodo de renderizado
NVIDIA. Con un contexto NVIDIA válido se activa el renderizado sin pantalla
en Gazebo. Cuando se encuentran los dispositivos y las bibliotecas NVIDIA,
el selector exige `power/runtime_status` igual a `active` antes y después
de la prueba EGL. Si la placa está suspendida, en transición o no se puede
verificar su estado, cancela con código 75. También cancela si la prueba
agota su tiempo o termina con código 137 o 143. En otros fallos ordinarios
de detección, `auto` usa llvmpipe con dos hilos.

Tras un fallo de reactivación, no encadenar reintentos. Revisar los mensajes
del kernel con `journalctl -k -b -1 -g 'after resume|NVRM: Xid'` si hubo un
reinicio. La comprobación limita intentos de apertura sobre una placa dormida.
No bloquea las transiciones posteriores ni protege otros programas.
Los lanzadores de Polo, la batería de obstáculos, sim.sh, sim_operational.sh
y smoke_sim_operational.sh usan el selector compartido. Mantener el checkout
actualizado antes de iniciar nuevos trabajos. El factor de Polo sigue en 2×.
El selector no cambia la configuración del sistema ni reinicia una misión
si Gazebo falla después de la comprobación. Usar un build actualizado de
salus_bringup. RViz conserva la sesión gráfica habitual.

Para exigir GPU y detener el lanzamiento si falla la comprobación, usar
`SALUS_POLO_RENDERER=nvidia`. Para forzar el respaldo usar
`SALUS_POLO_RENDERER=cpu`. Verificar GL_RENDERER en
`$HOME/.ignition/rendering/ogre2.log` dentro del contenedor.

El 18/12/2026 los tres perfiles con ocho CPU disponibles llegaron a WP37.
Entre 25 y 125 segundos de simulación se emparejaron 1.000 nubes por perfil.
Se excluyeron 4, 11 y 5 muestras respectivamente por orden temporal ambiguo.
Los tiempos de pared abarcan desde el paso físico hasta el árbitro.

| Renderizado | Mediana (ms) | P95 (ms) | Factor de tiempo real |
|---|---:|---:|---:|
| llvmpipe automático | 26,84 | 75,72 | 0,44 |
| llvmpipe con dos hilos | 24,93 | 38,29 | 0,58 |
| NVIDIA RTX 4060 Laptop | 20,87 | 30,15 | 0,70 |

Una corrida por condición con obstáculo persistente. No se midió una vuelta
completa ni el rendimiento con GPU y todos los procesadores disponibles.

### Transporte en el contenedor aislado de Polo

Polo y sus pruebas dirigidas arrancan con **Cyclone DDS y velocidad ×2**.
El lanzador modifica una copia temporal del mundo y conserva el perfil privado.
La velocidad es un objetivo de Gazebo y depende de la capacidad del equipo.
Dos pruebas cortas del 18/12/2026 alcanzaron ×1,91 y ×1,92 en marcha.
Cada una llegó a seis puntos con 120/120 respuestas, sin bloqueos, descartes
UDP de recepción ni frenadas por odometría atrasada. La segunda usó la
imagen de desarrollo recompilada con Cyclone DDS 0.10.5 y registró una
latencia p95 de 19,95 ms y máxima de 39,93 ms. Hubo avisos de saturación
de dirección y de frecuencia del árbol de comportamiento. Falta validar
vueltas completas a ×2.

Para cada ensayo elegí una sola línea con el perfil privado indicado arriba.

```bash
./tools/polo/start.sh "$PERFIL" --obstacles
SALUS_POLO_SPEED=1 ./tools/polo/start.sh "$PERFIL" --obstacles
SALUS_POLO_DDS=udp ./tools/polo/start.sh "$PERFIL" --obstacles
```

`SALUS_POLO_SPEED` admite 1, 1.5 y 2. En run_polo.sh el cuarto argumento
explícito tiene prioridad. `SALUS_POLO_DDS=cyclone` selecciona el valor
predeterminado. Para comparar Fast DDS, `udp` usa el búfer original,
`udp4m` solicita 4 MiB y `shm` habilita memoria compartida con IPC privado.
El cambio requiere un nuevo contenedor. Los umbrales de seguridad se conservan.

En Polo, Docker usa `--network none`. El archivo `tools/polo/cyclone_loopback.xml`
habilita el descubrimiento SPDP por la interfaz local dentro del contenedor.
El lanzador configura `ROS_LOCALHOST_ONLY=0` porque el XML ya selecciona
la interfaz. No copies ese XML al rover. Consultá el transporte desde el
contenedor con la misma configuración que Nav2.

```bash
docker exec salus-polo-sim bash -c 'source /opt/ros/humble/setup.bash && python3 -c "from rclpy.utilities import get_rmw_implementation_identifier as rmw; print(rmw())"'
docker exec salus-polo-sim tail -n 5 /trial/r3.log
```

Esperá `rmw_cyclonedds_cpp` en la primera salida. Ver también la
[comparación con Fast DDS](../tools/experiments/path_latency/README.md#comparación-de-cyclone-dds-y-fast-dds).

Si la patrulla se detiene por SAFETY_SCAN_STALE, revisar la recepción real
de /scan_3d_raw, /scan_3d, /obstacles_cloud, /scan y /scan_clean en ese
orden. La presencia del publicador no garantiza flujo. No anular el freno
ni reenviar muestras vencidas. En los ensayos con observe_sim.py, comparar
el contador de scan y max_scan_gap_s en observer.log. Para comprobar el
transporte, contar los archivos fastrtps en /dev/shm dentro del contenedor.

#### Comparación del 18/12/2026 en Gazebo

Seis contenedores secuenciales aislados, mismo mundo y configuración de
Polo. Vehículo quieto sin misión. Una copia instrumentada del servidor de
órdenes solicitó RESET al verificador real cada 190 ms por reloj de pared
tras 16 s de calentamiento, desde el grupo de servicios. Espera de 1 s.
Nunca ejecutar este sondeo sobre una misión activa porque RESET invalida
la admisión vigente. El monitor siguió activo y se mantuvieron los límites
de seguridad. Se comprobó la respuesta new_goal_pending_path en 753/753
solicitudes. No se reprodujo el vencimiento de WP15.

| Factor pedido | Perfil | Solicitudes | p95 / máx. (ms) | Descartes UDP iniciales / durante medición | Mapas recibidos (Hz simulados) | Factor efectivo |
|---|---|---:|---:|---:|---:|---:|
| 1,5 | UDP anterior | 130 | 64,2 / 101,8 | 665447 / 1738 | 2,41 | 0,60 |
| 1,5 | UDP 4 MiB | 128 | 72,8 / 110,3 | 39947 / 0 | 2,36 | 0,59 |
| 1,5 | SHM + UDP 4 MiB | 128 | 66,5 / 90,0 | 175541 / 0 | 2,42 | 0,58 |
| 1,0 | SHM + UDP 4 MiB | 111 | 342,3 / 350,5 | 392697 / 0 | 1,64 | 0,95 |
| 1,0 | UDP 4 MiB | 130 | 49,3 / 67,5 | 165202 / 0 | 1,81 | 0,81 |
| 1,0 | UDP anterior | 126 | 8,7 / 13,4 | 701432 / 1082 | 1,65 | 1,00 |

Los descartes son RcvbufErrors de todo el contenedor antes de la primera
lectura y su incremento hasta la lectura final. No identifican el servicio
afectado. El observador calcula Hz a partir de las marcas del costmap global.
Los seis YAML fueron idénticos con actualización y publicación a 3 Hz.
La carga del equipo varió, con otra simulación durante la primera serie.
Una corrida por combinación no aísla el efecto del transporte en latencia.
En esa serie histórica se usó Fast DDS con UDP original como control. El búfer ampliado redujo descartes,
pero no se demostró una mejora de latencia ni de continuidad en movimiento.
El p95 corresponde al servicio RESET completo, incluida la espera de ejecución
en los nodos. No mide directamente la latencia del LiDAR o de los frenos.

### Presupuesto de búsqueda directa en Gazebo

Los perfiles de simulación y de campo configuran 0,5 s para DirectCandidate.
En el ensayo consolidado, `SALUS_POLO_SHORT_DIRECT=false` permite repetir
el control histórico con los 6 s de GridBased. El launch simulado acepta el parámetro opcional
`DirectCandidate.max_planning_time` en segundos, numérico positivo y finito,
hasta el valor de GridBased inclusive. Smac comprueba el tiempo durante
la búsqueda, por lo que la duración observada de la acción puede superar
el presupuesto. La confirmación de acción, GridBased y el verificador
conservan sus tiempos. El ensayo se ejecuta exclusivamente en simulación. El cambio local de perfil no modifica el servicio desplegado.
