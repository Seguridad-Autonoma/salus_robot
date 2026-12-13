# Patrulla Sencilla Polo en Gazebo y RViz

Guía local del 13/12/2026. Desde una terminal del escritorio de SALUS, iniciá la ruta guardada de 51 puntos con un Rover virtual. La simulación corre aislada con Docker, red deshabilitada, ROS 2 Humble en dominio 118 y reloj simulado. La Jetson puede estar apagada.

## Iniciar una prueba

Primero revisá si ya hay una sesión. Si figura como activa, pasá directamente a **Ver el progreso**. Si figura como detenida, usá el apartado de cierre antes de arrancar otra.

```bash
docker ps -a --filter name=salus-polo-sim
```

Usá el escritorio gráfico local con Docker, la imagen `salus-robot:humble-dev` y acceso a X11. El código está en la rama local `agent/polo-direct-planning`. Para abrir la vista cenital y enviar la ruta automáticamente, ejecutá el bloque completo.

```bash
cd /home/leosole/.codex/worktrees/polo-direct-planning/salus_robot
./tools/polo/start.sh /home/leosole/Desktop/SALUS/salus_robot/artifacts/georeferenced-patrulla-sencilla-polo-default
```

El comando imprime la carpeta privada de la corrida y el identificador de Docker. Primero compila, después abre RViz y espera a que Nav2 esté activo. El simulador arranca en el primer waypoint. La ruta se envía una vez por `SetRouteMissionLL` en modo circular con orientación tangente. El archivo de Polo tiene vacías las listas de la misión con HOME. Por eso el estado de patrulla puede decir `IDLE` mientras la ruta dice `ACTIVE`.

El lanzador usa la solicitud de Cockpit con espaciado de 35 m, ventana de 120 m y máximo configurado de 5 puntos. Verificá en `r3.log` la línea `spacing=35.0 span=120.0 max=5`. La ruta actual de 51 puntos se expande a 76 poses. Entre los índices originales 32 y 33 se crean tres objetivos auxiliares a 35, 70 y 105 m. Estos no suman puntos de control. Un espaciado de cero desactiva esa expansión y puede provocar `ROUTE_GOAL_HORIZON_UNREACHABLE`.

**La ruta se repite** hasta que detengas el contenedor. Para evaluar una vuelta, revisá el cambio de iteración junto con los puntos acreditados y los bloqueos registrados. La iteración por sí sola no acredita los 51 puntos.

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
- El escenario es un terreno libre georreferenciado. El rumbo externo proviene de Gazebo. Este recorrido sirve para evaluar navegación y continuidad de la ruta. La validación con obstáculos, ruido GNSS, latencia y actuadores físicos requiere pruebas adicionales.

## Cerrar y volver a empezar

```bash
docker stop salus-polo-sim
docker rm salus-polo-sim
```

Para empezar de cero repetí el bloque de inicio. Conservá los registros que quieras comparar fuera de /tmp. Los datos geográficos son privados.

## Recuperar los archivos

Si desapareció el directorio de trabajo, recuperalo desde la rama local con este comando, ejecutado solo si el directorio ya no existe y la rama está disponible.

```bash
git -C /home/leosole/Desktop/SALUS/salus_robot worktree add /home/leosole/.codex/worktrees/polo-direct-planning/salus_robot agent/polo-direct-planning
```

Si faltan los archivos del escenario, regenerá el perfil desde la copia privada original. Ejecutá esto desde el repositorio principal, con el archivo privado presente.

```bash
cd /home/leosole/Desktop/SALUS/salus_robot
/usr/bin/python3 tools/prepare_georeferenced_patrol_sim.py \
  --routes-file artifacts/PatrullaSencillaPolo.private.json \
  --route-name PatrullaSencillaPolo \
  --source-world src/salus_simulation/worlds/free.world \
  --output-dir artifacts/georeferenced-patrulla-sencilla-polo-default
```

El lanzador y la vista están en `tools/polo/`. El perfil de navegación se genera con `tools/polo_navigation_sim.sh` a partir del YAML real, con reloj de simulación. Para trasladar el ensayo a otra computadora conservá también la rama Git y la copia privada de la ruta por separado.

## Ensayo de continuidad en Gazebo

El parámetro booleano `route_preference_layer.simulation_continuity` está desactivado por defecto y requiere reloj simulado. Para ensayarlo con el lanzador de Polo, pasá `-e SALUS_SIM_CONTINUITY=true` al contenedor. El script `tools/polo_navigation_sim.sh` genera el YAML de la prueba. La creación de obstáculos en Gazebo es un paso separado.

La capa toma la tangente de la ruta cercana al vehículo. Busca al menos tres celdas letales a entre 3 y 15 m por delante y hasta 2,5 m del eje de ruta. Conserva el lado del vehículo respecto al frente detectado y favorece un desplazamiento de 3,2 m respecto a ese frente. Aumenta el costo cerca del obstáculo durante el paso. El verificador sigue evaluando cada plan. La memoria se libera al avanzar 10 m más allá del frente, perderlo durante 7 s, reiniciar la capa o cambiar sustancialmente de dirección.

Es una heurística experimental para obstáculos aislados. Puede agrupar objetos próximos, incluir zonas prohibidas entre las celdas letales o elegir un lado con poco espacio. La cifra de 3,2 m describe una preferencia, no una distancia mínima garantizada.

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
