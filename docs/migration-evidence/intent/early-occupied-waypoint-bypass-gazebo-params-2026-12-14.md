# Verificación de parámetros en una corrida Gazebo nueva

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`, fuente
`71dbb537df286916090b9f501c673cd5900fa83f`. La corrida usó el checkout de
esta rama montado en solo lectura en `salus-polo-sim`, con `--network none`,
ROS domain 118 y el perfil privado de la Patrulla Sencilla Polo. Se compiló el
workspace del contenedor desde esa fuente: 14 paquetes, build exitoso.

Una vez activo `/route_executor`, `ros2 param get` devolvió:

```text
early_occupied_bypass: Boolean value is: True
experimental_waypoint_occupancy_evidence: Boolean value is: True
require_route_preference_ack: Boolean value is: True
```

Gazebo confirmó `data: true` para los tres obstáculos del perfil. La misión
comenzó con 51 checkpoints y avanzó hasta el checkpoint 9; se detuvo esta
corrida de configuración antes de llegar al checkpoint 22. Por eso no cuenta
como una reproducción del bypass, un ensayo de patrulla completa ni una prueba
del ACK bajo carga. En este intervalo no se registraron
`WAYPOINT_BYPASS_PREVIEW_STARTED` ni `ROUTE_PREFERENCE_ACK_TIMEOUT`.

El timeout se analizó con las capturas instrumentadas anteriores, cuyos logs
registran simultáneamente hora de pared y `header.stamp` ROS. La espera de
preferencia se mide en `route_executor_node.py` con `_steady_now()` basado en
`time.monotonic()` y vence a 1,5 s. En el intento de invalidación, desde la
recepción de la referencia nueva hasta la pausa transcurrieron 1,749 s de reloj
ROS y 1,7385 s de pared (razón 1,006). Esto descarta una diferencia material
entre reloj simulado y reloj monotónico como causa. La traza de esa corrida
muestra que la capa recibió la ruta nueva pero no produjo ciclos posteriores
de `updateBounds`/`updateCosts`, de modo que no publicó el ACK correspondiente.
El log de Nav2 registra `Failed to get result for compute_path_to_pose in node
halt!` y la cancelación del objetivo en el mismo intervalo. Es una pista
temporal, no prueba que el árbol de comportamiento haya detenido el ciclo del
costmap; la causa sigue sin aislarse. No se quitó el requisito de ACK ni se
relajó la validación. La repetición
instrumentada exitosa anterior aplicó el ACK en 0,200 s monotónicos y continuó
al despacho; queda documentada en
[la auditoría ACK y recorrido Polo](early-occupied-waypoint-bypass-gazebo-ackcycle-run.md).

Archivos de esta nueva corrida, fuera de Git: `/tmp/salus-polo.EFF98iDk/`.
Incluyen `build.txt`, `r3.log`, `paths.log`, `decisions.log`, `spawn.log` y
`container.log`. La simulación quedó detenida; el Rover y su servicio no se
consultaron ni modificaron.
