# Intento Gazebo — invalidación del bypass al despejar el waypoint

> Auditoría posterior: el request de retiro de esta corrida no especificó
> `ignition.msgs.Entity.type=MODEL`. La respuesta `data: true` no prueba que
> Gazebo quitara la caja; las celdas letales persistentes y el timeout no se
> deben atribuir a un modelo retirado. Esta corrida queda como antecedente
> inconcluso. La verificación corregida con request tipado se documenta en
> [`seguimiento de invalidación`](early-occupied-waypoint-bypass-gazebo-invalidation-followup-2026-12-14.md).

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`, SHA cargado
`d840963`. Corrida aislada en `salus-robot:humble-dev`, `--network none`, ROS
domain 131, workspace de solo lectura. Se recompilaron 14 paquetes. El plugin
de costmap procedía de una copia temporal con trazas de ciclo; no se cambió la
lógica de producción. No hubo conexión con el Rover real. Artefactos:
`/tmp/salus-polo-invalidation-d840963/trial/`.

## Secuencia observada

Se cargó el perfil georreferenciado de Polo, los tres obstáculos habituales y
una caja estática centrada en el waypoint ocupado (índice 20). La misión fue
aceptada con 51 waypoints; el ejecutor inició el preview al confirmar la
ocupación del índice 20 en ROS 25,971 s, conservando el yaw original del
sucesor. El monitor invocó el servicio Gazebo `/world/salus_empty/remove` para
quitar `polo_waypoint22`; el servicio respondió `data: true`.

La retirada del modelo no se reflejó como espacio libre en la muestra directa
del costmap: dentro de 1,5 m del objetivo continuaron observándose 11–17 celdas
letales y 79–87 celdas de costo alto en las muestras posteriores. No se puede
concluir con estos datos si quedó una observación LiDAR marcada, si otra
geometría del mundo comparte esas celdas o si el modelo no desapareció
efectivamente del sensor.

El evento no llegó a `WAYPOINT_BYPASS_PREVIEW_INVALIDATED`; tampoco se registró
`ROUTE_CHECKPOINT_SKIPPED`. Para el ACK, el último `updateCosts` instrumentado
terminó en ROS 25,752 s. El plugin recibió la referencia nueva en ROS 26,001 s
(dos poses, frame `map`) y volvió a recibir referencias hasta ROS 27,750 s, pero
no volvió a ejecutar `updateBounds` ni `updateCosts` en ese intervalo. El
timeout ocurrió con el reloj simulado avanzando aproximadamente a la par de la
pared: entre las recepciones ROS 26,001–27,750 s pasaron 1,749 s ROS y
1,738 s de pared (razón 1,006). Esta corrida no apunta a una discrepancia de
reloj: el plugin no procesó las referencias y no publicó el ACK correspondiente. El log Nav2
también registró `Failed to get result for compute_path_to_pose in node halt!`.

El servicio `GetRouteMissionState` terminó con
`active=False`, `paused=True`, `status=PAUSED`, 1 checkpoint alcanzado de 51 y
`blocked_reason_text='ROUTE_PREFERENCE_ACK_TIMEOUT'`. Nav2 también registró
`/global_costmap/costmap_raw` siguió publicando muestras, mientras
`cmd_vel_final` permaneció en cero con freno al 100 %.

## Resultado

Este intento no valida la invalidación ni la restauración del objetivo
original: el mapa no dejó evidencia de que el área se hubiera despejado antes
de que expirara el ACK. El punto ocupado quedó pendiente y sin crédito. No se
desactivó el ACK, no se forzó un despacho ni se liberó el freno. La corrida se
detuvo después de capturar el estado pausado.

La causa del timeout intermitente y la persistencia de las celdas tras retirar
el modelo siguen pendientes. Las trazas, incluido el muestreo del costmap, están
en `invalidation_audit.log`, `nav.log` y `r3.log` dentro del directorio privado
indicado arriba. Esta evidencia es solo de simulación y no valida hardware.
