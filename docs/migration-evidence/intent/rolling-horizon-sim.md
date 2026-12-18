# Horizonte deslizante en Gazebo

La base d0e18a8 une pares cortos que caben en el horizonte. En una recta
con visitas a 34, 99 y 152 m, la guía de 134 m ya queda fuera del radio
inicial. La base termina una acción en 99 m y espera otra. Ampliar el radio
reduciría el margen del costmap. Preparar otra acción exigiría coordinar
cancelación, aceptación y vigencia de dos solicitudes. Se eligió mantener
una sola acción finita y desplazar su ventana de planificación.

## Activación y alcance

Solo en los lanzadores de simulación con reloj simulado, usar
`SALUS_SIM_ROLLING_HORIZON=true`. El ejecutor declara `sim_rolling_horizon`
(bool, false) y el árbitro `sim_rolling_bt` (ruta XML, vacía por defecto).
El ejecutor llama al servicio ROS 2 `/nav_command_server/sim_rolling_goal_ll`
(SetNavGoalLL, QoS de servicios por defecto) solo para itinerarios extendidos.
El servidor lo ofrece mientras corre con el árbol experimental y sin el
árbol de prefijo opcional. Si falta, se pausa. Se mantienen el árbitro,
la generación de objetivo, la cancelación y el control de admisión habituales.

Se requiere adaptive_dense, ruta abierta, tangentes automáticas, horizonte y
span de 120 m, pose fresca y extremos originales en el tramo inicial.
Se conserva el máximo de poses. La aproximación admite 1,2 m de error
lateral y los puntos hasta 0,5 m de desvío respecto del eje, con progreso
estricto. Se termina en un original y se corta la extensión antes de roles
especiales, acciones o yaw explícito. Las visitas siguen a cargo del ejecutor.

El árbol revisa a 2 Hz las poses pendientes. Selecciona el prefijo consecutivo
a 120 m o menos de base_footprint en map, con TF de hasta 0,5 s.
Congela la selección durante cada cálculo. Un prefijo vacío o TF inválida
solicita detener el seguidor. El plan previo debe seguir sano. El candidato
debe llegar a 0,75 m del extremo seleccionado y pasar las dos evaluaciones
de salud antes de sustituirlo. El éxito del seguidor en un extremo intermedio
no basta para completar el itinerario. El ejecutor conserva su verificación
de llegada. No se reenvían comandos ni se amplían vencimientos.

## Comparación de la recta de 152 m

Gazebo, mundo libre, perfil clean, semilla 6400, tangentes automáticas,
guías cada 35 m y máximo de cinco poses. Una corrida serial por versión,
en el mismo host compartido. El evento de visita a 99 m fija t=0. Se toman
órdenes y odometría en ±5 s, referencia mediana de −5 a −1 s y mínima
desde −0,2 hasta +5 s.

| Medida | Base | Deslizante |
|---|---:|---:|
| Poses por acción | 3 + 2 | 5 |
| Planificaciones en la ruta | 5 | 7 |
| Velocidad previa (m/s) | 1,600 | 1,600 |
| Mínima en 99 m (m/s) | 0,706 | 1,5998 |
| Órdenes finales bajas (<0,1 m/s) | 2 | 0 |
| Muestras de orden / odometría | 200 / 295 | 204 / 290 |
| Mayor hueco de orden / odometría (ms) | 165 / 72 | 171 / 75 |
| Desvío máximo respecto de la cuerda inicio-fin (m) | 0,263 | 0,256 |
| Visitas en orden | 3/3 | 3/3 |
| Freno solicitado al final | 100 % | 100 % |

En la base, dos ceros con freno solicitado al 0 % quedaron separados
por 12 ms. El siguiente avance se observó 135 ms después del primero.
La odometría volvió al 90 % a los 771 ms del evento. El corte fue más breve
que en campo. El control a 34 m se mantuvo a 1,60 m/s en ambas versiones.
Con el cambio se incorporaron la guía de 134 m y el destino de 152 m
tras avanzar aproximadamente 15 y 33 m. El radio máximo estimado con
odometría fue 119,55 m. En 1798 muestras de orden durante la marcha
(excluidos 3 s de arranque y final) no hubo bajas. Se verificó velocidad
absoluta inferior a 0,1 m/s al cierre de ambas misiones.

El resultado se limita a esta geometría. No mide dispersión ni separación
frente a obstáculos. No se inyectaron fallos en Gazebo en esta pareja.
Quedan por probar allí la pérdida de sensores, la demora o rechazo de la
extensión y el bloqueo de la trayectoria. El modo queda apagado. No se
modificaron perfiles reales ni se accedió al vehículo.
