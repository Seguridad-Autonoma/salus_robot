# Horizonte deslizante de patrulla

La base d0e18a8 une pares cortos que caben en el horizonte. En una recta
con visitas a 34, 99 y 152 m, la guía de 134 m ya queda fuera del radio
inicial. La base termina una acción en 99 m y espera otra. Ampliar el radio
reduciría el margen del costmap. Preparar otra acción exigiría coordinar
cancelación, aceptación y vigencia de dos solicitudes. Se eligió mantener
una sola acción finita y desplazar su ventana de planificación.

## Activación y alcance

El perfil real activa el horizonte por defecto. El servicio admite
`SALUS_REAL_ROLLING_HORIZON=false` y el lanzamiento directo admite
`real_rolling_horizon:=false`. Ambos propagan la elección al ejecutor y al
árbitro con reloj de sistema. Los nodos aislados conservan su valor inactivo.
El perfil real usa `/nav_command_server/rolling_goal_ll` con
SetNavGoalLL y el árbol instalado `navigation_rolling.xml`. Exige pose inicial
vigente, detección de obstáculos y retención de colisiones. Activa la misma
protección de odometría y de proximidad descrita abajo. Las pruebas aisladas
con reloj de sistema cubren la selección de servicio, la prioridad manual,
las protecciones y el plugin con TF sintética. Falta validación en hardware.

En los lanzadores de simulación con reloj simulado, usar
`SALUS_SIM_ROLLING_HORIZON=true`. El ejecutor declara `sim_rolling_horizon`
(bool, false) y el árbitro `sim_rolling_bt` (ruta XML, vacía por defecto).
El ejecutor llama al servicio ROS 2 `/nav_command_server/sim_rolling_goal_ll`
(SetNavGoalLL, QoS de servicios por defecto) solo para itinerarios extendidos.
El servicio admite la coexistencia del prefijo opcional. Las solicitudes
ordinarias conservan su árbol. Las extendidas usan el árbol deslizante con
GridBased y comprobación de candidato. Si el servicio falta, se pausa.

Se requiere adaptive_dense, tangentes automáticas, horizonte y span de 120 m,
al menos cinco poses permitidas por ventana, pose fresca y extremos originales
en el tramo inicial. Se separan el itinerario finito (hasta 32 poses) y las
solicitudes al planificador (hasta cinco poses cada una). El recorrido puede
incluir curvas suaves, con coseno entre tramos de al menos 0,7 y distancia
entre poses mayor que el radio de poda de 2,5 m e inferior a 120 m. Las guías
sintéticas conservan la dirección. En circuitos largos, ante un giro
cerrado o el límite de 32, se busca un final anterior sobre un punto original
casi recto (coseno ≥ 0,98). Si falta un prefijo apto se conserva la segmentación
ordinaria.

Una vuelta mantiene el índice y la iteración por visita. Ningún pedido al
planificador incluye un circuito completo. En un anillo de 6 a 32 poses
con acción terminal se permite llevar hasta una vuelta en el itinerario.
El destino queda fuera de la primera ventana. La acción solo se ejecuta
al confirmar la llegada después de todas las visitas intermedias. Las acciones, roles especiales y
orientaciones explícitas quedan fuera de la extensión, salvo esa acción
terminal y el destino estricto sin acción al final de un conector de patrulla.

Cuando el último tramo ordinario termina justo antes del índice cero y
la conexión es prácticamente recta (coseno ≥ 0,98), se pueden unir el tramo
y el siguiente tramo denso completo. Se mantienen sus curvas interiores.
Se excluyen guías, roles especiales, acciones, rumbos explícitos y conjuntos
que abarquen toda la vuelta. Se comprueban distancias y datos finitos. El
índice cero y los siguientes conservan la iteración nueva. El evento
ROUTE_CHUNK_DISPATCHED añade rolling=True al usar cualquiera de los dos servicios deslizantes. El ejecutor sigue
comprobando la llegada y conserva el control de EXIT_LOOP y HOME.

En safety_arbitration_sim, sim_motion_guard (bool, true en el lanzador,
false por defecto en el nodo) habilita la protección independiente del
árbol, solo con use_sim_time. El árbol deslizante también la exige.
Ante velocidad automática se valida /odometry/local. Una edad negativa,
superior a 250 ms, muestra ausente o velocidad no finita provoca orden
cero y freno 100 %. Un temporizador de reloj monótono cada 20 ms comprueba
la antigüedad ROS mientras hay avance automático armado, incluso sin nuevos
Twist. No se reanuda por el mero retorno de datos. La autoridad manual
conserva su propio watchdog. La retención experimental de colisiones habilita
también las restricciones de rearranque y de velocidad existentes.

Si el camino activo pide recalcular por proximidad (clearance_degraded o
path_collision), ambos modos simulados mantienen freno al 100 % hasta recibir
KEEP_PATH. Así se bloquean también órdenes rezagadas del seguidor durante su
cancelación. El árbol deslizante espera un segundo antes de recalcular en este
caso. La secuencia de espera prosigue sin reiniciarse en cada tick.

El árbol revisa a 2 Hz las poses pendientes. Selecciona el prefijo consecutivo
a 120 m o menos de base_footprint en map, con TF de hasta 0,5 s.
Congela la selección durante cada cálculo. Un prefijo vacío o TF inválida
solicita detener el seguidor. El plan previo debe seguir sano. El candidato
debe llegar a 0,75 m del extremo seleccionado y pasar las dos evaluaciones
de salud antes de sustituirlo. El éxito del seguidor en un extremo intermedio
no basta para completar el itinerario. El ejecutor conserva su verificación
de llegada. No se reenvían comandos ni se amplían vencimientos.

## Referencia histórica de la primera versión, ea57b61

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
Las pruebas posteriores se describen a continuación.

## Ampliación del 18 de diciembre de 2026

La prueba integrada usa un recorrido sintético con una salida recta, una
rotonda de 16 puntos, dos acciones obligatorias y una petición de retorno por
batería baja en la segunda vuelta. El regreso incluye otra curva y termina en
HOME. Se comparte el perfil de simulación con retención de colisión, prefijo
opcional y odometría independiente. El árbol deslizante usa GridBased para
sus solicitudes extendidas. La base conserva la selección ordinaria.

La comprobación geométrica aparte de Patrulla Sencilla Polo usa la misión
privada de 51 originales expandida a 76 poses. Suponiendo despacho desde el
original previo, sin desvíos ni errores de localización, en 7 de los 51
inicios se obtuvo una extensión con el nuevo límite sobre rectas. Antes de
ese ajuste se obtenían cero. Los índices del siguiente original, desde cero,
son 4, 9, 15, 24, 31, 38 y 45. Son oportunidades independientes, no una
predicción de cortes evitados ni una ejecución de Polo en Gazebo.

### Resultado de la patrulla sintética

| Indicador | Base | Deslizante | Repetición deslizante |
|---|---:|---:|---:|
| Duración hasta AT_HOME y velocidad inferior a 0,1 m/s (s) | 381,333 | 380,352 | 380,799 |
| Checkpoints en orden | 40 | 40 | 40 |
| Acciones completadas | 2 | 2 | 2 |
| Objetivos aceptados | 11 | 6 | 6 |
| Solicitudes de planificación observadas | 41 | 47 | 48 |
| Tránsitos con orden baja sobre 34 | 6 | 2 | 2 |
| Detenciones físicas imprevistas en marcha | 6 | 3 | 4 |
| Mínima a los 99 m (m/s) | 0 | 1,567 | 1,578 |
| Distancia al eje p95 / máxima (m) | 0,328 / 0,600 | 0,323 / 0,806 | 0,353 / 0,541 |
| Retorno láser mínimo (m) | 3,247 | 3,072 | 3,061 |

Se consideró baja una muestra de velocidad absoluta inferior a 0,1 m/s
entre 1 s antes y 2 s después de la visita. Se excluyeron las visitas
4, 5, 6, 22, 29 y 40 por acción, fase o llegada. Se buscaron además
detenciones en toda la traza de Gazebo desde dos segundos antes del primer
paso, agrupando bajas separadas por menos de 250 ms. Se exceptuaron los
inicios a menos de dos segundos de esas fases o acciones. La distancia al
eje usa el segmento nominal más cercano y el láser mide desde el sensor.

Se repitió el corte de cierre de vuelta en la visita 21. Las otras cinco
fronteras problemáticas de la base se atravesaron en movimiento dentro de
la ventana. Hubo dos y tres paradas adicionales con freno 100 % en lugares
variables. En la primera ejecución deslizante también corría la suite local.
En la segunda, sin esa carga, persistieron las paradas. Un registro de la
primera muestra odometría 3 ms adelantada, sin demostrar que explique los
otros pulsos. Se añadió después SIM_ODOM_STOP con época de objetivo, origen
y edad firmada para la próxima medición. No se flexibilizó la vigencia.

La primera pareja precede al último ajuste para circuitos largos y al bloqueo
de órdenes rezagadas. La repetición los incluye. Ninguna patrulla informó
clearance_degraded ni path_collision. La comparación no demuestra una
mejora de la separación ni de la seguridad del vehículo.

### Inyecciones dirigidas en Gazebo

- Láser detenido unos 3 s. Orden baja en 0,996 s, modelo por debajo de
  0,1 m/s en 1,368 s, con 1,91 m de avance. Volvió a avanzar con datos.
- Estimador local detenido unos 3 s. También afectó TF. Freno 100 % en
  0,246 s y modelo detenido en 0,609 s tras 0,68 m. En la observación
  ampliada se reanudó a los 10,06 s desde la inyección.
- Extensión demorada 2,502 s con plan sano. Mínima de 1,591 m/s. Ante
  rechazos, parada en 0,45 s tras 0,43 m sin acreditar visitas falsas.
- Muro fijo durante 10 s. Base y deslizante se detuvieron a los 1,890 y
  1,536 s desde la solicitud de inserción. Separación longitudinal estimada
  de 3,63 y 3,83 m. No se observó avance tras frenar y se registraron 10 y
  5 nuevos intentos de plan. Los huecos máximos de órdenes fueron 2,058 y
  3,249 s. No se infiere publicación continua de freno. El árbol deslizante
  registró un error al cancelar Wait al cierre, sin la cascada de cancelaciones
  del primer diseño. Falta evaluar reanudación al retirar el muro.

En esa etapa no se cambió el lanzamiento real ni se desplegó. En esa prueba el horizonte estaba
desactivado por defecto. No está validado para hardware.

### Investigación posterior en Patrulla Sencilla Polo

La base 097870e aceptó la misión de 51 puntos. Registró 34 visitas y una
omisión por ocupación (índice 20) antes de solicitar intervención por
PLANNER_U_TURN en la aproximación al índice 36. No completó la vuelta.
De 53 grupos de órdenes consecutivas de freno máximo, 51 coincidieron con
edad de odometría negativa en el registro del árbitro. En el primer caso
el desfase fue de 3 ms. No se cambió el umbral ni se aceptaron datos futuros.

El primer ensayo de cierre con 926f0b3 aún detuvo el modelo en el circuito
sintético. La prueba inicial asignaba rol normal a la acción y el coordinador
la marca como hard. Se corrigió la prueba usando la clasificación del
coordinador y se admite esa acción estricta exclusivamente como destino
terminal de la vuelta. La prueba específica con la acción estricta está
cubierta offline. Falta repetir ese caso sintético en Gazebo.

### Comparación dirigida del cierre de Polo

Con b41096e se inició el simulador en el índice 48 de la misma misión de
51 puntos, en el escenario consolidado y con los mismos obstáculos. Se
comparó una pasada con el horizonte apagado y otra con el horizonte activo.
Se conservaron los ajustes del mundo, el perfil Nav2 y los límites del
planificador. Se registró la secuencia 49, 50, 0, 1 y 2 en ambos casos, sin
omisiones ni duplicados, pasando a la siguiente iteración en el 0.

| Medida | Base | Horizonte |
|---|---:|---:|
| Objetivos aceptados | 2 | 1 |
| Máximo de poses por cálculo | 5 | 5 |
| Velocidad mínima en el índice 50 (m/s) | 0 | 1,326 |
| Velocidad mínima en el índice 0 (m/s) | 1,200 | 1,214 |
| Detenciones entre 49 y 2 | 1 | 0 |
| Tiempo simulado entre 49 y 2 (s) | 84,231 | 84,012 |

En el índice 50, la base terminó su objetivo y pasaron 495 ms entre la
primera orden baja y la siguiente positiva. El modelo permaneció por debajo
de 0,1 m/s al menos 591 ms. La variante deslizante mantuvo una acción
con siete poses pendientes y una ventana de hasta cinco. El mínimo físico
de todo el tramo fue 1,173 m/s. Se observó un pulso de seguridad aislado
fuera del cierre sin detención física. La causa temporal se sigue por
separado y no se modifica la tolerancia de datos.

Este ensayo corto no demuestra que se complete la misión de principio a
fin. La evidencia de movimiento se limita a Gazebo.
La unión de pares rectos que caben completos en el horizonte pertenece al
ejecutor común, tal como se explica en [la decisión de rectas](straight-route-pairs.md).
La integración en Git no implica un despliegue ni validación en hardware.
