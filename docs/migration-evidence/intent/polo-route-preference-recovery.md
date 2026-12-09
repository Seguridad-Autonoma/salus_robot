# Polo 52 — preferencia por waypoints y reanudación de ruta

## Incidente y diagnóstico

El 4 de diciembre de 2026, la ruta automática de Polo 52 se detuvo tras una
predicción de colisión a las 20:46:51, hora de Córdoba. Los puntos del tramo
definían una recta de unos 35 m. El plan de Nav2 se apartó 1,75 m y la odometría
siguió la curva. La Jetson usaba Smac Hybrid-A* con el perfil `r3` (radio
mínimo de 3 m). Los tres reintentos terminaron con `clearance_degraded`.

El replay reprodujo una excursión comparable, 1,69 m en un costmap reconstruido
y 1,60 m en un mapa vacío. El último costmap completo precedía al plan por
4,7 s. La forma exacta del desvío y el objeto detectado no quedaron confirmados.
Cambiar el rumbo inicial, suavizar o insertar puntos no eliminó consistentemente
la excursión. Se probó un corredor fijo y se descartó como solución general
por requerir geometría específica de cada lugar.

## Diseño del prototipo

- El ejecutor publica los waypoints del tramo despachado más su predecesor
  inmediato, en orden. Esto cubre tramos de un solo objetivo y el cierre del
  bucle. Usar toda la misión como referencia daba preferencias similares
  para ida y vuelta cuando ambos trazados eran casi paralelos.
- La capa experimental agrega un costo cuadrático con peso 16 y tope 96
  dentro de una ventana de 45 m por lado respecto del rover. Opera sobre el
  costmap global y conserva el máximo entre el costo existente y la
  preferencia. Un rodeo puede separarse de la ruta. El valor de 1,35 m se usó
  para evaluar algunas alternativas offline y no es un límite del prototipo.
- El ejecutor contrasta el éxito de Nav2 con odometría fresca y la distancia al
  terminal del tramo. La tolerancia experimental de 2,5 m coincide con el
  PositionGoalChecker del escenario. Un éxito prematuro alimenta la
  recuperación existente sin acreditar el waypoint. La admisión también
  rechaza candidatos cuyo extremo queda a más de 0,75 m de su meta
  suministrada en el mismo frame. El bloqueo de la prueba se reprodujo incluso
  cuando esta comprobación del candidato no se disparó.
- Los reintentos siguen siendo acotados. La prueba de retirada libera el paso
  durante `WAITING_RETRY`; no verifica recuperación tras agotar los intentos.

## Evidencia

| Prueba | Resultado |
| --- | --- |
| Cinco pares paralelos de Polo y tres rumbos iniciales, Smac offline | Con la misión completa, 11/15 planes pasaron más cerca del tramo opuesto, con 2,37 m de desvío máximo. Con el tramo activo, 5/15 y 0,59 m. Los casos restantes se concentraron en los pares más juntos. |
| Rodeo integrado en Gazebo con preferencia habilitada | 2,35 m de excursión máxima del centro; el rover se reincorporó y completó la misión. |
| Bloqueo total sin verificar la pose terminal | Dos ejecuciones marcaron `COMPLETED` a unos 2,8 m para una meta a 33 m. El plan capturado terminaba cerca del primer waypoint, a 5,1 m. |
| Retirada durante la espera en Gazebo | La misión pasó de `WAITING_RETRY` a `COMPLETED` con el mismo ID. Se detuvo a 2,72 m y finalizó a 31,00 m, dentro de la tolerancia de llegada a 33 m. |

El replay usa geometría de la ruta, mapas sintéticos o reconstruidos y huella
configurada. La prueba de rodeo usó zonas sintéticas, no tráfico en movimiento.
Todavía queda medir la huella y la separación del rover en movimiento en los
pares paralelos más juntos y validar el comportamiento en hardware.

## Activación en simulación

Compilar el workspace con `--symlink-install`. Copiar
`src/salus_navigation/config/nav2_core_sim.yaml` a un YAML de prueba y, bajo
`global_costmap.global_costmap.ros__parameters`, añadir
`route_preference_layer` al final de `plugins` y definir:

```yaml
route_preference_layer:
  plugin: salus_navigation_costmap::RoutePreferenceLayer
  enabled: true
```

Pasar ese YAML a `sim_operational.launch.py` con
`nav2_params_file:=<ruta>` y usar `patrol_turn_profile:=r3`. Para Polo 52,
preparar el mundo georreferenciado con la librería privada de rutas y
seleccionar el waypoint 1 como datum y spawn. Los puntos GPS, costmaps
grabados y registros de simulación quedan fuera de Git. El bringup completo real habilita la capa por defecto. Ver [activación supervisada](../../runbooks/real-mvp.md#prueba-supervisada-de-preferencia-por-el-tramo-activo).

## Reincorporación tras un bucle y validación de llegada

El replay del 6 de diciembre reprodujo el retroceso de Smac hacia un objetivo
intermedio y la vuelta hacia una meta terminal a menos de un metro. El
ejecutor puede proponer la reincorporación de un checkpoint intermedio
automático al recibir un bloqueo por loop o giro en U. Requiere pose fresca
cerca del tramo de salida y reutiliza la cancelación, retención y validación
de bypass. Los checkpoints con acciones, roles especiales o yaw explícito
siguen protegidos. Si Nav2 informa éxito con pose vencida, el ejecutor espera
hasta dos segundos antes de pausar por falta de confirmación. Una pose fresca
fuera de tolerancia sigue el flujo de recuperación.

Para una vuelta local de PatrullaSencillaPolo, preparar el mundo con
`tools/prepare_georeferenced_patrol_sim.py --real-time-factor 2` y ejecutar
Gazebo en modo servidor. Medir el cociente de segundos simulados y reales
durante la vuelta. El factor solicitado es un objetivo de Gazebo y no un
cambio en el paso de física ni en los límites de velocidad del vehículo.

La primera corrida integral de Polo se bloqueó en el primer tramo de cinco
poses. El replay aislado encontró un bucle de 19,8 m hacia el punto de
arranque, que ya estaba bajo el Rover, cuando Smac recibió la tangente de
llegada de ese punto. Retirar solo ese objetivo del pedido conservó las cuatro
visitas pendientes y el plan superó el chequeo de maniobras. El ejecutor ahora
acredita un punto inicial automático con odometría fresca dentro de su
tolerancia antes del despacho y emite el evento de checkpoint alcanzado.

La repetición de cuatro poses con rumbo por desplazamiento también se
bloqueó. El primer plan se publicó con yaw global de 0°, mientras el spawn de
Gazebo tenía yaw de −118,6°. El replay Smac con inicio a 0° volvió a disparar
PLANNER_U_TURN. Para aislar el arranque del planificador, repetir con
`orientation_source:=external_heading`, que en simulación proporciona un
rumbo desde el reposo. La prueba con GNSS por desplazamiento sigue siendo
una prueba independiente de localización.

El fixture de rumbo externo usaba odometría relativa, que también reportaba
0° en reposo. Con la pose de referencia de Gazebo, el primer plan recibió
−118,6° y la prueba integral acotada salió del tramo inicial. Acreditó
cinco checkpoints en 47,7 segundos simulados y activó el tramo siguiente.
Esto valida el arranque con referencia absoluta simulada.

La vuelta acelerada se bloqueó en el checkpoint siguiente a los 17
acreditados. El ejecutor verificaba (313,22; −129,72) y la meta de Nav2
era (313,41; −129,17). La pose quedó a 2,56 m del primero, fuera de
la tolerancia de 2,5 m, mientras Nav2 declaró éxito repetidamente.
El despacho ahora reutiliza en Nav2 las coordenadas de mapa calculadas por
el ejecutor, igual que la verificación de llegada y el corredor de
preferencia. Las solicitudes GPS sin coordenadas preparadas siguen usando
fromLL. El cambio de servicio exige recompilar salus_interfaces y sus
consumidores juntos.

La vista previa de entrada publica ROUTE_ENTRY_PLAN_REJECTED para cada rumbo
rechazado y ROUTE_ENTRY_PAUSED al detenerse antes del despacho. Los eventos
quedan correlacionados por misión y tramo, también cuando el coordinador
posee la patrulla. Esto permite distinguir una vuelta rechazada por el guardia
de una vista previa sin plan o vencida sin aflojar sus condiciones.

### Alternativa de entrada hacia delante

Si todos los rumbos de entrada devuelven un bucle o giro en U, el
ejecutor puede pedir un único plan sin el primer checkpoint opcional.
Se aplica el filtro existente de posición y corredor. Se conservan los
puntos restantes, el objetivo final y las comprobaciones de maniobra y
de trayectoria. El punto omitido se registra como
`PLANNER_FORWARD_REJOIN` y no se acredita como alcanzado.

En Gazebo a 2×, con el coordinador de patrulla y rumbo absoluto simulado,
el tramo libre reprodujo tres rechazos `PLANNER_LOOP`. El candidato
alternativo permitió omitir el primer punto y acreditar los dos siguientes.
La prueba se limitó al tramo de entrada. La localización real y la vuelta
completa quedan fuera de esta verificación.

Con el corredor bloqueado en Gazebo, Smac rechazó los tres planes con
`PLANNER_ACTION_FAILED`. El ejecutor quedó en
`ROUTE_ENTRY_NO_ADMISSIBLE_PLAN` antes de despachar y sin acreditar puntos.
La suite de navegación pasó 421 pruebas.

### Medición de la trayectoria recorrida en la entrada

En la geometría reproducida, el primer checkpoint estaba unos 44° a la
izquierda del rumbo inicial, dentro del semiplano delantero. Una regla
basada en que el punto está detrás no se activa en este caso.

Se repitió el mismo tramo con `8aecd5a`, el coordinador, perfil `r3` y
rumbo absoluto simulado. La única diferencia de configuración fue
`route_preference_layer.enabled`. Se midió la posición central de
`/simulation/ground_truth` en los primeros 35 m de avance hacia el
objetivo del tramo, desde la primera publicación del controlador.

| Capa de preferencia | Distancia lateral máxima respecto de la recta al objetivo | Checkpoints alcanzados |
| --- | ---: | ---: |
| Activa | 2,00 m | 2 |
| Apagada | 1,29 m | 2 |

Las dos trazas cruzaron la recta. Esta prueba aísla el aporte de la capa
en esta entrada y deja pendiente verificar cualquier ajuste en tramos
paralelos. La preferencia sigue activa en los perfiles de producción.

Con la capa apagada y el corredor totalmente bloqueado, el ejecutor
quedó en `ROUTE_ENTRY_NO_ADMISSIBLE_PLAN` sin despachar un tramo.

### Distancia al trazado que usa la capa

Una segunda comparación registró `/route_executor/preference_path` y
`/simulation/ground_truth` con tiempo de simulación. Se usó el último
trazado publicado para cada pose y se tomó una muestra cada 0,2 m de avance
en los primeros 35 m. El datum y el punto de partida del mundo se alinearon
en el origen, con orientación de mapa de 0°.

Al despachar la reincorporación, la referencia empieza en el checkpoint
omitido, 4,7 m por delante longitudinalmente. El tramo entre ese punto y
el objetivo pasa aproximadamente a 1,4 m al lado de la posición inicial.
La distancia de salida al extremo del trazado es 4,92 m con las dos
configuraciones.

| Intervalo de avance | Distancia media con preferencia | Distancia media sin preferencia |
| --- | ---: | ---: |
| 0–35 m | 0,80 m | 1,06 m |
| 0–5 m | 3,01 m | 3,24 m |
| 5–15 m | 0,58 m | 1,02 m |
| 15–35 m | 0,35 m | 0,54 m |

En esta entrada la preferencia sí acerca el rover a los waypoints al
mismo tiempo que aumenta el alejamiento de la recta que une la pose
inicial con el objetivo. La próxima variante a contrastar es una
referencia de reincorporación que empalme el tramo de salida. Estos
resultados no justifican bajar globalmente el peso de la capa.

### Referencia de empalme en la reincorporación

En una copia experimental del ejecutor se cambió solo el trazado de
preferencia durante el primer tramo con `PLANNER_FORWARD_REJOIN`.
Se comparó un empalme recto desde la pose inicial con uno curvo que
arranca tangente al rumbo de Rover. Ambos se unieron al tramo original
12 m después del checkpoint omitido en esta geometría. Se dejó la
capa de preferencia activa con sus costos actuales. Las muestras del
empalme se publicaron como referencia, sin incorporarlas al pedido
de navegación como waypoints.

| Referencia | Excursión máxima respecto de la recta al objetivo | Excursión entre ambos lados | Distancia media al trazado original |
| --- | ---: | ---: | ---: |
| Actual | 2,28 m | 2,99 m | 0,80 m |
| Empalme recto | 1,61 m | 2,34 m | 0,74 m |
| Empalme curvo | 2,01 m | 2,65 m | 0,75 m |

Las métricas usan la posición física simulada, muestreada cada 0,2 m
de avance en los primeros 35 m. Las tres variantes acreditaron los dos
checkpoints siguientes. Los perfiles de producción quedan fuera del
experimento.

Con el corredor totalmente bloqueado, ambas variantes quedaron en pausa
sin despachar un tramo. Nav2 rechazó los candidatos originales, por lo que
el empalme experimental no llegó a activarse en este escenario.

En una segunda corrida del empalme recto, la excursión máxima fue 1,57 m
y la distancia media al trazado original fue 0,71 m. En esa repetición,
el ejecutor rechazó el primer éxito de Nav2 con
`candidate_invalid:terminal_pose_not_reached`. Un reintento acreditó el
checkpoint y permitió despachar el tramo siguiente. La comparación de
llegada y la prueba en tramos paralelos quedan pendientes antes de incorporar
el cambio al runtime.

### Verificación adicional de llegada y carriles paralelos

Se repitió la entrada original capturando además `/odometry/global`.
El ejecutor aceptó la llegada al primer objetivo en esa corrida. El rechazo
observado en la repetición anterior fue intermitente. El log anterior
confirma que Nav2 y el ejecutor usaban el mismo objetivo de mapa, pero no
conserva la pose que usó cada uno al evaluar la llegada. La causa exacta
del desacuerdo sigue sin confirmarse.

En una patrulla sintética con ida y vuelta separadas aproximadamente 4,1 m,
ninguna muestra de la huella entre 5 y 35 m de avance quedó más cerca del
carril de vuelta, tanto con la referencia actual como con el empalme recto.
Ambas configuraciones acreditaron el primer objetivo y detectaron
`PLANNER_LOOP` al planificar el tramo siguiente, que conecta la ida
con la vuelta. Este caso verifica la reincorporación, no la vuelta completa.

Nav2 Humble mide la llegada respecto del último punto del plan entregado
al controlador, mientras que el ejecutor verifica el waypoint de mapa.
En la corrida con desacuerdo, el extremo publicado del plan y el
waypoint distaban aproximadamente 0,10 m. Esa diferencia puede producir
un desacuerdo cerca del umbral común de 2,5 m. La medición posterior en
reposo situó a Rover dentro de ambos radios, por lo que la diferencia
entre las poses usadas al instante de llegada sigue por medir.
[Implementación del controlador de Nav2 Humble](https://github.com/ros-navigation/navigation2/blob/humble/nav2_controller/src/controller_server.cpp#L409-L425)

Se repitió con una separación de aproximadamente 1,8 m. Entre 5 y
35 m de avance, el empalme recto mantuvo el centro de Rover al menos
0,28 m del lado de ida respecto de la línea media aproximada. Con la
referencia actual, el centro rozó esa línea (mínimo de −0,01 m).
La distancia de la huella física al límite de carril no fue evaluada.
En ambas corridas se acreditó el primer objetivo, sin rechazo de llegada,
y reapareció el bucle al conectar con la vuelta.

### Vuelta completa a velocidad aumentada con interfaz gráfica

La patrulla Polo completó la vuelta y acreditó checkpoints de la segunda
en 871,2 s de reloj y 1536,4 s de simulación (1,76× efectivo). El empalme
recto estaba habilitado en la copia experimental del ejecutor. En la
primera vuelta no se registró `PLANNER_FORWARD_REJOIN`. La simulación
se detuvo mediante la cancelación de la patrulla durante la segunda vuelta.

En el log de la primera vuelta se agruparon 12 episodios de cambio de
consigna de dirección de al menos 10° en hasta 0,25 s de reloj, con
velocidad solicitada de al menos 0,6 m/s en ambas muestras. Ocho
coincidieron dentro de 0,2 s de reloj del inicio de un objetivo de Nav2.
El cambio mayor, 16,9°, ocurrió tras sustituir un plan durante el mismo
objetivo. Esta métrica describe consignas y abarca rectas y curvas.

En la segunda vuelta se capturaron 113,5 s simulados de posición real de
Gazebo en movimiento. La distancia al segmento más cercano de la
referencia completa de la misión tuvo mediana de 0,75 m, percentil 95
de 1,29 m y máximo de 1,51 m. Es una distancia al segmento más cercano
y puede subestimar el desvío respecto del carril asignado donde hay
ramales paralelos. La primera vuelta no tiene una traza continua de pose.

Cerca de los segundos simulados 2015 y 2019, Rover cambió el rumbo físico
8,2° y 9,0° en sentidos opuestos, con el mismo objetivo activo.
Se publicó un plan de Nav2 a los 2018,41 s entre los cambios. La
coincidencia identifica un intervalo para reproducir; la publicación
por sí sola no acredita la adopción del plan por el controlador.

### Primera investigación del cambio de dirección en recta

Para el episodio de los 2018,41 s se proyectó la misma pose física de
Rover sobre el plan publicado anterior y sobre el nuevo. A tres metros
de arco hacia delante, el punto comparable pasó de 0,29 m a 0,13 m a
la izquierda del eje de Rover. La tangente de ese punto cambió 5,6°.
La modificación del plan local es medible con el mismo objetivo activo,
pero su magnitud y el solo orden de publicación no explican por sí solos
los dos giros opuestos. Para la próxima reproducción registrar
`/controller_server/path_events` con ObservedRpp y correlacionar su
cabecera con el plan publicado, la consigna y la pose. Esto permite
separar la publicación de una propuesta de la adopción efectiva.

La inversión de la consigna ya había ocurrido antes de esa publicación.
Entre 2014 y 2015 s la velocidad angular solicitada fue negativa
(entre −0,29 y −0,22 rad/s). Entre 2017,75 y 2018,40 s ya era positiva
(entre +0,31 y +0,33 rad/s). El plan publicado a los 2018,41 s queda
descartado como disparador de la inversión de signo en este episodio.
El cambio de dirección previo bajo el mismo objetivo pasa a ser el
intervalo principal para revisar seguimiento y objetivo de anticipación.

### Integración del empalme

El empalme recto forma parte del ejecutor en la rama de trabajo y se
aplica cuando se habilita la vista previa de patrulla y ésta selecciona
la alternativa hacia delante. Las reglas de armado y despacho se
documentan junto a las de waypoints, orientación y horizonte en
[el README de navegación](../../../src/salus_navigation/README.md).
Con el código de la rama, el tramo corto en Gazebo produjo tres
`PLANNER_LOOP`, seleccionó `PLANNER_FORWARD_REJOIN` y acreditó los
dos puntos siguientes. Compiló `salus_navigation` y pasaron 424
pruebas de navegación en Humble.

### Geometría que precede a la inversión en recta

Se proyectó la huella física y el plan publicado a los 1985,51 s sobre
el tramo activo de preferencia 25–26 (índices de ruta expandida desde
cero). El tramo 25–26 mide 51,1 m y la continuación 26–27 gira sólo
0,54°. La presencia del tramo paralelo de vuelta explica por qué la
distancia al segmento más cercano de toda la misión subestimó este
desvío.

El plan publicado salió casi sobre el tramo de ida y se alejó hacia el
paralelo. A 40 m de avance sobre el eje, la separación era 3,02 m. En
los siguientes 8,7 m, el plan volvió a 0,24 m del eje cerca del punto
26, todavía intermedio dentro del chunk. Rover llegó a 3,85 m del eje
a los 2013 s. Entre 2013 y 2020 s se acercó hasta 0,46 m, mientras
el rumbo pasó de −1,8° a −37,5° y volvió a −1,4°. El rumbo de la
recta era −4,2°. La recuperación lateral ya estaba en curso antes de
que se publicara el plan siguiente a los 2018,41 s.

Una reconstrucción de Regulated Pure Pursuit con pose física y el
último plan publicado coincidió en el sentido del giro en 62 de 69
muestras con consigna de magnitud igual o superior a 0,04 rad/s. La
inversión reconstruida ocurrió unos 0,8 s más tarde que la orden
registrada y el error absoluto medio fue 0,20 rad/s. La traza carece
de la pose TF, la trayectoria adoptada y el punto de seguimiento
exactos por ciclo. Es evidencia de que la geometría permite producir
la corrección, con incertidumbre sobre el seguimiento exacto.

Hipótesis para reproducir en Gazebo: el plan prolonga un rumbo de
entrada unos 4° desalineado y vuelve demasiado tarde al carril de ida
para pasar por el punto intermedio 26. Repetir el tramo 25–26–27 con
idénticas metas, posición, mapa y perfil, variando sólo el rumbo
inicial entre el registrado y el alineado con la recta. Registrar el
plan adoptado y `/lookahead_point`, además de la referencia, odometría,
posición física y consigna. Comparar desvío respecto del tramo activo
y pico de corrección. Si la excursión persiste al alinear el rumbo,
aislar la orientación exigida en el punto 26 y el costmap.

### Prueba del rumbo inicial en el tramo 25–26–27

En Gazebo se trasladó al origen la geometría de la referencia grabada,
conservando sus ángulos, distancias y las dos metas 26 y 27. La prueba
envió ambas metas juntas vía `SetNavGoalLL`, con rumbos reconstruidos
a partir de las tangentes y el perfil `r3`. El tramo de preferencia se
publicó desde antes del despacho. La ejecución de la patrulla original
llegaba en movimiento; las tres variantes de este ensayo salieron en
reposo. El mundo libre y los parámetros fueron comunes a todas.

Se capturó `/simulation/ground_truth`, `/cmd_vel_final`,
`/lookahead_point` y `/controller_server/path_events`. Los primeros
planes adoptados se identificaron por la cabecera original de `/plan`.
El desvío se midió respecto del eje de ida 25–26.

| Rumbo de salida | Desvío máximo del primer plan adoptado | Desvío físico máximo | Mayor cambio de rumbo en 0,6 s en los últimos 15 m |
| --- | ---: | ---: | ---: |
| −9,72° registrado al publicarse el plan | 0,79 m | 0,75 m | 3,58° |
| −4,17° alineado con la recta | 0,76 m | 0,81 m | 4,66° |
| 0° aproximado en el avance original | 0,80 m | 0,79 m | 2,13° |

Las tres variantes completaron las metas en 54–55 s simulados. Variar
sólo el rumbo desde reposo no reprodujo la excursión original de 3,85 m
ni su corrección brusca. El siguiente contraste es un despacho en marcha
desde el chunk anterior, capturando la referencia y el costmap en cada
cambio de chunk para contrastarlos con el plan adoptado.

### Despacho con referencia anterior en el mapa de costos

Se reprodujo el tramo 25–26–27 con el mismo mundo libre, rumbos de
meta y perfil. Se usaron las referencias anterior y nueva grabadas
en la patrulla. En el ensayo en marcha, un objetivo previo llevó a
Rover hasta el empalme sin freno de llegada. Se comparó publicar la
referencia nueva antes del despacho con mantener la anterior durante
aproximadamente 1,1 s simulados después del despacho. En reposo se
repitió el contraste con pose y rumbo iniciales iguales.

Tres celdas sobre la recta nueva (a 8, 25 y 40 m) tenían costo 96 con
la referencia vieja y costo 0 con la nueva. La trayectoria adoptada se
correlacionó por cabecera con los eventos de ObservedRpp. Los desvíos
se miden respecto del mismo eje de ida.

| Despacho | Referencia en el costmap | Desvío máximo del primer plan adoptado | Desvío físico máximo | Pico angular pedido en los últimos 15 m |
| --- | --- | ---: | ---: | ---: |
| En marcha | Anterior | 2,95 m | 2,91 m | 0,486 rad/s |
| En marcha | Nueva | 0,77 m | 1,06 m | 0,085 rad/s |
| Desde reposo | Anterior | 3,29 m | 2,10 m hasta el aborto | Sin datos en esa ventana |
| Desde reposo | Nueva | 0,65 m | 0,61 m | 0,141 rad/s |

Las dos corridas en marcha completaron las metas. En el despacho
en marcha, las velocidades físicas iniciales fueron 1,33 y 1,57 m/s,
y los rumbos fueron −10,99° y −8,41°, respectivamente. El contraste
desde reposo verifica que el efecto sobre el primer plan también
ocurre con pose y rumbo iguales.

En la vuelta original se publicó la referencia nueva sólo 21 ms
simulados antes del plan. El mapa global en este perfil se actualiza
a 3 Hz. Se reprodujo el mecanismo, pero faltó el mapa consumido en
esa corrida para confirmar su estado exacto. El cambio propuesto es
condicionar el primer cálculo del tramo a una confirmación de que
la capa aplicó su referencia al mapa, con una espera acotada y el
comportamiento de bloqueo existente ante un vencimiento.

### Confirmación del costmap antes de despachar

La capa devuelve la referencia aplicada y el ejecutor verifica su
geometría y vigencia antes del primer plan. El costmap confirma al
terminar de escribir la capa en el mapa maestro. La espera máxima es
1,5 s monotónicos. Si falta la confirmación, la misión se pausa. La
composición real la habilita junto con la capa. La simulación requiere
`require_route_preference_ack:=true` con un YAML que cargue la capa.

Se compiló `salus_navigation_costmap`, `salus_navigation` y
`salus_bringup` en Humble. Pasaron 433 pruebas de navegación. Se
ejecutó sólo el tramo corto de una patrulla sintética de seis
waypoints. El código final activó el empalme, alcanzó los tres
checkpoints exigidos y despachó dos tramos tras esperar 0,145 s y
0,097 s reales. Los intervalos físicos simulados por debajo de
0,05 m/s fueron aproximadamente 0,15 s y 0,11 s, respectivamente.
La primera corrida de la implementación midió esperas de 0,188 s a
0,233 s y pausas de 0,32 s simulados. La corrida sin espera registró
una velocidad mínima de 0,12 m/s en el primer cambio y llegó al
límite de tiempo del ensayo antes de un segundo cambio comparable.
La variante sin confirmación disponible se pausó con
`ROUTE_PREFERENCE_ACK_TIMEOUT` antes del primer despacho.

El ensayo valida la admisión y el vencimiento. La continuidad de
movimiento entre tramos sigue pendiente de pulir y verificar. No se
ejecutó la patrulla completa de Polo ni hubo despliegue al rover.

### Notificación inmediata de llegada para continuar la ruta

El árbitro publica la telemetría terminal al recibir el éxito de
Nav2 cuando el objetivo tiene suprimido el freno normal de llegada.
Se conserva la publicación periódica de 5 Hz y el freno de los
objetivos que lo requieren. El cambio no altera la selección o el
tamaño de los tramos ni los cálculos del planificador.

Se hizo una comparación A/B en la patrulla sintética de seis
waypoints, deteniendo ambos ensayos al acreditar tres checkpoints.
En los dos cambios observados por condición, el tiempo de reloj
entre el éxito de Nav2 y el inicio del siguiente objetivo, descontada
la espera de confirmación del costmap, bajó de 155/194 ms a 47/37 ms.
La espera de confirmación cambió de 215/23 ms a 301/273 ms entre las
corridas. El hueco total fue 370/217 ms frente a 348/310 ms y hubo
velocidad cero en los cuatro cambios. La notificación adelanta la
transición, pero no elimina la microparada y el tiempo total depende
de la fase del ciclo del costmap. Pasaron 434 pruebas de navegación.

### Agrupación experimental de puntos de paso en recta

La extensión de `adaptive_dense` para puntos espaciados se limita al
horizonte actual de 60 m y al presupuesto de poses. Exige avance
ordenado, menos de 35 cm de separación del eje y un ángulo por
segmento de unos 8° como máximo. Se mantienen los límites de
checkpoints con acciones, roles especiales o rumbo explícito.
Se ofrece como opción de simulación `adaptive_dense_sparse_straight`,
apagada por defecto.

En una recta de cuatro puntos separados 24 m, ambas configuraciones
acreditaron cuatro checkpoints en dos despachos. La agrupación movió
la única transición intermedia del segundo al tercer punto. En el
segundo, la velocidad mínima subió de 0 a 1,57 m/s. El desvío lateral
máximo medido fue 0,64 m con la referencia y 0,22 m con la agrupación.

En la recta de cinco puntos separados 22 m, la referencia hizo
tres despachos sin reintentos. La agrupación hizo dos tramos lógicos.
La primera corrida necesitó volver a despachar el segundo tras un
`NAV_ABORTED`: el controlador informó que el plan transformado
tenía cero poses. En una repetición aislada completó los cinco
checkpoints en dos despachos, sin abortos, y pasó por el segundo
a más de 1,59 m/s. Se registraron los planes adoptados y el
desvío máximo fue 0,21 m, frente a 0,22 m con la referencia.
El fallo de transición de la primera corrida sigue sin causa aislada.

Compilaron `salus_navigation` y `salus_bringup` y pasaron 439 pruebas
de navegación. La patrulla completa de Polo queda fuera del ensayo.

### Prototipo de traspaso anticipado en recta

El observador de Gazebo `tools/experiments/continuous_straight_handoff.py`
pide un plan por tramo, valida el candidato con `/path_health/evaluate`
y prueba el reemplazo de `FollowPath` mientras el primer objetivo
sigue activo. Usa un corredor común recto de 34 m, con unión nominal
a 15 m. El traspaso se inicia cerca de 11 m, después de solicitar el
segundo plan a los 8 m. La prueba bloqueada usa una zona de exclusión
proyectada, con `source_topic: /handoff_experiment/keepout` en las capas
vectoriales del costmap del ensayo. Ejecutar únicamente en Gazebo
aislado, con el ejecutor de rutas y el coordinador apagados.

| Ensayo | Solicitudes al planificador | Velocidad mínima en la transición | Desvío lateral máximo |
| --- | ---: | ---: | ---: |
| Secuencial con 0,45 s simulados de espera modelada | 2 | 0,00 m/s | 0,18 m |
| Traspaso anticipado | 2 | 1,60 m/s | 0,43 m |
| Segundo objetivo en exclusión | 2 | Se detuvo a 13,01 m del origen | — |

En la prueba secuencial sin espera modelada el mínimo fue 1,56 m/s.
Con traspaso Nav2 registró la adopción de un nuevo plan en la acción
de control y el pico de velocidad angular cerca de la unión fue
0,047 rad/s. Al rechazar el segundo plan en el ensayo bloqueado,
el controlador terminó el primero con su tolerancia habitual y
Rover se detuvo antes de la zona.

Este prototipo prueba el traspaso de trayectorias, sin coordinación de
misiones ni crédito de checkpoints. El retardo secuencial es inyectado.
Queda por validar que la versión integrada acredite el punto de unión,
descarte planes caducados y preserve el corredor actual en cambios no
rectos. Con sólo dos llamadas por ensayo se compara cantidad de
planificación; no se midió CPU ni carga en Jetson.

### Curva suave y bloqueo posterior a la planificación

Se verificó en la Jetson `c7e4f66` el modo `adaptive_dense`, el
horizonte de agrupación de 60 m, la velocidad de 1,6 m/s y el radio
mínimo de 3 m. El ensayo de 34 m usó el YAML de Nav2 real, perfil r3
y preferencia activa, con reloj Gazebo, rumbo absoluto simulado y
tópico de exclusiones aislado. Sigue siendo un ensayo de FollowPath
directo. Los parámetros de armado de patrulla se verificaron en campo
pero el prototipo no los ejercita.

| Curva corta | Velocidad mínima en la unión | Desvío lateral máximo | Solicitudes de plan |
| --- | ---: | ---: | ---: |
| Secuencial, con espera modelada | 0,00 m/s | 0,47 m | 2 |
| Anticipado | 1,59 m/s | 0,34 m | 2 |

En el traspaso anticipado, el centro pasó a 0,04 m de la unión. Es
evidencia geométrica, sin acreditar un waypoint en el ejecutor real.
Con exclusión introducida después de preparar el segundo plan, la
revalidación rechazó ese plan. El primer ensayo bloqueado expuso que
`path_health` publica el rechazo del candidato en el tópico que
consume el árbitro. El controlador del primer tramo abortó por falta
de progreso. Para integrar el traspaso, el rechazo de un candidato
anticipado debe descartar esa propuesta sin sustituir el estado de
seguridad del plan activo. La protección del plan activo debe seguir
evaluándolo. La vuelta completa se reserva para el flujo integrado.

En la repetición aislada del bloqueo tardío, Rover se detuvo en
11,39 m, antes de la unión de 15 m. El resultado del primer objetivo
fue `ABORTED` por falta de progreso y no hubo traspaso.

### Validación aislada de la trayectoria futura

Se agregó `/path_health/preview` con el mismo tipo de servicio. La
consulta devuelve el resultado de geometría, maniobra y costmap sin
publicar al árbitro ni modificar el estado de la maniobra activa.
Se mantuvo el endpoint existente para la admisión y vigilancia de
trayectorias activas. Pasaron 440 pruebas de navegación.

En Gazebo, con la configuración de Nav2 real adaptada al reloj simulado,
el traspaso libre mantuvo 1,59 m/s y pasó a 0,04 m de la unión. Al agregar
la exclusión después de calcular el plan futuro, la consulta lo rechazó
por `clearance_degraded`. El primer objetivo terminó con éxito y Rover
se detuvo a 13,00 m, dentro de la tolerancia de la meta de 15 m. Hubo
dos solicitudes de planificación por ensayo.
Con la exclusión invadiendo también el tramo activo, el controlador
detectó colisión por delante y abortó antes del traspaso. Rover quedó
detenido a 9,09 m, antes de la exclusión que empezaba a 12 m.
El prototipo sigue usando FollowPath directo. Queda integrar la
coordinación y acreditación de checkpoints antes de correr Polo completo.

### Traspaso con acreditación de checkpoints

`tools/experiments/patrol_handoff_executor.py` es un adaptador de Gazebo
que se probó primero con rutas abiertas. Usa los servicios, armado de chunks, proyección,
acreditación de checkpoints y publicación de preferencia del ejecutor.
Su transporte experimental usa las acciones de Nav2 directamente. Se
ejecutó en un contenedor sin red externa, con el ejecutor habitual
desactivado, `use_sim_time=true` y `require_route_preference_ack=true`.
Se usó el YAML real de Nav2, perfil r3 y los parámetros de ruta de
35 m de espaciado, 120 m de horizonte de despacho y cinco poses en la
solicitud. La geometría corta tuvo cuatro checkpoints, separados 24 m
en el eje longitudinal, con desplazamientos laterales de 0, 0, 2,5 y 6 m.

El adaptador solicita el plan futuro una sola vez cuando faltan hasta
8 m para el terminal. Lo revalida en el endpoint aislado cerca de la
unión y mantiene la pose de unión en el pedido de planificación.
Acredita el checkpoint al entrar en su radio con odometría fresca.
El caso libre completó los cuatro puntos en orden, con un único crédito
del punto de unión, dos solicitudes de plan y un mínimo de 1,59 m/s
en la transición. Nav2 confirmó haber adoptado la otra trayectoria.

Al bloquear sólo el tramo futuro después de la preparación, se descartó
el plan por falta de espacio, se acreditaron los dos primeros puntos y
Rover se detuvo a x=30,44 m, antes de la exclusión en x=38 m.
Al invadir también el tramo activo, se acreditó sólo el primer punto y
Rover se detuvo a x=27,21 m, antes de la exclusión en x=30 m. En ambos
casos hubo dos solicitudes de plan y ningún traspaso.

El adaptador es deliberadamente independiente del arranque real.
Estos ensayos cubren el ejecutor de rutas y no el coordinador de bucles
ni la autoridad de transferencia del servidor de comandos de producción.
La vuelta completa y el ensayo de expiración con retardo inyectado
quedan pendientes.

### Circuito corto con coordinador y validación tardía

Se envió un circuito de siete puntos al servicio normal de patrulla en
Gazebo, con el adaptador experimental como ejecutor. En el primer empalme
la velocidad medida por Gazebo se mantuvo entre 1,597 y 1,608 m/s durante
los dos segundos centrados en el traspaso. Los créditos llegaron en orden
y el punto de unión se acreditó una sola vez.

Más adelante Nav2 declaró alcanzado el terminal en (80, 6) m, pero el
ejecutor no pudo acreditarlo por distancia. El circuito se pausó con
tres puntos acreditados y `candidate_invalid:terminal_pose_not_reached`.
Ese fallo fue posterior al empalme medido. Queda por comparar la pose del
localizador al instante del éxito con la pose usada por Nav2, y verificar
la diferencia entre el final de la trayectoria entregada y el waypoint.
Se pospuso la patrulla completa de Polo por este resultado.

El plan futuro tiene un plazo de 3 s de reloj monotónico y se descarta
también si el tramo activo termina primero. El parámetro experimental
`sim_future_validation_delay_s` es un número en segundos de reloj
monotónico, de 0 a 15, con valor predeterminado de 0. Retrasa el consumo
del resultado de validación futura sin dormir el ejecutor. Con 10 s de
demora, el tramo activo terminó primero, se registró el descarte sin
traspaso y Rover se detuvo en x=30,31 m con dos créditos. Esta corrida
ejercitó el descarte al terminar el tramo, antes del plazo monotónico.

### Arranque de Polo Sencilla

Se comparó la misma misión de 51 waypoints con el ejecutor habitual y el
adaptador experimental, con el perfil real de Nav2 en Gazebo. El arranque
original quedó sobre dos segmentos posibles. Para comparar los ejecutores
se desplazó el inicio simulado 4 m hacia delante manteniendo el rumbo.

El ejecutor habitual acreditó el primer waypoint. El adaptador se pausó
antes de acreditarlo cuando consultaba la salud del plan activo sin las
metas del tramo. Pasar esas metas al evaluador permitió acreditar el
primer waypoint. Después, el detector emitió
`maneuver:WAITING_REPLAN:PLANNER_U_TURN` y el adaptador se pausó.
La pausa ahora registra el motivo del evaluador. Queda comprobar cómo
resuelve esa geometría el flujo habitual, que sí dispone de replanificación.

En la comparación visible, el plan inicial del adaptador pasó a menos
de 0,14 m de los cinco puntos del primer tramo. Antes de acreditar
ninguno, solicitó un plan futuro porque el terminal estaba cerca del
arranque. Ese plan dibujó el giro en U y quedó hasta 19,23 m de los puntos
del tramo activo. El validador lo descartó antes de enviarlo al controlador.
Ahora la anticipación exige haber acreditado en orden los checkpoints
intermedios del tramo activo. La repetición eliminó el pedido prematuro,
pero el plan activo aún disparó el mismo aviso tras el primer crédito.

La reproducción con la trayectoria y la pose del aviso en RViz mostró
que el detector clasificaba el tramo como `PLANNER_U_TURN` al incluir
el primer waypoint ya acreditado. Con la misma geometría y sólo las metas
pendientes, el aviso desapareció. El adaptador ahora recorta el prefijo
acreditado al validar el plan activo, usando el identificador de misión y
la ocurrencia del waypoint por vuelta. La planificación y la protección
contra maniobras conservan sus respectivas validaciones.

### Comparación visible con el ejecutor habitual

La referencia de Polo Sencilla en RViz usó `integration_sim.launch.py`
con `launch_routes:=true`. Ejecutó el `RouteExecutorNode` habitual del
árbol de trabajo de la rama, con `adaptive_dense`, perfil de giro r3,
preferencia de ruta con confirmación y el YAML real de Nav2 adaptado a
simulación. Usa el despacho habitual mediante el servidor de comandos y
el árbol de comportamiento de Nav2. El otro lanzamiento desactiva ese
ejecutor e inicia `tools/experiments/patrol_handoff_executor.py` con
`FollowPath` directo para probar el traspaso anticipado.

Ambas corridas visibles usaron los mismos 51 waypoints y arrancaron 4 m
más adelante para evitar la ambigüedad de selección entre dos tramos
junto al inicio. La referencia recuperó el avance tras un desacuerdo de
distancia al terminal y se cerró por pedido del operador con 20 puntos
acreditados. En la repetición experimental con `15f830c`, Rover pasó el
punto del falso aviso de giro en U y acreditó al menos seis puntos.
La vuelta completa con el traspaso anticipado sigue en evaluación.

### Reintento habitual después de un traspaso

Antes del cambio, el desacuerdo de llegada en el waypoint 14 dejó a
Rover con 13 créditos. El adaptador experimental rechazaba el despacho
de recuperación que exige una trayectoria validada. Ahora entrega ese
reintento al ejecutor habitual y cancela su trabajo especulativo, sin
cambiar la tolerancia de 2,5 m.

En una corrida focalizada de Polo, con el punto de partida simulado
movido a la recta anterior al waypoint 12, se confirmó el traspaso en
el waypoint 12. Se reprodujo el desacuerdo de llegada al waypoint 14.
El ejecutor habitual validó el reintento, acreditó ese waypoint y
despachó el tramo siguiente. Las 133 pruebas focalizadas de dominio,
correlación de metas y recuperación pasaron. Luego se relanzó la
patrulla completa desde el arranque usado en la comparación visible.

### Medición de llegada al waypoint 14

En una corrida aislada de Gazebo, iniciada en la recta previa al
waypoint 12, se reprodujo el desacuerdo de llegada al waypoint 14.
Al recibir el éxito de FollowPath, la pose global tenía 60 ms de
antigüedad. Con esa misma pose en `map`, la distancia al waypoint
era 2,529 m y al último punto de la trayectoria era 2,469 m. La
separación entre ambas referencias en la reproducción previa era
0,072 m. La diferencia de objetivo alcanza para explicar el desacuerdo
en esta muestra, incluso antes de comparar transformaciones.

Con la pose más reciente en `odom`, el diagnóstico midió 2,416 m al
final del plan transformado con la TF más reciente y 2,188 m usando la
TF a la fecha del plan. Son mediciones del adaptador al recibir el
resultado, no valores internos del ciclo exacto de Nav2. Para evaluar
una corrección, conservar el radio de 2,5 m, alinear la meta terminal
realmente utilizada por el controlador con el waypoint y verificar el
uso de TF en el chequeo de llegada con una marca temporal coherente.

En la vuelta completa se observó un segundo efecto del desacuerdo
en el waypoint 14. Al despachar el reintento, la pose global registrada
ya estaba a 1,947 m del waypoint original. El plan de reintento dibujó
un círculo de aproximadamente 21 m para volver a ese mismo punto con
el rumbo pedido. El detector terminó en `PLANNER_LOOP` y Rover
permaneció inmóvil durante el reintento. La vuelta quedó con 13 créditos.

Para corregir este caso, probar primero una confirmación terminal
acotada con pose global fresca y el waypoint original antes de pedir
otro plan. Mantener el radio y los requisitos de llegada vigentes.
El objetivo terminal y la referencia temporal de Nav2 siguen siendo
una segunda línea de corrección si persiste el desacuerdo.

El ejecutor vuelve a comprobar el waypoint original antes de despachar
un reintento por `terminal_pose_not_reached`. Sólo puede acreditarlo
con una muestra global fresca y posterior a la que se usó al rechazar
la llegada del mismo tramo. La comprobación conserva el radio de
2,5 m. Una muestra repetida, vencida o fuera del radio mantiene el
reintento validado.

En la prueba focalizada se reprodujo el desacuerdo tras el empalme del
waypoint 12. Al éxito de FollowPath, la pose global daba 2,608 m al
waypoint 14. Antes de reintentar, una muestra posterior permitió
acreditarlo por `recovery_geometry`. Se despachó directamente el
tramo siguiente, sin solicitar el retorno al waypoint 14. Pasaron las
137 pruebas focalizadas. En la suite de navegación pasaron 443 pruebas.
El smoke de arranque real en PC quedó bloqueado por la ausencia del
plugin `salus_navigation_bt::ObservedRpp` en el entorno utilizado.

La confirmación previa al reintento admite hasta 3 m sólo para un
checkpoint normal de la vuelta de patrulla, sin acción ni rumbo
explícito. Requiere éxito previo de Nav2 y una pose global posterior
y fresca del mismo tramo. Al usar el margen por encima de 2,5 m se
emite `ROUTE_TERMINAL_RECOVERY_MARGIN_USED` con el punto y la distancia.
HOME, los recorridos finitos y los puntos con acción o rumbo explícito
conservan 2,5 m. Pasaron 142 pruebas focalizadas, incluidas las de
límite, vigencia de la pose y elegibilidad.

En la vuelta completa con el margen de 3 m, otra discrepancia de
llegada en recta dejó 9,345 s simulados entre el aviso de recuperación
y la confirmación. El temporizador ordinario de 5 s se mide con reloj
monotónico, mientras Gazebo avanzaba aproximadamente al doble.
La misma vuelta luego quedó en 28 créditos por un caso diferente:
la revalidación descartó un empalme futuro por `PLANNER_U_TURN` y el
adaptador pausó al terminar el tramo activo.

El ejecutor ahora puede confirmar la llegada con una muestra posterior
antes de que venza la espera de reintento. Sólo toma este camino cuando
la salud del plan y la frescura de datos lo permiten y no hay parada
por colisión. Si la evidencia no alcanza, conserva la espera y el
reintento validado. En la prueba focalizada del waypoint 14, la primera
pose dio 2,506 m y la acreditación se produjo 0,105 s simulados después
del éxito de FollowPath, sin entrar en espera de recuperación. Pasaron
142 pruebas focalizadas.

La reproducción del plan grabado al llegar al waypoint 28 confirmó el
falso positivo de revalidación. La primera validación recibió la unión
y los waypoints ordenados del tramo siguiente. La segunda recibió sólo
el terminal, así que interpretó el retorno de la ruta como un giro en U
no pedido. Con la misma trayectoria y el mismo rumbo medido, el detector
rechaza con sólo el terminal y acepta con las metas ordenadas. El
adaptador conserva las metas originales para ambas validaciones.

En la vuelta reiniciada con `1e3db7f`, los primeros cinco traspasos
confirmados mantuvieron al menos 1,56 m/s en la ventana de un segundo
a cada lado del cambio. En el registro hasta el segundo 635,67 de
Gazebo hubo siete episodios de marcha casi nula después del arranque.
Se midió desde la primera muestra de velocidad de hasta 0,05 m/s
hasta volver a superar 0,25 m/s, contando episodios de al menos
0,12 s. Duraron entre 0,13 y 0,55 s y coincidieron con el despacho
secuencial del siguiente tramo. Hubo dos discrepancias de llegada,
resueltas con `ROUTE_TERMINAL_CONFIRMED_BEFORE_RETRY` sin la espera
ordinaria. El plan del waypoint 28 todavía no se había alcanzado
al tomar este corte.

### Diseño pendiente para llegada y continuidad

La vuelta experimental pasó el empalme del waypoint 28 y seguía activa
con 41 de 51 puntos al corte de la investigación. El PR de llegada se
preparó desde main y contiene la confirmación rápida y el margen de
recuperación. Las siguientes propuestas son experimentos separados.

**Llegada.** Nav2 Humble compara su pose con el último punto del plan,
transformado al marco del costmap local. El ejecutor compara su pose
global con el waypoint original. Registrar el objetivo original y el
final efectivo, las poses comparadas, sus marcos y marcas temporales,
y la decisión del controlador en el ciclo exacto de llegada. Correlacionar
con la secuencia del plan y el intento. Comparar en el waypoint 14 y en
la recta. Si basta alinear la referencia temporal, conservar el
comprobador de Nav2. Si persiste el desacuerdo por objetivos distintos,
probar un criterio de llegada específico de patrulla con el waypoint
solicitado como referencia, correlacionado con el objetivo activo.
Validar que la ruta pueda entrar al radio de 2,5 m del waypoint antes
de entregarla. Evitar desplazar artificialmente el final del plan o
aumentar globalmente la tolerancia. Mantener la confirmación rápida del
ejecutor como protección ante la latencia de muestras.

**Continuidad.** El despacho habitual de una meta nueva cancela la
anterior y espera su terminal si todavía está activa. Adelantar sólo
esa llamada no conserva FollowPath. Comparar primero precálculo y
confirmación de preferencia en segundo plano, con un candidato pendiente
y costo medido. Luego probar que el árbol de navegación adopte la
trayectoria revalidada dentro de la misma ejecución de FollowPath.
Conservar las metas ordenadas, el horizonte actual, la acreditación del
checkpoint al cruzarlo y el despacho habitual si la preparación caduca,
hay un bloqueo o la adopción no llega a tiempo. Invalidar el candidato
si cambia la misión, el tramo o el estado relevante del mapa. Mantener
la autoridad del servidor de comandos y la recuperación habitual.

Para comparar, medir confirmación de referencia y validación del
costmap por separado, tiempo de planificación, demora hasta la adopción,
velocidad mínima, tiempo con velocidad cero, carga del planificador y
créditos de waypoint. Usar un recto, una curva de Polo y un bloqueo tardío
antes de gastar otra vuelta completa. La configuración real y el árbol
habitual deben permanecer como línea base de las pruebas.

### Comparación de criterio de llegada en el controlador

Se cerró la corrida visible tras confirmar el primer crédito de la
segunda vuelta. En dos corridas cortas separadas del waypoint 12 al 14
se probó un comprobador instrumentado de Gazebo. Ambos casos conservaron
2,5 m. La referencia usó el criterio nativo de Nav2 y el prototipo
comparó la pose del controlador, transformada a `map`, con el
waypoint original 14. Esta referencia se fijó en la configuración del
experimento y no forma parte del runtime del Rover.

En el ciclo que declaró éxito, el caso nativo midió 2,345 m hasta el
extremo que recibió el controlador y 2,756 m hasta el waypoint original
desde la misma pose del controlador. Al recibir el resultado, el
ejecutor midió 2,494 m hasta el waypoint y lo acreditó. En el caso con
el waypoint original, el controlador midió 2,382 m al declarar éxito
y el ejecutor midió 2,349 m al recibirlo. Ambas corridas acreditaron el
punto sin reintento. La comparación demuestra que el criterio nativo
puede dar por finalizado el movimiento fuera del radio del waypoint
original y que la referencia experimental evitó esa condición en esta
corrida. Las corridas independientes no prueban que desaparezcan todas
las diferencias de pose o de instante.

Para generalizar, asociar la meta original con el plan activo, en vez
de inferir identidad por cercanía. Validar la transformación y su
vigencia, probar el caso en recta y conservar la confirmación fresca
del ejecutor. El prototipo no cambió el despacho entre tramos.

### Vuelta completa con referencia asociada al plan

El experimento `tools/experiments/arrival_reference` elimina la
coordenada fija del waypoint 14. El evaluador publica la meta terminal
original de cada trayectoria candidata aprobada con la marca de
esa trayectoria. El controlador registra la marca del plan adoptado y
el comprobador sólo admite la referencia correspondiente. Usa una pose
TF reciente de Rover en map y el mismo radio de 2,5 m. La caché guarda
hasta ocho referencias y el comprobador no acredita un objetivo sin
asociación. Sólo se cargó el plugin en Gazebo. La prueba usa el
despacho habitual entre tramos y los 51 puntos de Polo.

La prueba completa se inició en RViz con el mismo punto de partida
simulado de las corridas comparativas. La primera llegada instrumentada
dio 2,493 m al waypoint original y 2,519 m al extremo que recibió el
controlador, con una pose de 42 ms de antigüedad. El cierre de la vuelta
y la idoneidad de esta asociación para el runtime real siguen pendientes.

### Acreditación con la medición del controlador

La llegada en el waypoint 7 de la vuelta con referencia común confirmó
que dos estimaciones de pose todavía podían discrepar. En el
experimento siguiente, el controlador publica la adopción del plan y
la pose TF exacta usada al declarar llegada. El ejecutor acepta esa
evidencia sólo tras recibir el éxito correlacionado de Nav2, con una
marca de plan posterior al despacho, del plan adoptado, con el mismo
waypoint y con una muestra de hasta 0,5 s dentro del radio normal. La
evidencia se consume una sola vez. Si no es aceptable, aplica la
verificación habitual con odometría global. La lógica se mantiene
aislada en el overlay de Gazebo.

En dos corridas cortas con el ejecutor habitual, los waypoints 7 y 14
se acreditaron con la misma medición del controlador, a 2,4530 m y
2,4787 m respectivamente. No hubo espera de recuperación en esas
llegadas. También se verificaron rechazos por plan ajeno, pose vencida,
meta incorrecta, pose fuera del radio, colisión y reutilización.
No se modificó el despacho secuencial de tramos. Queda probar una
vuelta completa con esta versión y definir mensajes y correlación
de objetivo para el runtime real.

En la vuelta completa con medición compartida, el primer corte de
análisis a 410,235 s de Gazebo registró siete llegadas terminales
confirmadas con evidencia compartida y ninguna entrada en espera
de recuperación. Después de excluir el arranque se observaron seis
detenciones de 0,168 a 0,588 s siguiendo la métrica de 0,05 a 0,25
m/s. Coincidieron con los despachos posteriores a los waypoints 5,
7, 9, 10, 11 y 14. En los puntos 7 y 14 duraron 0,294 y 0,441 s,
respectivamente. La evidencia compartida se recibió antes de estas
detenciones. Los tramos se despacharon en modo secuencial.

Al cerrar manualmente la vuelta con evidencia compartida, se habían
acreditado 43 de 51 puntos y Rover seguía en movimiento hacia el
siguiente a 1,60 m/s. El último estado aún era ACTIVE. El controlador
publicó 27 confirmaciones terminales y las 27 se correlacionaron y
acreditaron en el ejecutor. No hubo espera de recuperación, aviso de
intervención ni falta de referencia de plan en esta corrida.
Se midieron 22 detenciones de 0,126 a 0,588 s simulados, con mediana
de 0,305 s. Todas coincidieron con el despacho secuencial siguiente.
Quedaron ocho puntos y el cierre de vuelta sin ensayar en esa corrida.
Se observaron avisos de saturación de dirección, independientes de
la confirmación de llegada.

El PR #370 sobre main actualizado contiene la confirmación rápida y el
margen de recuperación. El build y las verificaciones de seguridad,
integración y navegación canónica pasaron para su SHA 050d35b.
El experimento con medición compartida permanece en Gazebo. Para su
integración futura queda probar el resto de la vuelta y el cierre, y
reemplazar el transporte diagnóstico del prototipo por evidencia
correlacionada con la ejecución real de la meta y del plan.
