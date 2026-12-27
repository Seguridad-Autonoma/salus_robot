# Polo — autorización final de salteo y pruebas de interrupción

## Límite de autoridad

La notificación COLLISION_HOLD_RELEASED es posterior a la primera orden del
servidor de comandos. El ejecutor de rutas no puede usarla como autorización
previa. Para el salteo anticipado se crea una retención distinta con un
identificador aleatorio. Solo el objetivo siguiente de esa generación admite
un permiso con ese identificador. El ejecutor lo renueva a 40 Hz mientras la
misión y los datos permiten liberar. Un permiso vence como máximo en 100 ms,
acotado también por la vigencia de la pose, mapa, entradas y transición.
El servidor verifica el plazo ROS y la edad local monotónica, exige los demás
controles de rearranque y consume la autorización una sola vez. Las órdenes
de parada no necesitan permiso. La cancelación, sustitución y pausa revocan
la autorización. Hay latencia de transporte entre nodos, por lo que no se
presupone revocación instantánea.

La comparación final de curvatura mantiene la tolerancia de 1e-6. Al
completarse la comprobación de arco, un temporizador de 10 ms puede consumir
la última consigna segura del mismo ciclo si llegó después de la solicitud
y hace menos de 50 ms. Se comprueban odometría, monitor, escaneo, objetivo
y arco igual que al recibir una nueva consigna. Se mantiene el freno si
el control de seguridad aún limita el arranque por debajo de 1,2 m/s.
El ejecutor vuelve a comprobar los datos antes de acreditar la omisión.

## Espera de la preferencia

En el ensayo reducido previo al ajuste, en polo-normal.noiXGu, la solicitud
DirectCandidate comenzó en 14,154 s ROS. Nav2 canceló la acción pero la
búsqueda falló unos 6,18 s de pared después de iniciarse. Entre mapas
observados a 13,182 y 23,373 s en otra corrida también hubo una interrupción.
En la corrida del timeout los mapas consecutivos relevantes fueron 14,088 y
19,713 s ROS. Esto muestra la coincidencia temporal, sin probar qué mutex
o proceso causó la interrupción.

La transición comienza al confirmar ocupación, sin esperar el próximo tick
de recuperación. Si transcurren 1,5 s sin ACK ni mapa posterior al despacho,
se permite un solo nuevo intento bajo retención, después de recibir mapa y
evidencia vigentes. Se conserva el plazo absoluto de 20 s de validación y
el de 1,5 s de cada ACK. La falta de pose o TF impide el despacho. Un ACK
sin coincidencia no permite liberar. La prueba unitaria comprueba que la
segunda expiración pausa. Esta recuperación requiere más cobertura en Gazebo.

## Gazebo aislado en PC, 14 de diciembre

Las corridas reducidas usan cinco puntos y una caja insertada en Gazebo tras
el despacho. La posición global se reenvía por un tópico intermedio solo
para el ejecutor de ruta. Los registros temporales locales están en /tmp.
Los índices 1, 2 y 3 del tramo corresponden a WP22, WP23 y WP24.

* polo-normal.yOOMKh. Confirmación e inicio en 18,573 s ROS. Liberación en
  21,561 s. El ejecutor midió 3,152 s monotónicos. Conservó el rumbo
  −4,357° del sucesor, omitió el índice 1 y alcanzó 2 y 3 a 43,110 y
  75,636 s ROS. Los registros señalan espera de validación, odometría o
  movimiento y vencimiento del arco. La meta de 2 s no está demostrada.
* polo-lost.hHZMRu. Se interrumpió el reenvío de pose al iniciar el cambio a
  14,352 s ROS. A 14,850 s se rechazó por WAYPOINT_BYPASS_STALE_INPUTS,
  sin liberar ni acreditar. El controlador indicó freno completo. Es
  pérdida de pose en el consumidor, no una caída de todo el EKF.
* polo-replace.Txt7FI. Se solicitó otra misión al comenzar la transición en
  36,045 s ROS. ROUTE_LOOP_REPLACED llegó en 36,402 s. El conteo cambió
  de cinco a tres puntos sin aceptación ni crédito de la candidata anterior.
  Este caso verifica invalidación, no finalización de la misión nueva.
* Las dos primeras pruebas preceden al envío explícito de revocación
  adicional. La última lo incluye. Los casos de permiso vencido, revocado,
  de generación ajena y orden segura incompatible se prueban en
  test_waypoint_permit.py.

La nueva corrida integral utiliza los 51 puntos desde el anclaje del tramo,
las tres cajas habituales y una caja adicional en el giro. Directorio
polo-supervision-full.hXwWf8. Se reinició únicamente el cliente de envío
tras un timeout inicial de get_state. No contar como vuelta aprobada hasta
revisar los créditos y bloqueos. Sin despliegue en hardware. El perfil
real de aquel ensayo mantenía desactivado el salteo anticipado por defecto.
El [perfil actual](../../runbooks/real-mvp.md#continuidad-d-en-el-robot)
lo habilita salvo desactivación explícita.

## Comprobación antes del despacho inicial (14/12/2026)

En patrulla circular con salto anticipado, si el mapa reciente ya muestra
ocupación letal de un checkpoint elegible, demorar el envío original hasta
confirmar con mapas distintos separados por al menos un segundo ROS. Una
huella libre permite retomar el objetivo original. Sin evidencia inicial
vigente o al agotar tres segundos sin poder iniciar la validación, se usa
el flujo normal de Nav2. El salto solo se acredita tras validar el sucesor.

Ensayo aislado en Gazebo desde el giro de Polo, misma caja WP22 y perfil
R3. Desde CHECKPOINT_PRECHECK del índice 20, primer objetivo Nav2 al
sucesor a 0,84 s, DirectCandidate aceptado a 1,10 s, ROUTE_CHECKPOINT_SKIPPED
a 2,16 s y desplazamiento superior a 10 cm a 2,45 s (tiempo de pared,
ground truth muestreado cada ~60 ms). Cero solicitudes al punto ocupado.
Una corrida, sin validación en hardware.

### Llegada en marcha desde el tramo anterior

En la vuelta completa previa, al acreditar el índice 19 se despacharon
dos poses sin CHECKPOINT_PRECHECK. Hubo ocho búsquedas fallidas antes de
confirmar el índice 20. No se guardó la edad ni el contenido del mapa de
ese instante. Una repetición instrumentada de la versión anterior sí
detectó la ocupación con un mapa de 0,21 s. La ventana de fallo identificada
en código es el despacho inmediato con mapa previo libre, vencido o ausente.

Para puntos elegibles dentro de 15 m se exige una observación libre
posterior a la transición para despachar inmediatamente. Con ocupación se
mantiene la confirmación de 1 s, la retención y la validación del sucesor.
Tras 4 s de espera inconclusa se permite planificar el objetivo original.
Pruebas de regresión con mapa libre anterior y actualización libre u ocupada.

Gazebo aislado con R3, cuatro cajas, salida unos 78 m antes del giro y
llegada por los índices 18 y 19. A 1×, desde la acreditación del 19,
plan al sucesor aceptado a 2,01 s y desplazamiento de 10 cm tras liberar
el freno a 5,69 s acumulados. Hubo esperas de odometría y vigencia del
arco de arranque. Sin solicitudes a Nav2 para el punto ocupado.
A 2×, el plan al sucesor se aceptó a 0,94 s y el movimiento se confirmó
a 2,27 s de pared. En ambos ensayos ya había indicios al llegar. El caso de
mapa libre seguido de ocupación se cubrió en la prueba automatizada, sin
forzar datos del sensor en Gazebo.

## Paso lateral y reintento de una visita cercana · grupo B

Antecedentes en [#419](https://github.com/Seguridad-Autonoma/salus_robot/issues/419)
y [#416](https://github.com/Seguridad-Autonoma/salus_robot/issues/416). La
preferencia de coste de los PR #380 y #383 puede dejar varios centros con el
mismo coste entre dos bordes. En el ensayo de camión y pared, una guía de
salida permitió arrancar y volvió a perder margen al replanificar. Dos
referencias paralelas mantuvieron el paso centrado durante el seguimiento.

- Una propuesta de desvío retenida a un único sucesor normal puede incluir dos
  guías temporales. Se busca una franja de coste inferior a 100, delimitada
  y conocida, en el eje de la visita bloqueada. Se muestrea a 25 cm hasta
  4 m por lado y se comprueba la huella de las dos guías con 35 cm de
  separación añadida. El plan completo conserva los controles de Nav2,
  maniobra, salud, adopción y colisión. Si no hay propuesta se conserva
  la solicitud habitual. Las guías no cambian la ruta, el índice ni el
  rumbo del sucesor. El evento WAYPOINT_PASSAGE_GUIDE recoge sus posiciones.
- Tras NO_VALID_PATH el diagnóstico anterior far_obstacle_persistent
  puede coexistir con un acceso bloqueado. La prueba local empieza de nuevo
  tras el aborto y exige mapas posteriores y evidencia letal persistente.
  Si durante la cancelación o la retención desaparece la ocupación de una
  visita normal, se vuelve a comprobar el último metro antes de decidir
  entre restituir el punto y evaluar tránsito. El plazo no se amplía.
- Un rechazo de margen con una visita normal despejada hasta 8 m
  permite limitar el reintento a esa visita cuando la siguiente pose queda
  fuera del horizonte reducido. La ventana siguiente se calcula desde la
  ruta original. La reducción requiere pose y mapa vigentes. El crédito
  sigue dependiendo de la comprobación de llegada.

En Gazebo, con el perfil Polo consolidado, la versión 6357867 completó
ancho60 y ancho85 a 1×. A 2× en ancho60 la distancia mínima observada
a WP2 fue 18,77 m. No se confirmó ocupación ni se entró en el horizonte
de tránsito de 18 m. Se agotaron los reintentos sin autorizar el desvío.
En estrecho a 1× y 2× se acreditó WP1 y el robot se detuvo antes de las cajas. El cruce de 2,40 m sigue sin completarse. El control
de parada y el resultado del recorrido se informan por separado. Las
capturas de mapa prueban decisiones puntuales, sin demostrar repetibilidad
en campo. Pendiente verificar en hardware. Sin cambios en las dimensiones,
los umbrales de coste, el frenado o el contrato ROS.

## Esquina de regreso · aproximación y salida en bucle

La ida y el regreso cercanos al WP22 corresponden a visitas distintas.
En la ida el 22 estaba ocupado. En el regreso se rechazó por margen la
aproximación al 39. Al resolver el acceso, la referencia de entrada lateral
podía provocar un giro en U al planificar el tramo conjunto 40–41.

En el perfil r3 se reutiliza la consulta previa de entrada. Tras el rechazo
por margen de un único punto automático normal, se prueba el arco hacia el
siguiente punto normal. El rumbo intermedio también se rechazó en uno de
los mapas. Al salir, sólo si la regla de incorporación usó el rumbo del
robot en lugar de la tangente se consulta el tramo con la tangente.
Se evalúa como máximo una alternativa por envío. La evaluación del camino
completo en modo PROBE no acredita visitas ni autoriza movimiento.

En Gazebo, con los dos mapas reconstruidos, dinámica pi84 y la ruta original
en bucle sin coordinador, se acreditaron 39, 40 y 41 con separaciones mínimas
de 0,88 m y 1,16 m. Con una caja adicional en el 40, el desvío permitió llegar
al 41 sin acreditar el 40. Hubo varias pausas breves. En la ida se omitió
el 22 por ocupación confirmada y se acreditó el 23. Un aviso de odometría
a 2× motivó la repetición de la ida a 1×, que aprobó sin ese aviso.

Son pruebas dirigidas de simulación. Quedan la comparación de la batería
completa en la versión integrada y la validación en campo en #416 y #419.
