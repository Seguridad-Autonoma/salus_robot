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
real mantiene desactivado el salteo anticipado por defecto.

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
