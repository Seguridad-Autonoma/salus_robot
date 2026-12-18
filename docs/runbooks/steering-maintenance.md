# Diagnóstico remoto de dirección

Preparar el runtime con tools/prepare_real_runtime.sh en un workspace
independiente. Confirmar la pareja de SHAs de firmware y runtime antes de
habilitar el mantenimiento. Para systemd definir
`SALUS_STEERING_MAINTENANCE=true` y
`SALUS_STEERING_FIRMWARE_REVISION=<ocho dígitos hexadecimales>` en el
archivo de entorno del servicio. En launch manual los argumentos
equivalentes son `steering_maintenance_enabled` y
`steering_firmware_revision`. Construir el binario desde el SHA exacto
de firmware que se quiera emparejar, incluso si se fusionó mediante squash.
Operar por SSH con
ros2 run salus_control steering_maintenance. El servicio usa la frontera DDS
del controlador del rover.

- Usar estado y leer-perfil para comprobar la conexión. Capturar con
  capturar archivo.json --trigger both para conservar la consigna simultánea
  de Jetson. Armar, disparar, descargar y desarmar también funcionan por separado.
- Usar probar-perfil ki -5 --seconds 20 --capture ensayo.json en una recta
  elegida de la patrulla. El ensayo revierte al terminar. Guardar confirma
  explícitamente el último candidato evaluado cuando la tracción está inhibida.
- Usar medir-tiempo inicio y medir-tiempo fin para comparar el tiempo del
  PID con y sin captura/descarga. Revisar p99, vencimientos, máximos, frescura
  y cadencia de tramas, CRC y descartes.

El TX de diagnóstico del ESP32 queda limitado a 100 bytes/s. El PWM registrado
es el porcentaje entero que entrega el puente tras comprobar sus límites.
El tiempo de las muestras ESP32 se estima a partir del ciclo, su período
nominal y el intervalo de solicitud y respuesta guardado en la traza.

Antes de usar en patrulla, verificar en banco RC, freno, parada remota, pérdida
de enlace y centro vigente. Exigir cero nuevos vencimientos y menos de 1 ms de
aumento de p99. Instalar preservando particiones, NVS y configuración de campo.

## Observador de fricción v1 en desarrollo

Solo para banco con firmware compatible y mantenimiento habilitado explícitamente.
El PI sigue a cargo del motor. La Jetson solicita un perfil fijo de diagnóstico.
No hay activación automática, cambio de ganancias ni escritura en NVS.
Usar un solo cliente de mantenimiento a la vez. La operación 15 detiene
globalmente la observación. El token identifica una sesión y carece de
funciones de autenticación.

```bash
ros2 run salus_control steering_maintenance estado-observador
ros2 run salus_control steering_maintenance observar-friccion simple --seconds 10
ros2 run salus_control steering_maintenance detener-observador
ros2 run salus_control steering_maintenance estado-observador
```

Para iniciar se exigen las comprobaciones de autonomía y recta estable de
probar-perfil. Para detener se requieren enlace, revisión y capacidad válidos.
Verificar mode=0. Las razones son 0 arranque, 1 observando, 2 detenido,
3 caducado y 4 pérdida de elegibilidad. Ante falta de confirmación consultar
de nuevo cuando vuelva el enlace. El firmware vence la sesión a los 2 s
sin renovación o al alcanzar 60 s. No reinicia el ensayo al reconectar.

Los perfiles simple, doble y suave solo cuentan propuestas hipotéticas.
El apagado pone la propuesta instantánea en cero y conserva los contadores.
Una muestra propuesta no mide el efecto físico. La operación revertir
continúa reservada a ensayos de ganancias temporales. Ninguna de estas
operaciones deshace una escritura persistente ni recupera un binario averiado.

## Ensayo activo v2 y vuelta al PI de base

Prototipo para validación en banco. La versión 2 conserva los modos pasivos
y añade el modo 4. El arranque del controlador UART requiere el parámetro
booleano adicional `allow_steering_friction_trial` para autorizar ese modo.
Su valor predeterminado es false. El permiso se lee al iniciar el controlador.
No se necesita para desactivar. Una nueva sesión exige solicitud explícita.
Mantener restringido el acceso a DDS y al puerto serie. El token y CRC no
autentican al cliente. No ejecutar clientes de mantenimiento en paralelo.

Para volver al PI de base desde una Jetson emparejada con mantenimiento
habilitado, interrumpir el cliente de ensayo y verificar con la CLI.

```bash
ros2 run salus_control steering_maintenance pid-original
ros2 run salus_control steering_maintenance estado-observador
```

Confirmar mode=0, temporary=false y ganancias esperadas. La CLI detiene
la sesión (15), consulta con ticket nuevo (13), revierte un ensayo de
ganancias temporal si lo detectó (7), lee el perfil (5) y comprueba de nuevo
el modo. Si el canal está ocupado o falla, esperar el vencimiento local y
volver a verificar. El PI conserva su integrador. Las ganancias persistidas
siguen siendo la base. No hay actualización ni restauración del binario.

El subcomando de ensayo `compensar-curvatura --seconds N` exige N entre
1 y 60, recta inicial, autonomía, avance y plan local reciente. Usa
/received_global_plan (nav_msgs/Path, Nav2 a CLI, QoS sensor_data,
base_footprint). Estima curvatura en 1/m con muestras a 0,5, 2, 3,5 y 5 m
por longitud de arco. Usa al menos tres puntos y filtro de 180 ms. Rechaza
planes vencidos al renovar (150 ms por defecto). Verificar marco, sellos de tiempo y
frecuencia reales antes de cualquier ensayo. La cadencia de la Jetson y
el detector de reposo por AS5600 difieren del modelo de Gazebo.

La operación 14 lleva token, secuencia, modo 4 y código 128 a 219.
La Jetson calcula la transición suave del segundo pulso entre 0,012 y
0,05 1/m y la del umbral entre 0,065 y 0,13 1/m. Renueva cada 280 ms.
La ESP32 cancela después de 400 ms sin renovación al evaluar el siguiente
ciclo o consulta, a los 60 s totales o al perder elegibilidad. La fecha del
plan no viaja por UART. El vencimiento se mide desde la recepción.
No usar la simulación como evidencia de tiempos, carga o distancia real.
Validar sensor, centro, límites, freno, RC, parada remota, pérdida de enlace,
arranque, p99 y vencimientos en banco antes de evaluar en movimiento.

### Ventana de validez del plan

El cliente de ensayo admite `--plan-ms` con 150 (predeterminado), 250, 350
o 400 ms. Los valores ampliados son experimentales para simulación.
Un sello repetido, anterior, futuro o vencido no sustituye el plan aceptado
ni reinicia su plazo. Se suma la edad al recibirlo y el tiempo monotónico
transcurrido. Un marco incorrecto o una geometría nueva inválida descartan
la estimación. Por defecto, si falta una estimación vigente al renovar, se cierra la
sesión sin reactivación automática. El vencimiento local de la ESP32 sigue
siendo de 400 ms desde la última configuración recibida. Es independiente de
la edad del plan, por lo que la ventana no limita por sí sola la antigüedad
del ajuste que se está aplicando. Verificar en banco antes de uso real.

### Pausa de plan opcional en v3

La versión de diagnóstico del candidato ESP32_SALUS 7cfbf2a0 es 3. Verificar
primero la revisión efectiva, el estado y las ganancias persistidas. En
real_mvp el permiso adicional se llama SALUS_ALLOW_STEERING_FRICTION_TRIAL.
Su valor por defecto es false. Dejarlo deshabilitado para comprobar arranque
y control de base. No hay inicio automático. No implementar una renovación
desatendida desde systemd.

Solo tras validar en banco y autorizar un ensayo supervisado, la CLI admite
`compensar-curvatura --plan-ms 400 --reactivar --seconds 30`. Requiere
revisión emparejada, capacidad 3, permiso explícito, plan y telemetría válidos.
Al perder el plan, cada renovación transmite 255 para dejar solo al PI.
Para volver a compensar exige dos planes válidos con sellos distintos y
posteriores al inicio de la pausa. No reabre sesiones tras freno,
pérdida de elegibilidad, apagado, reinicio o vencimiento de UART.
Se mantiene el plazo total original, máximo 60 segundos. El estado en
pausa sigue siendo 4, por lo que no equivale al apagado. La CLI informa
pausas y recuperaciones confirmadas al finalizar. El comando pid-original
debe confirmar modo 0, ganancias esperadas y temporary=false.

### Patrulla continua bajo autorización renovable en v4

El firmware 126332f5 de ESP32_SALUS añade el modo 5. La Jetson exige la
revisión configurada y capacidad 4. El arranque continúa en modo 0. El permiso
SALUS_ALLOW_STEERING_FRICTION_TRIAL (false por defecto) habilita solicitudes
de ambos modos activos. Por sí solo no inicia ningún modo. Actualizar los dos
extremos antes de usar patrulla continua. El modo 4 de compensar-curvatura
conserva la duración obligatoria de 1 a 60 s.

Con validación de banco previa y autonomía estable, la orden explícita para
la sesión continua es `ros2 run salus_control steering_maintenance compensar-patrulla`.
Mantener el cliente en ejecución. Usa ventana de plan de 400 ms por defecto,
pausa ante pérdida del plan y dos mensajes nuevos para recuperar. No inicia
la navegación. Por defecto no reinicia sesiones. No reiniciar el proceso automáticamente.
El ensayo conserva todas las restricciones de avance y telemetría.
Freno, pérdida de avance, fin del objetivo, control manual, parada de emergencia,
inhibición local, vencimiento o pérdida de conexión terminan la compensación.
Una nueva patrulla necesita otra activación explícita. No se guarda en NVS.

Para volver al PI durante la sesión se puede ejecutar desde otra terminal
`ros2 run salus_control steering_maintenance pid-original`. Es la excepción
al uso de un solo cliente. Espera si el canal tiene una solicitud en curso.
Comprobar modo 0 y temporary=false. Al invalidarse el token el cliente que
renovaba puede informar una interrupción. El modo 5 pausado sigue siendo 5.
El PI es el perfil de base existente y puede tener ganancias guardadas.

La secuencia de 16 bits avanza desde 1. Tras aceptar 65535 se rota el token
sin abandonar el modo y se continúa en 1. Los dos contadores de diagnóstico
se saturan en 65535. La renovación de patrulla sin recuperación de vencimiento es de 260 ms.
Con recuperación se solicita al cumplirse 200 ms o al recibir la respuesta
anterior, lo que ocurra más tarde. Solo hay una operación en curso.
ACTIVA y FIN en stderr delimitan confirmaciones de ajustes activos. El tiempo
excluye armado y pausas y no mide pulsos físicos del motor. Sin renovación válida
por 400 ms la ESP32 cancela en el siguiente ciclo de control o consulta.
La ventana del plan y la de UART son independientes. El apagado por UART
depende del enlace y no equivale a una parada de emergencia.

En patrulla la Jetson espera la respuesta anterior antes de renovar.
Para ObserveSet de perfil 5, el transmisor de 50 Hz antepone los 7 bytes
de movimiento a los 26 de mantenimiento en una sola escritura no bloqueante
si el puerto está libre y hay avance habilitado sin freno ni E-stop.
Se mantienen ambos CRC y el token y secuencia de sesión. Las tramas se
validan por separado. No hay atomicidad de recepción. Cada ticket se intenta
una sola vez y nunca se reutiliza el último ajuste al perder el cliente.
Una escritura parcial cancela el ticket. Si faltan bytes de movimiento se
envía una trama completa solo de movimiento para resincronizar.
El límite de envío activo sigue en 80 ms y el de respuesta en 380 ms.

Con ESP32_SALUS cee1531c la separación mínima de respuestas de patrulla
aceptadas baja de 250 a 100 ms. El resto conserva 250 ms. No se cambia el
PID ni su frecuencia. A 115200 8N1 los 33 bytes ocupan unos 2,86 ms de línea.
Verificar en banco los tiempos de control, corte a 400 ms, freno, E-stop,
parada remota, sensor y desconexión antes de evaluar en movimiento.
Ejecutar en ESP32_SALUS `bash tools/test_steering_observer.sh /ruta/salus_robot`
y `bash tools/test_sensor_pause.sh /ruta/salus_robot`. El ensayo de 600 s
usa reloj sintético, separa la trama de movimiento antes del receptor C++
y no reproduce el controlador USB, el parser de movimiento ni la carga ROS.

Ante una interrupción, conservar el primer mensaje de error y el ticket.
`not sent` indica falta de oportunidad para enviar. `write failed` indica
escritura fallida o parcial. `no acknowledgement` indica escritura completa
sin respuesta válida a tiempo. Verificar revisión y modo antes de un nuevo
ensayo. No reactivar una sesión vencida automáticamente.

### Recuperación supervisada de un vencimiento aislado (experimental)

La opción de Jetson `--recuperar-vencimiento` de `compensar-patrulla` está
desactivada por defecto. No cambia los 400 ms en la ESP32. Al vencer se
pierde la autorización y vuelve el PID base. Una renovación activa admite recuperación tras rechazo explícito v4 o
si el controlador retiró el ticket exacto sin intentar escribir antes de 80 ms.
En este último caso se requieren dos lecturas v4 separadas por al menos
260 ms con modo cero, motivo 3 y token sucesor exacto. No se retransmite
la orden. Una escritura parcial o sin respuesta sigue siendo terminal. No se recupera una solicitud inicial,
una pausa, un rechazo distinto, un silencio ni un corte del cliente.

### Pausa por separación entre órdenes de avance

Con las dos recuperaciones supervisadas, después del ACK de armado 254,
el cliente mide los intervalos de recepción de /cmd_vel_final con reloj
monotónico. Más de 200 ms obliga a suspender pulsos (255) en la siguiente
renovación si todavía faltan evidencias. Nunca se retransmite movimiento.
La pausa conserva el token. A partir de 400 ms de silencio se cancela la sesión.
El plazo UART de 400 ms de la ESP32 es independiente y no se modifica.
Sin armado se mantienen los controles previos de antigüedad y continuidad.

Para reanudar se requieren órdenes de avance válidas durante al menos 100 ms,
telemetría de avance y navegación posteriores al retorno, edad de cmd_vel_safe
de hasta 200 ms y un plan aceptado generado después del retorno. Un veto de
seguridad durante el hueco o 1,2 s sin recuperar cancelan el intento.
La recepción en la Jetson no mide el tiempo exacto de generación en Nav2.

### Comprobaciones al abrir otra sesión tras vencer UART

El cliente exige continuidad de la acción y del contador de resultados de
Nav2, avance automático, telemetría válida, sin freno ni parada. Los vetos
observados quedan registrados durante el proceso. Exige recta estable,
dos planes nuevos, revisión idéntica, ausencia de perfil temporal y una
segunda confirmación del estado de la ESP32. La comprobación dura entre
1,2 y 3 segundos. Con el nuevo token se empieza en secuencia 1.
Un segundo vencimiento antes de 60 segundos desde la última recuperación
confirmada cancela el ensayo. Este intervalo experimental limita reintentos,
no limita la duración de la patrulla. No habilitar sin supervisión.

### Pausa supervisada por lectura AS5600 aislada

`compensar-patrulla --recuperar-sensor` requiere firmware compatible
(ESP32_SALUS b878776) y emparejamiento de revisión. Es opcional. Código
254 en el primer ObserveSet de perfil 5 y secuencia 1 arranca sin pulsos.
Una placa anterior rechaza la activación. No hay reintento degradado.

Si la Jetson observa dirección inválida durante la sesión solicita pausa
255 hasta recibir tres muestras distintas válidas, sin freno aplicado y
separadas en conjunto por al menos 200 ms. Si el intervalo alcanza 2 s se
cancela. Una orden de freno, cambio de misión, pérdida de autoridad o parada
no permite reanudar. La ESP32 aplica su propio filtro a frecuencia de PID y
exige un segundo desde la falla y una renovación nueva. La ventana UART
sigue en 400 ms. Una segunda anomalía en menos de 60 s cancela la sesión.
El bloqueo de tracción por falla persistente sigue siendo independiente.
La opción de vencimiento es separada y puede quedar vetada tras datos
inválidos. No se vuelve a abrir una sesión por pérdida del sensor.

### Modo continuo supervisado durante una patrulla

Versión de banco con ESP32_SALUS `7f0766ab`. Se selecciona explícitamente
en una recta estable con `compensar-patrulla --continuo` en el cliente
`steering_maintenance` ya emparejado. Incluye recuperación de sensor, plan,
huecos de mando y vencimiento aislado. La preferencia dura mientras el
cliente supervisado sigue vivo dentro de esa patrulla. No se persiste en
NVS ni se arranca automáticamente al reiniciar. No ordena movimiento ni
cambia el freno o las ganancias. Para cancelar, usar `pid-original` y
confirmar estado, perfil y salida del cliente, incluso entre segmentos.

El armado 253 del perfil 5, secuencia 1, no produce pulsos. La ESP32
mantiene los 400 ms y descarta la autorización al parar. Solo velocidad cero
aislada (máscara 16, sin pausa de sensor) antes del vencimiento deja motivo
5 en modo 0. Las demás pérdidas conservan su tratamiento. Un firmware
anterior rechaza el nuevo armado. El perfil supervisado previo usa 254.

* Con avance y frenado local se solicita pausa 255. La reanudación no
  libera el freno. Una orden explícita de frenado cancela el cliente.
* Al terminar con éxito un objetivo se admite velocidad cero y fuente
  inactiva entre tramos con telemetría vigente y enlace PI confirmado.
  Se exige observar la orden cero, verificar la misma misión por
  `/route_executor/get_patrol_mission_state`, revisión, perfil base, modo 0,
  motivo 5 y token sucesor exacto. Se comprueban durante la espera y antes
  de usar el nuevo token. Cambiar de misión, pasar a manual, cancelar,
  pedir retorno, perder enlace o detectar emergencia bloquea el rearmado.
* Para el nuevo segmento se exige avance autónomo real, sin freno, ventana
  estable de 1,2 s y dos planes nuevos. El primer envío vuelve a ser 253.
  Una lectura ambigua o un veto requiere nueva intervención del operador.

Pruebas sin hardware desde ESP32_SALUS con
`bash tools/test_continuous_patrol.sh /ruta/salus_robot`. Se inyectan tres
paradas normales y un veto terminal. La reproducción independiente de cuatro
transiciones grabadas habilitó el chequeo de retorno después de 5,44, 3,37,
2,29 y 4,23 s. Esa grabación no contiene respuestas del firmware nuevo.
Falta validar las dos partes juntas en banco y después en patrulla.

### Diagnóstico de odometría de Polo

En la captura del 17/12/2026 hubo tres eventos de odometría vencida entre
las 21:35 y las 21:43 de Argentina. Al decidir, el árbitro informó 270, 261
y 279 ms de edad. El grabador ya había recibido muestras de 79, 83 y 48 ms
de edad aproximada respecto del instante del log. El grabador y el receptor
son suscriptores diferentes. El registro no demuestra si hubo demora de
DDS, del ejecutor, del proceso o entre la decisión y su log.

En transiciones POLO_MOTION contrastar odom_stamp_ns con el sello de
/odometry/local. callback_age_ns incluye desde el sello hasta la entrada al
callback. held_ns cubre desde la entrada al callback hasta consultar el dato.
Su suma es odom_age_ns. El umbral de 250 ms y la frenada siguen intactos.

Para una ruta en bucle independiente, seleccionar explícitamente
`compensar-patrulla --continuo --ruta-bucle ID` con el campo `mission_id`
de `/route_executor/get_route_mission_state`. Se exige el mismo identificador
al entrar y al recuperar tras cada parada. Se rechazan rutas pausadas, con
acción en curso, bloqueadas, con error, con retorno a HOME, batería baja o
con una patrulla padre. No hay selección automática de otra misión.

### Renovación local de la patrulla continua

Ejecutar la misma CLI con `--continuo` dentro del contenedor del controlador,
con el mismo UID y dominio ROS. Mantenerla abierta. El socket Unix local
comprueba el UID y recibe supervisión cada 75 ms. No transporta órdenes
de movimiento ni ajustes de PWM. Cerrar la consola o perder la supervisión
durante 380 ms cancela la sesión. Para volver al perfil base ejecutar
`pid-original` allí mismo y verificar modo 0 y perfil sin cambios temporales.
Durante la sesión el canal de mantenimiento queda reservado. La consola
muestra ACTIVA y FIN entre confirmaciones y el registro del controlador
conserva los motivos de salida y las esperas entre segmentos.

El controlador usa un ejecutor ROS separado para telemetría, planes y
misión. Lee el ticket directamente del transporte UART cada 5 ms mientras
espera respuesta. Se mantiene un solo envío emparejado por secuencia,
80 ms para enviarlo, 380 ms para la respuesta y 400 ms desde la última
renovación válida en la ESP32. Los tiempos de supervisión y de la ESP32
se cuentan desde eventos distintos. La pérdida de supervisión no implica
una parada de emergencia. No hay renovación automática con datos viejos.
Los demás ensayos conservan el servicio ROS de mantenimiento.

Probar en aislamiento con `test_local_patrol.py` y las pruebas de firmware
de patrulla continua. En hardware comparar los intervalos de confirmación,
los motivos de salida y los retornos tras paradas normales. La prueba con
reloj simulado no mide la latencia real del planificador de la Jetson.

### Diagnóstico del primer veto de patrulla

En la Jetson con el controlador instrumentado, buscar la línea de la sesión
en el diario de la unidad y en el tópico de registros ROS.

```bash
journalctl -u salus-robot-real.service -o short-unix --since today | grep -E 'PATROL_VETO|Continuous patrol ended'
```

La línea `PATROL_VETO` contiene un objeto JSON con la primera condición
detectada por ContinuousPatrol. Se conserva aunque entren datos sanos o
aparezcan otras fallas antes de la salida. La escritura se hace al salir
del observador, tras el intento de desactivación cuando corresponde.
Usar `wall_s` para cruzar con rosbag. La hora del diario puede ser posterior.
No hay escrituras a disco por muestra ni tráfico UART adicional.

* `cause` distingue canal y condición. Por ejemplo, `drive.gap` marca un
  intervalo excesivo o negativo **entre callbacks**. Se guarda la edad
  anterior antes de actualizarla. `drive.stale` indica datos vencidos al
  evaluar y `drive.missing` que no llegó ninguna muestra. Para enlace y
  navegación se usan los prefijos `link` y `nav`. Consultar `limit_ms`.
* `monotonic_s` y `age_ms` usan el reloj monotónico de la Jetson. El
  instante de recepción es el de procesamiento en el ejecutor privado.
  No indica cuándo el middleware recibió el mensaje. Las demoras de
  publicación a callback de tracción y enlace aparecen en
  `timing.drive_dispatch_ms` y `timing.link_dispatch_ms`. Se calculan con
  reloj de sistema en hardware real y no gobiernan el veto.
* `timing` también guarda duración de la última consulta de misión,
  operación y duración de la última transacción UART completada y el
  último spin de más de 75 ms si ocurrió. Comparar su inicio monotónico
  con el del fallo. Son indicios, no una atribución causal.
* `stopping`, `completed`, `zero`, `event`, `plans` y `window_ms`
  contextualizan la espera de una nueva recta. Los cambios de misión y
  las discrepancias del estado de parada se registran sin exponer el token.

Si la sesión termina por otra excepción, consultar también la línea
`Continuous patrol ended`. El diagnóstico no modifica el veto, los tiempos
de elegibilidad ni la protección de 400 ms de la ESP32.

### Adquisición de PWM para el modelo de dirección

El script independiente `tools/capture_steering_pwm.py` usa el servicio de la
Jetson. No requiere reinstalar ROS ni cambiar firmware en la pareja probada
con ESP32 7f0766ab. No mueve el vehículo ni activa la compensación.
Operar únicamente bajo supervisión, con E-stop físico accesible, tras las
comprobaciones de banco de esta guía. Confirmar servicio, pareja, misión,
estado, ausencia de otro cliente y espacio libre antes de iniciar.
Conservar el comando y la salida del supervisor continuo junto al diario
de la unidad. Los mensajes ACTIVA/FIN se imprimen en stderr y no se debe
suponer que se encuentran en /rosout.

Ejemplo desde el checkout local, en Bash. Usar el mismo directorio D en
ambas terminales. Iniciar bag una sola vez en la primera y mantenerla abierta.

```bash
D=/ros2_ws/state/pwm-$(date +%s)
echo "$D"
pwm_campo() {
  local op=$1
  shift
  [[ $D =~ ^/ros2_ws/state/pwm-[0-9]+$ ]] || return 2
  local args
  printf -v args ' %q' "$op" "$D" "$@"
  ssh jetson "docker exec -i salus-robot-real-runtime bash -c 'source /ros2_ws/install/setup.bash && python3 -$args'" <tools/capture_steering_pwm.py
}
pwm_campo bag
```

Esperar las suscripciones y comprobar que crecen los archivos de registro.
Ejecutar solamente la opción correspondiente en la segunda terminal tras
definir allí la función y el mismo D. El parámetro de supervisión expresa
una confirmación actual del operador. No programar su ejecución al arranque.

* **PI original.** En una recta estable, `pwm_campo base --count 2 --estop-accessible`.
  El disparo manual es del registro, no del mando. Captura 64 ciclos previos
  y 64 posteriores, con descarga por índice a continuación. Reservar unos
  40 segundos por ventana. Si deja de cumplirse la condición de recta antes
  de otra toma, la secuencia termina. El último bloque permanece en RAM.
* **Adaptativo.** Empezar con búfer libre. En una recta supervisada ejecutar
  `pwm_campo arm --estop-accessible` inmediatamente antes de iniciar la sesión
  continua autorizada por separado. Solo arma el disparo por inversión
  directa del signo de dirección. No detecta un paso intermedio por cero.
  No consultar ni descargar durante la sesión. Tras su salida confirmar
  modo 0 y ejecutar `pwm_campo fetch --estop-accessible` si quedó congelada.
  Si no hubo disparo, no existe una ventana completa. No dar por activa la
  compensación por el mero hecho de haber armado la captura.
* **Conservación.** La herramienta no inicia una serie sobre un búfer ocupado.
  Ante un fallo de descarga, conservar el bloque y repetir fetch tras verificar
  estado. Antes de liberar la última ventana para otra serie, verificar el
  JSON con `python3 tools/capture_steering_pwm.py verify archivo.json`, guardar
  copia y usar el subcomando desarmar de steering_maintenance. No borrar un
  bloque pendiente. Al finalizar, enviar SIGINT solo al PID identificado
  en bag.pid dentro del contenedor tras verificar su comando y directorio.
  Comprobar metadata.yaml. Guardar el diario de salus-robot-real en formato
  short-unix desde el inicio hasta el cierre y conservar el conjunto en privado.

Cruzar los tiempos de cada JSON con los eventos del controlador y los datos
de la bolsa. Las listas de comandos de fetch se obtienen al descargar y
pueden ser posteriores a la captura. Usar la bolsa para esa alineación.
Los ciclos ESP32 son de 16 bits y su período nominal es 30 ms. A los 32,8 min
puede confundirse una vuelta del contador. Descargar pronto y contrastar
anchors.jsonl y la correlación de ángulos con la telemetría. Excluir intervalos
ambiguos, pausas, maniobras manuales, límites y datos inválidos. Los valores
de PWM son porcentajes ordenados al puente, no mediciones eléctricas. El
formato no distingue por sí solo una propuesta de compensación del PI.

### Perfil experimental de anticipación variable para la próxima sesión

La Jetson separa la geometría del seguimiento y la fricción. Se conservan las
ganancias PI, el mapa global de 25 cm, el protocolo UART y el firmware v4.
La anticipación se calcula en ObservedRpp, dentro de Nav2. Sigue disponible
cuando termina una sesión de compensación. La renovación de la fricción sigue
en el controlador UART local y requiere supervisión.

- Con el vehículo detenido, configurar `SALUS_ADAPTIVE_LOOKAHEAD=true` en el
  entorno del proceso de lanzamiento de navegación real. Verificar después
  del arranque con `ros2 param get /controller_server FollowPath.adaptive_lookahead`.
  El valor predeterminado es falso. Se lee durante la configuración del plugin.
  En simulación se requiere ObservedRpp y la clave `adaptive_lookahead: true`
  dentro de `controller_server.ros__parameters.FollowPath`.
- El tiempo nominal sigue siendo 2,2 s. Sobre el plan podado se estiman dos
  curvaturas mediante ternas de puntos a 0,5, 2, 3,5 y 5 m de arco. Se toma
  el máximo absoluto. Hasta 0,012 m⁻¹ se buscan 3 s y desde 0,050 m⁻¹ se
  buscan 2,2 s. Entre ambos se interpola con 3x² − 2x³. Se aplica al ciclo
  siguiente, con una bajada máxima de 2 s/s y subida de 1 s/s en marcha.
  Una recta recalculada conserva la rampa. Un plan nuevo curvo, geometría
  insuficiente, falta de avance, excepción de planificación o pausa de
  control de al menos 400 ms restablecen directamente 2,2 s.
- Registrar velocidad y punto de anticipación efectivo de RPP. El parámetro
  nominal no refleja la rampa. RPP limita la distancia a 2,3–4,5 m. A 2,1 m/s
  ambas configuraciones alcanzan 4,5 m. Separar esos tramos en el análisis.
- Comparar primero PI base a 2,2 s con PI base y anticipación variable.
  Luego sumar la compensación con el procedimiento supervisado de esta guía.
  Medir dispersión y cambios de sentido del volante en rectas, error lateral
  RMS y p95 en curvas y transiciones, tiempo confirmado activo sobre tiempo
  elegible, duración de cortes y primer veto. Controlar ruta y velocidad.
- Si el supervisor local llega tarde tras una renovación confirmada y todavía
  no emitió otra, descarta el ajuste pendiente. Para recuperar exige la misma
  misión, continuidad, perfil y revisión correctos, planes nuevos y dos
  lecturas de vencimiento v4 con el token sucesor. Se conserva el límite de
  una recuperación por vencimiento en 60 s. Un veto, una operación incierta
  o pérdida de supervisión siguen cerrando la sesión. La espera de disponibilidad
  del servicio de misión procesa telemetría en intervalos de hasta 50 ms.
- Para revertir, usar `pid-original` y verificar modo 0. Para volver además a
  la anticipación fija, retirar la variable o darle valor false y reiniciar
  navegación con el Rover detenido siguiendo el procedimiento de operación.

Pruebas locales en `test_adaptive_lookahead.cpp`, `test_steering_recovery.py`
y `test_local_patrol.py`. Validan transiciones y decisiones con entradas
sintéticas. Quedan por medir la respuesta física y la continuidad en patrulla.

### Ensayo temporal de dos ganancias

Requiere emparejar una imagen de ESP32 que reconozca el selector 2 del
opcode 6. El firmware anterior rechaza la operación. Con el perfil estable
leído y anotado, sin otro cliente ni compensación de fricción y con los
controles de banco y supervisión de esta guía, el comando de ejemplo es

```bash
ros2 run salus_control steering_maintenance probar-par --kp 10 --ki 10 --seconds 20
```

Los argumentos kp y ki son porcentajes enteros relativos a los valores
activos, no ganancias absolutas. Se requieren ambos, distintos de cero,
entre −10 y +10. Con 6/6/0 el ejemplo da 6,6/6,6/0. Duración de 1 a 60 s,
20 s por defecto. El cambio se aplica junto en un ciclo, sin asignar Kd
ni activar el supervisor de curvatura. Los ocho bytes son selector 2,
delta Kp firmado, duración, delta Ki firmado, 0x50, 0x49, 0, 0.
La CLI lee el perfil antes, después del cambio y tras pedir reversión.
Al cancelar o perder elegibilidad se restaura la base. Sin latido vence
a los dos segundos y el plazo total no se renueva. Estos tiempos son del
ensayo de ganancias. Los 400 ms de la compensación siguen independientes.
No se permite guardar este ensayo. Se invalida el candidato temporal
anterior para impedir un guardado equivocado. Tras una pérdida de enlace
comprobar leer-perfil y estado antes de otro intento. No encadenar pruebas
para exceder los límites. Un perfil fijo guardado y un ensayo son distintos.

#### PWM durante el ensayo de dos ganancias

Con la misma autorización y supervisión, agregar `--capture par.json` a
`probar-par` para una sola ventana. Usar una ruta nueva, directorio escribible,
sin otro cliente y búfer libre. Si está congelado, descargar y verificar la
copia antes de desarmar. Esta opción necesita al menos 7 s para precarga,
disparo y confirmación. El ensayo sin captura conserva el rango de 1 a 60 s.

Se dispara por tiempo tras al menos 2,1 s de precarga, manteniendo los
latidos. La consulta de estado guarda el ciclo de referencia y las órdenes
de Jetson con el búfer congelado y el par temporal aún activo. Se descargan
los 128 ciclos solo después de comprobar la restauración. Un fallo no borra
el búfer. Revisar estado y perfil antes de recuperar datos o repetir. El
opcode 10 devuelve ganancias, el indicador temporal se obtiene del estado
confirmado durante el ensayo. El campo capture.temporary corresponde a ese
instante, no al estado actual. Consultar pair_trial.restored para la reversión.

Validar con tools/capture_steering_pwm.py y conservar el bag. Seleccionar
muestras con flags 3, sin límites, ángulo válido y ciclos consecutivos.
La ventana nominal de 3,84 s cubre 64 muestras previas y 64 a partir del
disparo. El período de 30 ms es nominal. Para ajustar la respuesta del motor
usar diferencias de ciclos entre PWM y ángulo del mismo búfer. Para alinear
con ROS conservar los dos tiempos de la consulta y cuantificar su incertidumbre.
No inferir latencia exacta Jetson-motor del punto medio de la respuesta.

### Valores absolutos y memoria de arranque

Requiere firmware ESP32_SALUS 89e9c613 o sucesor compatible y revisión de
imagen emparejada. El cliente previo y el firmware deb5dc58 se limitan a
porcentajes. Las órdenes siguientes son operaciones independientes de
steering_maintenance. No ejecutar automáticamente una tras otra.

| Operación | Uso |
|---|---|
| leer-perfil | Kp, Ki, Kd activos y estado temporal |
| leer-guardado | Perfil de arranque leído al inicio o última escritura verificada |
| probar-pi --kp 6.60 --ki 6 --seconds 20 --capture prueba.json --detalle | Ensayo absoluto supervisado, sin escritura flash |
| guardar-pi --kp 6.60 --ki 6 | Guardar exactamente el par del ensayo completo tras evaluar la evidencia y detener el Rover |
| restaurar-fabrica | Guardar de nuevo 6/6/0 en reposo |
| descargar copia.json --detalle | Recuperar el búfer congelado sin cambiar ganancias |

Kp acepta 5,40 a 10 y Ki 0 a 10, con hasta dos decimales y punto o coma.
Kd permanece en cero. Son límites de software. Un valor admitido no acredita
estabilidad. No saltar de una predicción de Gazebo a un valor permanente.
Ki cero detiene la acumulación y no borra el estado integral por sí solo.
Para ensayar se aplican los requisitos de banco, supervisión y recta del
ensayo temporal. La prueba dura de 1 a 60 s, o de 7 a 60 s con captura.
El cambio a ambos coeficientes se aplica en el mismo ciclo. La cancelación,
el vencimiento del latido o la pérdida de elegibilidad restauran la base.
Solo una prueba absoluta que completa su plazo deja candidato de guardado.
Otro ensayo o un reinicio descartan ese candidato. Verificar el perfil activo
tras cancelar o si hay un fallo de comunicación.

Para guardar o restaurar, detener el vehículo, finalizar navegación y manual,
activar la parada remota, verificar inmovilidad efectiva y freno, y mantener
la tracción inhibida. Se comprueban telemetría y estado del controlador.
Sincronizar NVS, perfil activo y lectura tras reinicio en banco antes de uso
en patrulla. Un fallo de confirmación requiere comprobar ambas lecturas antes
de rearmar. El comando revertir termina el ensayo temporal. pid-original
detiene compensación y ensayo temporal, pero respeta la base guardada.
restaurar-fabrica sí reemplaza la base de dirección.

La opción --detalle agrega esp_start_us, interval_us, elapsed_us y
requested_pwm_percent por ciclo. El primer intervalo es desconocido.
La temporización relativa proviene del reloj de la ESP32. El instante Unix
sigue siendo una estimación por ancla y período nominal. Capturar también
odometría, ruta, velocidad, mandos y freno con el registro pasivo.
La lectura ampliada de 128 muestras agrega 128 consultas después de revertir,
sin alterar la frecuencia UART. Si falla, conservar la RAM y recuperar con
descargar, sin --detalle si el firmware es anterior. No rearmar el búfer
hasta verificar la copia. Probar primero carga y plazos en banco.
