# AS5600, UART y reloj de la referencia de giro

[Seguimiento #420](https://github.com/Seguridad-Autonoma/salus_robot/issues/420) · 28/12/2026

**Decisión de ensayo.** Conservar la frecuencia de las tramas, el muestreo de
rueda a 20 Hz, la calibración, los topes y la entrada del EKF. Para decidir
una corrección falta identificar la lectura física que corresponde a cada
trama. El dato que sí tenemos es la hora de decodificación en la Jetson.

## Dónde se mide cada cosa

1. En el firmware clásico revisado ([4bcac26](https://github.com/Seguridad-Autonoma/ESP32_SALUS/blob/4bcac26/src/pid.cpp#L787-L808)
   y bdb10b8), el PID lee ANGLE por I²C, aplica las protecciones del sensor y
   guarda una copia. Espera una notificación hasta 30 ms entre ciclos. Puede
   despertar antes y hay que sumar el trabajo de cada vuelta. Una cuenta del
   AS5600 representa 360/4096 grados del mecanismo.
2. El [transmisor](https://github.com/Seguridad-Autonoma/ESP32_SALUS/blob/4bcac26/src/pi_comms.cpp#L365-L393)
   resta el centro, envuelve el resultado y envía centésimas de grado con
   signo en los bytes 4 y 5 de 0x55. El valor −32768 significa inválido.
   Cada 10 ms puede transmitir la misma copia del PID. Ocho bytes en 115200
   8N1 ocupan 0,694 ms de cable, sin esperas ni colas. Las edades de Hall y
   tracción de 0xF4 no datan el ángulo.
3. El [decodificador](../../../src/salus_control/salus_control/rpy_esp32_comms/protocol.py)
   valida longitud, encabezado y CRC. El
   [controlador](../../../src/salus_control/salus_control/controller_server_node.py)
   publica telemetría general a 10 Hz. Para la rueda toma la última recepción
   nueva cada 50 ms y resta la edad local al reloj ROS. Un sello reciente
   informa sobre la recepción. La secuencia del adaptador de medición es
   local y tampoco identifica el intento I²C.
4. El [perfil real](../../../src/salus_localization/launch/localization_local_real.launch.py)
   invierte el signo, limita a ±30° y usa 0,94 m entre ejes. La
   [odometría](../../../src/salus_localization/salus_localization/ackermann_odometry.py)
   calcula el giro como velocidad firmada por tangente del ángulo dividida
   por distancia entre ejes. El signo de avance se conserva hasta confirmar
   reposo. La medida del mecanismo y el ángulo de rueda equivalente requieren
   calibración independiente del mapa de mando.

## Campo · corte fijo de la patrulla reanudada

El servicio observado utilizó c9910a2. Se revisaron las versiones de firmware
por Git, sin leer el binario de la placa. La captura comenzó a las 01:58:43 ART.
Se excluyeron las transiciones fuera de automático y se usaron suscripciones
best effort. Se conserva localmente el prefijo de 16.462.120 bytes, SHA256
b713edac762a2e2df012790514e5f71dbb896e16b586f81c9e0ad465c5bc7032.
Los registros y recorridos permanecen privados.

| Contraste | Resultado |
|---|---|
| Contador de control UART en 1.801,54 s sin huecos de 500 ms o más | 100,01 Hz, sin incremento observado de errores CRC ni descartes del parser |
| Entero de UART en JSON dividido por 100 frente a grados | 18.032/18.032, sin centinelas |
| JSON y telemetría general, candidato único posterior en 30 ms | 17.698/17.698 coinciden en ángulo y velocidad |
| Muestra de rueda y odometría con sello idéntico | 34.433/34.433 reproducen la velocidad y el giro |
| Cuatro canales, aproximando recepción en ±2 ms | 7.510/7.513 coinciden en ángulo y velocidad |
| Recepción estimada en Jetson hasta el observador de odometría | Mediana 13,62 ms, p95 38,55 ms en esos 7.513 cruces |

Los tres desacuerdos temporales se dieron con sello de rueda entre 1,90 y
1,98 ms anterior a la recepción estimada del JSON. La mayor diferencia de
ángulo fue 0,09°. Es posible cruzar dos tramas distintas. Sin secuencia de
origen no se puede atribuir una pérdida al cable. Se vieron 501 muestras sin
odometría emparejada y 360 odometrías sin su muestra. Durante un hueco de
854 ms del observador, el grabador de incidentes conservó 15 odometrías
locales, 7 telemetrías generales y 9 IMU. El contador UART avanzó 80 tramas
en 764 ms interiores. El registro interno no incluye cada muestra de rueda.

## Simulación de fallos y frecuencias

El banco local combinó funciones de firmware compiladas en host y las
funciones de ROS. Se comprobaron 4.096 cuentas, el salto de 240 cuentas,
lectura corta, asentamiento, CRC, vencimiento, desborde del reloj y 2.100
combinaciones de fase. Se inyectó una detención del PID con el transmisor
activo. El interlock disparó a los 120 ms y quedó enclavado. Con el estado
de tracción actualizado aparecieron freno pedido al 100 %, E-stop, failsafe
e historial de ángulo vencido. A los 251 ms el ángulo de 3,64° seguía con
fresh y steer_valid en la muestra de rueda. El fallo fue inducido en PC.
No se observó este fallo en la patrulla.

La entrada real tiene require_steer_valid desactivado. Ante la pérdida de
ángulo con Hall válido, Ackermann puede integrar como si avanzara recto.
Se probaron 20 combinaciones en el callback real en PC, a 1,5 m/s constantes,
15° y 20 Hz. Tres ángulos inválidos seguidos produjeron 150 ms de giro cero.
Exigir ángulo válido descartó también la velocidad y dejó un hueco de 200 ms
entre publicaciones. La prueba aísla la integración sin modelar la frenada.
Cambiar solo el centinela o el parámetro no cubre los dos casos.

En 400.000 fases por escenario, suponiendo período PID de 30 ms sin carga
adicional, el p95 de edad al publicar fue 35,23 ms. Duplicar TX lo redujo a
31,81 ms. Aumentar solo la Jetson a 50 Hz redujo el p95 de edad del último
dato retenido de 73,75 a 48,47 ms, repitiendo aproximadamente una de cada
tres adquisiciones. Ninguna variante eliminó la diferencia entre el sello
de recepción y el instante físico. Conocer la edad al transmitir permitiría
estimar el instante, sujeto a la demora posterior. No adelanta la entrega.

## Giro y trayectoria

Se contrastó el factor 0,821294 ajustado el día 18 en
[#459](https://github.com/Seguridad-Autonoma/salus_robot/issues/459)
con el [comparador ecc37aa](https://github.com/Seguridad-Autonoma/salus_robot/blob/ecc37aa/tools/wheel_curvature.py)
y los sellos de las señales. En 73 ventanas de un segundo con ángulo medio
absoluto de al menos 8°, el RMS de giro frente a IMU pasó de 0,0533 a
0,0130 rad/s. Mejoraron los 29 grupos de ventanas contiguas del mismo signo.
En las inversiones mejoraron 11 de 22 grupos. En 26 bloques de curva de
cuatro segundos con RTK, el RMS de posición final de la antena pasó de
33,79 a 30,54 cm. Mejoraron 13 de 26. El acuerdo con la IMU no garantiza
una mejora de trayectoria.

Al comparar con la IMU el ángulo de 80 ms antes, fijado en la captura del
27, el RMS del giro con el factor pasó de 0,0177 a 0,0142 rad/s. Mejoraron
117 de 119 bloques de 15 s. Es una alineación retrospectiva. La respuesta
mecánica, los filtros y los relojes también entran en la comparación. No
atribuir 80 ms al enlace ni modificar el sello común del Hall y la dirección.

## Próxima comprobación mínima

- Conservar la trama 0x55, las protecciones y la única autoridad de control.
  Aprovechar el historial 0xF3 para detectar fallos. Separar siempre las
  muestras del observador de las recibidas por los consumidores.
- En banco, ligar a la copia del ángulo un contador de intentos, validez y
  tiempo de fin de lectura, incluidos fallos. Medir edad al encolar TX con
  el mismo reloj. Distinguir reinicios, desborde, secuencia de envío y edad
  de Hall. Si se expone un diagnóstico, probar el consumidor compatible antes
  de cambiar el emisor. No hace falta inventar un ángulo nuevo en cada trama.
- Comparar ambos sentidos, rectas e inversiones con fecha de origen de GPS
  antes de proponer una calibración. Ver el [ensayo de relojes](gnss-clock-420.md).
  Mantener la medición original para diagnóstico y validar por separado el
  uso de la velocidad cuando el ángulo falta.
- Comprobar pérdida y recuperación en banco, RC, E-stop, failsafe y freno.
  No se realizó validación HIL, ajuste de NVS, flasheo ni despliegue.
