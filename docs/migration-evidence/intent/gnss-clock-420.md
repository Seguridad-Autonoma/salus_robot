# Reloj de GPS al contrastar la dirección · 28/12/2026

Relacionado con [#420](https://github.com/Seguridad-Autonoma/salus_robot/issues/420)
y [#463](https://github.com/Seguridad-Autonoma/salus_robot/issues/463).

**Mantener la configuración del robot.** La fecha de medición importa
al comparar la curva que predice la rueda con la de la antena. Cambiar el
reloj global de MAVROS puede alterar la admisión de posiciones del guard.

## Patrulla observada

En 51 desplazamientos iguales, GPS_RAW_INT.time_usec registró 26 intervalos
de unos 400 ms y 25 de unos 600 ms. Los 51 intervalos correspondientes en
/salus/gps/fix fueron de unos 500 ms. A 1,5 m/s, una diferencia de 100 ms
produce 15 cm de desacuerdo aparente por intervalo.

En otra captura de tres minutos se recibieron 357 paquetes. Se asociaron
347 fixes con RTK fijo, diferencia de sello respecto a la envoltura MAVLink
inferior a 50 ms y diferencia de rapidez menor de 0,015 m/s. Se aceptaron
332 intervalos de posiciones consecutivas, con rapidez de 1 a 2 m/s y
separación ROS de 500 ± 65 ms. Se comparó la distancia con la rapidez
media de los extremos por el tiempo entre ellos.

| Desacuerdo absoluto | Con sello ROS | Con intervalo original |
|---|---:|---:|
| Mediana | 14,85 cm | 0,65 cm |
| p95 | 17,45 cm | 2,46 cm |

La posición y la velocidad proceden del mismo receptor. Es una comprobación
de coherencia temporal. No mide desvío lateral físico. Los intervalos
no siempre alternan. No aplicar una corrección por paridad de mensajes.

## Reproducción en PC

El [launch de SALUS](../../../src/salus_hardware/launch/pixhawk_real.launch.py)
impone un nombre global al proceso MAVROS. El banco Humble aislado, con
MAVROS 2.14.0 como en la Jetson, reprodujo los nombres, remapeos, lista
de plugins y archivos de parámetros. Un autopiloto sintético en loopback
respondió a TIMESYNC y entregó una posición cada 500 ms con 40 y 140 ms de
edad alternados. No hubo conexión con dispositivos. Se midieron los
intervalos después de 55 s.

| Caso | Solicitudes TIMESYNC | SYSTEM_TIME enviados | Error mediano de intervalo |
|---|---:|---:|---:|
| Nombre actual, 69 s | 0 | 0 | 99,924 ms |
| Sin imponer nombre, 67 s | 669 | 66 | 0,001 ms |
| Nombre actual y timesync_rate explícito a 10 Hz, 69 s | 689 | 0 | 0,001 ms |

Con el nombre actual aparecen diez nodos llamados mavros_node. La sección
de la configuración APM dirigida al nodo time deja de aplicar su tasa.
El [plugin de reloj](https://github.com/mavlink/mavros/blob/2.14.0/mavros/src/plugins/sys_time.cpp#L150-L208)
usa cero por defecto. La [conversión de tiempo](https://github.com/mavlink/mavros/blob/2.14.0/mavros/src/lib/uas_timesync.cpp#L40-L49)
devuelve la hora corriente si no hay offset ni passthrough. El
[plugin de posición](https://github.com/mavlink/mavros/blob/2.14.0/mavros/src/plugins/global_position.cpp#L208-L218)
pide esa conversión y el [adaptador SALUS](../../../src/salus_hardware/salus_hardware/pixhawk_sensor_adapter.py)
mantiene el sello. En el robot no se observaron mensajes de timesync_status
en una consulta de cuatro segundos. La causa se aisló en PC, sin probar
el cambio en la Pixhawk real.

Quitar el nombre altera también los tópicos y activa otros parámetros.
Forzar solo la tasa mantuvo el tópico en el banco, pero enviaría mensajes
a la Pixhawk y alteraría los sellos de otras entradas. Antes de converger,
incluso los dos casos sincronizados mostraron errores de unos 100 ms.

## Efecto sobre la admisión y el seguimiento

Se repitió el [ensayo de Nav2](gnss-restart-evidence.md) con los dos
perfiles de EKF, misma planta, camino, ruido y reloj de entrega por par.
Se emuló un GPS ya sincronizado, conservando la fecha de la posición
original o asignándole la de emisión. Se usaron edades adicionales de
40/140 ms o de 140/240 ms, observadas aproximadamente respecto al reloj
de ATTITUDE. Cada patrón usa una semilla distinta. Comparar dentro de cada
par y no atribuir a la edad todas las diferencias entre semillas.

Con calentamiento a 3× y seguimiento a 1× completaron el recorrido 32/32
ejecuciones por emisión y 9/32 por origen. En las otras 23 el guard no
autorizó enviar el plan. La primera diferencia fue la falta de una
estimación próxima al sello de posición. La [comparación actual](../../../src/salus_localization/salus_localization/gnss_initialization_guard.py)
utiliza la última pose y permite que sea hasta 150 ms más nueva que la
medición. Un fix retrasado puede quedar fuera de esa tolerancia. Esto
ocurre antes de confirmar un par válido y es distinto del orden de
llegada resuelto en #467. La frecuencia del fallo cambió a velocidad real.

| Control íntegro a 1× | Autorizados | Posiciones admitidas en la recta inicial |
|---|---:|---:|
| Emisión, ambos patrones | 8/8 | 192/192 |
| Origen, 40/140 ms | 4/4 | 96/96 |
| Origen, 140/240 ms | 0/4 | 48/96 |
| Origen y búsqueda de pose próxima, ambos patrones | 8/8 | 192/192 |

Solo en el banco se ensayó buscar en hasta 32 estimaciones la pose más
cercana al sello, conservando vigencia, límites de tiempo y discrepancia.
Se completaron ocho acciones con esa variante. En todas se vieron tres
diagnósticos con route_ready falso durante los primeros 2,92 s, con
TRACKING y sin solicitud de pausa. Con sello de emisión no hubo caídas.
La vigencia de 0,6 s que exige la disponibilidad deja menos margen cuando
la posición ya llega con edad. El banco no representa la misión completa.

El RMS lateral mediano de esos ocho recorridos pasó de 18,41 cm por emisión
a 19,11 cm con sello original e historial. Mejoró en cuatro. Los avisos de
doble apagado de algunos procesos se produjeron al cerrar el ensayo.
Se conservaron las exclusiones previas al envío y los estados de acción.

**Pendiente.** Antes de una prueba física contrastar convergencia, reinicios,
pérdidas de RTK, edad al recibir, vigencia y entrega fuera de orden al EKF.
No relajar tolerancias ni modificar el reloj del Hall para compensar el GPS.
La [medición de la dirección](steering-timing-420.md) sigue separada.
