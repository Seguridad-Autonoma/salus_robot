# Rumbo manual FLOAT y recuperación FIXED · #417

El 21/12/2026 se observó WAIT_HEADING con FLOAT. Los 226 estados tipados
fueron FLOAT. RTCM reciente no permite determinar por qué no hubo FIXED.
La recta privada dio 22 ventanas solapadas de 2 m en hasta 2,5 s, mediana
1,40° ENU frente al yaw global de 42,34° en la comparación por velocidad.
La dispersión del curso no mide precisión absoluta.

En Humble, dentro de Docker sin red y con el workspace cargado, pasar a
`python3 tools/replay_visual_course.py` por stdin las filas de heading1
con llegada en [17:25:42, 17:26:08) de Argentina. Se usa /imu/data y se
reconstruye solo FLOAT desde el diagnóstico porque falta RTK tipado en
esa ventana. Cuatro muestras visuales, mediana 3,08° ENU. Captura parcial,
referencia intermitente. No se inyecta orientación en el EKF.

El curso visual exige avance manual PI o RC sin objetivo, dirección hasta
3°, velocidad desde 0,8 m/s, giro hasta 0,05 rad/s y hasta 5° acumulados.
Exige al menos cuatro fixes, intervalo máximo 0,75 s, último fix hasta
0,5 s, 2 m en hasta 2,5 s, desvío transversal hasta 0,2 m y coherencia con
la rueda (20 % más 0,2 m por segmento o 0,3 m acumulados). Son criterios
visuales iniciales pendientes de validar en campo. Se descarta al cambiar
de calidad, perder cobertura, girar o retroceder. Cockpit 2eca545 distingue
pendiente, estimado y confirmado. El ejecutor conserva la admisión.

Cuatro regresiones fallaban antes del cambio por reutilizar fixes o salidas
pendientes. Se corta esa ventana al perder FIXED, también entre fixes.
Con RMW_IMPLEMENTATION=rmw_fastrtps_cpp y un dominio exclusivo, ejecutar
`python3 tools/check_course_recovery.py` desde la raíz en Docker sin red.
Usa curso, selector, guard y EKF real con TF desactivado, posición cartesiana
sintética sin navsat_transform y recta este a 0,92 m/s. Se acumulan 41°
por velocidad angular. A 2 Hz regulares, FIXED en t=4, avance en t=6,
TRACKING y route_ready en t=9,5 (3,22 m, yaw 0,07°, residuo 0,045 m).
FLOAT en t=13, FIXED en t=16, TRACKING en reposo en t=17 sin permiso.
Avance en t=18, permiso en t=21,5 (3,22 m, yaw 0°, residuo 0,045 m).
Sin reinicios ni servicios. Con jitter se pueden perder ventanas al
superar 2,5 s y demorar la confirmación. No se amplió el límite.
Falta validar con FIXED real, revisar la causa del FLOAT y verificar el
render en el vehículo. Sin despliegue ni cambios de firmware.

## Segunda iteración · Continuidad manual con IMU y odometría

La primera versión de campo quedó en 4639d5c. Los siguientes cambios
solo corresponden al PR. En la recta de heading1, el yaw local cambió unos
17°. Se integra la velocidad lineal de /odometry/local_global y el giro
de /salus/imu/data muestreado a la cadencia de esa odometría. La velocidad
angular local actúa como control de coherencia porque puede compartir IMU.
El ángulo global del EKF y el yaw absoluto local quedan fuera de este cálculo.

La ventana visual toma al menos cuatro muestras y 2 m en hasta 5 s.
Admite intervalos entre fixes de hasta 1 s. Se renueva en avance desde
0,45 m/s, dirección hasta 3° y giro hasta 0,05 rad/s. Las correcciones
breves de dirección aportan puntos intermedios para comprobar la geometría.
Se exigen excursión integrada hasta 5°, desviación lateral hasta 0,2 m
y diferencia de distancia hasta 0,25 m más 20 % del recorrido integrado.
El curso de la cuerda se corrige con la mitad del giro y se aplica un
35 % de la innovación circular. Una diferencia mayor a 12° borra la estimación.

La propagación dura hasta 2 s desde la última referencia. Se retira ante
cambio de calidad o mando, reversa, giro mayor a 0,18 rad/s, dirección
mayor a 8°, diferencia de giro mayor a 0,12 rad/s, diferencia de velocidad
mayor a 0,4 m/s o pérdida de datos locales por más de 0,5 s. El guard
informa visual_propagated tras 0,6 s sin renovar. La UI vence el marcador
provisional tras 1 s sin diagnóstico. Son límites de visualización.
No cambian el criterio FIXED de 2 m en 2,5 s a 0,8 m/s ni la admisión.

Replay de la misma recta y orden de llegada, agregando /odometry/local_global.
Se obtuvieron 35 de 52 fixes con referencia frente a 4 en la primera versión.
Hubo 26 renovaciones y 9 predicciones, con mediana 0,60° ENU, desviación
poblacional 2,64° y hasta 3,51 s entre observaciones disponibles. Es una
medida de continuidad sobre una captura parcial con FLOAT reconstruido.
No permite establecer precisión absoluta ni generalizar a otras trayectorias.
En las ventanas con RTK tipado se observaron 30–32 satélites, antigüedad
de corrección de 0,33 a 1,35 s, contador de 1120 a 2133 y cero errores CRC.
Faltan datos del receptor sobre uso de correcciones y resolución de
ambigüedades para explicar la permanencia en FLOAT.

En las 24 renovaciones con rumbo previo, la magnitud de la corrección
circular aplicada tuvo mediana 0,25° y máximo 0,60°. Se excluyen las dos
adquisiciones sin estimación anterior. La repetición del ensayo con EKF
dio admisión inicial tras 4 s de avance y readmisión tras 3,5 s. Los
tiempos dependen de cuándo procesa el guard los mensajes.
