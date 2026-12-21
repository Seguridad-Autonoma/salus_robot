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
