# Adquisición de rumbo y posición en FLOAT · #436

El 26/12/2026 el robot con f9c43f6 permaneció en WAIT_POSITION al recibir
FLOAT después del reinicio. El alcance amplía #417. Se conserva el perfil
estricto y la autorización por el guard activo.

El perfil con FLOAT verificado admite arranque sin FIXED. Requiere tres estados
FLOAT tipados consecutivos con contador creciente, fuente estable,
recepción y entrega Pixhawk activas, sin incremento de errores CRC.
La edad máxima del estado es 1,5 s y la de las correcciones 2,5 s con
transporte incluido. Los cambios de calidad reinician la evidencia de curso.
Se exigen tres fixes de hasta 0,5 s con varianzas horizontales positivas
de hasta 0,04 m², intervalos de hasta 1 s y desplazamiento compatible con
la velocidad (tolerancia de 15 cm más 20 %). El guard usa telemetría de
rueda y el estimador usa odometría local. El desplazamiento en reposo
respecto al inicio de la parada queda limitado a 20 cm. En FLOAT el EKF
recibe una varianza horizontal mínima de 0,1225 m² por eje. Son valores
experimentales. Se mantienen las comprobaciones de rumbo, reversa,
alineación, pausa y distancia sin confirmación. El diagnóstico
`float_navigation` indica admisibilidad de muestras. Para iniciar ruta
sigue siendo necesario `route_ready`.

En Humble aislado con red Docker none y RMW Fast DDS, ejecutar
`python3 tools/check_course_recovery.py --float` y repetir sin argumento.
Con FLOAT a 1 Hz, GPS a 2 Hz y 41 grados iniciales de error, el EKF
autorizó tras 5 s de avance a 0,92 m/s. Al perder correcciones retiró
la autorización y volvió a confirmarla tras 4,5 s de avance. El ensayo
estricto necesitó 4 y 3,5 s respectivamente.

En replay parcial del 26/12, con coordenadas relativas y tiempo de registro,
se observaron 894 estados FLOAT y 1.790 fixes. El estimador obtuvo 112
cursos válidos. La política de entrada del guard admitió 244 de 270 fixes
con velocidad medida superior a 0,03 m/s en módulo. En una parada aparente
de 272 s la posición varió 0,29 y 0,37 m por eje. El replay solo evalúa
entradas y curso, sin reproducir el EKF de campo ni validar una patrulla.
Una traslación constante puede pasar todos los controles. Falta comparar
contra puntos conocidos, comprobar el margen lateral de la ruta y verificar
en banco y campo la pérdida, el retorno a FIXED y la pausa supervisada.

## Perfil real y auditoría del 29/12/2026

El perfil del 26/12 quedó fuera de los despliegues posteriores basados en
main. La patrulla nocturna del 28/12 usó 50bb909a y el guard activo
estricto. A las 21:50:22, 23:50:13 y 23:59:11 ART se observaron 45, 87 y 33
estados FLOAT consecutivos a 1 Hz. En las tres ventanas el guard alcanzó
`dead_reckoning_limit` y el historial registró `ROUTE_LOCALIZATION_PAUSED`.
El receptor volvió a FIXED en las tres. Las correcciones figuraban frescas y
sin incremento de CRC. Esto no identifica la causa de perder FIXED.

Reproducción parcial de la variante anterior 2b5ebd2 por tiempo de registro
con estados tipados, fixes y velocidad medida. El filtro de entrada quedó
listo 2,71 s y 36,05 s después del fallo en las dos primeras ventanas.
En la tercera nunca quedó listo. Se interrumpió la serie al envejecer
la corrección anterior más de 2,5 s entre dos estados (`correction_gap`).
La reproducción no ejecuta el control ni predice el recorrido físico.
Se mantienen los umbrales. A 1,5 m/s los 6 m disponibles se consumen en
4 s. Aun con correcciones frescas, obtener tres estados, tres fixes y
confirmar posición puede agotar esa distancia. También rige el límite
de 8 s de movimiento sin posición confiable.

Los dos launches reales usan `allow_float_navigation:=auto`. Con guard
activo, curso y guard aceptan FLOAT verificado. Con off o shadow se mantiene
la exigencia de FIXED para el curso. Forzar `true` fuera de active falla al
configurar. Para volver a la política estricta usar `false` en el siguiente
arranque autorizado. La simulación legacy conserva sus entradas.

### Cómo revisar una patrulla

En modo activo, el guard tipado escribe `GNSS_FLOAT` y un objeto JSON en el
registro del servicio. Publica la misma evidencia en los campos adicionales
de `/localization/gnss_guard/status` (DiagnosticArray, reliable, profundidad
10). El puente web guarda eventos de menos de 0,5 s en el historial operativo
con la categoría navigation aunque no haya un cliente conectado. Se usa el
escritor asíncrono existente. No se guardan coordenadas, identificadores
de fuente ni contenidos RTCM en estos eventos.

Consultar una copia de solo lectura del historial. Usar el intervalo UTC de
la salida, incluyendo el retorno y las cancelaciones. Si se cancela una
ruta, la recuperación puede quedar fuera del identificador original.

```sql
SELECT timestamp, patrol_id, code, details
FROM history_events
WHERE timestamp >= :desde_utc AND timestamp < :hasta_utc
  AND (component = 'gnss_guard' OR code IN
    ('LOCALIZATION_PAUSED', 'ROUTE_LOOP_PAUSED', 'ROUTE_LOOP_STARTED'))
ORDER BY sequence;
```

Agrupar por `episode_ns`. Los códigos llevan el prefijo `GNSS_FLOAT_`.

- START marca la primera observación FLOAT vigente. ELIGIBLE indica que pasó
  el filtro de entrada. REJECT identifica la primera aparición de cada
  causa y REVOKED la retirada de la admisión. UPDATE resume cada 30 s sin
  otros eventos. Revisar `float_enabled`, `float_reason`, `status_count`,
  `fix_count` y `correction_age_s`.
- POSITION indica la primera publicación al EKF. `float_positions` y
  `float_headings` cuentan publicaciones. `goal_positions` exige además un
  objetivo activo observado en los últimos 0,5 s. `first_position_s` y
  `first_ready_s` miden el tiempo hasta publicar XY y poder iniciar ruta.
  Un giro puede impedir confirmar curso sin cancelar la misión existente.
- PAUSE identifica el enclavamiento. Comprobar el motivo y la pausa efectiva
  en navegación. END indica salida de FLOAT o vencimiento del estado RTK.
  Verificar `rtk_current` y `rtk_quality` (5 es FIXED). `outcome` distingue
  pausa observada, posiciones publicadas con objetivo, posiciones sin
  objetivo confirmado o ninguna posición. Una pausa ya presente al inicio
  también cuenta. Cruzar START y el historial antes de atribuirla a FLOAT.
- TRACKING confirma seguimiento en FIXED sin pausa del guard. Revisar
  `route_ready` por separado. `elapsed_s` incluye la recuperación y
  `duration_s` solo FLOAT. `peak_unverified_m` es el máximo del contador
  del guard durante FLOAT. `peak_residual_m` mide la mayor diferencia entre
  posición admitida antes de limitar y predicción. `fixed_residual_m` usa
  la primera posición protegida nueva en FIXED. Ninguno mide error absoluto.
- UNRESOLVED marca 600 s sin observar recuperación tras END. Otro FLOAT
  abre un episodio nuevo. Ante reinicio, interrupción, falta de cierre o
  pérdida de diagnósticos, tratar la evidencia como incompleta. Contrastar
  con el registro del servicio y las bolsas de incidentes disponibles.

### Reproducción aislada

En Humble con red deshabilitada, ejecutar `python3 tools/check_course_recovery.py`
sin opciones, con `--float` y con `--transition`. El último ensayo incluye
objetivo activo sintético y movimiento recto a 0,92 m/s. Verifica FIXED,
10 s en FLOAT con publicaciones, retorno a FIXED y readmisión sin pausa.
Las pruebas de `test_gnss_initialization_guard.py` reproducen también las tres
duraciones a 1,6 m/s con entradas sintéticas, ambos órdenes de recepción,
dos fixes ausentes en el episodio largo y una pausa de control por correcciones
vencidas. El código de simulación de uso habitual conserva su perfil estricto.

### Corrección del 29/12 y reproducción completa del 28/12

En 3b8cbce los controles se encadenaban. Con los estados a 1 Hz y los fixes
a 2 Hz podían consumir los 6 m antes de admitir la primera posición. El guard
ahora reúne en paralelo los estados, los fixes contrastados con la velocidad
y las proyecciones en map. Cada fix admite una única proyección a ±50 ms.
Puede esperar una proyección adelantada. Solo se aprovecha la evidencia
espacial provisional en DEGRADED con rumbo establecido, fuera de
relocalización. No se publican las posiciones anteriores. Se mantienen las
tres confirmaciones por serie, el rechazo a partir de 1 m, la limitación a
20 cm en recuperación, la pausa a 6 m u 8 s y los controles de rumbo.

Para enlazar dos estados se estima el instante de recepción de la corrección
a partir del sello menos la edad comunicada. Debe avanzar como máximo 2,5 s,
con la misma fuente, contador creciente y CRC estable. El adaptador Pixhawk
suma a la edad recibida el tiempo desde que recibió el estado de la fuente.
La latencia entre procesos introduce incertidumbre en esa estimación.

El guard retira la confianza al vencer la corrección. Si el estado y la última
muestra siguen vigentes, conserva la coherencia espacial hasta comprobar la
renovación. Un corte, una muestra inválida o una discontinuidad invalidan la
serie. Se vuelve a verificar la edad al usar cada muestra. Ningún dato
provisional reinicia la distancia. Se desechan los rumbos pendientes al
vencer la autorización. En la auditoría puede aparecer REVOKED antes de una
renovación sin que se haya interrumpido la misión.

El ensayo local usó las entradas grabadas, la velocidad y el giro de
`/odometry/local_global`, el estimador de curso y el EKF de 15 estados de
robot_localization con el ruido del perfil de serie. Se inicializó el filtro
con la estimación anterior a FLOAT y se realimentaron las salidas protegidas.
Se supuso un objetivo activo todo el tiempo. Se probaron diez fases del
temporizador de 5 Hz por episodio, separadas 20 ms. La versión 3b8cbce pidió
pausa en 30/30 ensayos. La nueva mantuvo el objetivo sin pedir pausa y
recuperó TRACKING en FIXED en 30/30.

| Inicio ART | FLOAT | Primera XY | XY admitidas | Máximo sin verificar | Regreso a TRACKING tras FIXED |
|---|---:|---:|---:|---:|---:|
| 21:50:22 | 45,001 s | 2,396 s | 74 | 3,81 m | 1,39 s |
| 23:50:13 | 87,009 s | 2,081 s | 167 | 3,18 m | 1,09 s |
| 23:59:11 | 32,977 s | 2,073 s | 59 | 3,43 m | 1,10 s |

En el tercer episodio se sostuvo la posición sin publicar un rumbo FLOAT
nuevo. Continuar una ruta ya iniciada y autorizar un arranque son decisiones
distintas. En 24 controles adversos iniciales se rechazó FLOAT y se pidió
pausa. Se probaron contador detenido, CRC creciente, corrección vencida,
DGPS, falta de entrega, varianza excesiva, falta de velocidad y salto de 5 m.

Hay dos límites importantes para interpretar la reproducción.

- Las grabaciones incluyen detenciones y conducción manual. Si se mantiene
  fija la secuencia del EKF histórico calculada sin el parche y se fuerza
  el objetivo activo, el segundo episodio agota la distancia hacia los
  80–81 s. El residuo supera 2 m al final. Ese control comprueba el rechazo
  de posiciones discrepantes. La realimentación del ensayo anterior cambia
  las predicciones. Se conservan las proyecciones de antena registradas.
- La simulación de movimiento continuo usa otra trayectoria. No permite
  deducir el error absoluto de la patrulla. Faltan una referencia externa y
  validación supervisada en campo. Mantener #436 abierto.

### Objetivo activo en Nav2 durante todo FLOAT

Se adaptó localmente `tools/check_gnss_route.py` en un contenedor sin red.
FollowPath y el EKF global recibieron una trayectoria cinemática de curva y
recta, odometría con sesgo de giro de 0,001 rad/s en FLOAT y posiciones con
perturbación lateral sinusoidal de 1,5 cm. Se usó el estimador de curso
durante FLOAT. El ensayo conservó tiempos relativos de los mensajes,
edades de corrección, incrementos del contador, varianzas, orden de llegada
y ausencias de fixes. El paso de simulación fue de 50 ms. La vuelta a FIXED
se publicó en el siguiente ciclo sintético de 2 Hz. Las trazas de campo
permanecen fuera del repositorio.

| FLOAT simulado | Velocidad mínima en FLOAT | Primera XY | Posiciones con objetivo | Rumbos | Máximo sin verificar | Resultado |
|---|---:|---:|---:|---:|---:|---|
| 45,5 s | 1,6 m/s | 2,40 s | 68 | 52 | 3,85 m | Meta sin pausa |
| 87,5 s | 1,6 m/s | 2,10 s | 167 | 146 | 3,53 m | Meta sin pausa |
| 33,0 s | 1,6 m/s | 2,10 s | 59 | 53 | 3,53 m | Meta sin pausa |

Las tres rutas terminaron en FIXED con TRACKING. Hubo intervalos breves
sin admisión de nuevas rutas. Una posición publicada durante el objetivo
es evidencia de actividad del filtro. Para comprobar continuidad en campo
hay que contrastar las pausas, el movimiento medido y el resultado de Nav2.
