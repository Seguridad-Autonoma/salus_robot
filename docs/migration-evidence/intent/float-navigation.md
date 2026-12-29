# Adquisición de rumbo y posición en FLOAT · #436

El 26/12/2026 el robot con f9c43f6 permaneció en WAIT_POSITION al recibir
FLOAT después del reinicio. El alcance amplía #417. Se conserva el perfil
estricto y la autorización por el guard activo.

El perfil experimental admite arranque sin FIXED. Requiere tres estados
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

Reproducción parcial de las entradas de 2b5ebd2 por tiempo de registro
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
Las pruebas del adaptador cubren la pausa a 1,5 m/s incluso con correcciones
frescas y la recuperación breve en reposo. No hay despliegue ni evidencia
de precisión física del perfil nuevo. Sigue pendiente #436.
