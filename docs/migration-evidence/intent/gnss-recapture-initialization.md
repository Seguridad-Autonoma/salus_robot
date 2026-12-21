# Inicialización y recuperación GNSS: caracterización preliminar

## Revisión del 14 de diciembre sobre 8a71c22

El perfil real sigue en off. La suite local registró 1688 pruebas, cinco
omitidas y cero fallos. El smoke estacionario de Gazebo llegó a TRACKING.
La vuelta de Polo con rumbo externo se completó. Ver el cierre al final.

La continuidad entre fixes se comprueba también en adquisición, sin limitar
el residual contra una predicción inicial equivocada. Una posición fuera de
tolerancia interrumpe las confirmaciones. Diez rechazos angulares consecutivos
con intervalos de hasta un segundo enclavan FAULT. La pérdida de detención o
calidad durante la corrección de posición autorizada cancela el intento.
Después de confirmar posición se admite obtener rumbo por desplazamiento.
La versión inicial exigía liberación explícita. Ver el cambio de
[recuperación automática](gnss-auto-release.md) tras confirmar la detención.
La pausa impide consumir un permiso de reinicio de waypoint.

El servicio set_pose podía responder antes de que el EKF incorporara la pose.
Se descartan los resultados históricos con rumbo inicial incorrecto, incluidos
45° y 135° a 2 Hz, rumbo demorado y hueco de proyección. Los comparadores
ahora esperan odometría y verifican el rumbo en reposo de cada EKF entre
los segundos 2 y 10. Las cifras históricas de abajo se conservan como registro
de la investigación. Las comparaciones de 10 Hz requieren repetir la matriz
antes de usarlas para decidir la integración.

En la repetición sintética a 2 Hz, los siete ángulos (0°, 45°, ±90°,
±135° y 180°) terminaron en TRACKING con error final menor a 0,007 m
y convergencia en hasta 2 s desde el primer rumbo válido. También pasaron
curva, demora de rumbo y hueco de proyección con 180° iniciales (hasta
2,01 s). Resumen local en `artifacts/gnss-initialization/verified/summary.json`
para los siete nominales. Las cifras corresponden al estímulo sintético,
sin validar precisión en campo ni maniobras de patrulla.

## Evidencia histórica

La base de trabajo es `b487a36`. `ef51f77` introdujo la protección;
`e086246` y `0d8e74b` añadieron confirmación de posición por el EKF;
`71aaab1` restauró entradas directas en el perfil real. La evidencia del
incidente del 10 de diciembre está en `gnss-recapture-polo.md`.

Una inspección de solo lectura en la Jetson encontró un arranque registrado
el 11 de diciembre a las 19:59 (hora mostrada por el equipo) y patrullas
posteriores ese día. Aún falta identificar la hora exacta del incidente C y
correlacionar eventos y registros; el reinicio por sí solo no demuestra la
hipótesis de rumbo. La búsqueda preliminar local no encontró grabaciones ROS
originales del 10 o 11 de diciembre; no es una búsqueda exhaustiva.

## Reproducción sintética de la política anterior

El test `test_gnss_startup_characterization.py` alimenta la política con
posiciones prescritas: al inicio coinciden GNSS y EKF; luego el GNSS avanza a
1,2 m/s y el EKF en sentido opuesto a la misma velocidad. Es una construcción
geométrica, no una simulación del EKF, ni usa el estimador real de rumbo.
La protección se activa antes de recibir rumbo; acepta un residual de 2,4 m y
rechaza el de 3,6 m y los siguientes. En otra prueba, tras emitir el primer
rumbo válido a 180° del EKF, rechaza el siguiente si el EKF aún no se alineó.
Con residuales constantes de 3,53 m y 44 m rechaza 100 muestras en cada caso.
Esto demuestra mecanismos posibles en la política, no la secuencia real ni
la recuperación de un vehículo.

Reproducción en un entorno Humble con pytest instalado:

```sh
PYTHONPATH=src/salus_localization python3 -m pytest -q \
  src/salus_localization/test/test_gnss_startup_characterization.py \
  src/salus_localization/test/test_gnss_recapture_policy.py
```

Resultado preliminar: 7 pruebas aprobadas. Falta comparar con la política
corregida usando entradas idénticas, robot_localization y gps_course_heading,
además de los escenarios, recuperación, modos, diagnósticos, gráficos,
smokes, CI y validación de patrulla previstos en el plan. No hay evidencia
para activar la protección en el robot.

## Comparación preliminar con EKF real

`tools/gnss_initialization/compare_ekf.py` ejecuta tres procesos aislados de
`robot_localization` con las máscaras y configuración EKF reales, sin TF ni
comandos. Los alimenta con movimiento sintético idéntico, posición proyectada
sintética y el cálculo de rumbo `CourseHeadingEstimator` del producto; no
inyecta yaw verdadero como medición. Inicializa mediante `set_pose`, espera
10 s detenido, avanza 15 m a 1,2 m/s y vuelve a detenerse. El EKF anterior usa
`GnssRecapturePolicy`; el corregido usa `GnssInitializationPolicy`.

En la primera ejecución con 180° y entradas sintéticas nominales a 10 Hz, la
primera orientación apareció a los 11,70 s. El error de rumbo bajó a 5° a los
12,50 s en directo y corregido, y a los 14,10 s en el filtro anterior. El
corregido entró en `TRACKING` a los 12,70 s. El mayor residual GPS/EKF fue
0,364 m y el anterior no se bloqueó. Este resultado no reproduce el incidente C:
no incluye `navsat_transform`, geometría de antena, ruido, ni reproduce el
ritmo observado de GNSS de aproximadamente 2 Hz. Por tanto no valida el perfil
completo ni demuestra que el fallo de campo tuviera la causa hipotética.

Los datos temporales locales se escriben en `artifacts/gnss-initialization/`
(ignorado por Git). Para repetir sin acceso al dominio ROS del robot:

```sh
docker compose run --rm -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=220 ros2 \
  bash -lc 'source /opt/ros/humble/setup.bash && source install/setup.bash && \
  python3 tools/gnss_initialization/compare_ekf.py --yaw-error 180 \
  --output artifacts/gnss-initialization/ekf-180.csv'
```

En la base operacional se observan rechazos de anclaje entre 22:16 y 22:29
(hora Córdoba), posteriores al arranque registrado a las 19:59. No consta
que esos eventos correspondan al incidente C ni sus mediciones de posición.
Una búsqueda acotada de bags en el directorio personal de la Jetson encontró grabaciones de septiembre,
noviembre y a partir del 12 de diciembre; no es evidencia de inexistencia de
copias en otras rutas o equipos.

### Reproducción sintética de 180° a 2 Hz

Con el mismo perfil EKF y las mismas entradas para las tres configuraciones,
se redujo la frecuencia de fixes y rumbo a 2 Hz; la velocidad local se mantiene
a 10 Hz. En esta ejecución el primer rumbo válido apareció a los 12,01 s.

| Configuración | Error final de posición | Error final de rumbo | Tiempo hasta ≤ 5° desde rumbo válido |
| --- | ---: | ---: | ---: |
| Directa | 0,0068 m | < 0,001° | 2,00 s |
| Anterior | 16,90 m | 65,04° | No convergió durante la prueba |
| Corregida | 0,0068 m | < 0,001° | 2,00 s |

La política corregida pasó a `TRACKING` a los 15,01 s. El filtro anterior rechazó
29 posiciones posteriores a la aparición de la estimación, mientras que el
corregido rechazó dos durante la espera inicial de tres posiciones. Los seis
gráficos de este ensayo están en `artifacts/gnss-initialization/plots-180/`;
la trayectoria, orientación real y GPS son sintéticos y no incluyen ruido.
Estas cifras no establecen precisión física ni paridad de hardware. Los CSV
contienen las observaciones de cada EKF, el estado y las decisiones.

```sh
docker compose run --rm -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=223 ros2 \
  bash -lc 'source /opt/ros/humble/setup.bash && source install/setup.bash && \
  python3 tools/gnss_initialization/compare_ekf_2hz.py --yaw-error 180 \
  --output artifacts/gnss-initialization/ekf-180-2hz.csv'
python3 tools/gnss_initialization/plot_comparison.py \
  artifacts/gnss-initialization/ekf-180-2hz.csv \
  artifacts/gnss-initialization/plots-180
```

El graficador requiere Matplotlib. También se ensayó una interrupción sintética
explícita de 4 s de posición proyectada durante el arranque; en esa ejecución
los tres EKF convergieron. La interrupción no es una afirmación de que haya
ocurrido en la patrulla real. No se ha validado aún la patrulla Gazebo ni la
reproducción de los incidentes con sus bags originales.

### Matriz nominal a 2 Hz

| Yaw inicial | Error final anterior [m] | Error final corregido [m] | Tiempo corregido a ≤ 5° desde rumbo válido [s] |
| ---: | ---: | ---: | ---: |
| 0° | 0,007 | 0,007 | 0,00 |
| 45° | 0,007 | 0,007 | 0,00 |
| 90° | 0,007 | 0,007 | 0,00 |
| 135° | 0,380 | 0,007 | 0,00 |
| 180° | 16,895 | 0,007 | 2,00 |
| −90° | 0,008 | 0,007 | 0,00 |
| −135° | 11,790 | 0,007 | 1,00 |

Un tiempo cero indica que la estimación ya estaba dentro de 5° al llegar el
primer rumbo, no que el estimador de rumbo exista antes de moverse. Los siete
casos cumplen los límites nominales en este fixture sintético; faltan
variaciones de velocidad, curvas, dinámica física, `navsat_transform` y la
patrulla Gazebo para extender la conclusión. Los 2 Hz son una aproximación
observada y no un reloj exacto del sensor real.

### Comparación experimental de incertidumbre

`compare_recovery_ekf.py` alimenta cuatro EKF aislados con pérdida sintética
de RTK de 15 a 18 s y un desplazamiento artificial de 2,39 m durante los dos
segundos siguientes. Es un escenario diseñado para probar el mecanismo, no la
reproducción del incidente A. La alternativa `recovery_variant.py` limita el
cambio a 0,4 m/s según tiempo entre muestras y suma a la matriz de covarianza
el producto exterior del desplazamiento introducido por el límite. Es una
hipótesis conservadora de modelado, no una calibración estadística.

En una ejecución, el máximo cambio entre muestras del residual contra la
trayectoria sintética, durante la ventana 17–22 s, fue 2,265 m con entrada
directa, 0,110 m con inicialización corregida y 0,012 m con incertidumbre
ajustada. El error absoluto máximo fue respectivamente 2,270 m, 0,119 m y
0,121 m. La alternativa redujo el salto en ese caso, pero no mejoró todas las
métricas y carece de evaluación con el bag original: **no está integrada en
el guard activo**. El gráfico es `plots-180/07_recuperacion_gnss.png`.

```sh
docker compose run --rm -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=228 ros2 \
  bash -lc 'source /opt/ros/humble/setup.bash && source install/setup.bash && \
  python3 tools/gnss_initialization/compare_recovery_ekf.py --yaw-error 0 \
  --outage-start 15 --outage-duration 3 \
  --output artifacts/gnss-initialization/ekf-recovery-variant.csv'
python3 tools/gnss_initialization/plot_recovery.py \
  artifacts/gnss-initialization/ekf-recovery-variant.csv \
  artifacts/gnss-initialization/plots-180/07_recuperacion_gnss.png
```

### Ensayo Polo y referencia documentada

El primer intento de patrulla con el guard activo sustituyó la orientación
externa del escenario por `course_over_ground`, a diferencia de la guía
`docs/SIMULACION_PATRULLA_POLO.md`. La solicitud de 51 puntos fue aceptada,
pero el vehículo simulado no se desplazó, el planificador rechazó la maniobra
como `PLANNER_U_TURN`, el estimador de rumbo informó velocidad insuficiente y
el guard permaneció en `WAIT_POSITION`, sin mediciones de posición proyectada.
La corrida fue detenida y no demuestra un defecto aislado del filtro: cambió
una condición de arranque necesaria de la prueba de navegación existente.

Se inició una referencia nueva siguiendo la guía (orientación externa, guard
`off`, tres obstáculos y continuidad), en contenedor separado y sin red. Esa
referencia usa rumbo perfecto de simulación, por lo que no satisface por sí
sola el criterio del plan de investigar orientación desconocida. El ensayo de
arranque incorrecto debe diseñarse por separado sin alterar las reglas de Nav2
ni presentar esta referencia como validación de la hipótesis de campo.

### Escenarios breves adicionales

Tres entradas sintéticas adicionales se compararon con el EKF real, a 2 Hz,
con yaw inicial de 180°. La orientación procede del estimador real de rumbo,
y las entradas son idénticas entre variantes. El retardo de rumbo es una
supresión sintética de su salida, no una reproducción de un giro real.

| Escenario | Error final corregido | Yaw final corregido | Tiempo a ≤5° desde rumbo válido | Estado final |
| --- | ---: | ---: | ---: | --- |
| Avance a 1,6 m/s | 0,0086 m | <0,001° | 2,00 s | TRACKING |
| Rumbo suprimido durante 5 s desde el inicio de marcha | 0,0068 m | <0,001° | 0,50 s | TRACKING |
| RTK degradado durante 4 s al iniciar marcha | 0,0069 m | <0,001° | 1,50 s | TRACKING |

Con 1,6 m/s el filtro anterior terminó con error 18,04 m. Con rumbo tardío,
su error final fue 2,47 m. La variante de RTK incorpora deliberadamente
covarianza degradada en la posición sintética; no sustituye una grabación de
campo ni valida aún la maniobra de arranque en curva. Datos en
`artifacts/gnss-initialization/ekf-180-1_6ms.csv`,
`ekf-180-heading-delay.csv` y `ekf-180-rtk-delayed.csv`.

Repetición en contenedor aislado, con workspace instalado:

```sh
python3 tools/gnss_initialization/compare_ekf_2hz.py --yaw-error 180 --speed 1.6 --output artifacts/gnss-initialization/ekf-180-1_6ms.csv
python3 tools/gnss_initialization/compare_ekf_2hz.py --yaw-error 180 --heading-delay 5 --output artifacts/gnss-initialization/ekf-180-heading-delay.csv
python3 tools/gnss_initialization/compare_ekf_2hz.py --yaw-error 180 --outage-start 11 --outage-duration 4 --output artifacts/gnss-initialization/ekf-180-rtk-delayed.csv
```

### Smoke de composición en Gazebo

Se ejecutó `tools/gnss_initialization/smoke_guard_sim.sh` en un contenedor sin
red, con `orientation_source:=external_heading` y `gnss_guard_mode:=active`.
La primera ejecución reveló que rumbo y posición proyectada llegaban en orden
distinto: se aceptaban ambas entradas, pero el guard quedaba en `WAIT_HEADING`.
La comparación de tiempos ahora acepta rumbo hasta 0,15 s posterior a la
posición; una prueba unitaria conserva ese límite. En la repetición el EKF
leyó ambos tópicos protegidos y el guard alcanzó `TRACKING`. Es un smoke de
conexión estacionario con orientación externa del simulador, no una prueba de
patrulla ni una medición de rumbo GNSS desconocido.

```sh
docker run --rm --network none --shm-size=1g -v "$PWD:/ros2_ws" -w /ros2_ws \
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=218 -e GZ_PARTITION=salus-gnss-guard-short \
  salus-robot:humble-dev bash /ros2_ws/tools/gnss_initialization/smoke_guard_sim.sh
```

Se añadió además un arranque sintético en curva durante 2 s, con curvatura
0,15 m⁻¹, seguido de avance recto hasta recorrer 15 m. El cálculo real de
rumbo esperó hasta disponer de una ventana recta. Con yaw inicial erróneo de
180°, el primer rumbo válido llegó a los 14,50 s: el guard corregido terminó
a 0,0068 m y <0,001° del movimiento sintético, y entró en `TRACKING`; alcanzó
5° a los 2,00 s desde el rumbo válido. La variante anterior terminó a 15,22 m
y 30,86°. Este modelo cinemático simplificado no sustituye una vuelta en
Gazebo. Repetición:

```sh
python3 tools/gnss_initialization/compare_ekf_2hz.py --yaw-error 180 --curve-duration 2 --output artifacts/gnss-initialization/ekf-180-curve.csv
```

El perfil de simulación sólo sustituye las entradas configuradas del EKF cuando
`gnss_guard_mode:=active`. Los modos `off` y `shadow` conservan incluso las
entradas de un YAML EKF personalizado. La regresión está cubierta por
`test_gnss_guard_sim_launch.py`; el smoke activo se repitió con éxito tras el
ajuste.

Validación previa de las pruebas cortas: compilación completa y suite
`colcon` en contenedor sin red, 1648 pruebas, cero fallos y cinco omitidas;
seis pruebas adicionales de la variante experimental aprobadas. El smoke de
composición activo descrito arriba también pasó. En ese corte, la patrulla Polo completa y
la comparación con bags históricos seguían pendientes.

### Comparación GPS durante Polo del 14 de diciembre

Con guard activo y rumbo externo, hubo una transición por invalid_quality
recuperada en 0,21 s. En una ventana de 18 s con RTK_FIXED, comparando
por sello temporal con Gazebo (diferencia menor a 25 ms), la mediana
del error horizontal fue 0,319 m para GPS y 0,299 m para EKF global.
En otra ventana de 12 s fue 0,754 m y 0,751 m. Al reescalar en el análisis
los ejes de la proyección de 111320 m/grado con los radios de curvatura
WGS84 en el datum, las medianas bajaron a 0,028 m y 0,030 m (63 y 284
pares). El GPS antes y después del guard dio la misma mediana.
El efecto es compatible con un error de escala de simulación. No cambiar
sólo el GPS sin verificar también /fromLL, ruta, datum y obstáculos.
La corrida en curso cargó la versión previa del selector.

### Proyección WGS84 en simulación

El GPS y /fromLL comparten la proyección del elipsoide sobre el plano
tangente del datum. La altura de referencia es cero. El GPS compensa
la antena después de proyectar. /fromLL conserva el punto geográfico.
El generador de perfiles usa la misma función para la geometría relativa
y el rumbo inicial. Los desplazamientos del receptor simulado se generan
en el plano tangente. La ruta real con navsat_transform no cambia.

Las referencias independientes se calcularon con GeographicLib
LocalCartesian.Reverse en el datum de free.world. Para repetir el smoke
en el contenedor aislado con el workspace compilado, ejecutar
`CHECK_DISTANT_GPS=1 bash tools/gnss_initialization/smoke_guard_sim.sh`.
En reposo en (315, −180) m, el error mediano frente a Gazebo fue
0,0246 m para GPS, 0,0234 m después del guard y 0,0114 m para el EKF.
El límite de la prueba es 0,10 m para cada salida.

Comparación en movimiento sobre los mismos 79 fixes de Polo con 18,95 m
de desplazamiento. Se comparó la salida anterior con la reproyección
de /gps/fix usando el rumbo y brazo de antena del diagnóstico original
y la misma pose de Gazebo a menos de 25 ms. Error mediano de GPS
0,902 m antes y 0,024 m después. Es un cálculo paralelo, sin realimentar
el EKF de esa vuelta. Resultado agregado tras repetir los paquetes afectados
1698 pruebas, cinco omitidas, cero fallos.

### Polo WGS84 con selector corregido, 14 de diciembre de 2026

Corte parcial de la corrida salus-polo.KvZFEGIi. Perfil de 51 puntos,
35 m de espaciado, ventana de 120 m, máximo de 5 puntos, tres obstáculos,
continuidad, rumbo externo y guard activo. La primera solicitud llegó a
ACTIVE. Al acreditar 35/51 no se registraron bloqueos ni PLANNER_U_TURN.
Dos candidatos directos rechazados por clearance_degraded fueron resueltos
por GridBased en las mismas solicitudes (407601000000 y 434172000000).

El guard adquirió en 0,699 s. En la lectura RTK_FIXED seguía en TRACKING
con 6590 posiciones aceptadas, dos rechazadas, dos transiciones de estado,
cero recuperaciones y sin pausa enclavada. En 16,065 s de simulación y
21,38 m de desplazamiento, comparando con la pose física de Gazebo por
sello más próximo a menos de 25 ms, se obtuvieron los siguientes errores
horizontales en centímetros.

| Fuente | Pares | Mediana | Percentil 95 | Máximo |
|---|---:|---:|---:|---:|
| GPS proyectado | 107 | 2,61 | 5,38 | 7,90 |
| GPS tras el guard | 104 | 2,61 | 5,38 | 7,90 |
| EKF global | 482 | 3,49 | 12,79 | 19,84 |

La muestra valida el arranque y la proyección en movimiento con rumbo
externo. No acredita la vuelta completa, el inicio con rumbo desconocido
ni la precisión del hardware.

### Cierre de la vuelta del 14 de diciembre

La ruta pasó a ACTIVE a las 15:38:14 UTC, cambió de iteración con 50
acreditaciones y alcanzó 51/51 a las 16:03:01 UTC (24 min 47 s).
La última lectura antes de la parada automática lap_and_count fue 52,
pues el contador acumula ocurrencias de la siguiente vuelta.
No se registró bloqueo de ruta, PLANNER_U_TURN ni salida de TRACKING.
De 82 planes aceptados, 78 fueron directos y cuatro usaron GridBased
tras clearance_degraded. GUIDE_REPLAN omitió una guía auxiliar hacia
el 40. El registro de estado acredita el total acumulado, sin enumerar
cada visita por índice. Las cifras de precisión corresponden a la muestra
anterior. El guard real se mantiene desactivado por defecto. Quedan
pendientes los bags históricos y la validación en rover.
