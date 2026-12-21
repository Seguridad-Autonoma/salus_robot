# Posición RTK FLOAT en un segundo EKF · #417

## Alcance

La primera investigación de [rumbo](rtk-course-recovery.md) encontró
estabilidad relativa en FLOAT. El error absoluto necesita una referencia.
En las capturas del 21/12/2026 la covarianza de posición fue idéntica en
las 502 observaciones. No se utiliza ese valor como garantía de precisión.

El ensayo compara dos procesos Humble de robot_localization con parámetros
del perfil global real y TF desactivado. Ambos reciben la misma odometría,
las mismas posiciones FIXED admitidas y el mismo rumbo protegido. Solo el
segundo añade odom2 con X e Y de /trial/weak_xy. Su salida /trial/assisted
no vuelve al guard ni al primer EKF. Los dos tópicos son Odometry, reliable,
profundidad 10, creados y destruidos dentro del ensayo sin red. No hay
launch, parámetro de activación, autoridad TF ni conexión con el rover.
La fuente de orientación sigue siendo la existente, sin usar el curso visual
para navegar. No se llama a set_pose ni se falsea RTK de campo.

## Criterios experimentales

- Se requiere una posición FIXED aceptada en TRACKING con rumbo confirmado,
  admisión vigente y residuo de hasta 20 cm. Sin ese origen el arranque
  en FLOAT permanece sin correcciones.
- La referencia dura hasta 12 s. Rechazar cambio de fuente, aumento de CRC,
  retroceso del contador o discontinuidad de posición superior a 1 s.
  Exigir recepción y entrega activas, correcciones frescas de hasta 2,5 s
  incluyendo transporte y avance del contador en 2 s.
- Comparar con la predicción del filtro estricto alineada hasta 120 ms.
  El residuo admisible crece desde 8 cm a 3 cm/s hasta 35 cm. Contrastar
  también con el recorrido integrado desde FIXED por velocidad de rueda
  y giro de IMU. Más de 10 cm de desacuerdo revoca el origen. Un par
  desincronizado descarta la ventana. La rueda puede compartir error con
  la odometría, especialmente con deslizamiento.
- Exigir cinco observaciones en al menos 1,9 s dentro de 2,6 s con dispersión
  máxima de residuos de 12 cm. La corrección llega como máximo a 1 Hz.
  La desviación asignada en metros es 0,35 más 0,02 por segundo desde FIXED
  más la dispersión. La varianza por eje nunca baja de la mayor de las dos
  varianzas de entrada. Es una ponderación experimental sin calibrar.
- Sin condiciones suficientes, el segundo EKF sigue su predicción local.
  La vuelta a FIXED descarta la ventana y usa la vía estricta. El árbitro
  y la autorización autónoma conservan su comportamiento.

## Reproducción

Desde la raíz del workspace compilado en Humble con install/setup.bash
cargado, red Docker none y dominio ROS exclusivo, ejecutar cada escenario
en un proceso nuevo. La captura privada se entrega por stdin y el replay
solo imprime agregados. El inicio corresponde a un intervalo estacionario.

```bash
python3 tools/replay_float_position.py --stationary-start 1797884774 < captura-concatenada.jsonl
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
for scenario in drift bias jump ramp small; do
    python3 tools/check_float_position.py "$scenario" || exit 1
done
```

Las tres ventanas privadas se deduplicaron por sello de cabecera, usando
el último mensaje anterior de cada sensor. El replay usa tiempo de muestra,
sin reconstruir latencias de entrega ni reproducir el reloj del receptor.
Se observaron 502 posiciones, 226 estados tipados FLOAT y ningún FIXED.
En 50 posiciones faltó estado tipado vigente y las 452 restantes carecían
de referencia confirmada. No se admitió ninguna. En una prueba hipotética
se tomó la primera posición de 12 s en reposo como origen relativo.
Se aceptaron seis correcciones, se descartó un par por desfase temporal
con la rueda y se rechazaron todas las posiciones al sumar un metro.
Esta variante solo mide estabilidad local.

## Comparación del 21/12/2026

La trayectoria sintética va al este a 0,92 m/s desde t=6 hasta t=21 s.
Se pierde FIXED en t=13 y se recupera en t=23 s. El ensayo toma la mediana
del error horizontal respecto a la trayectoria conocida entre t=21,5 y
t=23 s, durante la parada previa al retorno a FIXED. Las cifras corresponden
a una ejecución por escenario y no acotan el error en campo.

| Perturbación durante FLOAT | EKF estricto | Segundo EKF | Correcciones FLOAT |
|---|---:|---:|---:|
| Odometría local +0,032 m/s en marcha, rueda sin sesgo | 23,32 cm | 3,95 cm | 8 |
| Salto GNSS de 1 m | 2,25 cm | 2,25 cm | 0 |
| Sesgo GNSS constante de 18 cm | 2,25 cm | 2,25 cm | 0 |
| Sesgo GNSS creciente de 2 cm/s | 2,25 cm | 2,70 cm | 3 |
| Sesgo GNSS constante de 7 cm | 2,25 cm | 5,99 cm | 8 |

La primera versión con umbral fijo de 35 cm dejó pasar el sesgo de 18 cm,
con error de 16,69 cm. La referencia temporal lo rechazó. El caso creciente
aún llegaba a 12,83 cm antes de añadir el control de rueda e IMU.
Las cinco pruebas conservaron la ruta bloqueada en FLOAT y en la parada
posterior. La readmisión ocurrió a t=28,5 s tras 3,5 s de avance en FIXED.

**Decisión**. Mantener el experimento fuera de autonomía. Un sesgo pequeño
y sostenido aún empeora una predicción buena. El ensayo favorable separa
el error de odometría local de la lectura de rueda. No representa una
pérdida de adherencia que afecte a ambas. Se necesitan transiciones reales
FIXED → FLOAT → FIXED con referencia externa, variación de velocidad,
giros, deslizamiento y obstrucciones. Medir máximos y percentiles además
de medianas, y compararlos con los márgenes reales de las rutas antes de
considerar cualquier promoción.

## Continuidad del guard en ruta · 21/12/2026 · #417

Este ensayo del guard usa el EKF de producción con entradas protegidas.
La asistencia XY experimental anterior queda desconectada. El guard conserva
la admisión cerrada durante FLOAT. Solo recupera una confirmación anterior
si observa el paso de FIXED a FLOAT fresco con admisión vigente, sin reversa,
con EKF e IMU vigentes, velocidades de ruedas y EKF hasta 0,03 m/s, giro hasta
0,02 rad/s, variación de pose hasta 10 cm y 2°. La ventana completa dura
hasta 4 s, incluyendo la recuperación. Requiere tres posiciones FIXED
coherentes a 15 cm o menos de la referencia y el regreso a TRACKING.
La prueba de arranque parte de un rumbo ya confirmado. El arranque en frío
sigue requiriendo evidencia de orientación.

En DEGRADED o RECOVERING se solicita pausa por dead_reckoning_limit tras
6 m o 8 s de movimiento acumulado sin posición confiable. Se toma la mayor
velocidad entre ruedas y EKF y se imputan 5 m/s si falta la medida válida.
Se integran muestras del reloj del guard cada 200 ms. El contador puede
superar el límite por un intervalo de muestreo, más la distancia de frenado.
Una parada conserva el saldo. TRACKING con posición reciente lo restablece.
La navegación inactiva confirmada y el RC fresco sin telemetría de navegación
quedan fuera de esta orden de pausa. Una pausa por límite utiliza el circuito
de realineación existente con vehículo detenido, navegación inactiva, diez
posiciones estables y confirmación posterior del curso en recta manual.
La misión queda pausada.

### Reproducción aislada

Desde la raíz compilada, ejecutar en contenedores independientes sin red.

```bash
for case in normal brief gap long silent reference; do
  docker run --rm --network none --cpus 3 -v "$PWD:/ros2_ws:ro" -w /ros2_ws \
    -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=71 salus-robot:humble-dev bash -c \
    "source /opt/ros/humble/setup.bash && source install/setup.bash && python3 -u tools/check_gnss_route.py $case" || exit 1
done
```

Se ejecutan controller_server de Nav2, FollowPath con Regulated Pure Pursuit
del perfil sin obstáculos y robot_localization de Humble. El ensayo inyecta
sensores sintéticos en los callbacks del guard, usa la salida EKF en TF
map a base_footprint y convierte pause_due en cancelación y frenado. Se
usa un costmap local sin obstáculos en map y SimpleGoalChecker a 0,65 m.
La ruta mide 20 m en X y cambia 3 m en Y con perfil cosenoidal. El modelo
cinemático a 20 Hz limita curvatura a 0,45 por metro y aceleración y frenado
a 1 m/s², con consigna de crucero de 1,6 m/s. Durante la pérdida se añade
0,018 rad/s de sesgo al giro odométrico. La medida de rumbo absoluta se
suprime durante la curva. Las posiciones llegan a 2 Hz.

El margen es el mínimo vertical entre las cuatro esquinas de la huella con
5 cm de relleno y los bordes en Y a ±1 m del eje, usando la trayectoria del
modelo independiente del EKF. Incluye el frenado. Una corrida local dio

| Caso | Resultado | Margen |
| --- | --- | --- |
| FIXED continuo | Meta sin pausa | 50 cm |
| FLOAT 2 s detenido y 2 s en curva, primer FIXED con salto lateral de 2,391 m | Arranque recuperado al tercer FIXED en reposo, salto rechazado y meta sin pausa | 32 cm |
| Silencio GNSS 2 s en curva | Meta sin pausa | 36 cm |
| FLOAT sostenido | Solicitud de pausa a los 3,7 s de pérdida y detención | 24 cm |
| Silencio GNSS sostenido | Solicitud de pausa a los 3,9 s y detención | 22 cm |
| Mismo silencio sin el nuevo límite, solo en el ensayo | Cruce del borde a los 5,55 s de pérdida | Fuera |

Los tiempos y márgenes varían con DDS y la carga. Es una prueba de ruta
cerrada con controlador y estimador reales en software. Quedan pendientes
la cadena completa de arbitraje y freno, latencias, adherencia, diferentes
anchos y velocidades y la validación de los límites con datos de campo.
La prueba no garantiza contención con otros sesgos ni ante una pérdida
de tracción común a los sensores. No se habilita la fusión XY de FLOAT.

## Observador pasivo de continuidad

Refs Seguridad-Autonoma/salus_robot#417. El banco de 398 m sobre 3269633
motivó llevar el cálculo de compatibilidad entre trayectoria y FLOAT a un
proceso independiente. Ningún launch lo inicia. No crea un segundo EKF ni
publica posiciones, TF, autorizaciones, pausas o comandos. El único publicador
observado fue /parameter_events de rclpy. No hay cliente de servicios,
servidor de relocalización ni opción para activar navegación.

Con el workspace Humble compilado y cargado, en una sesión de observación
autorizada, ejecutar en primer plano y terminar con Ctrl+C.

```bash
ros2 run salus_localization float_observer > observacion.jsonl
```

No iniciar un segundo guard. El proceso lee los tópicos existentes con QoS
de sensores. Necesita /salus/imu/data, /controller/drive_telemetry,
/odometry/local_global, /salus/gps/fix, /salus/hardware/gnss_primary/rtk_status,
/localization/gnss_guard/status, /localization/gnss_guarded y /odometry/gps.
Si faltan posiciones no hay una decisión por muestra. Un archivo vacío
no demuestra que la conducción sea confiable.

La referencia requiere posiciones FIXED ya aceptadas por el guard activo,
admisión confirmada, residuo hasta 20 cm y tres comparaciones de rumbo
coherentes con al menos 3 m desde cada inicio hasta el extremo común.
Se integra la velocidad del intervalo y el giro al final del paso según los
sellos del sensor. Debe comprobarse esa convención en las capturas físicas.
Se conservan intervalos de rumbo compatibles con 30.001 sesgos de giro.
La referencia original vence a los 300 s y se descartan trayectorias por
discrepancia, huecos, reversa o pérdida de evidencia. La ventana de renovación
no reinicia la trayectoria. Un salto incompatible con todas las hipótesis
marca conflicto inmediato. Las diferencias menores se evalúan a varias escalas.

Cada línea contiene tiempo ROS en segundos, motivo, candidate, unverified_m
y would_pause. candidate indica que se propondría una medición XY. No
confirma que un EKF la hubiera utilizado. would_pause es el evento hipotético
de conflicto o agotamiento del límite de 6 m u 8 s, sin arbitraje de misión.
El observador no reproduce la decisión final de Nav2. No escribe posiciones
ni identificadores del receptor. La actividad del guard real sigue siendo
independiente.

### Replay sin grafo ROS

El replay acepta líneas [tiempo de recepción, tópico, mensaje], omite
duplicados por tópico y sello y usa /imu/data como alias histórico.
Evalúa los callbacks en orden de entrada sin avanzar el temporizador de
silencio. No reconstruye temas ausentes ni inventa un anclaje FIXED.

```bash
cat heading1.jsonl heading2.jsonl heading3.jsonl | python3 tools/replay_float_observer.py
```

En las capturas privadas del 21/12/2026 hubo 502 posiciones distintas,
240 sin estado RTK vigente al procesarlas y 262 sin referencia confirmada.
No hubo candidatos. El replay histórico por sello de muestra de la primera
sección combina los archivos de otra manera. No se comparan sus recuentos
de estado ausente con el orden de recepción.

En un contenedor sin red el ejecutable instalado recibió mensajes sintéticos
por DDS, registró siete candidatos y marcó trace_discrepancy ante un salto
de 2,391 m. Los tests del adaptador cubren ruido de ±5 cm, vencimiento de la
referencia original, deriva, reversa, reloj y falta de datos. Las cinco rutas
de 398 m con más de 250 s en FLOAT corresponden al banco previo con dos EKF.
No validan el observador en campo. Falta una captura con FIXED confirmado,
tramo en FLOAT, retorno a FIXED, datos de ruedas e IMU sincronizados y una
referencia independiente de trayectoria. Evaluar carga y latencias antes de
considerar cualquier integración con control.
