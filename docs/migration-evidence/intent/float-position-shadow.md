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
