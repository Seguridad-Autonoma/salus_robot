# Arranque GNSS y salida del reposo · 28 de diciembre de 2026

[Efecto de conservar el tiempo de origen del GPS sobre el guard y Nav2](gnss-clock-420.md).

## Qué cambia en el software

En el guard de inicialización, una posición podía confirmar un rumbo previo.
Si llegaba primero la posición, el último rumbo de una recta corta quedaba
esperando otra posición. Esto explica la diferencia de autorización según el
orden de entrega. Los saltos al reanudar con el filtro ya alineado tienen
otro origen y requieren otra validación.

La [política](../../../src/salus_localization/salus_localization/gnss_initialization_policy.py)
evalúa el par cuando llega la segunda observación. Conserva como máximo una
posición y un rumbo pendientes. Para un par válido, el rumbo puede preceder
a la posición hasta 0,60 s o seguirla hasta 0,15 s. La siguiente confirmación
exige sellos posteriores a los dos ya consumidos. Se mantienen tres pares
coherentes, tolerancias de 0,5 m y 5°, calidad, vigencia, reversa y pausa.
La [regresión de política](../../../src/salus_localization/test/test_gnss_initialization_policy.py)
cubre ambos órdenes, muestra ausente, repetición e interrupciones. La
[prueba del nodo](../../../src/salus_localization/test/test_gnss_initialization_guard.py)
comprueba el estado publicado.

El cambio se limita a la adquisición y la realineación. El contrato de
mensajes, las autoridades de TF, los parámetros instalados y los actuadores
se conservan. Para revertir el cambio de política, restaurar la versión
previa de la política y sus pruebas en una rama de revisión y repetir el
smoke de adquisición. Restaurar la versión anterior reintroduce la
dependencia del orden. Los parámetros de ensayo se retiran por separado
omitiendo el archivo parcial en el banco.

## Decisiones de localización

| Pregunta | Decisión y alcance |
|---|---|
| [#463 · Salida del reposo](https://github.com/Seguridad-Autonoma/salus_robot/issues/463#issuecomment-8137022996) | Mantener el perfil instalado. El candidato de PC combina Q de posición de 0,50 m²/s, Q de rumbo de 0,02 rad²/s y varianza inicial de rumbo de 3,29 rad². En 13 salidas el mayor pico corregido bajó de 13,64° a 2,41°. El mayor p95 de la desviación declarada en X subió de 0,19 a 0,50 m. Esa desviación no mide error lateral físico. |
| [#464 · Antena](https://github.com/Seguridad-Autonoma/salus_robot/issues/464#issuecomment-8137552328) | Conservar navsat_transform, datum y brazo de 0,66 m hacia adelante y 0,20 m a la izquierda. El comparador con rumbo propagado y el de covarianza adicional no mejoraron de forma repetible. No añadir un retardo fijo. |
| [#465 · Giro](https://github.com/Seguridad-Autonoma/salus_robot/issues/465#issuecomment-8138693512) | Conservar el giro seleccionado a 10 Hz y su varianza Z observada de 1,21847 × 10⁻⁷ (rad/s)² como referencia provisional. RAW a 20 Hz sirve de contraste. Evitar una resta constante y la fusión duplicada. |

### Qué explica la antena

Al cambiar 10° el rumbo, la compensación puede cambiar unos 12 cm aunque
la antena esté quieta. En 843 pares, la longitud del brazo se reprodujo con
menos de 1 mm de diferencia. En los 687 con asociación angular única, el
desfase mediano entre el fix y TF fue de 41 ms y el p95 de 86 ms. En las
13 salidas, la mayor variación por paso atribuible al giro del brazo bajó
de 16,29 a 2,95 cm con el candidato. Interrumpir la realimentación en dos
salidas cambió los picos de 2,41° a 2,49° y de 0,90° a 1,03°.

Sobre 46 pares comunes con LiDAR, el desacuerdo lateral RMS fue 7,82 cm
con el candidato solo, 7,88 cm propagando rumbo, 7,85 cm ponderando la
covarianza y 7,97 cm con ambas alternativas. Solo cinco pares superaron o
igualaron 5° de giro. La reversa y las pérdidas con recuperación se probaron
en simulación. El [banco](../../../tools/offline_ekf_replay/README.md)
incluye una regresión para ambos sentidos que exige compensar con el rumbo
correspondiente al instante pedido aunque se haya recibido uno posterior.

### Qué explica la Pixhawk

El 21/12 la integral durante 50,9 s de reposo fue −31,697°. El cambio de
TF global fue +0,002° y el estimado por LiDAR fue −0,0038°. El 27/12 la
[comparación de canales](https://github.com/Seguridad-Autonoma/salus_robot/issues/465#issuecomment-8137831880)
permitió atribuir casi toda la diferencia de ese día al término AHRS.
En la [patrulla del 28/12](https://github.com/Seguridad-Autonoma/salus_robot/issues/465#issuecomment-8138456085),
la diferencia de integrales de giro en 146,9 s fue 69,17° y la contribución
de AHRS fue 68,87°. La trayectoria local también depende de la rueda.
Faltan los registros internos para atribuir el caso del día 21. En Rover
4.5.7, la preferencia del núcleo 0 tampoco demuestra qué núcleo estuvo activo.

Al reproducir en PC la misma rueda con los dos giros y el perfil combinado,
RAW redujo el máximo de corrección angular de 3,31° a 2,22°. En cinco
degradaciones FLOAT sintéticas de dos segundos, el desacuerdo lateral RMS
de desplazamiento de antena frente a posiciones retenidas pasó de 6,3 a
11,0 cm. Al repetir una curva aislada pasó de 4,3 a 18,5 cm. Se reconstruyeron
el datum, la calidad y la covarianza GNSS. Son pruebas sobre trayectoria
grabada, sin reacción del vehículo a los cambios de estimación.

Al simular la vuelta a 2 Hz, los 196 diagnósticos observados permitían
iniciar una ruta. Con un corte de giro de dos segundos siguieron publicando
los EKF. La admisión se retiró temporalmente sin pedir pausa. La frecuencia
debe comprobarse en el canal consumido tras arranque y reconexión antes de
considerar RAW. Una pausa de misión y la admisión de una ruta son mecanismos
distintos. Conservar los límites de navegación sin posición verificada.

## Salida en curva con Nav2 · 28/12/2026

El [guard integrado](https://github.com/Seguridad-Autonoma/salus_robot/pull/467)
se usó en los dos perfiles. El perfil instalado sigue igual. En el banco de PC
se aplicó al segundo EKF únicamente el archivo de ensayo
[balanced.yaml](../../../tools/offline_ekf_replay/gnss/balanced.yaml).
El efecto observado corresponde al conjunto de tres cambios de la tabla de
localización. No se aisló el aporte de cada uno en este ensayo.

### Seguimiento en simulación

Se ejecutaron el guard activo, selector, navsat_transform y EKF global de
4f50d0e, con robot_localization 3.5.4 y el controlador de Nav2 de Humble.
FollowPath usó ObservedRpp, WaypointGoalChecker, 20 Hz, anticipación de
2,2 s y consigna de 1,6 m/s. Cada filtro produjo su propia transformación
map → odom. El plan fijo en map incluyó un arco de 70° y salida recta.
Cada par compartió la geometría, la semilla y el ruido RTK fijo de 1,3 cm
por eje a 2 Hz con 20 ms de edad. La odometría local sintética tuvo un
exceso de velocidad del 2 % y giro cinemático conocido.

El modelo Ackermann usó 0,94 m entre ejes, conversión de mando del producto,
tope de 18°, PI 8,4/8,4 cada 30 ms, 180 ms de demora del motor, ganancia
de giro 0,864 y 94 % de la velocidad objetivo en régimen. Son hipótesis de
simulación. Se excluyeron Gazebo, obstáculos, Smac, replans y hardware.

[Resultados de los 16 pares y dos controles](gnss-nav2-pairs.csv).
Cada caso c indica semilla, reposo en segundos, radio en metros y sentido
(+1 izquierda, −1 derecha). Se cruzaron dos semillas, dos reposos (9,3 y
31,2 s), dos radios (3 y 4,5 m) y ambos sentidos. Se compararon base y
balanced dentro de cada caso. Las 32 acciones finalizaron con estado 4.
En la salida se mantuvo la autorización, sin pausas. Se admitió la misma
cantidad de posiciones dentro de cada par y ningún rumbo por desplazamiento.

| Mediana entre casos | Base | Combinado | Pares con reducción |
|---|---:|---:|---:|
| Pico de corrección de rumbo | 10,31° | 0,76° | 16/16 |
| Mayor salto angular de map → odom | 10,28° | 1,13° | 16/16 |
| Mayor cambio entre órdenes angulares | 0,120 rad/s | 0,018 rad/s | 14/16 |
| Suma de cambios absolutos de mando angular | 0,703 rad/s | 0,193 rad/s | 15/16 |
| RMS lateral en 8 m | 21,08 cm | 18,97 cm | 13/16 |
| Pico lateral en 8 m | 33,49 cm | 31,76 cm | 14/16 |

Los picos y cambios de mando cubren los primeros 2,92 s. Para rumbo se
descuenta la integral trapezoidal del giro entre publicaciones. Para
mando se comparan órdenes sucesivas con avance superior a 0,05 m/s.
El error lateral se obtiene de la posición verdadera simulada respecto
al plan cada 5 cm. El porcentaje al límite mide la fracción de esos
puntos con mando absoluto de al menos 59,5 %. En tres pares el RMS lateral
aumentó entre 0,46 y 0,78 cm.

El calentamiento corrió a 3× hasta un segundo antes del plan y el
seguimiento a 1×. Los controles verifyA (izquierda, 4,5 m, 31,2 s,
semilla 1) y verifyB (derecha, 3 m, 9,3 s, semilla 2) se repitieron
enteros a 1×. En cada par se descartó el intento inicial por timeout de
lifecycle antes de enviar el plan y se repitieron ambas ramas tras dar
0,5 s más al descubrimiento. El pico de rumbo volvió a bajar. En A el
RMS lateral pasó de 15,49 a 16,81 cm. En B el mayor cambio de mando pasó
de 0,023 a 0,033 rad/s. Se mantienen fuera de las medianas.

### Datos reales reservados y próxima prueba

En la [salida reservada del 28 a la 01:24:59 ART](https://github.com/Seguridad-Autonoma/salus_robot/issues/463#issuecomment-8139510412)
el pico de rumbo bajó de 2,09° a 1,08°. El RMS lateral de predicción del
desplazamiento de la antena aumentó de 3,00 a 7,73 cm al apartar los dos
últimos puntos RTK. También aumentó al reservar los puntos tercero y cuarto.
Esta medida permite contrastar el estimador. El vehículo siguió las órdenes
del sistema activo durante toda la captura. Las otras dos izquierdas del
27 mejoraron, con sensibilidad de una a 50 ms de desfase. La derecha
exploratoria tuvo un intervalo de 202 ms y se excluyó del grupo principal.

## Verificación pendiente

1. En #463 mantener el perfil operativo. Registrar en automático salidas en
   ambos sentidos con reposo superior a 4 s, giro local de al menos 10°
   en 2,92 s y sin intervalos de odometría superiores a 150 ms. Registrar
   rueda, IMU, RTK, fix con covarianza, ambas odometrías, TF, guard y mando
   final. Separar manual, frenado y recuperación. Reproducir en PC con el
   mismo guard y comparar admisión y posición independiente además del
   rumbo. Registrar también fallos y exclusiones. No activar el candidato
   sin resolver el desacuerdo lateral y acordar una prueba supervisada.
2. En #465, contrastar la curva con LiDAR simultáneo, identificar el primario
   efectivo si hay registros y comprobar degradación en misión y reconexión
   en PC. Mantener separados el estudio de la IMU y la conversión de rueda.
3. En [#417](https://github.com/Seguridad-Autonoma/salus_robot/issues/417),
   falta verificar el diagnóstico en Cockpit y la transición real de RTK
   tras un reinicio autorizado. Conservar privados los registros y coordenadas.

Este trabajo aporta pruebas de software y análisis de registros. No cambia
el estado de validación física ni autoriza despliegues o movimiento.
