# Curvatura medida de rueda · #459

## Alcance

Determinar si el ángulo centrado de la ESP32 clásica predice el giro del
chasis en avance automático. Comparar dos cálculos fuera de línea con las
mismas observaciones. Conservar el signo y las unidades del sensor en UART y
DriveTelemetry, el recorte del adaptador, la dirección de marcha, la autoridad
de TF y los filtros actuales. El ajuste experimental nunca entra en ROS.

La [entrada de 20 Hz](wheel-samples-20hz.md) y la telemetría de 10 Hz deben
identificarse por separado. Para decidir se necesita comprobar ambos sentidos,
rectas, velocidad, desfase y trayectoria con referencia independiente. Los
registros de campo se mantienen fuera de Git.

## Reproducción en PC

Desde la raíz con Python 3 y NumPy, indicar el directorio privado de CSV,
la sesión de ajuste y después las de contraste. La herramienta no importa ROS.
El test del adaptador real sí necesita el entorno Humble del proyecto.

```bash
python3 tools/wheel_curvature.py "$DATOS" 18a 18b 21 26 27
PYTHONPATH=tools python3 -m unittest tools/test_wheel_curvature.py
python3 -m pytest -q src/salus_localization/test/test_wheel_telemetry_replay.py
```

CSV ordenados, sin encabezado, con punto decimal, tiempos en segundos Unix
y banderas 0/1. Evitar duplicar una sesión con otro reloj en la misma corrida.

| Sufijo de cada sesión | Columnas después del tiempo |
|---|---|
| `-samples.csv` o, si falta, `-drive.csv` | Grados centrados y velocidad Hall en m/s de DriveTelemetry, válido |
| `-imu.csv` | Componente z de velocidad angular de `/imu/data` en rad/s |
| `-cmd.csv` | Velocidad lineal y angular de `/cmd_vel_final`, fuente, freno en % |
| `-fix.csv` opcional | Este y norte locales en metros de la antena GNSS, válido |
| `-gps.csv` opcional junto con fix | Componentes horizontales en m/s de `raw/gps_vel` |

La columna válida de rueda exige ready, fresh, drive_enabled, speed_valid y
steer_valid, sin estop, freno aplicado ni reversa solicitada. El ensayo excluye
ángulos inválidos aunque el nodo real admita degradar a cero. Esta selección
no prueba que la lectura Hall sea físicamente posible. Esa protección se
sigue en #415 y el filtro de pulsos en Seguridad-Autonoma/ESP32_SALUS#28.

Usar recepción del grabador para replicar el histórico. Como control repetir
con los sellos de cada sensor y conservar recepción de la orden sin sello.
Para GNSS usar la posición sin fusionar de `/salus/gps/fix` o
`/global_position/raw/fix`. Proyectar respecto del primer punto con los radios
de curvatura locales de WGS84. Exigir fix válido y el estado RTK fijo más
próximo a ≤ 0,8 s por recepción con correcciones frescas. Mantener filas
inválidas marcadas para impedir puentes. La calidad observada a 1 Hz no
garantiza cada fix individual.

## Método y límites

- Calcular `ω = −v tan(clip(ángulo, ±30°)) / 0,94` con conversión a radianes.
  Ajustar una vez `k = Σ(ω·gyro) / Σ(ω²)` sobre medias de curva de 18a.
  El sesgo es predicción menos IMU. El RMS usa los errores de las medias
  por segundo. Cada ventana pesa igual.
- Avance ≥ 0,55 m/s, AUTO > 0,1 m/s sin freno a ±100 ms e IMU a ±80 ms.
  Agrupar por segundo entero. Mínimo 13 muestras a 20 Hz o 7 a 10 Hz,
  cobertura ≥ 0,65 s y hueco máximo 0,25 s. Para comparar retardos usar la
  intersección de muestras disponibles en los cuatro desplazamientos.
- Curva si la magnitud del ángulo medio alcanza 8°, recta si es menor que 3°.
  Sensor negativo significa izquierda. Separar velocidades en 1 m/s. Contar
  rachas de segundos consecutivos del mismo signo como aproximación a maniobras.
  Una discontinuidad puede dividir una maniobra y las rachas de distintos
  subconjuntos no son sumables.
- Inversión si se cruzan ambos umbrales de ±3° dentro del segundo. Marcar
  aparte segundos con datos inválidos, parada, freno o cambio de autoridad
  hasta 0,3 s antes o después. Curva estable exige ausencia de ambos eventos
  y desviaciones de ángulo y velocidad menores que 2° y 0,1 m/s.
- Comparar velocidad en segundos estables con al menos dos medidas GPS
  emparejadas a ±80 ms con fixes válidos. Para trasladar la rapidez al centro
  usar `v = sqrt(rapidez² − (ω x)²) + ω y` con la media de giro IMU. Es un
  diagnóstico que depende del giro y supone velocidad lateral nula.
- Contrastar por separado con posición RTK sin IMU ni EKF. Integrar velocidad
  y giro a mitad de intervalo, trasladar a la antena nominal (0,66 y 0,20 m)
  y comparar nueve fixes a 2 Hz, con intervalos entre 0,3 y 0,7 s y huecos
  de rueda ≤ 0,20 s. Usar bloques sucesivos sin reutilizar intervalos.
  Alinear el origen y el primer desplazamiento de dos intervalos sin escalar.
  Comparar posición final y dirección del último desplazamiento de dos
  intervalos. Ambos desplazamientos deben medir al menos 0,5 m en GNSS.
  Un bloque de giro requiere algún dato de ≥ 8° en magnitud, incluso si la
  media de un segundo no llega al umbral. Es una prueba de forma local de
  trayectoria de antena, sensible al desfase y a la geometría del montaje.
  No mide el rumbo absoluto del chasis ni el error de localización global.

## Evidencia de campo · 27/12/2026

- 18a y 18b proceden del banco de PI del 18/12. El primero incluye distintas
  ganancias. El cierre del segundo documenta Jetson 7dfab464 y ESP32 89e9c613
  con PI 8,4/8,4. No se asignó esa versión a cada bolsa del barrido.
- El 21 se conservan fragmentos de patrulla de la campaña 89fae56 y 7e10be1.
  El 26 corresponde a captura F en 96f1ae3 y bdb10b8. En ambos se reconstruye
  la entrada desde telemetría de 10 Hz.
- El 27 se escucharon diez minutos de patrulla en Jetson 53f0243. La última
  lectura de versión previa a este registro en ESP32_SALUS#28 fue 88668706.
  No se interrogó la placa durante la captura. El observador fue pasivo y
  best effort. Las tasas son nominales y se descartaron huecos sin rellenar.
- Con el reloj de recepción, el ajuste da **0,821294**. Sobre 18b, 21 y 26
  se reproducen 24 ventanas en 16 rachas con RMS 0,04941 → 0,01449 rad/s.
  Las rectas de entrenamiento empeoran de 0,01573 a 0,01612 rad/s.

| Curvas | Entrada | Segundos / rachas | Sesgo actual → k | RMS actual → k, rad/s |
|---|---|---:|---:|---:|
| 18a · ajuste | 20 Hz | 87 / 40 | +0,01810 → +0,00543 | 0,05192 → 0,01202 |
| 18b | 20 Hz | 12 / 6 | +0,01446 → +0,00869 | 0,05048 → 0,01401 |
| 21 | 10 Hz | 6 / 5 | +0,02620 → −0,00186 | 0,03913 → 0,01470 |
| 26 | 10 Hz | 6 / 5 | −0,01558 → −0,01146 | 0,05604 → 0,01523 |
| 27 | 20 Hz | 41 / 20 | +0,02567 → +0,00450 | 0,04869 → 0,01425 |
| Contraste completo | mixto | 65 / 36 | +0,01984 → +0,00321 | 0,04896 → 0,01434 |

| Contraste fuera del ajuste | Segundos | Sesgo actual → k | RMS actual → k, rad/s |
|---|---:|---:|---:|
| Curva izquierda | 44 | +0,04827 → +0,00117 | 0,05120 → 0,01213 |
| Curva derecha | 21 | −0,03973 → +0,00749 | 0,04388 → 0,01812 |
| Curva < 1 m/s | 33 | +0,02481 → +0,00088 | 0,04793 → 0,01204 |
| Curva ≥ 1 m/s | 32 | +0,01471 → +0,00562 | 0,05000 → 0,01638 |
| Curva estable | 34 | +0,03337 → +0,00572 | 0,05285 → 0,01318 |
| Recta | 833 | +0,01084 → +0,00996 | 0,01647 → 0,01474 |
| Inversión de dirección | 13 | +0,00829 → +0,00793 | 0,02515 → 0,02573 |
| Cerca de parada, cambio de autoridad o dato inválido | 40 | +0,00837 → +0,00595 | 0,03239 → 0,01471 |

El RMS mejora en 35 de 36 rachas de curva. En las 64 ventanas comunes al
barrido de IMU de −100, 0, +100 y +200 ms respecto de rueda, el RMS actual
es 0,05197 / 0,04897 / 0,04964 / 0,05326. Con k se obtiene
0,02009 / 0,01442 / 0,01334 / 0,01796 rad/s. No se eligió el mejor retardo
para informar el resultado principal.

### Verificaciones de la patrulla nueva

De 20:08:52 a 20:18:52 ART hubo 11 617 muestras de rueda y 5880 de IMU.
En 10 457 pares válidos por sello exacto, la fórmula actual reprodujo el
giro publicado en `/wheel/odometry` sin diferencia numérica. Repitiendo
por sellos de sensor se obtienen 42 ventanas de curva y RMS 0,04884 →
0,01418. Con telemetría de 10 Hz por recepción se obtienen 36 y 0,04927 →
0,01493. No se suman estas repeticiones a la validación.

En 20 segundos de curva estable con GPS, Hall promedió 1,101 m/s, la antena
1,051 y el centro estimado 1,059. Sustituir solo la velocidad baja el RMS
de 0,04905 a 0,03821 rad/s. Con Hall y k baja a 0,01350. En 332 segundos
de recta estable, Hall promedió 1,490 y el centro 1,458 m/s. La diferencia
de velocidad influye, sin explicar todo el efecto. En las 14 izquierdas con
GPS el ángulo medio fue −16,7° a 1,03 m/s y en las seis derechas +10,9° a
1,28 m/s. No atribuir la diferencia de errores exclusivamente al sentido.

Con posición RTK del 27, mejoran 11 de 15 finales de bloque de giro. El
RMS de posición baja de 0,319 a 0,267 m y el de dirección del desplazamiento
de 5,73° a 4,73°. El 21 mejoran dos de cinco finales y el 26 no hay bloques
de giro admisibles con ese reloj. En conjunto mejoran 13 de 20 finales
(0,301 → 0,259 m) y 10 de 20 direcciones (5,44° → 4,45°). La mejora media
no es uniforme. Ni el RTK fijo ni el menor RMS demuestran que la ruta
completa, el EKF o el seguimiento de Nav2 hayan mejorado.

## Decisión

Conservar el modelo actual en el robot. El factor resume una diferencia
repetible en el giro, pero mezcla geometría, velocidad y dinámica. En una
derecha de 8,12° a 1,54 m/s del 27, la IMU dio −0,231 rad/s, el cálculo actual
−0,233 y el candidato −0,192. Se repite con el reloj de los sensores. La
ventana precede a un freno de seguridad. La clase estable solo describe
la dispersión durante ese segundo.

En Gazebo, `sim_gazebo_backend.py` obtiene un ángulo central de articulaciones
o de la propia odometría. El banco histórico de PI ya usaba 0,864 en su
planta de giro. No aplicar la ganancia a ninguno ni invertirla en el mando.

Antes de tocar el modelo, contrastar ambos sentidos con el mismo rango de
ángulo y velocidad, comprobar el cero mecánico, la batalla y la posición
real de antena. Medir ángulos físicos de ambas ruedas y distancia por vuelta
bajo carga. Conservar sincronizados Hall, sensor, IMU, GPS y freno. Si la
mejora persiste en una sesión independiente sin perder precisión en rectas,
inversiones o un sentido, evaluar un único factor en la entrada de odometría
del perfil real, reversible a 1. Dejar intacto el valor del sensor.

## Cierre del estudio de escala · 28 de diciembre de 2026

**Decisión de medición.** Conservar la conversión actual. En la
[patrulla de contraste](https://github.com/Seguridad-Autonoma/salus_robot/issues/459#issuecomment-8138703588)
el factor de giro congelado redujo el desacuerdo RMS frente a RAW a 20 Hz
de 0,0503 a 0,0133 rad/s en 13 ventanas de curva. Solo cuatro fueron
estables y del mismo lado. Al combinar las escalas previas de avance y giro
mejoraron 26 de 33 bloques de posición de antena, pero solo cuatro de las
ocho curvas. Cambiar 100 ms la asociación temporal también puede invertir
la conclusión sobre el rumbo. La [comparación de IMU](https://github.com/Seguridad-Autonoma/salus_robot/issues/465#issuecomment-8138693512)
muestra por qué el giro directo tampoco basta para calibrar la dirección.

El comparador de trayectorias ahora examina todas las órdenes registradas
entre el primer y el último fix del bloque, incluidos sus extremos. Descarta
un freno, una interrupción del avance solicitado o una salida de automático
aunque ocurra entre dos muestras de rueda. La regresión inyecta un freno
a mitad del intervalo de 50 ms. En los 113 bloques históricos aceptados
no apareció ese caso. Las cinco sesiones reproducen los resultados previos.
La comprobación depende de que la orden conste en el registro.

El estudio de escala no acredita la latencia desde la adquisición del AS5600
hasta la recepción en la Jetson. El [seguimiento de dirección](https://github.com/Seguridad-Autonoma/salus_robot/issues/420)
conserva la auditoría de tiempos, calibración y margen por sentido. Antes
de aplicar cualquier factor se mantienen las comprobaciones físicas previas.
