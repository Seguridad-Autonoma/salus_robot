# Odometría de ruedas a 20 Hz

## Intención

La ruta física anterior calculaba odometría a la frecuencia de batería y
diagnóstico. El ESP32 ya envía unas 100 tramas por segundo. Se muestrea
la recepción UART a 20 Hz y se conserva la telemetría general a 10 Hz.
No se altera el firmware, la IMU, el arbitraje ni el envío de órdenes.

## Contrato y degradación

El perfil real integrado habilita un único flujo de muestras de ruedas
hacia Ackermann. Los perfiles independientes y la simulación por defecto conservan
la ruta anterior. El EKF local sigue siendo la única autoridad de
`odom → base_footprint`. El contrato y QoS se detallan en los README
de salus_control y salus_localization.

Cada ciclo toma la última trama disponible. Mientras esté fresca se
requiere una recepción monotónica nueva y se aproxima su sello ROS
restando la edad de recepción a la hora local. No es el sello físico del
sensor Hall. No se interpolan muestras. Antes de la primera recepción no
se publica. En silencio se omiten las repeticiones hasta vencer el plazo
de frescura existente. A partir de entonces se indica `fresh=false` y
Ackermann conserva el tratamiento de velocidad cero y el límite de
integración de 0,2 s. El valor numérico de la telemetría vencida puede
corresponder a la última muestra y nunca debe usarse sin validar frescura.

## Validación y reversión

Pruebas con UART inerte, ROS 2 Humble, Cyclone DDS, red aislada y sin
actuadores. Ver test_wheel_samples.py y test_real_mvp_launch.py.
Antes de desplegar, verificar carga y temporización del controlador,
covarianzas del EKF con muestras correlacionadas, distancia integrada,
pérdidas del enlace, RC, E-stop y distancia de parada. Para revertir,
restaurar conjuntamente la entrada original de Ackermann y desactivar
el publicador en el perfil integrado. Estado ported, hardware_validated false.

## Mediciones locales del 18 de diciembre de 2026

Se reemplazó el transporte del controlador por un cliente inerte que entrega
velocidad constante de 1 m/s, dirección recta y sellos cuantizados a 10 ms.
Se suscribió un observador a los dos canales generales y a la odometría. Se
midieron cuatro ventanas de ocho segundos en orden anterior, nuevo, nuevo,
anterior con las mismas clases de controlador y Ackermann. La velocidad se
integró con error menor a 0,25 m sobre 8 m. Las dos pruebas nuevas congelaron
la recepción 0,7 s y comprobaron velocidad cero, seguidas por 0,4 s de
recuperación con avance positivo menor a 0,45 m.

| Ventana | Ruedas (Hz) | Telemetría JSON y DriveTelemetry (Hz cada una) | CPU del proceso (% de un núcleo) |
|---|---:|---:|---:|
| Anterior 1 | 10 | 10 | 10,61 |
| Nueva 1 | 20 | 10 | 13,61 |
| Nueva 2 | 20 | 10 | 13,85 |
| Anterior 2 | 10 | 10 | 9,59 |

La CPU incluye el observador y excluye el EKF. No se extrapola a la Jetson.

En un segundo ensayo se ejecutó el launch local de Ackermann y EKF con la
configuración física, una IMU sintética a 10 Hz y la misma fuente inerte,
sin abrir dispositivos. Tras tres segundos de arranque se midieron ocho
segundos por perfil. El anterior produjo 10 Hz de TF local y el nuevo
22,91 Hz. El p95 entre sellos de TF pasó de 100,66 a 55,52 ms. La frecuencia
del filtro depende también de la fase de la IMU. Es un ensayo corto de
cadencia, no una validación de precisión, latencia de Nav2 ni frenado.

## Comparación de frecuencias en Gazebo · 18/12/2026

El perfil integrado de simulación admite `sim_wheel_hz:=10` (predeterminado)
y `sim_wheel_hz:=20` para `vehicle_io_profile:=legacy`. La variante rápida usa
el temporizador de 50 ms y conecta Ackermann a /controller/wheel_samples.
El perfil canónico mantiene su fuente independiente. No cambia la frecuencia
de telemetría general ni la configuración de los filtros.

El controlador simulado toma la última recepción de odometría y evita
repetir muestras frescas. Usa la hora ROS del muestreo, igual que la
telemetría simulada. Restar un intervalo de tiempo de pared al reloj
acelerado de Gazebo distorsionaría el sello. El transporte UART conserva
el cálculo anterior. La simulación no reproduce la latencia física de UART.

Sobre una misma captura de velocidad física de 4e483e4 entre 25 y 82 s,
se muestreó el último valor disponible a intervalos de 100 y 50 ms, con
desfases iniciales en pasos de 5 ms. El error absoluto medio del valor
retenido pasó de 0,00216 a 0,00132 m/s. El retraso medio de muestreo tras
la primera lectura sostenida por debajo de 0,05 m/s pasó de 47,5 a 22,5 ms.
Estas cifras describen muestreo ideal, sin DDS, filtros ni control en lazo
cerrado. No miden la distancia de frenado. Falta la comparación en Gazebo.

Pruebas en test_wheel_samples.py y test_sim_wheel_rate.py. Para comparar
en Gazebo se mantienen el escenario, el código y los parámetros de navegación
y se registra la cadencia efectiva de ruedas, telemetría y odometría filtrada.

### Resultado de 4621a19

Una corrida por perfil con la misma caja temporal. Se contaron sellos
de origen desde el segundo 25 de Gazebo. La telemetría general quedó en
10 Hz en ambos casos. No se observaron sellos duplicados de ruedas.

| Perfil | Ruedas medidas | p95 entre muestras | EKF local | EKF global | Detención final |
|---|---:|---:|---:|---:|---:|
| 10 Hz | 10 Hz | 102 ms | 29,943 Hz | 29,962 Hz | 54,47 s |
| 20 Hz | 19,994 Hz | 54 ms | 29,939 Hz | 29,925 Hz | 115,46 s |

Ambas misiones solicitaron intervención. Los dos perfiles acumularon 27
fallos o rechazos de planificación cada uno. Con una sola pareja no se
puede atribuir la diferencia de espera al muestreo. Se conserva 10 Hz
como valor predeterminado y se usa 20 Hz para el ensayo de anticipación.
