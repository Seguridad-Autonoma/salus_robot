# Arranque GNSS y salida del reposo · 28 de diciembre de 2026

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

## Verificación pendiente

1. Para [#463](https://github.com/Seguridad-Autonoma/salus_robot/issues/463#issuecomment-8137295476),
   reservar una salida de reposo ajena al ajuste. Comparar perfiles con el
   mismo guard y giro. Registrar ambos TF, NavSatFix con covarianzas, RTK,
   odometrías, mando final y posición independiente. Medir el pico corregido
   durante los primeros 2,92 s, el error lateral, los recortes y la autorización.
   La sombra observa el mando del sistema activo. Solo el ciclo cerrado permite
   atribuir un cambio de mando al candidato.
2. En #465, contrastar la curva con LiDAR simultáneo, identificar el primario
   efectivo si hay registros y comprobar degradación en misión y reconexión
   en PC. Mantener separados el estudio de la IMU y la conversión de rueda.
3. En [#417](https://github.com/Seguridad-Autonoma/salus_robot/issues/417),
   falta verificar el diagnóstico en Cockpit y la transición real de RTK
   tras un reinicio autorizado. Conservar privados los registros y coordenadas.

Este trabajo aporta pruebas de software y análisis de registros. No cambia
el estado de validación física ni autoriza despliegues o movimiento.
