# Freno sostenido del 27/12/2026 · Investigación en PC

[Registro de campo](https://github.com/Seguridad-Autonoma/salus_robot/issues/438#issuecomment-8136373184).
El episodio se detectó al estudiar #438. La causa de la antigüedad de
odometría del 26/12 sigue abierta. Este episodio corresponde a una
replanificación de #443 con inmovilidad posterior relacionada con #418.

## Evidencia de la patrulla

A las 23:04:33,414 ART el controlador recibió fuente 3 con freno 100.
Recibió avance a las 33,750. El sensor de rueda informó menos de
0,1 m/s a las 35,229. Entre las 33,665 y las 56,222 se registraron 227
reportes frescos de la placa con E-STOP y freno 100. En ese intervalo
el grabador registró 369 órdenes automáticas positivas. La odometría
seguía fresca. No se capturó el flujo completo de tramas UART.

En ROS 9ced3bd todo freno positivo activa E-STOP. El firmware 2324159
cambió la salida de ese estado al proteger arranque y pérdida de
comunicación. Una orden de marcha o cero con tracción habilitada ya no
rearma. En la revisión 8866870 documentada para ese día continúa la
misma lógica. La última orden antes del hueco fue cero con tracción
habilitada a las 55,530. El timeout nominal de 700 ms predice neutro
hacia 56,230, entre el último informe con E-STOP y el primero sin él
a las 56,329. El avance se volvió a solicitar a las 57,830. Es una
explicación consistente. No se puede excluir otro bloqueo simultáneo
ni atribuir los estados a una actuación de un operador.

## Contraste reproducible

Se ensayaron el controlador de campo y el prototipo con las entradas
registradas y una segunda variante que incorpora las horas del diario.
Se variaron nueve fases del control nominal a 30 Hz y se muestrearon
tramas a 50 Hz. Se usaron el codificador de producción, CRC, el
enclavamiento C++ y la función de selección de freno de la placa. La
respuesta de la placa se modeló a 10 Hz. Para el contrafactual solo se
reetiquetaron los cinco mensajes del freno de trayectoria. La admisión
de esa etiqueta se comprobó aparte con los callbacks Python e híbridos
y un reloj controlado. La simulación no representa la dinámica física,
la llegada exacta a la UART ni una ejecución completa de FreeRTOS.

| Caso con tiempos del diario | Freno hasta primera trama sin freno |
|---|---:|
| ROS 9ced3bd y firmware 8866870 | 22,80–22,84 s |
| Prototipo manteniendo la orden de emergencia | 22,80–22,84 s |
| Freno de trayectoria con telemetría modelada válida | 0,32–0,38 s |
| Sin confirmación de la placa | Sin avance hasta el fin de la ventana |

En el prototipo la primera trama admisible para tracción llegó
aproximadamente 10–50 ms después de la consigna de recuperación.
El valor de campo de 22,557 s es el intervalo entre muestras de
telemetría y no tiene exactamente los mismos extremos que el modelo.

Ver [contrato y límites](../src/salus_control/README.md#prototipo-local-de-freno-por-margen-de-ruta).
La opción se mantiene desactivada. Antes de integración deben revisarse
compatibilidad de consumidores, confirmación por telemetría y bloqueo
de arranque. Falta probar con tracción físicamente aislada y E-stop
accesible el ciclo de frenado, cambios de modo, cortes de UART durante
el freno, RC, dirección, rearme y ausencia de avance sin una orden nueva.
No se habilitó en vehículo.

## Preparación de las dos versiones

El complemento de ESP32_SALUS es la revisión local `a84e7e5b` sobre
`a163425`, perfil `esp32dev-ota-uart`. Impide ceder el control a RC o
a una consigna de mantenimiento tras perder UART en freno completo.
Un E-STOP conserva su propio enclavamiento. El protocolo UART sigue en v2.
No usar el modo experimental con el firmware anterior.

El perfil inicial se ensayó con activación explícita. En la revisión
posterior del 28/12 el arranque estándar solicita el freno por defecto con
horizonte real y retención por colisión. `SALUS_EXPERIMENTAL_PATH_BRAKE=false`
lo desactiva. El controlador exige confirmación por UART de `a84e7e5b` o
`b4b86cb3`. Esta última desciende de la primera y añade el diagnóstico
del AS5600. Se compararon los objetos Xtensa de tracción, RC, PID de
velocidad, bloqueo, puente H y Hall sin símbolos de depuración. Coincidieron
los seis. En cada revisión se ensayaron 11.520 secuencias en PC, incluidas
pérdidas de UART y retorno de RC. La imagen intermedia `650a2b57` que
revirtió en el arranque queda fuera de las revisiones aceptadas.

El receptor cancela el permiso y cualquier respuesta en curso al observar
otro arranque en una trama válida de salud, tracción o dirección. La prueba
estática no habilita el uso del freno experimental en el vehículo. Mantener
la opción desactivada en campo hasta la verificación con tracción aislada.
Comprobar `path_brake_available` en el estado automático. Si se conserva un
lanzador externo que fuerza el valor por SHA de ROS, actualizarlo en
mantenimiento para delegar en el perfil estándar o reenviar el valor correcto.
La lista OTA de revisiones autorizadas no sustituye la comprobación UART.
Verificar el mismo valor en los dos nodos. La interfaz CmdVelFinal
incorpora la fuente del freno y dos marcas de tiempo. Regenerar interfaces
y consumidores juntos, incluido el observador de patrulla.

En PC se compiló hasta salus_bringup y se probaron el lanzador con un
sustituto del servicio, los parámetros de ambos nodos, control y navegación.
Los callbacks Python e híbridos mantuvieron ROLLING_ODOM_STOP con 251 ms.
En la placa queda por verificar la secuencia de telemetría y freno aplicado
con tracción aislada, especialmente ante pérdidas y reinicios. Si falla
alguna transición, mantener la inmovilización y volver al perfil anterior.

## Revisión del 28/12 · Orden en cola al autorizar

En la base c9910a2f se [reprodujo una liberación indebida](https://github.com/Seguridad-Autonoma/salus_robot/issues/438#issuecomment-8138736792)
al procesar después del permiso un Twist previamente publicado. La
[decisión de compatibilidad](decisions/0020-path-brake-release.md)
documenta la nueva evidencia requerida por el controlador.

Las regresiones de `test_rolling_protection.py` preservan la marca de DDS
con Python y C++ y cubren la frontera temporal de KEEP_PATH.
`test_path_brake.py` verifica el rechazo de la orden de otra retención
y del duplicado que llegó antes de la confirmación. En el banco local,
las 36 fases rechazaron la orden atrasada y admitieron una nueva tras
la autorización de trayectoria. La lógica de placa fue un modelo C++
con telemetría sintética. Esta evidencia no valida el vehículo ni
explica el origen de la odometría atrasada del 26/12.
