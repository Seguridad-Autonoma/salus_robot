# Estado de sensores y vigencia de la tracción

## Alcance y evidencia
La prueba histórica uart_e2e de ROS2_SALUS (0777a4c) muestra telemetría de rueda y PWM.
En salus_robot, 0351c1c drena el puerto y a84d20f multiplexa mantenimiento.
El escritor periódico puede repetir una orden sin actualización del productor.
La interfaz actual carece de historial de fallos. Ausencia de flancos también puede significar reposo.

## Contratos y límites
Conservar tramas v2, API pública, autoridad de control y prioridad de parada.
Extensión opcional de recepción pasiva, con CRC, edad y memoria acotada.
El adaptador de simulación no inventa datos del sensor. Sin cambio de Nav2, calibración o despliegue.
Validar fragmentación, cortes, compatibilidad, vencimiento y reconexión en host.
Medición de carga, actuación y desconexión física pendientes de banco.
