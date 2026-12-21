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

## Extensión de tracción del 21/12/2026

El receptor b487d63 y el firmware 9aec94e6 expusieron dos avisos
hall_invalid_state en una prueba breve. La misma bandera agrupa estados
repetidos y extremos 000 o 111. El registro previo carece de términos del PID.
El candidato 0xF4 añade recuentos, contexto y salida ordenada, sin cambiar
actuación. La prueba con puerto virtual conservó 600 tramas de control, 46 de
detalle y 15 ventanas con anomalías sin descartes. Falta medir en equipos.
Ver [captura y análisis](../../runbooks/traction-capture.md).
