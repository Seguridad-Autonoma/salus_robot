# Compensación de fricción reversible

Antes de probar la compensación en dirección interesa medir qué ciclos
habrían generado una propuesta. La extensión v2 incorpora el cálculo de geometría en la Jetson y la compensación
activa temporal en la ESP32. No se modifica el protocolo periódico
de conducción, la prioridad del freno, RC ni la parada de emergencia.

La CLI verifica la revisión por operación 11 y consulta la capacidad por
13. Una respuesta válida tiene resultado cero, modo, motivo, token uint32
no nulo y versión 1. Los enteros son little endian. La consulta 13 con
selector 1 sustituye los últimos cinco bytes por dos contadores uint16
y una propuesta int8. La operación 14 lleva token, secuencia uint16 desde
uno, modo de 1 a 3 y byte cero en pasivo. Renovación pasiva nominal cada 750 ms. Ver modo activo v2 en el procedimiento.
La operación 15 invalida el token. Otra consulta con ticket nuevo verifica
el apagado. Ver el [procedimiento](../../runbooks/steering-maintenance.md).

Las pruebas de Python cubren versión incompatible, sesión ajena,
confirmación, pérdida de telemetría y enlace. El intercambio local con
steering_diagnostics.cpp usa tiempo simulado. Quedan pendientes UART
física, presupuesto temporal, arranque y recuperación en banco.

La extensión 3 permite suspender pulsos manteniendo la misma sesión. Se
probó contra ESP32_SALUS 7cfbf2a0. La prueba host intercambia tramas reales
de diagnóstico con reloj simulado. La vuelta de Polo usa C++ nativo y entradas
directas, sin UART. Los ensayos físicos siguen pendientes.

El modo 5 de la extensión 4 se inicia explícitamente para eliminar los cortes
artificiales cada minuto. La prueba de transporte comprueba compatibilidad y
la prueba de sesión recorre el límite de 65535 renovaciones. La ESP32 126332f5
comprueba secuencia, vencimiento, parada e imposibilidad de convertir un ensayo
en patrulla. No hay autorización persistente después de reiniciar.

## Renovación de patrulla del 17 de diciembre de 2026

Con fe141328 y ESP32 25a794a4 hubo siete confirmaciones de modo 5 y una
octava solicitud sin confirmar. El motivo 3 confirma vencimiento. El registro
de solicitudes ROS no identifica qué bytes llegaron a la placa. La transmisión
de movimiento siguió a unos 50 Hz sin nuevos errores en el intervalo.

El transporte introducido en 8c794fb y extendido en 277693d podía consultar
una cola ocupada justo después de cada orden de movimiento y descartar toda
la ventana. También marcaba una escritura parcial como enviada. Se reproduce
con reloj y puerto simulados en test_steering_renewal.py. La causa exacta
en campo queda abierta. Preservar prioridad del movimiento, ticket único,
validación de sesión y cancelación local a los 400 ms. Validar en hardware la
latencia y continuidad antes de concluir que se resolvió la interrupción.

En 827364a6 se registraron 42 respuestas de modo 5 antes de un rechazo
0100031f5f6ca904. La última separación entre solicitudes del cliente fue de
343,84 ms. El evento ROS precede a la escritura física. No permite atribuir
la latencia a un componente concreto. No hubo cambio de objetivo, freno
ni errores de CRC en las muestras del intervalo examinado.

Para el ensayo opcional se simularon retrasos de 160 ms añadidos a un ciclo
de 260 ms con el C++ de 25a794a4 y reloj sintético. Hubo tres recuperaciones
ante eventos en los segundos 8, 80 y 145. Con eventos en 8 y 20 el segundo
dejó modo 0. El umbral de 60 segundos es provisional. La continuidad de la
telemetría se infiere de los mensajes observados. No se detectan necesariamente
transitorios entre muestras. Pendiente de ensayo supervisado en campo.

Con 9709171 y ESP32 25a794a4 se registró 2048 y raw 65535 en modo 5.
En los primeros 360 s hubo cuatro muestras de ángulo inválido entre 3593
mensajes. La primera coincidió con pérdida de elegibilidad, no con el plazo
UART. El lector de diagnóstico competía por el búfer de Wire, una causa
posible que requiere contrastar con los contadores pid.i2c del nuevo firmware.
El ensayo host tools/test_sensor_pause.sh de ESP32_SALUS usa dos eventos
sintéticos separados por 61,402 s y las primeras dos secuencias de freno del
registro, sin abrir dispositivos. Validar en banco antes de uso en marcha.
