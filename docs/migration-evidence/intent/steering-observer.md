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
