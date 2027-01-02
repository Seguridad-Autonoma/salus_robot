# ADR 0022 · Freno de servicio en mando manual

Decisión para [#475](https://github.com/Seguridad-Autonoma/salus_robot/issues/475).
El freno momentáneo de Cockpit y la parada remota requieren condiciones
distintas de liberación. Se conserva el enclavamiento de emergencia de la
ESP32. El controlador UART reconoce una solicitud manual de servicio solo
con fuente MANUAL, Twist íntegramente cero, freno 100 y revisión compatible.
Comparte la comprobación de firmware y de telemetría del freno de trayectoria.
Cada fuente conserva su propia regla de salida. El ajuste experimental de
trayectoria solo controla la fuente PATH_BRAKE.

Una muestra manual de reposo posterior a la entrega del freno y con
telemetría válida permite soltarlo. El controlador descarta los pedidos
de marcha que llegan mientras se frena. Mantener pulsado el acelerador
con realimentación válida mantiene el freno. El controlador nunca sintetiza
el neutro UART con tracción deshabilitada para rearmar una emergencia.

El watchdog manual publica SOURCE_SAFETY. Si la última muestra tenía
freno, pide 100 %. En otro caso pide velocidad y freno cero. Esto distingue
una pérdida de mando de una liberación voluntaria, incluso si Cockpit
enviaba aceleración mientras el controlador aún retenía el freno.
Los consumidores que reconocían el watchdog por SOURCE_MANUAL deben usar
el evento MANUAL_WATCHDOG_STOP. Actualizar navegación y control juntos.
La disposición de CmdVelFinal y los siete bytes UART v2 siguen iguales.

No se amplía la lista de revisiones admitidas. Una placa antigua puede
ceder autoridad a RC tras perder UART durante el freno de servicio.
En revisiones sin confirmar se conserva E-STOP y puede persistir el
síntoma original. La simulación sin UART y el adaptador de sombra conservan
su conversión de freno a emergencia. Para revertir, restaurar ambos
paquetes de la misma versión anterior. Validación física pendiente.
