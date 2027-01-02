# Liberación del freno manual de Cockpit

## Alcance y antecedentes

El reporte de [#475](https://github.com/Seguridad-Autonoma/salus_robot/issues/475)
describe avance, freno, liberación y nuevo avance bloqueado en admin y móvil.
El bloqueo y desbloqueo del mando permitía recuperar la marcha.

| Fuente | Evidencia |
| --- | --- |
| ROS2_SALUS, control_logic.py en 78b9638 | Cualquier porcentaje positivo solicita E-STOP. |
| Cockpit 418c05f | Espacio y el botón móvil comparten setManualBrakeHeld. Sin entradas se repite una orden manual de reposo. |
| ESP32_SALUS 2d8dd90 y 2324159 | La segunda versión exige una trama neutra con tracción desactivada para salir de E-STOP. |
| salus_robot 66ec6a0 | El reposo manual habilita tracción a velocidad cero. El vencimiento de órdenes genera un neutro distinto. |
| [Ensayo de trayectoria](../../FRENO_TRAYECTORIA_438.md) | a84e7e5b y b4b86cb3 protegen el freno completo ante pérdida de UART y retorno de RC. |

El primer desacuerdo aparece al soltar el freno. Es plausible que la
interrupción de órdenes al bloquear haya permitido el neutro por timeout.
Faltan tramas del incidente para acreditarlo. Cockpit #75 trataba la salida
de manual entre sesiones. Aquí el mando permanece activo.

## Evidencia en PC

Se reprodujo la secuencia con el controlador y el codificador UART de ROS,
UartEstopLatch y resolveAppliedBrakePercent de la ESP32. Con el código
anterior, 40 muestras en reposo y 20 de avance a 50 ms conservaron freno
100 en 2324159 y b4b86cb3. El enclavamiento de 2d8dd90 se liberó.

Con el [ADR 0022](../../decisions/0022-manual-service-brake.md) se pasaron
órdenes set_manual_cmd por el códec web, el publicador manual, el árbitro
y los callbacks del controlador, con reloj y telemetría simulados. Las
tramas codificadas se evaluaron con la lógica C++ de b4b86cb3.

| Fase | Tracción habilitada | E-STOP | Freno aplicado por el modelo |
| --- | --- | --- | --- |
| Avance a 1 m/s | Sí | No | 0 % |
| Freno manual | No | No | 100 % |
| Reposo manual confirmado | Sí | No | 0 % |
| Nueva orden de avance | Sí | No | 0 % |
| Pérdida de mando mientras se frena | No | Sí | 100 % |

Las pruebas de regresión están en test_path_brake.py y
test_command_arbitration.py. El smoke de seguridad verifica el origen y
el porcentaje del watchdog con y sin freno. El modelo no reproduce
latencias UART, la mecánica ni la planificación de tareas de la placa.

## Aceptación en banco pendiente

Con autorización, tracción aislada y E-stop accesible, verificar la revisión
y manual_service_brake_available. Correlacionar /cmd_vel_final,
/controller/status y /controller/drive_telemetry en admin y móvil.
Comprobar freno físico, liberación en reposo, acelerador retenido, traspaso
de sesión, pérdida de mando y UART, RC y parada remota. Una emergencia
debe seguir exigiendo su rearme. No se ha desplegado esta modificación.
