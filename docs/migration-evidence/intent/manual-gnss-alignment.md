# Sentido de marcha y recuperación con conducción manual

## Alcance y evidencia histórica

La revisión de campo `7dfab464` derivaba `reverse_requested` del comando.
En el bag del 18/12/2026, entre las 21:51:20,472 y 20,525, la velocidad
publicada pasó de +1,04 a −1,07 m/s sin una detención observada. El
desplazamiento de la antena y el giro del IMU contradijeron el signo
asignado. El guard rechazó diez posiciones consecutivas y entró en FAULT
con 2,63 m de discrepancia. La causa más probable fue atribuir a la rueda
el sentido pedido durante la desaceleración.

La revisión `b751c3a` protege contra saltos GNSS. Se conservan el umbral
de 1 m, el rechazo de muestras, la autorización explícita de las misiones
y el servicio de mantenimiento. La recuperación que antes requería llamar
a ese servicio se inicia también con evidencia de parada y RTK estable.
No se cambian límites de circulación, grabaciones, firmware ni UART.

## Contratos y decisión

La estimación de sentido de `ackermann_odometry` usa el pedido al arrancar
y al salir del reposo. Conserva el signo al soltar reversa con inercia.
Durante una discrepancia con la petición, el estimador de curso existente
descarta la ventana. No se publica TF adicional.

El guard activo observa NavTelemetry y las señales existentes. Tras un
fallo de posición o rumbo, se exige un grupo de diez posiciones estables
en reposo, filtro e IMU recientes y ausencia de objetivo antes de volver
a alimentar posición. Solo se confirma el rumbo por avance manual recto.
La posición debe converger en el EKF y tres pares de rumbo y posición
deben concordar. Sigue vigente la liberación de navegación con detención
confirmada de [gnss-auto-release](gnss-auto-release.md).

## Verificación y límites

Reproducción de 2351 mensajes de /controller/wheel_samples de los segmentos
176 a 179. Se integró a orden cero con el sello de cada muestra, distancia
entre ejes de 0,94 m e inversión del ángulo medido. Es una prueba de
odometría, sin simular la respuesta del EKF.

| Ventana local | Distancia firmada anterior / nueva | Giro anterior / nuevo | IMU |
| --- | --- | --- | --- |
| 21:50:39,00–40,30 | −0,40 / −0,40 m | −0,19 / −0,19° | +0,08° |
| 21:50:57,41–59,00 | +0,63 / −0,64 m | −3,13 / +3,23° | +4,55° |
| 21:51:20,50–22,61 | −1,26 / +1,31 m | +24,14 / −24,88° | −21,60° |

Los tests test_direction_and_alignment.py y test_gnss_initialization_guard.py
cubren transiciones, interrupciones, evidencia manual y nueva alineación.
La velocidad es una magnitud. Un arranque ya en movimiento, rodar en pendiente
o invertir físicamente sin registrar reposo pueden dejar una estimación
incorrecta. El RTK fijo tampoco descarta un sesgo común de la base. Faltan
ensayos supervisados con cambio de sentido, mando RC y Cockpit, posición de
referencia independiente y validación del EKF real antes de operar.

## Pruebas aisladas del 18/12/2026

Compilación Humble de 15 paquetes, 48 pruebas focalizadas, suite de 2053
pruebas sin errores ni fallos y 7 omitidas. Pasaron smoke_localization_sim
y smoke_guard_sim en red aislada. En dos ensayos adicionales se conectó
el nodo EKF de robot_localization con los parámetros globales reales y TF
desactivado a un guard con entradas sintéticas. Con un escalón de posición
de 2,63 m, RTK fijo a 2 Hz, reposo y avance manual simulado a 1 m/s se
observó FAULT → WAIT_POSITION → WAIT_HEADING → ALIGNING → TRACKING sin
llamar servicios. Al entrar en TRACKING el residuo estaba por debajo de
0,05 m en ambos ensayos. Se inyectaron directamente los rumbos, con
orientaciones iniciales de 0° y 25°. Esto no verifica el estimador de curso
físico, el mando ni la ruta completa en Cockpit.
