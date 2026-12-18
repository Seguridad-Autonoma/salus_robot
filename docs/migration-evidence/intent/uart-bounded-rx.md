# Recepción UART sin esperar a llenar un lote

## Intención y límites

El receptor del perfil físico debe entregar las tramas completas al decodificador
sin esperar datos posteriores. Con 8 bytes a 100 Hz se acumulan unos 40 bytes
durante el timeout de 50 ms de una lectura de 128. La marca de recepción se
asigna al decodificar y no equivale al instante de medición del sensor.

El único lector pide entre 1 y 128 bytes según la cola de pySerial. Cuando no
hay datos espera uno con el timeout original. El analizador conserva fragmentos
entre llamadas. No se cambian TX, CRC, mantenimiento, vigilancia de frescura,
arbitraje, telemetría ROS, odometría, IMU ni firmware. No usar un segundo lector
sobre el dispositivo activo. El cambio requiere que el puerto admita in_waiting.

## Evidencia del 18 de diciembre de 2026

- test_uart_rx.py ejecuta el bucle RX sin abrir hardware. Cubre silencio, cola
  acotada, fragmentación, tramas de batería y mantenimiento, ruido, CRC,
  freno, RC, E-stop y failsafe. Los datos corruptos no renuevan la muestra.
- Jetson con servicio activo en ccbd57cd. En otro proceso, sin TX ni acceso al
  dispositivo físico, se creó un par PTY a 115200 y se ejecutó el receptor de
  esa revisión alternando únicamente la expresión de lectura (A/B/B/A).
  Cada pasada envió 500 tramas de ocho bytes a 100 Hz con índice en el campo
  de velocidad, CRC válido y bits de E-stop y failsafe. Se comparó el instante
  monotónico anterior a escribir con el de decodificación para el mismo índice.
  El tiempo de CPU corresponde exclusivamente al hilo RX durante cinco segundos.
  No se midió latencia física de frenado.

| Lectura | Mediana ms | p95 ms | CPU de un núcleo |
|---|---:|---:|---:|
| Original A1 | 25,410 | 47,743 | 1,530 % |
| Acotada B1 | 0,354 | 2,346 | 2,915 % |
| Acotada B2 | 0,383 | 3,004 | 2,950 % |
| Original A2 | 25,110 | 48,378 | 1,489 % |

Las cuatro pasadas recibieron 500 tramas válidas cada una sin descartes ni
errores de CRC. El PTY no reproduce el adaptador USB ni su planificación.

## Descartes que siguen bajo investigación

En 31 s de observación pasiva del servicio original, el hilo RX leyó 25 008
bytes según rchar. El contador de control avanzó 3101 tramas válidas y el de
CRC no aumentó. Los descartes crecieron en tres pasos de 72 separados por
10 s. En dos ventanas de unos 100 ms, 152 bytes leídos coincidieron con
10 tramas válidas de 8 y 72 bytes descartados. Las consultas de ambos contadores
no son atómicas y puede quedar una lectura parcial pendiente entre extremos.

El parser cuenta bytes al resincronizar. El ensayo con 72 bytes extra reproduce
el contador sin perder tramas válidas. Esto no identifica el contenido real.
El firmware de referencia configurado, 7f0766ab, usa UART0 y escribe 8 bytes
o una respuesta de dirección de 25 junto a los 8. La reconexión Wi-Fi tiene
un intervalo de 10 s, coincidencia insuficiente para atribuirle el tráfico.
La observación no permite identificar al emisor. No se filtró ningún patrón.

## Validación pendiente y reversión

Antes del uso operativo, comprobar en banco el adaptador real, los intervalos
de TX, la respuesta de mantenimiento, pérdida y retorno de UART, RC, E-stop y
frenado. Capturar en banco la línea TX del ESP32 con un analizador pasivo para
identificar los bytes adicionales y correlacionarlos con la actividad del
firmware. Verificar carga sostenida y cadencia de telemetría. Ante una regresión
restaurar la versión anterior del receptor con el robot detenido. No requiere
migrar datos ni cambiar configuración. Estado ported, hardware_validated false.
