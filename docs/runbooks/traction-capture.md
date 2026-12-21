# Prueba de aceleración y diagnóstico Hall

## Alcance

Candidato de banco. El capturador solo se suscribe a ROS y escribe JSONL por
stdout. No abre el puerto serie ni adquiere el mando. El firmware instalado
9aec94e6 y el receptor b487d63 del 21/12/2026 permiten revisar el recorrido,
pero no producen 0xF4. El emparejamiento nuevo requiere receptor y firmware
compatibles y revisión de dirección actualizada. No usar el antiguo autotune
como capturador pasivo. Puede solicitar actuación. La traza larga de Telnet
pasa por una cola con textos de 256 bytes y puede truncarse.

## Registros

Con ROS Humble y el workspace cargado, desde la raíz del checkout y en un
directorio privado de datos, elegir un nombre nuevo por sesión. Por ejemplo

```bash
umask 077
registro=$(mktemp --suffix=.jsonl)
python3 tools/traction_capture.py --seconds 120 >"$registro"
python3 tools/traction_analyze.py "$registro"
```

Máximo 600 s o aproximadamente 32 MiB. Confirmar los recuentos de stderr.
La primera columna es hora Unix de recepción en Jetson. La segunda identifica
el tipo de fila. `cmd`, `safe`, `c` corresponden a los tres niveles de comando.
El modo manual puede producir solo `c`. `d` contiene velocidad Hall en magnitud,
ángulo, freno, solicitud de reversa, parada, habilitación, validez de velocidad y
ángulo, frescura, fuente y disponibilidad. `gps` contiene rapidez horizontal y
sello de origen de gps_vel. `quality` indica calidad RTK, `battery` tensión y
corriente del BMS, `health` alertas y contadores del enlace. El receptor no mide
corriente exclusiva del motor, fuerza de frenado ni tensión en el actuador.

En `trace` se conserva el reloj de la ESP32 por arranque, secuencia y hora de
recepción de la trama UART. El tiempo de la muestra del lazo es ms menos
drive_age_ms módulo 2³². Se compara con ROS por proximidad temporal, con
latencia de transmisión y planificación. Ningún sello garantiza sincronía
exacta. Un período de 65535 µs y una edad del lazo de 255 ms están saturados.
Los términos P/I/D y base se expresan en puntos porcentuales. La velocidad
está en m/s. Duty es la orden al periférico de 8 bits después de inhibiciones.
La consigna target es firmada tras límites locales. Comprobar la ruta desde
cmd_vel_final. No se registra la orden UART cruda previa al recorte.

## Acumulación habitual

El proceso registra ESP32_TRACTION a nivel INFO a lo sumo una vez por segundo
con el último contexto anómalo pendiente, y HALL_PATTERNS cada 30 s si hay
muestras. El histórico depende de la retención del diario de ROS. Un reinicio
puede perder el intervalo abierto. Para un informe de tasas, sumar recuentos
de los resúmenes antes de dividir. No promediar tasas ni contar líneas de log.
El servicio devuelve las últimas ventanas en RAM. El muestreo completo se
guarda solo cuando se ejecuta el capturador.

Se comparan ventanas consecutivas sin huecos, con generación y arranque
iguales. Los contadores son módulo 65536. Más de una vuelta entre muestras
no es observable. Se cuentan repetidos, 000, 111 y saltos por cada mil
períodos aceptados más rechazos. El primer flanco de arranque puede no crear
un período. No confundir ese cociente con una probabilidad por sensor.
Las condiciones se asignan al final de la ventana. Un cambio de ángulo de al
menos 2° se separa de cambios menores. Una ventana puede abarcar varias causas.
Revisar también ms y windows, especialmente en reposo. La traza lenta no
sustituye al registro de pulsos individuales ni detecta todos los pulsos
espurios eléctricamente plausibles.

## Secuencia propuesta

1. Comenzar con parada remota, tracción aislada y E-stop accesible. Comprobar
   revisiones, calibración, valores de freno, RC y calidad Hall. Medir CPU,
   jitter del ciclo de 30 ms, pila, cadencia, CRC, descartes y reacción a
   pérdida de enlace. Comparar versiones con y sin traza. 0xF4 ocupa hasta
   9,29 ms junto al control en el ciclo de 10 ms que lo envía. El margen real
   se debe medir. Si interfiere, reducir el tamaño antes de pruebas dinámicas.
2. Comprobar en banco la secuencia de pulsos y la respuesta a consigna cero.
   Registrar trazas completas. El banco sin carga no sirve para ajustar la
   aceleración final. Confirmar con el operador la zona, parada accesible,
   espacio de frenado, sentido de marcha y ausencia de misión antes de rodar.
3. Con peso operativo, superficie plana y recta, anotar carga, pendiente,
   estado de neumáticos, batería, perfil y calibración. Empezar por la menor
   consigna alcanzable. Comparar 0,525, 1,20, 1,60 y 1,70 m/s cuando el espacio
   lo permita. Repetir tres veces por nivel desde reposo. Escalonar las ventanas
   de 5, 10 y 20 s según distancia disponible. A 1,70 m/s durante 20 s se
   requieren 34 m solo de tramo nominal, más margen de frenado. Separar giros,
   frenado, reversa y cambio de relé. No elevar límites para corregir errores.
4. Revisar el tiempo al primer movimiento, rampa, respuesta filtrada, P/I/D,
   base, duty, saturación, asistencia, frenado y GNSS. Si cambia la consigna
   antes del lazo, resolver el arbitraje. Si Hall y GNSS discrepan, investigar
   escala, patinaje o señal antes de modificar ganancias. Si coincide la
   medición pero hay saturación, revisar margen del actuador. Evaluar ganancias
   solo con déficit repetible, tracción disponible y referencia estable.

El analizador descarta pulsos de menos de 250 ms, usa la primera y última
orden iguales y corta ante huecos superiores a 250 ms. La cola del tramo
empieza 2 s después de la primera orden. Es una ventana de análisis, sin
garantía de régimen estacionario. Como filtro conservador exige 5 s, GNSS
fijo (código 5), cobertura y ausencia de intervenciones para informar errores.
Revisar las limitaciones de cada tramo. Una entrada cero inicial no prueba
reposo físico. A unos 8 Hz de traza y 2 Hz GNSS no se reconstruye cada ciclo
del PID. No se modifican ganancias automáticamente.
