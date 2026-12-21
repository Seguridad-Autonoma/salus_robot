# Optimización de la Jetson de SALUS

## Decisión del 18 de diciembre de 2026

Conservar la odometría de ruedas a 20 Hz y la telemetría general a 10 Hz.
Los temporizadores de evasión y reanudación mantienen la cadencia rápida
solo cuando hay una maniobra que la necesita. Con el robot quieto, la CPU
total pasó de 76,62 % a 67,40 % tras instalar ambos temporizadores bajo
demanda. Queda pendiente comprobar la respuesta en movimiento antes de
decidir si conviene subir la frecuencia de la IMU.

## Qué cambió y por qué

| PR | Problema observado | Cambio y condición de uso |
|---|---|---|
| #386 · mapas | Cada parche reconstruía la lista completa de celdas. | `nav_snapshot_server` actualiza la copia del mapa directamente. Se conserva el original. |
| #387 · Netdata | Las consultas frecuentes al motor Docker consumían CPU. | El [colector Docker](../deploy/netdata/README.md) consulta cada 15 s. Puede perder eventos breves. Se configura por separado y el arranque de SALUS no lo instala. |
| #388 · Cockpit | El puente copiaba telemetría sin clientes y repetía la codificación del LiDAR. | [Web Bridge](../src/salus_web/README.md) evita copias sin oyentes y comparte la vista previa del escáner. Conserva permisos y estado por cliente. |
| #395 · rutas | El permiso de evasión despertaba al ejecutor cada 25 ms en reposo. | Con evasión anticipada habilitada, `route_executor` activa los 40 Hz para esa maniobra y cancela la renovación al terminar o revocar el permiso. |
| #396 · comandos | La comprobación de reanudación se ejecutaba cada 10 ms sin solicitud pendiente. | `nav_command_server` activa los 100 Hz ante una validación elegible. Vuelve a comprobar objetivo, cancelación y mando manual antes de liberar la espera. |
| #397 · serie | La lectura de 128 bytes solía esperar hasta 50 ms y agrupar tramas de 8 bytes. | El [receptor UART](migration-evidence/intent/uart-bounded-rx.md) espera un byte en reposo y procesa hasta 128 disponibles. Conserva el analizador, CRC y transmisión. |
| #398 · ruedas | El ESP32 entregaba unas 100 tramas/s y la odometría quedaba limitada por la telemetría a 10 Hz. | El [perfil real integrado](migration-evidence/intent/wheel-samples-20hz.md) toma la última recepción nueva cada 50 ms. Ackermann consume una sola entrada. El controlador independiente deja esta opción apagada. |

Los cambios de GNSS #389 y #390 y el arbitraje de cancelaciones #394 se
conservaron en las tres mediciones. No se les atribuye ahorro. El #391 de
`incident_recorder` quedó fuera del despliegue. Las pruebas con Cyclone DDS
no demostraron que causara la irregularidad de comandos y tampoco descartaron
los picos infrecuentes. No reducir la evidencia registrada para obtener una
mejor cifra de CPU sin validar antes la reconstrucción de incidentes.

## Comparación con el robot detenido

Los identificadores de columna son revisiones de campo. Preservan los ajustes
locales de dirección y PID. El orden de instalación difiere del orden de
integración en Git. La última columna reúne los cambios de las anteriores.

| Indicador | Base `ccbd57cd` | + #397 y #398 `40cac7e8` | + #395 y #396 `edf3f258` |
|---|---:|---:|---:|
| CPU total de la Jetson | 70,77 % | 76,62 % | 67,40 % |
| RAM usada (MiB) | 3222 | 3059 | 3060 |
| CPU de route_executor (% de un núcleo) | 34,81 | 35,80 | 28,06 |
| CPU de nav_command_server (% de un núcleo) | 33,57 | 33,62 | 13,18 |
| CPU del observador (% de un núcleo) | 17,59 | 21,39 | 19,01 |
| Ruedas (Hz) | 10,00 | 19,99 | 20,00 |
| Telemetría general / IMU (Hz) | 10 / 10 | 10 / 10 | 10 / 10 |
| Intervalo p95 entre llegadas de ruedas (ms) | 110,25 | 60,42 | 55,39 |
| TF local / global (Hz) | 19,96 / 19,96 | 23,45 / 23,28 | 20,65 / 20,64 |
| Antigüedad p95 de TF local (ms) | 33,51 | 48,09 | 45,73 |
| Antigüedad p95 de TF global (ms) | 75,78 | 67,70 | 82,69 |
| Desde decodificación UART hasta observar el JSON, p95 (ms) | 50,39 | 18,41 | 17,18 |

La reducción conjunta de los dos nodos de navegación equivale a 28,18
puntos de un núcleo, unos 4,70 puntos sobre seis núcleos. La diferencia
total también incluye el observador, otros procesos y el efecto del reinicio.
Cada etapa agrupó dos cambios. Estas capturas no aíslan el coste de cada PR.

El p95 es el valor que no supera el 95 % de las muestras. Una TF más
frecuente puede llegar con datos más antiguos. La edad de la TF global
subió a 82,69 ms en la última ventana. El tiempo del JSON empieza después
de decodificar la trama y excluye la espera de lectura. El sello de ruedas
ahora aproxima el instante de recepción UART, antes reflejaba la publicación.

## Cómo verificar y repetir la comparación

1. Registrar fecha, commit de campo, perfil de arranque, imagen, middleware,
   clientes de Cockpit y carga externa. Distinguir lo fusionado en Git de lo
   montado en el contenedor. No compilar ni ejecutar simulaciones al medir.
2. Con Cyclone DDS, observar en lectura durante 300 s tras 3 s de descubrimiento.
   Usar el mismo observador en las dos ventanas y conservar los archivos por
   separado. Confirmar velocidad cero, tracción deshabilitada, datos frescos
   y ausencia de comandos de movimiento. Hubo 3000 muestras válidas por ventana.
3. Cada 5 s tomar del host los deltas de CPU de /proc/stat y la memoria total
   menos la disponible. Medir los procesos por tiempo de CPU dividido por
   tiempo transcurrido. Incluir y declarar el coste del observador.
4. Comparar frecuencia, intervalos entre llegadas y edad de los sellos de
   `/wheel/odometry`, `/salus/imu/data` y `/tf`. Revisar también
   `/controller/drive_telemetry`, `/controller/telemetry` y los contadores UART.
   Las tres ventanas registraron cero errores CRC y TX nuevos y 30 incrementos
   de 72 bytes descartados. El origen de esos bytes sigue sin identificar.
5. Fuera de la ventana, verificar el estado activo de Nav2 y Collision Monitor,
   la recepción de telemetría por WebSocket y una respuesta PNG del servicio
   de mapas. Tras el último cambio se recibió una imagen de 384 × 384.
   Esto no cubre la inspección visual de Cockpit ni la conducción.

## Persistencia y validación pendiente

El servicio de campo quedó habilitado con una configuración persistente de
systemd. Verificar la fuente y la caché efectivas después de cada actualización.
Los archivos temporales de /run no sobreviven al reinicio. Netdata usa su
propio volumen. No se ensayó un reinicio completo de la Jetson en esta serie.

En una patrulla autorizada y con E-stop accesible, comparar CPU, precisión de
trayectoria, cadencia de comandos antes y después de Collision Monitor,
cancelaciones, recuperación de permisos y distancia de parada. Conservar
las protecciones de frescura, RC y frenado. Si aparece una regresión, detener
el robot y volver al perfil previo verificado bajo supervisión.

Para cada nueva entrada registrar hipótesis, PR, configuración efectiva,
evidencia antes y después, efectos adversos, criterio de reversión y pruebas
pendientes. Separar resultados de simulación, banco, reposo y patrulla.
