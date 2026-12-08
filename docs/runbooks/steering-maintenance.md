# Diagnóstico remoto de dirección

Preparar el runtime con tools/prepare_real_runtime.sh en un workspace
independiente. Confirmar la pareja de SHAs de firmware y runtime antes de
habilitar el mantenimiento. Para systemd definir
`SALUS_STEERING_MAINTENANCE=true` y
`SALUS_STEERING_FIRMWARE_REVISION=<ocho dígitos hexadecimales>` en el
archivo de entorno del servicio. En launch manual los argumentos
equivalentes son `steering_maintenance_enabled` y
`steering_firmware_revision`. Construir el binario desde el SHA exacto
de firmware que se quiera emparejar, incluso si se fusionó mediante squash.
Operar por SSH con
ros2 run salus_control steering_maintenance. El servicio usa la frontera DDS
del controlador del rover.

- Usar estado y leer-perfil para comprobar la conexión. Capturar con
  capturar archivo.json --trigger both para conservar la consigna simultánea
  de Jetson. Armar, disparar, descargar y desarmar también funcionan por separado.
- Usar probar-perfil ki -5 --seconds 20 --capture ensayo.json en una recta
  elegida de la patrulla. El ensayo revierte al terminar. Guardar confirma
  explícitamente el último candidato evaluado cuando la tracción está inhibida.
- Usar medir-tiempo inicio y medir-tiempo fin para comparar el tiempo del
  PID con y sin captura/descarga. Revisar p99, vencimientos, máximos, frescura
  y cadencia de tramas, CRC y descartes.

El TX de diagnóstico del ESP32 queda limitado a 100 bytes/s. El PWM registrado
es el porcentaje entero que entrega el puente tras comprobar sus límites.
El tiempo de las muestras ESP32 se estima a partir del ciclo, su período
nominal y el intervalo de solicitud y respuesta guardado en la traza.

Antes de usar en patrulla, verificar en banco RC, freno, parada remota, pérdida
de enlace y centro vigente. Exigir cero nuevos vencimientos y menos de 1 ms de
aumento de p99. Instalar preservando particiones, NVS y configuración de campo.
