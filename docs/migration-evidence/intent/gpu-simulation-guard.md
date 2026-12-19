# Protección de la GPU en simulación

El 18/12/2026 se observaron dos fallos durante la reactivación de la GPU.
En ambos casos el kernel informó que el dispositivo PCIe no respondía tras
la reanudación y registró Xid 79 y 154. No se determinó la causa física.

El selector compartido comprueba el estado de energía antes de abrir EGL
y vuelve a comprobarlo después de la prueba. Con dispositivos y bibliotecas
NVIDIA presentes sólo acepta `active`. El código 75 detiene el lanzamiento
si el estado es desconocido o la GPU está suspendida o en transición.
El límite de la prueba EGL es 20 s con 3 s de gracia. No se reintenta tras
un timeout. Un proceso bloqueado en el kernel puede sobrevivir al cliente.
El estado puede cambiar después de la lectura. No se garantiza que el
dispositivo permanezca conectado ni se cambia la política de energía.

Las pruebas de selección cubren los modos auto, nvidia y cpu en nueve
escenarios por modo. Un doble de Docker registra los intentos de abrir EGL.
Con la GPU local suspendida, auto y nvidia devolvieron 75 sin ejecutar Docker
y el estado permaneció suspendido. No se provocó una reactivación real.
No se modificaron interfaces ROS, el paso de física, la velocidad fija de
2× de Polo, los parámetros del robot ni los servicios de la máquina.

## Comprobación del 18/12/2026

Con la placa suspendida y Docker limitado a listar contenedores, la cola
rechazó el intento explícito NVIDIA antes de abrir EGL. Se registró
`start_error`, se liberó el turno y la GPU permaneció suspendida.

Dos pruebas preliminares en CPU alcanzaron P3 y registraron una pausa
posterior al último punto. En la primera se editó el script al salir y
se produjo un error de lectura. Se mantuvieron los criterios de navegación
y se redujo el intervalo de lectura de eventos a 50 ms sólo en modo corto,
con una consulta de estado de Docker por segundo. No se contabilizaron
intentos interrumpidos. Las dos repeticiones finales del escenario libre
en CPU explícita alcanzaron P1, P2 y P3 sin pausas ni omisiones, con
factor solicitado 2× y efectivo 1,78× y 1,85×. No se comparó rendimiento
con GPU. La suite local informó 2090 pruebas sin errores ni fallos y siete
omitidas. La variante corta con espera se verificó después con las pruebas
de obstáculos y las dos repeticiones.
