# Polo y la antigüedad de la odometría

## Evidencia y alcance
El control automático de Polo introducido en b487a36 usa la velocidad local
para decidir si puede continuar. El 14/12/2026, sobre aa0621c, cinco episodios
de freno de seguridad en 100 s coincidieron con stale_odometry. En un registro
anterior de 55 s un observador independiente tenía muestras de 54 a 222 ms
en nueve transiciones. Esto sugiere retraso en el consumidor, sin descartar
retrasos del EKF, del transporte o de planificación de tareas.

## Contrato
El servidor de navegación consume /odometry/local (nav_msgs/Odometry,
RELIABLE, VOLATILE, KEEP_LAST 1) durante el modo de retención experimental.
Un grupo exclusivo independiente permite recibir la última velocidad mientras
otras suscripciones están ocupadas. La marca de tiempo original del EKF sigue
determinando la vigencia. La barrera de 250 ms, el freno de seguridad, los
permisos de reinicio y el PID quedan intactos.

## Comprobación
Ver test_polo_odometry.py. En campo contrastar odom_age_ns en POLO_MOTION
con el observador independiente y contar transiciones por minuto en una ruta
comparable. Pendiente de validación real. Revertir con el runtime previo.

Validación local en Humble sobre aa0621c el 14/12/2026. Compilaron 15
paquetes. Colcon informó 1700 pruebas, 5 omitidas, cero errores y fallos.
Pasó navigation_core en simulación. Con el grupo predeterminado ocupado,
el test DDS recibió la última de ocho muestras. El ensayo de frontera
conservó el freno ante datos ausentes, futuros, vencidos y velocidad NaN.

## Patrulla 43d324d4 y aislamiento del receptor

En 277693d se observaron cuatro cortes comparables. La edad vista por el
árbitro fue 261, 266, 376 y 261 ms. El grabador ya tenía muestras de 77,
191, 198 y 136 ms. Esto no identifica por sí solo si el retraso se produce
en DDS, el ejecutor o el bloqueo compartido. La hipótesis comprobable es
que la espera del receptor tras otras tareas permite decidir con datos viejos.
Comparar en Humble bloqueando los trabajadores y el mutex de navegación.
Mantener intactos la fuente, cabecera, QoS, límite y orden de las protecciones.

El ejecutable crea polo_odometry_receiver sólo en modo Polo, dentro del
proceso nav_command_server y con el tópico resuelto por el nodo principal.
Un SingleThreadedExecutor dedicado recibe Odometry. Comparte sólo la última
referencia bajo un bloqueo propio y no publica órdenes. La decisión sigue en
el árbitro. La hora de recepción nunca sustituye la marca de la fuente.

Comparación local en Humble, DDS real en contenedor aislado con cuota de
una CPU. Publicación sintética cada 33 ms, ocho repeticiones por nivel.
Se tomó la edad justo antes de soltar el bloqueo, no la latencia del actuador.
Los tiempos de bloqueo son mínimos, redondeados al intervalo del publicador.

| Bloqueo solicitado | Mediana en 277693d | Mediana aislada | Muestras >250 ms antes / después |
| --- | ---: | ---: | ---: |
| Ninguno | 33,4 ms | 33,5 ms | 0 / 0 |
| 120 ms | 167,8 ms | 33,4 ms | 0 / 0 |
| 280 ms | 336,1 ms | 33,3 ms | 8 / 0 |
| 350 ms | 404,4 ms | 33,4 ms | 8 / 0 |

Al retirar el publicador ambas versiones pidieron freno 100 %. El ensayo
test_polo_receiver_under_load_and_publisher_loss comprueba también remapeo,
una sola suscripción y recepción sin ejecutar el nodo principal.
No se simula aquí la distribución real de carga, el GIL ni la latencia del
EKF de la Jetson. En campo comparar transiciones por minuto, edad de la
odometría, frecuencia del controlador y tiempos de frenado. Validar por
separado waiting_for_safe_start y slow_zone. Reversión al runtime 277693d.
