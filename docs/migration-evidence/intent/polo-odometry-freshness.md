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
