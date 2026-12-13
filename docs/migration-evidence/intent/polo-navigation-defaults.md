# Navegación Polo en el perfil real

El objetivo es llevar las mejoras de la patrulla simulada al perfil operativo
sin cambiar las autoridades de TF, actuadores ni control manual. La referencia
de campo es 3f5e538, con GNSS y orientación directos, R3 y evidencia de
ocupación. Se mantienen esas entradas y la confirmación de freno.

Comprobar en PC los parámetros efectivos con reloj de sistema, la omisión de
guías sin crédito de misión y el arranque mínimo de 1,2 m/s. En Gazebo repetir
el tramo de retorno al 40 con LiDAR. Separar un bloqueo por límite de velocidad
de un fallo de plan. No hay evidencia de una vuelta completa con la meseta,
de un pasillo estrecho ni de validación física. Preparar un workspace separado
en Jetson y dejar la activación para una ventana supervisada.
