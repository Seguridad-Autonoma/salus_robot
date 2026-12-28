# 0020 · Orden posterior a la autorización de trayectoria

Decisión local para #438, pendiente de integración. Dos órdenes idénticas en
Twist y CmdVelFinal no permiten distinguir una muestra en cola de una nueva.
La marca DDS de publicación de /cmd_vel_safe identifica la salida del monitor
en el mismo host. No identifica cuándo calculó Nav2 su entrada /cmd_vel.

Se agregan dos enteros de 64 bits al final de CmdVelFinal. La navegación
identifica el último freno de trayectoria por su hora de publicación local y
solo acredita una muestra posterior al permiso. El controlador compara esa
referencia con la que recibió en el freno. Cero significa sin acreditación.
No hay segundo canal que ordenar, temporizadores nuevos ni cambios de UART.

El cambio de disposición requiere reconstruir y actualizar juntos todos los
productores y consumidores, incluido el grabador y los lectores de bolsas.
No mezclar binarios ni reproducir bolsas anteriores como si tuvieran el nuevo
tipo. Conservar sus definiciones originales. Revertir el conjunto como unidad.
No habilitar el perfil experimental en campo hasta comprobar la cadena completa
con tracción aislada, el reloj de origen y el comportamiento del monitor.
