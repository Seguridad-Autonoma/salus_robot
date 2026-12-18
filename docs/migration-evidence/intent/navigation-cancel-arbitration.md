# Arbitraje automático durante la cancelación

## Evidencia y alcance

Una captura histórica de campo contiene la siguiente secuencia en orden de
recepción. Los tiempos son relativos al primer freno de seguridad tras
cancelar el bucle. No son tiempos del actuador.

| Tiempo en ms | Registro |
|---:|---|
| −20,8 | ROUTE_LOOP_CANCELLED |
| 0 | /cmd_vel_final SAFETY con freno al 100 % |
| 0,4 | BRAKE_REQUESTED |
| 27,3 | AUTO a 1,6 m/s |
| 31,3 y 40,2 | SAFETY con freno al 100 % |
| 99,3 | AUTO a 1,6 m/s |
| 99,6 | GOAL_CANCELLED |
| 156,6 | AUTO a 1,6 m/s |

En la inspección de solo lectura del 18 de diciembre de 2026, el archivo de
arbitraje instalado en el contenedor coincidía byte a byte con el de la base
3e1dc91. El perfil real tenía activa la rama Polo. Una odometría fresca y
velocidad positiva permiten el paso de 1,6 m/s en esa rama. No se deduce una
aceleración física de las órdenes registradas.

## Política

Antes del cambio, se repetía un freno en un hilo mientras la recepción
independiente de /cmd_vel_safe podía publicar AUTO entre dos repeticiones.
La confirmación terminal también borraba la solicitud de cancelación.

El árbitro conserva la generación cancelada bajo el mismo bloqueo que usa
para aceptar y publicar órdenes. Invalida la última muestra y los permisos de
reinicio. El primer freno se publica bajo ese bloqueo antes de pedir a Nav2
que cancele. El servicio de freno también inhibe AUTO durante su intervalo
positivo, incluso si llega antes que la cancelación. Se conserva la toma
manual explícita.

Una cancelación explícita inhibe AUTO incluso si el objetivo acaba de
terminar. El resultado terminal, el rechazo, un timeout y una aceptación
tardía de la generación cancelada no conceden autoridad. Solo una generación
posterior aceptada puede hacerlo. Durante un freno vigente las muestras se
descartan. La salida requiere otra recepción tras el bloqueo. Se conserva el
paso entre tramos exitosos sin cancelación y sin freno solicitado.

## Límites y verificación

Twist no lleva identificador de misión ni sello temporal. La barrera se aplica
al procesar la muestra. Una muestra antigua entregada por primera vez después
de rearmar una meta nueva no es distinguible por contenido. No cambia la
interfaz ROS ni el arbitraje manual, la UART o el firmware.

Las pruebas de cancelación cubren el orden del registro de campo, Polo con
odometría fresca, espera terminal, respuestas fuera de orden y objetivos
nuevos. Los smokes de navegación y cancelación de ruta comprueban la
ausencia de AUTO durante la cancelación y hasta después del freno. El ensayo
en hardware y la comprobación del frenado físico siguen pendientes.
