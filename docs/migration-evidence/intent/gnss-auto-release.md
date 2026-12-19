# Recuperación de la pausa de localización

## Evidencia y alcance

El cambio `2c956d4` separó el fallo del sensor de la pausa de navegación.
El 18/12/2026 en la Jetson con `7dfab464` se observaron 23,5 m de discrepancia.
Tras la relocalización explícita y la alineación, el guard indicó TRACKING,
route_ready=True y pause_latched=False. Ambos servicios de liberación
aceptaron la solicitud sin reanudar la misión. El código del ejecutor
comprueba su pausa antes de admitir una ruta. Esto explica por qué recuperar
el rumbo por sí solo podía dejar a Cockpit sin posibilidad de iniciar.

## Decisión

El guard mantiene su política de fallo y relocalización. Informa también
la detención medida. Ambos consumidores esperan una muestra nueva después
del fin del fallo según el contrato del README de salus_navigation.
La ausencia del campo en versiones anteriores impide la liberación automática.
Se conserva la cancelación hasta que se acepte un objetivo nuevo, incluso
si no había objetivo al fallar. Las demás protecciones son independientes.

## Verificación

Los tests test_localization_pause.py y test_gnss_initialization_guard.py
cubren el estado de ambos consumidores y la señal de detención. Queda
pendiente validar en campo el ciclo completo desde Cockpit con esta versión.

En ROS Humble aislado se inyectó la secuencia de pausa, fin de fallo,
seguimiento en movimiento y seguimiento detenido en ambos nodos ROS.
Solo la última muestra liberó ambos bloqueos. Se comprobó que el servidor
seguía sin objetivo y conservaba la cancelación. En Gazebo el smoke
`tools/gnss_initialization/smoke_guard_sim.sh` observó TRACKING con
`stationary=True` y `route_ready=True`. Para la red aislada se configuró
Cyclone DDS con peer local y MaxAutoParticipantIndex=100 tras agotar los
índices del contenedor en el primer intento.
