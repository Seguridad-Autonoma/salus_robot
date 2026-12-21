# Continuidad de tránsito en rectas

## Evidencia y alcance

El 18 de diciembre de 2026 se observó el cierre de FollowPath con velocidad
cero, éxito de NavigateThroughPoses, cambio de tramo y espera de plan nuevo.
En un paso interior recto hubo una replanificación sin ese cierre de navegación.
Los registros privados quedan fuera del repositorio. La comparación de árboles
entre 6c7ac380 y 4e4c6b6 conserva las políticas de navegación y el plugin
de control. La duración de cada intervalo también depende del despacho,
del árbol y de la disponibilidad de un plan admitido.

El emparejamiento de 8e44047 y las ventanas adaptativas de 211d6d4 se
basan en el primer punto de la ventana. Si es una guía, el primer original
termina la acción incluso cuando la ventana siguiente también empieza en
una guía y cabe completa. El límite radial de 4e19550 sigue vigente.

## Decisión

Recuperar un par de originales normales en ese caso mediante una única
acción con todas sus poses. Se comprueba la recta desde el predecesor y
se rechaza una unión parcial. No se tocan las políticas de tramos densos
de tres o más originales, los árboles, el árbitro ni la vigencia de datos.
Preparar una segunda acción en paralelo exigiría correlacionar su plan,
autoridad, cancelación y aceptación antes de habilitar la transferencia.
Se descarta en este cambio. Un punto normal interior requiere evidencia
fresca de odometría y el éxito terminal sin ella mantiene la pausa y el freno.

## Verificación

En test_straight_windows.py, la recta de 115 m con guías cada 35 m pasa
de dos terminales a uno y conserva cuatro poses y dos visitas. Un horizonte
de 114 m conserva el primer terminal. Se cubren cambios de dirección,
acción, orientación explícita, rol, límites, respuesta tardía y rechazo.
La prueba caracteriza despachos y no mide velocidades. En campo no se
demostró que el par completo quepa en WP18. La geometría observada indica
que excedería el horizonte. La mejora de velocidad requiere comparación en
simulación y una futura validación autorizada en hardware.
