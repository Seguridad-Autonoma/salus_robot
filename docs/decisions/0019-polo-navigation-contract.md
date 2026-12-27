# 0019 · Guías de ruta y verificación previa

El ejecutor sigue siendo propietario de los puntos reales. SetNavGoalLL añade
optional_prefix (bool, false por defecto) y EvaluatePathHealth añade el valor
PROBE=3 para evaluar sin adoptar. CheckRouteGuides recibe el sufijo de poses
en map y devuelve skip_count (uint32, poses iniciales auxiliares). Servicio
/route_executor/check_guides, QoS ROS de servicios predeterminado, ofrecido
por route_executor mientras está en ejecución y consultado por el árbol
navigation_optional_prefix de bt_navigator. La falta de respuesta no autoriza
omitir objetivos. Conservar el verificador y el árbitro único de velocidad.

Para #448 la respuesta añade `approach_blocked` (bool, por defecto falso).
En `navigation_through_poses_direct`, después de dos fallos completos
sobre el mismo sufijo, el árbol consulta el mismo servicio. Sólo usa esa
señal para devolver el fallo a la misión. Si el servicio falta o no contesta
en 50 ms, continúa la recuperación ordinaria. La señal no afecta a
`skip_count` ni concede permiso de movimiento u omisión. La confirmación
para el desvío vuelve a empezar tras el aborto.

Recompilar y activar juntos interfaces, plugins, ejecutor, servidor y clientes
ROS. No mezclar artefactos antiguos y nuevos. La API web no cambia. Volver al
workspace anterior completo para deshacer el cambio de contrato.
