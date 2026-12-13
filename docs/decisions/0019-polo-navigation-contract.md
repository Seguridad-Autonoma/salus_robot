# 0019 · Guías de ruta y verificación previa

El ejecutor sigue siendo propietario de los puntos reales. SetNavGoalLL añade
optional_prefix (bool, false por defecto) y EvaluatePathHealth añade el valor
PROBE=3 para evaluar sin adoptar. CheckRouteGuides recibe el sufijo de poses
en map y devuelve skip_count (uint32, poses iniciales auxiliares). Servicio
/route_executor/check_guides, QoS ROS de servicios predeterminado, ofrecido
por route_executor mientras está en ejecución y consultado por el árbol
navigation_optional_prefix de bt_navigator. La falta de respuesta no autoriza
omitir objetivos. Conservar el verificador y el árbitro único de velocidad.

Recompilar y activar juntos interfaces, plugins, ejecutor, servidor y clientes
ROS. No mezclar artefactos antiguos y nuevos. La API web no cambia. Volver al
workspace anterior completo para deshacer el cambio de contrato.
