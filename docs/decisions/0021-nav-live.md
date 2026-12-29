# ADR 0021 · Capas opcionales para Nav Live

El antecedente f4f1e4e del visor anterior y ADR 0004 mantienen la captura
limpia de un solo PNG. El operador solicita inspección temporal y espacial
sin enviar el grafo ROS a través de 4G. Se conserva GetNavSnapshot, con una
paleta oscura que diferencia espacio libre, desconocido, inflación y obstáculos.
Las anotaciones, las mediciones, la orientación y el historial pertenecen al cliente.

El servidor de instantáneas ofrece además /nav_snapshot_server/get_nav_scene
(salus_interfaces/srv/GetNavScene, QoS de servicio ROS predeterminada, sin lifecycle).
El cliente salus_web selecciona esta respuesta únicamente para get_nav_snapshot
con format=layers-v1. Se mantienen correlación, política de solo lectura y límites
de frescura. Nada depende de este servicio para arrancar o controlar SALUS.

scene_json pasa al campo scene en nav_snapshot. Versión 1, stamp_ms ROS,
extent en metros centrado en la pose local, local y overview opcional. Cada mapa
incluye frame, origen inferior izquierdo, ancho y alto en metros, png Base64 con
la fila superior al norte del eje Y positivo, pose [x,y,yaw] en metros y radianes
o nula, plan y zonas prohibidas con huecos. Las líneas se expresan en metros en
su propio mapa. Solo los caminos se simplifican con tolerancia de 25 mm. El mapa
global es un muestreo para contexto, sin garantía de conservar obstáculos finos.
La máscara independiente hits es PNG gris de retornos en la ventana extent.
Los valores de ages son milisegundos al generar la escena, por sello ROS o por
recepción monotónica para telemetría sin cabecera. retained señala el plan
conservado de la acción activa. El cliente devuelve route_revision con la última
revision recibida. Si coincide, se omite routes. Un cliente que pierde la base
solicita una revisión vacía. El cambio de misión a vacía también cambia la revisión.

Se reutilizan suscripciones y grupos de callbacks. El monitor de colisión puede
aportar /slow_zone_raw y /critical_slow_zone_raw (PolygonStamped), y
/collision_monitor_state (CollisionMonitorState). El consumidor nav_snapshot_server
usa reliable, volatile, profundidad 1, fuera de lifecycle. Sin mensaje reciente
no se afirma una intervención. La geometría no determina una acción.
El índice de ruta opcional proviene del sondeo de grabaciones ya existente.
El renderizado es bajo demanda y no persiste imágenes ni inicia sondeos.
