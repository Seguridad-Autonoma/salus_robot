# salus_navigation_dispatch

Adaptador de recepción para navegación simulada, el perfil real con horizonte deslizante, el banco aislado de #439 y el grabador opcional de #452. La validación del perfil real se limita al banco local de software. Se compila con colcon, rclcpp, pybind11 y Python 3.10 en ROS 2 Humble. No instala un ejecutable ROS, no publica órdenes y no depende de hardware.

Tres ejecutores rclcpp de un hilo atienden odometría, entradas de mando y sensores, y un temporizador de pared de 20 ms. El adaptador libera el GIL durante la espera y lo toma antes de entregar el mensaje CDR completo al callback Python. La espera ociosa máxima de 100 ms permite cerrar los hilos. El temporizador usa tiempo monótono y despierta al ejecutor por separado.

El propietario resuelve los nombres antes de entregarlos. Los receptores utilizan el dominio ROS del entorno y no heredan argumentos globales de nombre o remapeo. En navegación sólo se admiten los perfiles volátiles con historial acotado de las cuatro entradas documentadas en [salus_navigation](../salus_navigation/README.md). No usar para eventos de durabilidad transitoria, otros dominios ni configuraciones de seguridad DDS distintas dentro del proceso.

Antes de destruir el nodo se detienen y esperan los hilos nativos y se liberan las referencias a los callbacks. En navegación, una excepción se entrega al árbitro para enclavar un freno de seguridad. Ver [evidencia y límites](../../docs/migration-evidence/intent/nav-hybrid-dispatch.md).

El [grabador de incidentes](../salus_incident/README.md) usa por defecto la fábrica
`raw_dispatcher("incident")` en su propio proceso. El contexto y el ejecutor
son independientes de navegación. El grabador resuelve los nombres y conserva
la política de suscripción, el reloj, los disparadores y el cierre. Sólo usa
`listen` y `next`. Una falla de ese receptor se notifica al grabador.
