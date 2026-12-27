# #439 · Despacho híbrido de entradas de movimiento

El objetivo es reducir el coste de las esperas del ejecutor de Humble sin trasladar la autoridad de mando ni duplicar la política de seguridad. El [banco aislado](../../../tools/nav_dispatch_bench/README.md) midió una reducción del 62,35 % de CPU del proceso en ARM con carga sintética. La mejora de latencia de odometría varió entre series. La causa de las frenadas de campo sigue abierta.

## Contrato

La opción sim_hybrid_dispatch sólo se ofrece en la composición simulada con detección de obstáculos. Predeterminado false. El perfil híbrido requiere reloj simulado, vigilancia del movimiento y detección de obstáculos. La composición real conserva el ejecutable de Python. Para revertir en simulación basta iniciar con el valor predeterminado.

El reloj de Polo mantiene el TimeSource de Humble en su propio ejecutor. Los receptores rclcpp entregan mensajes completos a las funciones originales sin pasar por el grupo de callbacks de servicios y acciones. Los bloqueos existentes ordenan las decisiones y la última lectura de odometría. El temporizador monótono sigue en 20 ms. La ventana de validez se mantiene en [0, 250 ms]. Una excepción del despachador enclava la salida de seguridad a 100 % y se propaga al ejecutor principal. No hay sustitución automática de ejecutores durante la misión.

## Verificación

El banco de integración debe comprobar que los callbacks de reloj, odometría y watchdog progresan aun sin ejecutar el grupo Python, que se rechazan los perfiles incompatibles, que una excepción impide reanudar y que todos los hilos terminan. Probar en Gazebo el reintento después de un STOP y la cancelación, y el reemplazo de una misión pausada tras toma manual. Distinguir el resultado de un fallo de preparación del mundo.

## Resultado local del 27/12/2026

ROS 2 Humble, Gazebo Fortress, PC x86, Cyclone DDS y reloj dedicado. Se utilizó el bloqueo de simulación compartido por intento, con dos comprobaciones de inactividad y liberación después del cierre del contenedor. No se detectó solapamiento al cotejar los eventos de Docker.

| Intento | Espera de cola | Duración del contenedor | Resultado |
|---|---:|---:|---|
| Preparación de recuperación | 62,72 s | 60,76 s | El directorio de zonas no admitía escritura. Nav2 no se activó. Sin resultado funcional. |
| Recuperación y cancelación | 70,21 s | 19,54 s | Aprobado |
| Pausa manual y reemplazo | 38,26 s | 12,83 s | Aprobado |

Los dos scripts ahora usan un directorio temporal de zonas por ensayo. Las corridas válidas registraron el ejecutor híbrido y el reloj dedicado sin SIM_ODOM_STOP.

- En recuperación se inyectó CollisionMonitorState.STOP durante la marcha después del primer punto. A partir del índice de inicio de la inyección se registró una orden de avance antes de la primera salida de seguridad. Ese índice precede al primer envío del inyector y no mide latencia de frenado. Hubo 67 órdenes consecutivas de velocidad cero y se conservó el crédito del primer punto. El reintento pasó de [0, 1, 2] a [1, 2] y el retroceso máximo registrado fue 0,007 m. La cancelación posterior produjo cinco órdenes de seguridad con freno al 100 % y ninguna orden automática después del primer freno en la ventana observada de 0,6 s.
- Tras tomar y liberar el modo manual, se reemplazó la misión pausada por otra con ID diferente. La segunda alcanzó COMPLETED con créditos [0, 1, 2] una sola vez, en orden. Pasó la verificación de perfiles de navegación.
- El banco del módulo instalado procesó 200 órdenes automáticas y 500 controles en 10 s. Al cortar las entradas aplicó freno al 100 % con edad de 252,85 ms. Pasaron los ocho casos de borde. Esta verificación de integración no repite la medición comparativa en la Jetson.

Para repetir, usar un entorno local aislado, con el workspace compilado, sin controladores reales, y reservar la cola compartida por separado para cada comando.

```bash
SMOKE_HYBRID_DISPATCH=true bash tools/smoke_route_recovery_sim.sh
SMOKE_HYBRID_DISPATCH=true SMOKE_ROUTE_SCENARIO=restart bash tools/smoke_route_executor_sim.sh
```

Quedan pendientes un obstáculo sensorado que aparezca durante la marcha, la validación operativa bajo carga de patrulla y la atribución de los atrasos del incidente #439. La señal inyectada prueba la reacción del árbitro y del ejecutor de ruta, sin evaluar la detección física.
