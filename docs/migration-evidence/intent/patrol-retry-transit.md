# Patrulla · Reintentos y visitas durante un desvío

## Alcance y antecedentes

Seguimiento en [#416](https://github.com/Seguridad-Autonoma/salus_robot/issues/416)
y [#419](https://github.com/Seguridad-Autonoma/salus_robot/issues/419). Se mantiene
el estado `ported` de navegación y queda pendiente la validación de campo.

El 21 de diciembre, con la base 89fae56, un tramo enviado por el servicio
de horizonte deslizante se reintentó tres veces por el servicio ordinario.
Después de acreditar el primer punto quedaban cinco poses. La última estaba
a 156 m y el planificador rechazó el destino por quedar fuera del mapa.
La función que recortaba el tramo reconstruía los puntos sin conservar el
modo de envío. Esto explica esos reintentos, sin determinar la causa de la
detención inicial.

En otro ensayo, una visita ya observada por odometría al rodear el punto
original impedía evaluar el siguiente desvío hasta llegar al sucesor. La
reproducción aislada distingue este caso de un punto ocupado que nunca
se visitó. Una ruta válida al sucesor también puede pasar fuera del radio
del punto de tránsito.

## Decisiones

- El ejecutor conserva el modo de envío y las vueltas del tramo pendiente.
  Solo recorta las visitas consecutivas acreditadas. El árbol deslizante
  limita cada planificación a cinco poses y 120 m. Con una sola pose
  pendiente, el servicio individual requiere una posición reciente y el
  destino dentro del horizonte. Si falta esa evidencia se pausa la ruta.
- La odometría fresca posterior a la liberación resuelve la visita original.
  Mientras siga pendiente, queda bloqueado el encadenamiento de desvíos.
  Las acciones y los puntos obligatorios mantienen sus reglas.
- La búsqueda directa dispone de 0,5 s en los perfiles de navegación.
  GridBased conserva 6 s. Si un directo admisible pierde la visita, una
  referencia opcional permite comparar una alternativa hacia el mismo
  sucesor. La espera adicional es de hasta 500 ms monotónicos más el
  tiempo de cancelación. Ambos caminos requieren la validación final.
  Los detalles de vigencia y QoS están en el
  [contrato de navegación](../../../src/salus_navigation/README.md).
- El cierre normal y la interrupción del contexto ROS liberan los
  ejecutores sin repetir el cierre del contexto. Los errores inesperados
  se propagan. Esta corrección es independiente del progreso de la patrulla.

Se conservan el radio de visita de 2,5 m, la autoridad de TF y de comandos,
la evaluación del camino, la retención del freno y los márgenes de colisión.

## Verificación y límites

Los ensayos de sufijos y despacho distinguen el último punto, guías,
vueltas, falta de posición reciente y objetivos lejanos. Las pruebas del
árbol comprueban la ventana móvil, la referencia vencida, el cambio de
meta y el respaldo al fallar o vencer la alternativa. Las pruebas de cierre
cubren ambos ejecutores. El perfil directo se verifica con
`python3 -m unittest tools/polo/test_direct_budget.py` en el workspace ROS.

En el banco de obstáculos, contrastar la entrada a la curva del acoplado,
el paso ante un punto ocupado, el cruce transitorio y la continuidad tras
retirar una barrera en un tramo más largo que el horizonte. Distinguir la
llegada al destino de la acreditación de cada visita. No se exige marcar
como visitado un punto omitido.

El caso de falta de margen al acercarse al WP39 sigue abierto. La preferencia
solo opera si existe un directo admisible y una alternativa mejor. No hay
cambios en percepción, ESP32 ni arranque del vehículo. La evidencia de
simulación no establece paridad en hardware.
