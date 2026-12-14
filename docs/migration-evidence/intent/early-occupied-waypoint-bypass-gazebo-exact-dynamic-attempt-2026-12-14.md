# Intento de obstáculo dinámico desde la primera pose exacta

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`; build de los
14 paquetes en `salus-robot:humble-dev`, `--network none`, workspace montado de
solo lectura. El SHA de `route_executor_node.py` fue
`f9e54f40b2c32e514bdf57625652abdbd10d96ad4592c7a4d73da4cf406f0be0`. No hubo
conexión con el Rover.

## Resultado

El fixture completo de 78 waypoints fue rechazado por
`ambiguous_forward_segments`; no hubo despacho y se excluye como navegación.
Después se preparó una copia reducida de cinco puntos de la ruta original,
incluyendo los puntos reales de WP22 y WP23, con la pose inicial conservada.
No se modificaron las coordenadas de obstáculo en el planificador.

En el fixture reducido, la misión se aceptó y se despachó el tramo `[1,2]`
con yaws `[-36,575952°, -4,350330°]`. El evento de despacho registró
`robot_xy=[0,004609, -0,008521]`, consistente con el origen del mapa. Más tarde,
`GetRouteMissionState` informó misión `ACTIVE`, `current_checkpoint_index=1`,
distancia al objetivo de 35,718 m y `action_active=false`. El robot no avanzó,
no apareció `ROUTE_CHECKPOINT_OCCUPIED` ni comenzó un preview. Por tanto, esta
corrida no valida la detección dinámica, el bypass ni la llegada a WP23/WP24;
no se forzó el estado ni se le acreditaron checkpoints.

El primer intento alternativo combinó el rumbo de la primera pose con el
fixture de ocho puntos preparado para la segunda. Despachó un objetivo en
`(4,824, -7,072)`, distinto del WP22 de la primera pose (`(4,615, -11,821)`),
por lo que también queda excluido como reproducción de esta pose. Este hallazgo
evita reutilizar el fixture de una incidencia como si fuera común a ambas.

## Diagnóstico y artefactos

La diferencia entre los fixtures está documentada aquí para el próximo intento:

- Primer intento, fixture incompatible: `/tmp/salus-polo-dynexact0.7JczWe/`.
- Fixture reducido de cinco puntos: `/tmp/salus-polo-dynexact0.mpsvUv/`.
- Perfil de primera pose con fixture reducido: `/tmp/salus-polo-dynexact0-profile.Qqr3DE/`.

El build compiló 14 paquetes; se consultaron los tres parámetros del ejecutor
en el intento previo con fixture incompatible y dieron `True`. No se usaron
esas consultas como evidencia de parámetros del intento reducido. El contenedor
de la prueba inconclusa fue detenido y eliminado. El log de estado muestra que
la solicitud de ruta se envió, pero el objetivo de Nav2 no quedó activo; el
siguiente paso debe diagnosticar la secuencia de aceptación del action server
en esta ejecución headless antes de volver a inyectar el obstáculo.
