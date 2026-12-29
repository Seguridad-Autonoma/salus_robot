# Nav Live Q · Seguridad-Autonoma/salus_robot#469

Antecedentes de la captura legacy 0338ea4 y f4f1e4e, ADR 0004, Cockpit #11,
#235, #257 y #446. El PNG compuesto oculta el cuadrante del minimapa y no
permite aislar observaciones de costes. Conservar esa API, la política de
retención de planes y el rechazo de mapas o TF no válidos. Añadir una
representación independiente solo para el visor. Ver ADR 0021.

La prueba test_live_scene cubre proyección, capas ausentes, ráster y revisión.
test_live_scene_gateway comprueba correlación. smoke_navigation_snapshot
ejercita ambos servicios. Las mediciones estacionarias no validan patrulla,
tracción, latencia de red móvil ni el control de la unidad.
