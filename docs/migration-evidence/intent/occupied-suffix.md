# Continuidad al omitir un punto ocupado

En la reconstrucción de una patrulla la sustitución terminaba en el
primer sucesor. Tras acreditar ese punto, el siguiente objetivo pasaba de
intermedio a primero y el plan proponía una media vuelta. El historial
permite observar esa geometría, pero no la petición original de yaw ni
el mapa de costos. La escena anonimizada es una aproximación.

La variante D reutiliza la parte restante de la ventana ya preparada
cuando se anticipa una ocupación confirmada. No añade metas ajenas a esa
ventana. Conserva la frontera de acción, la vuelta de cada visita, el
horizonte y la validación con freno. No cambia la recuperación por tránsito
ni la selección de yaw. La omisión sólo se acredita tras la liberación
validada y las visitas intermedias siguen requiriendo odometría.

Comparar con el mismo perfil y los mismos mundos, distinguiendo ocupación,
tramo efectivamente enviado, progreso hasta la salida, vetos, margen e
intervención. Que un punto futuro bloquee la aproximación sigue siendo
un riesgo. Sin validación en hardware.

[Ensayos de salida libre y cierre](../wp2-continuity/README.md) ·
[Activación supervisada y reversión](../../runbooks/real-mvp.md#continuidad-d-en-el-robot).
