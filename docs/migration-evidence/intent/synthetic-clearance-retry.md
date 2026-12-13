# Reintento sin subobjetivo sintético ante margen insuficiente

El 12 de diciembre de 2026 a las 02:46:17 (Córdoba), el plan grabado
rechazado por `clearance_degraded` llegaba a un subobjetivo generado a 35 m
del checkpoint anterior, antes del checkpoint real siguiente. La huella
alcanzó costo 111 en 20 muestras. Smac, con la misma pose y el mismo costmap,
generó una ruta al checkpoint real que el verificador aceptó. En el trazado
completo, la huella alcanzó costo máximo 55 en 122 muestras. El terminal
quedó a 0,102 m del objetivo, sin rechazo de maniobra.

El ejecutor conserva el sufijo restante y el objetivo terminal. Solo elimina
el primer punto si es sintético y precede inmediatamente a un checkpoint
original. Aplica la recuperación existente con pose fresca, validación del
candidato, espera por datos y hasta tres intentos. El evento de reintento
registra `trim_reason=synthetic_prefix_clearance`.

Las pruebas del ejecutor reproducen el despacho al checkpoint sin el
subobjetivo, con aceptación en el tercer intento o detención tras agotar
el presupuesto. La prueba física queda pendiente.
