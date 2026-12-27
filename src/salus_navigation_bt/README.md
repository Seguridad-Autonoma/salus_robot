# salus_navigation_bt

- Responsabilidad: plugins Behavior Tree propios de Nav2.
- No contiene: árboles completos, parámetros Nav2 ni lógica general de misión.
- El árbol de navegación directa por varias poses usa `ShouldRetryPlanning`
  antes de la recuperación externa. Cuenta pares consecutivos de fallos de
  cálculo de DirectCandidate y GridBased para las mismas poses. Un rechazo
  del camino directo por seguridad no cuenta como fallo de cálculo.
  Ver [contrato y comportamiento sin servicio](../../docs/decisions/0019-polo-navigation-contract.md).
- Prueba: `colcon test --packages-select salus_navigation_bt`.
- Migración: caracterizar validación de despeje y trazas antes de portar código.

