# Continuidad de WP2 después de esquivar el camión

Evidencia del 18 de diciembre de 2026. Estado de migración `ported`.
La trayectoria medida permitió reconstruir la aproximación. Faltan los
costmaps originales y el pedido exacto de orientación al planner. La
ubicación de las superficies es aproximada. Los cierres son sintéticos.

## Qué cambia

En una patrulla en bucle, al confirmar anticipadamente la ocupación de WP1,
el ejecutor puede reutilizar WP2 → WP3 → WP4 si ya pertenecían a la ventana
activa. Así conserva la orientación intermedia de WP3. Se excluyen las guías
de entrada al sucesor y se respetan acciones, vuelta e horizonte. Si el
sucesor está protegido o fuera de la ventana se conserva el objetivo único
cuando resulta admisible. La recuperación por tránsito sigue usando un
único destino. La retención, la validación del plan y el permiso de salida
siguen vigentes. Un punto intermedio requiere evidencia de paso por odometría.

## Resultados de cinco corridas

| Caso | Versión | Destinos del desvío | Resultado | Margen mínimo |
|---|---|---|---|---:|
| Camión | A | WP2 | Bloqueo tras WP2 | 1,80 m |
| Camión | D | WP2–WP4 | Llegada a WP4 | 1,96 m |
| Camión, otro anclaje | D | WP2–WP5 | Llegada a WP4, fin de observación | 1,72 m |
| Cierre inicial | D | WP2 por falta de camino | Parada con intervención, sin activar D | 1,48 m |
| Camión y cierre posterior | D | WP2–WP4 | Parada después de WP3 con intervención | 1,70 m |

![Primer par con igual ventana inicial](camion.png)

El primer par comparte anclaje y ventana. A pidió −101,88° en WP3 al
reiniciar y registró 104 vetos después de WP2. D pidió +33,51° y registró
cero. Son orientaciones absolutas en el marco de campo. Los vetos incluyen
candidatos y reintentos. El gráfico gris representa odometría del incidente
hasta la detención. El segundo intento D tuvo otro anclaje. Esta muestra
no estima la tasa de éxito ni demuestra que el entorno real fuera idéntico.

![Momento previo al cierre y parada final](retorno.png)

En el caso combinado, WP1 se omitió por ocupación a los 61,335 s ROS.
WP2 se acreditó a los 83,745 s. Gazebo confirmó la barrera a los 84,210 s
y el primer barrido compatible se registró a los 85,923 s. Tras WP3
(92,469 s) hubo 55 vetos por giro en U. La parada final empezó a los
106,092 s y el pedido de intervención llegó a los 132,426 s
(`PLANNER_U_TURN`). Quedaron 5,07 m entre la envolvente y la barrera.
El margen de la tabla es el mínimo frente a cualquier sólido durante
todo el recorrido. Estas distancias dependen del modelo y no fijan
umbrales de frenado para el vehículo.

## Cómo verificar

- [Registro por intento](attempts.csv). Los índices locales 2, 3, 4 y 5
  equivalen a WP1, WP2, WP3 y WP4. Tiempos en segundos ROS, rumbo en grados,
  distancias en metros. `loaded` coteja el sello del primer plan cercano a
  WP3. Los créditos y la pose medida determinan el progreso.
- [Preparación del banco y cola](../../../tools/obstacles/README.md).
  Perfil Polo, semilla 6400, RTF solicitado 2. A usa el árbol de producción
  de `619bca2` con herramientas de evaluación en `e3424fc`. D usa
  `3f116cc`. El cierre posterior se añadió en `87f8488`, con el mismo
  árbol de producción. El CSV registra el SHA de compilación. En una
  revisión posterior compilar de nuevo y conservar los identificadores
  de imagen, parámetros, caso e informe de cada intento.
- Para comparar A y D, usar salidas y builds independientes y pedir
  `reingreso_wp2_cara` individualmente en cada revisión. Cotejar anclaje,
  ventana, ocupación y tramo despachado antes de comparar resultados.
  Usar `reingreso_wp2_cierre` como control de parada y
  `reingreso_wp2_cara_cierre` para exigir la continuidad antes del cierre.
  Comprobar en el visor la quietud, el permiso de salida y los eventos.
  Un timeout o una corrida sin activación no acreditan la protección de D.
- [Configuración y aceptación física pendientes](../../runbooks/real-mvp.md#continuidad-d-en-el-robot).
  La integración de PC utiliza sensores sintéticos y reloj de sistema.
  En el perfil real el salto anticipado queda habilitado por defecto.
  El caso R3 de integración verifica el arranque sin definir la variable
  y el perfil estándar prueba la desactivación explícita. La integración
  comprueba parámetros y conexiones, sin ejecutar una patrulla física.
  Los ensayos de Gazebo usaron opciones de recuperación de Polo, cuya
  habilitación en el servicio real se debe verificar por separado.
