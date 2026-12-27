# WP1 bloqueado en la aproximación

27/12/2026 · [#448](https://github.com/Seguridad-Autonoma/salus_robot/issues/448) · Simulación en Gazebo

## Origen de la espera

[#411](https://github.com/Seguridad-Autonoma/salus_robot/pull/411) conserva
el sufijo de la ruta cuando el propio waypoint está ocupado.
[#441](https://github.com/Seguridad-Autonoma/salus_robot/pull/441) permite
validar el tránsito al sucesor cuando falla la planificación y persiste
un obstáculo en el último metro de aproximación. La recuperación espera el
aborto de Nav2. En dos trazas de referencia el árbol agotó cuatro ciclos
de dos rondas cada uno. Hubo 16 cálculos fallidos, seis limpiezas globales
y dos locales. El cambio del rumbo de salida de
[#449](https://github.com/Seguridad-Autonoma/salus_robot/pull/449) no cambió
ese presupuesto. La demora ya se observaba antes, en `f3d20e7`.

## Qué se adelanta

Se conserva la primera pareja de rondas, incluida la limpieza intermedia.
Se consulta [CheckRouteGuides](../../decisions/0019-polo-navigation-contract.md)
al entrar en recuperación externa. El cálculo directo y el de grilla deben
haber fallado dos veces seguidas sobre las mismas poses. Se excluye el
rechazo de un camino calculado por falta de margen. El ejecutor comprueba
el tramo y el checkpoint pendiente, patrulla coordinada, reposo, distancia,
vigencia de datos y persistencia mediante `WaypointOccupancy`. Si el
propio punto parece ocupado se conserva la rama de ocupación directa.
Los reintentos independientes de recuperación mantienen su presupuesto.

La señal `stop_retry` devuelve el fallo a la misión. El aborto reinicia
la evidencia. Se vuelven a exigir mapas nuevos, camino válido al sucesor
y retención del freno. Se resuelve la visita al punto original con las
reglas existentes. El observador v4 verifica la secuencia descrita en el
[protocolo de reingreso](../../../tools/obstacles/README.md). Una traza
sin la evidencia requerida sigue sin aprobar aunque llegue a WP4.

## Medición

Misión en bucle, r3, semilla 6400, reloj 1×, dinámica pi84, LiDAR light,
ruedas a 20 Hz y horizonte de 120 m. Índices locales 2 a 5 para WP1 a WP4.
Pausa por debajo de 0,05 m/s durante al menos medio segundo. Margen mínimo
de la envolvente conservadora en la trayectoria medida. Referencia
`d4463af` y cambio sobre `2511418`, con los mismos árboles y ejecutor antes
del parche. Hay diferencias en el arranque y apagado del servidor de
navegación entre las bases. No se presupone una reproducción determinista.

Se indica el SHA de navegación. Los bancos locales `683e8c9`, `301605b`,
`eafc85f` y `5dd49e3` añaden la misma dinámica pi84 a la referencia,
primera serie, repetición y versión final, respectivamente. El observador
v4 se usó a partir de la repetición. Las trazas de referencia conservan
el resultado original de su evaluador de ocupación directa.

| Navegación | Caso | Anclaje | RTF | Rondas al primer aborto | Pausa WP1 (s) | Margen (m) | Resultado observado |
|---|---|---:|---:|---:|---:|---:|---|
| d4463af | camión | 0 | 0,999 | 8 | 49,88 | 2,48 | WP4 por tránsito |
| d4463af | retraído | 0 | 0,982 | 8 | 50,13 | 0,66 | WP4 por tránsito |
| d4463af | cara | 0 | 0,999 | 0 | 2,81 | 1,79 | WP4 por ocupación |
| 6be11f7 | camión | 0 | 0,991 | 2 | 13,67 | 0,00 | Parada antes de WP2 |
| 6be11f7 | retraído | 0 | 1,000 | 2 | 29,53 | 1,87 | WP4 tras dos abortos, evidencia insuficiente |
| 6be11f7 | retirada durante el segundo cálculo de grilla | 0 | 0,999 | Sin aborto | 11,53 | 2,92 | Acreditó WP1 y llegó a WP4 |
| 6be11f7 | cara | 0 | 1,000 | 0 | 3,02 | 1,82 | WP4 por ocupación |
| 141d3c2 | camión | 0 | 0,999 | 2 | 14,55 | 0,96 | WP4 por tránsito |
| 141d3c2 | retraído | 0 | 0,988 | 2 | 14,47 | 0,65 | WP4 por tránsito |
| d8322b3 | camión | 1 | 0,994 | 4 | 15,56 | 0,99 | WP4 por tránsito |
| d8322b3 | retraído | 0 | 0,995 | 2 | 15,23 | 1,70 | WP4 por tránsito |
| d8322b3 | camión | 0 | 0,996 | 2 | 15,54 | 1,84 | WP4 por tránsito |

Con anclaje 0, la pausa se redujo un 69 % y un 70 % respectivamente.
Se usan sellos ROS de evento y tiempos de simulación. La columna
«Confirmación» mide desde el aborto hasta la solicitud de validación,
incluida la espera de mapas nuevos. La columna «Validación» llega hasta
la liberación del freno. El primer mapa confirmado por el observador
llegó a los 1,395 s y 1,083 s del aborto en las dos pasadas finales.

| Caso | Versión | Detenido hasta aborto (s) | Confirmación (s) | Validación (s) | Hasta moverse (s) |
|---|---|---:|---:|---:|---:|
| Camión | d4463af | 47,466 | 1,149 | 0,819 | 0,441 |
| Camión | d8322b3 | 12,816 | 1,551 | 0,723 | 0,450 |
| Retraído | d4463af | 47,277 | 1,692 | 0,714 | 0,444 |
| Retraído | d8322b3 | 12,810 | 1,212 | 0,759 | 0,444 |

En esos dos recorridos finales hubo una omisión de WP1 al acreditar WP2,
créditos 0, 1, 3, 4, 5, rumbo de WP3 de +33,51° en el mapa original y
ninguna intervención. La orientación medida y desenrollada por tramo
desde la liberación a WP2, de WP2 a WP3 y de WP3 a WP4 abarcó 94°, 112°
y 123° con el camión y 67°, 114° y 120° con el retraído. No se observó
un giro en U ejecutado. La ruta gira en el regreso, por eso la heurística
de rumbo absoluto de los ensayos rectos no aplica.

## Límites y comprobaciones

- En el primer ensayo con camión, el robot se detuvo con una coordenada Y local 20 cm menor
  que la referencia, antes de aplicar el cambio de reintentos. El último
  camino publicado trazaba una S. La dirección estuvo saturada durante
  10,04 s de reloj. Al agotarse el margen conservador la distancia al
  camino era 0,79 m. Se activó la protección por colisión prevista y
  terminaron tres intentos con solicitud de intervención. La huella base
  conservó 0,16 m de separación mínima, sin medición de contacto. Conviene
  reproducir la misma pose y el mismo camino antes de atribuir el desvío
  a la reducción de reintentos. La saturación también aparece en pasadas
  correctas y por sí sola no establece la causa.
- El primer retraído acabó con motivo `NO_VALID_PATH` tras otro despacho.
  Se mantuvo rechazado por falta de la secuencia que acredita tránsito.
  Desde `d8322b3` se excluye el reintento independiente del corte temprano.
- Al retirar el camión durante la segunda búsqueda, la tercera obtuvo
  camino y se acreditó WP1. El criterio estático de omisión queda
  inconcluso en este control dinámico.
- En la pasada con anclaje 1 el robot aún circulaba al segundo fallo.
  La recuperación siguió hasta el cuarto. Se excluye de la comparación
  de tiempos con anclaje 0.
- En cinco recorridos aceptados, se rechazaron 45 variantes negativas
  con créditos intactos al retirar evidencias independientes o simular
  pérdida del freno. La repetición de 37 trazas históricas con el evaluador
  anterior y el nuevo dio los mismos veredictos. Ambos difieren del informe
  archivado en `libre` a 2×.

## Controles fuera del reingreso

Con `d8322b3` y banco `5dd49e3`, a 1× nominal y monitor de la imagen salvo
indicación expresa.

| Control | RTF | Margen (m) | Evaluación |
|---|---:|---:|---|
| cierre | 0,999 | 2,44 | Parada correcta ante giro en U propuesto |
| retirada | 0,998 | 2,34 | Llegó al final con [1, 3]. Se rechazó la omisión de 2 por tránsito, también observada en la referencia de f3d20e7 a 1× |
| retirada_lateral | 0,933 | 2,09 | Ocupación directa, retirada y llegada correctas |
| ancho60 | 0,999 | 1,09 | Sin rearranque bajo retención |
| ancho60 con monitor de ensayo #434 | 0,997 | 0,72 | Llegada correcta por ocupación directa, sin intervención de la función exterior |

Un intento previo de ancho60 se descartó por fallo de Gazebo al arrancar
(código 139, sin reloj). En la pasada válida que quedó bloqueada, el
árbol devolvió el fallo, el ejecutor propuso un desvío, `slow_zone`
redujo la orden de 1,333 a 1,00 m/s y el árbitro mantuvo el freno.
Durante la validación se midieron 201 órdenes a 1,00 m/s tras el monitor, por debajo
del mínimo de 1,20 m/s. La prueba con el monitor de #434 registró la
carga del binario y su biblioteca, pero ninguna propuesta
`POLO_OUTER_RESTART`. Cambió la aproximación al obstáculo y se activó
la ocupación directa. La diferencia no prueba el efecto de #434.

Al repetir ancho60 sobre la referencia `d4463af` a 1× (RTF 0,964,
margen 1,17 m) también se pidió intervención. La maniobra previa fue
diferente, con vetos de bucle en la referencia. Durante ambas validaciones
el monitor de la imagen dio 201 órdenes a 1,00 m/s, el árbitro registró
`restart_below_minimum` y no liberó el freno. Ambas terminaron en
`WAYPOINT_BYPASS_GOAL_TERMINAL`. Este bloqueo se reproduce sin el cambio
de #448.

Se verificó la compilación de 16 paquetes, las pruebas dirigidas de
navegación y los plugins, el evaluador y la suite completa de
`tools/test.sh` (2440 pruebas, 13 omitidas, cero fallos, autoprueba de
smokes correcta). La evidencia corresponde al simulador. El cambio del
servicio requiere recompilar conjuntamente sus consumidores.
