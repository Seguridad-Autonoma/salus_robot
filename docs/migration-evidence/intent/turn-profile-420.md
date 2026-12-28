# Radio, dirección y velocidad en patrulla

Revisión del [#420](https://github.com/Seguridad-Autonoma/salus_robot/issues/420)
sobre `53f0243`, 27/12/2026. Se conserva R3 con ±18° en automático y
1,6 m/s de velocidad deseada. La configuración admite un arco ideal de
3 m. En campo hubo correcciones que agotaron la dirección disponible.
Queda por determinar su efecto sobre el seguimiento. No se cambiaron
parámetros, firmware ni protecciones.

## Qué se verificó en software

Con distancia entre ejes de 0,94 m, el ángulo equivalente de un arco es
`atan(0,94 / R)`. El límite automático de 18° equivale a 2,89 m de radio
ideal. El [controlador](../../../src/salus_control/salus_control/control_logic.py)
usa la curvatura de la orden final, que puede diferir de la del plan.
El [launch de control](../../../src/salus_control/launch/control_real_uart.launch.py)
invierte el signo y usa ±30° como escala del 100 % y límite manual.

Se comprobó `command_from_cmd_vel` en ambos sentidos a 1,2 y 1,6 m/s,
con `angular.z = ±linear.x / R`, fuente automática y freno cero.

| Radio | Ángulo solicitado en magnitud | Mando en magnitud | Resultado |
| --- | ---: | ---: | --- |
| 4 m, estándar | 13,22° | 44 % | Sin recorte |
| 3 m, R3 | 17,40° | 58 % | Sin recorte, margen nominal de 0,60° |
| 2,2 m, contraste | 23,14° | 60 % | Recorte a 18° |

La [prueba de integración en PC](../../../src/salus_bringup/test/test_real_stack_integration.py)
leyó por ROS 4 m en `standard` y 3 m en `r3` para ambos planificadores.
El caso de prueba `r3-hybrid` usa el mismo perfil `r3` con
`real_hybrid_dispatch:=true`. En las tres ejecuciones se leyeron
1,6 m/s en el controlador.
Son lecturas con entradas sintéticas. La versión activa en la Jetson
se comprueba por separado con el [runbook](../../runbooks/real-mvp.md#radio-y-velocidad-efectivos).

## Qué significa la velocidad

| Parámetro o etapa | Valor y alcance |
| --- | --- |
| `FollowPath.desired_linear_vel` | `double`, m/s. Consigna base de 1,6 en los tres YAML de Nav2 y en los perfiles `urban` y `rural`. El selector de radio no modifica la velocidad. |
| Regulación por curvatura | Umbral de radio de 4 m incluso con R3. Intervalo nominal de 1,2 a 1,6 m/s. El mínimo de aproximación es 0,7 m/s. |
| Arbitraje y seguridad | Pueden reducir la orden hasta cero. Con la política de Polo activa, un replan por obstáculo en marcha puede limitar el avance a 0,65 m/s conservando la curvatura. |
| Conversión de avance en `salus_controller` | Rango de salida de 0 a 4 m/s por defecto, zona muerta por debajo de 0,10 m/s. Los 0,75 m/s son una referencia para calcular dirección cerca de cero. |

El perfil ofrece una consigna fija. No hay un selector común de máximo
automático con rango continuo validado. Los 4 m/s del conversor no son
una velocidad de patrulla aprobada. Ver [Nav2](../../../src/salus_navigation/config/nav2_core_real.yaml),
[perfiles](../../../src/salus_navigation/salus_navigation/navigation_profiles.py)
y [arbitraje](../../../src/salus_navigation/salus_navigation/nav_command_server.py).

En la [captura F del 26/12](https://github.com/Seguridad-Autonoma/salus_robot/issues/414#issuecomment-8107651527)
con ROS `96f1ae3` y ESP32 `bdb10b8`, la orden de 1,60 m/s llegó a la
placa. Con al menos 20 s de consigna estable, 174 pares dieron medias
de 1,492 m/s por GPS y 1,530 m/s por Hall filtrado. El déficit de velocidad
medida se caracterizó en #414. La consigna no garantiza la velocidad física.

## Dirección en la misma patrulla

En los 300 s de F se cruzó cada muestra de `detalle.jsonl` con la última
orden de `controlador.log` de hasta 100 ms de antigüedad. Se exigió fuente
automática, tracción habilitada, sin freno ni parada de emergencia, velocidades
pedida y medida mayores de 0,10 m/s y telemetría fresca y válida.
Se obtuvieron 2.201 pares. En 56 el mando alcanzó ±60 %. El redondeo a
porcentaje entero también puede alcanzar ese valor justo antes de los 18°.

| Mando registrado | Pares | Pedido equivalente mediano | Mediana del sensor |
| --- | ---: | ---: | ---: |
| −60 % | 31 | −23,50° | −21,93° |
| +60 % | 25 | +18,94° | +21,58° |

El pedido previo al recorte se reconstruyó en el signo del sensor con
`−atan(0,94 × angular.z / linear.x)` a partir del diario. Hubo una secuencia de
46 órdenes al −60 % en 3,17 s. Pasados los primeros 0,5 s, los 26 pares
restantes dieron medianas de −24,49° pedidos y −22,02° medidos.
La [ESP32](https://github.com/Seguridad-Autonoma/ESP32_SALUS/blob/bdb10b8/src/pid.cpp#L234-L269)
aplica el porcentaje al recorrido calibrado de cada lado. La diferencia
con ±18° de ROS no mide directamente el error del PI ni el ángulo de rueda.

Los registros del [#443](https://github.com/Seguridad-Autonoma/salus_robot/issues/443)
cubren dos episodios al +60 % de 1,48 y 0,94 s. Dividir la velocidad media
de rueda por la magnitud de la velocidad angular media de la IMU
(`/salus/imu/data`, eje z) dio radios aproximados de 3,97 y 3,49 m.
Al desplazar las ventanas 0,4 s hacia adelante dieron 3,15 y 3,35 m.
Son transitorios breves del mismo signo. No determinan el radio mínimo
estable ni vinculan la saturación con la parada posterior por replanificación.

### Error lateral al llegar al límite

En las bolsas de #443 se cruzaron las horas de recepción de
`/controller_server/path_events` y `/path_health` con el diario de F.
El error es la distancia estimada al trazado según
[Path Health](../../../src/salus_navigation/salus_navigation/path_health.py).
No es una medición externa de la posición.

| Inicio del mando al +60 % (ART) | Observación |
| --- | --- |
| 21:33:56,921 · plan 160 | Durante el mando, el error creció de 0,26 a 0,51 m. Un segundo después del último mando al límite llegó a 0,59 m con aviso de obstáculo lejano. La última publicación de rumbo GPS anterior al giro tenía unos 10 s. |
| 21:34:30,829 · plan 163 | El error pasó de 0,01 m justo antes a 0,10 m al salir del límite. Alcanzó 0,34 m y volvió a 0,03 m antes del aviso de pérdida de margen. Se recibió rumbo GPS 0,7 s antes del giro. |

En esas ventanas no se alcanzó el umbral de replanificación por error
lateral de 0,90 m. El segundo episodio se recuperó con el mismo plan.
En el primero hubo un cambio de plan tras avisos de obstáculo. Los datos
no aíslan el efecto del rumbo, del plan nuevo y del recorte de dirección.
Las bolsas no cubren los 3,17 s de mando al −60 %.

## Comparación de radios y fallos conservados

En [Gazebo con recta previa](pr330-main-and-incident-review.md#comparación-con-recta-previa),
a 1,6 m/s y con 18°, R3 completó ambos giros y R4 bloqueó la derecha
por `PLANNER_LOOP`. Con R3 el rumbo GNSS ya era válido antes de girar.
Desde reposo sin adquirir rumbo, la derecha de R3 terminó a 2,51 m para
una tolerancia de 2,50 m. En la [serie de octubre](../ekf-turns-20261018/navigation-r3/trials/)
también hubo un fallo de lectura de velocidad antes de navegar. El
[ensayo de 24°](https://github.com/Seguridad-Autonoma/salus_robot/issues/331)
registró tres fallos de llegada a 1,8 m/s. Reducir el radio no corrige una
orientación inicial equivocada.

## Comprobación pendiente

Aprovechar el próximo registro de patrulla con mando al límite en ambos
sentidos. Contrastar el error antes, durante y después de cada giro con
rumbo válido y el mismo plan activo. Distinguir la recuperación del error
de una sustitución del plan o una parada por obstáculo. Registrar el
resultado por sentido de giro y conservar R3 como referencia mientras
se valida la medición en [#459](https://github.com/Seguridad-Autonoma/salus_robot/issues/459).
La decisión final sigue los criterios de [#420](https://github.com/Seguridad-Autonoma/salus_robot/issues/420),
que incluyen la calibración, el margen repetible en ambos sentidos,
las pruebas con Smac y Nav2 completos y la confirmación en campo.
La evidencia disponible no justifica elevar el límite a 24° ni modificar
las ganancias del PI.
