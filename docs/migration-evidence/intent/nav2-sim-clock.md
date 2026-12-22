# Cadencia de Nav2 en simulación

En ROS2_SALUS 75ec6d4 el perfil nav2_global_v2_sim_rolling_wifi_params.yaml
pide 20 Hz. En salus_robot baa8cda el perfil sim conserva esa consigna y pide
actualizar los mapas local y global a 5 y 3 Hz. En Navigation2 1.1.20
(a097086719c88f781aa59788eca29ac6ca5e56db), computeControl y mapUpdateLoop
usan WallRate incluso cuando use_sim_time está activo. En las mediciones de
Polo del 18/12/2026, durante 12 s simulados de avance uniforme se recibieron
241, 132 y 102 Twist al solicitar 1×, 2× y 3× respectivamente.

Se requiere programar los ciclos contra el reloj ROS de cada nodo, conservar
las frecuencias configuradas, interrumpir la espera al cancelar o desactivar
y descartar ciclos vencidos. El instante de recepción de Twist incluye la
latencia del observador. Una prueba breve de cadencia no acredita la ruta
completa ni la equivalencia física. El perfil real conserva el Nav2 de sistema.

## Decisión y alcance

La imagen de desarrollo aplica un parche al código fijado de Navigation2
y compila los dos núcleos contra las cabeceras de Humble. No instala un
overlay en el entorno ROS. Se conserva la definición pública de las clases.
El launch parcial de simulación antepone la ruta privada solo en el entorno
de los dos procesos que ejecutan esos bucles. El manifiesto de dependencias
del runtime real y Dockerfile.real quedan intactos.

Cada ciclo espera hasta un vencimiento absoluto del reloj ROS. Un retraso
descarta los vencimientos perdidos y conserva la fase. Un salto hacia atrás
reinicia la cuenta desde el nuevo instante. Durante una pausa se revisa la
cancelación o desactivación cada milisegundo de pared, sin adelantar el ciclo.
El límite de publicación se evalúa en el mismo reloj. Cuando actualización
y publicación coinciden se publica en cada actualización válida, evitando
perder ciclos por el redondeo del paso físico. Los tiempos de cómputo de
Smac, el árbol de comportamiento y los demás temporizadores quedan fuera
de este cambio.

## Medición

En el perfil consolidado de Polo, con el mismo mundo y paso máximo de 3 ms,
se cuentan los mensajes entre los segundos simulados 3 inclusive y 15
exclusive desde el primer Twist positivo. Se asigna a cada recepción el
último /clock observado. Para cada mapa se compara published_footprint
(actualizaciones con pose válida) con costmap_raw (publicaciones). El
observador se suscribe también a /scan y /odometry/local. El cociente de
tiempo simulado y monotónico se calcula entre la primera y la última orden
de la ventana. Se usa una ejecución por factor, sin solapamiento.

| Factor pedido | Efectivo | Twist | Control Hz | Intervalo p95 ms | Actualizaciones local / global | Publicaciones local / global |
| --- | --- | --- | --- | --- | --- | --- |
| 1× | 1,00× | 240 | 20,00 | 51 | 60 / 36 | 60 / 36 |
| 2× | 1,84× | 240 | 19,99 | 90 | 60 / 36 | 60 / 35 |
| 3× | 2,17× | 240 | 19,99 | 78 | 60 / 36 | 60 / 36 |

A 2× se recibieron 35 mapas globales completos dentro de la ventana. Entre
el primero y el último se midieron 3 Hz. La observación por recepción no
permite atribuir la diferencia de un mensaje al publicador. Los p95 de
Twist incluyen la cuantización del reloj y el transporte. Cada perfil
registró 120 escaneos. A 3× se recibieron 357 mensajes de odometría local
en la ventana frente a 360 a 1× y 2×.

Al pausar Gazebo a 2× se mantuvo constante el número de registros durante
un segundo de pared. Con /clock detenido, FollowPath aceptó la cancelación,
el controlador publicó velocidad cero y ambos servidores aceptaron la
transición de desactivación.

En los ensayos cortos completos hubo 0, 5 y 4 avisos del controlador a
1×, 2× y 3× respectivamente. Las ventanas de medición son más cortas que
los ensayos. Los promedios no garantizan cumplir cada vencimiento ni
mantener 3× efectivos. No se cambió el factor por defecto.

El build Release de 15 paquetes, 18 pruebas focalizadas, la suite local
(2031 pruebas, 7 omitidas, cero fallos o errores), las 95 pruebas auxiliares
y el autocontrol del harness pasaron. El smoke de navegación en mundo libre
verificó navegación, cancelación y control manual en la imagen de desarrollo
con las bibliotecas privadas. Sin despliegue ni pruebas en hardware.

## Ensayo dirigido del 22 de diciembre de 2026 · Refs #419

Rama experimental basada en 610bb65. El intento a 2× previo sin parche
entregó 108 órdenes en los 10 s simulados desde la primera orden de avance.
Usamos el mismo escenario de obstáculo repentino y perfil de campo acotado
con renderizado CPU, cola común y límite de 60 s de pared por intento.
La referencia histórica usa otra revisión. No se atribuye causalidad a una
sola corrida. Los registros del observador no representan el reloj del árbitro.

| Cambio | Pedido | Efectivo | Órdenes en 10 s | Avisos SIM_ODOM_STOP | Llegadas |
| --- | --- | --- | --- | --- | --- |
| e9206bb · Control y mapas | 1× | 1,00× | 201 | 0 | 1 de 3 |
| e9206bb · Control y mapas | 2× | 1,88× | 201 | 1 | 1 de 3 |
| b0dfbc9 · Grupo propio para /clock | 2× | 1,13× | 201 | 0 | 3 de 3 |
| b0dfbc9 · Repetición | 2× | 1,93× | 201 | 0 | 1 de 3 |
| 46d0c49 · RateController en tiempo ROS | 2× | 1,94× | 200 | 0 | 1 de 3 al corte |

El árbitro detectó una muestra 6 ms en el futuro en e9206bb. La prueba
sin Gazebo retiene el grupo de arbitraje y comprueba el avance de /clock
de 28,050 a 28,056 s. Fallaba antes de b0dfbc9. Sigue rechazando edades
negativas y mayores a 250 ms. No se cambia la política del watchdog.
El registro de avisos limita la frecuencia y no cuenta todas las frenadas.

En 46d0c49 se comprobó en los mapas de memoria la carga de los dos núcleos
y del decorador de simulación. El test de este último usa tiempo inyectado,
pausa, salto y acción en curso. Pasaron los 198 tests Python focalizados
de la compilación incremental y los 18 del banco. Desde el inicio del
avance, odometría local y global a 29,96 y 29,99 Hz, edad p95 de recepción
30 y 27 ms, escaneo a 10 Hz. El p95 del intervalo de mando inicial fue
69 ms. El resto incluye detenciones y una interrupción de casi 30 s.
Hubo 36 rechazos por giro en U y 22 por margen degradado. El supervisor
cortó a los 60 s reales. Falta caracterizar la geometría y la oportunidad
de replanteo a partir de las trazas antes de repetir. El fallo previo a
1× y el éxito a 1,13× impiden atribuir el resultado sólo al factor.
No se acredita estabilidad a 2×, integración, suite completa ni hardware.

## Obstáculo repentino sobre main · 22/12/2026

Referencia 89fae56 de main, verificada con GitHub antes y después.
Refs Seguridad-Autonoma/salus_robot#419. Trabajo local sin integrar.

La prueba A se compiló directamente desde main. El commit 9a29d85 sólo
instrumenta el banco, añade el selector SALUS_TEST_RTF (1 o 2, por defecto
el valor de la matriz) y la marca de odometría local. B y C usan 2d223e2.
La imagen optimizada comparte todas las capas de la referencia y agrega
las bibliotecas del parche. Se verificaron los binarios cargados y el
factor del mundo efectivo. El caso, semilla 6400, mapa, misión, parámetros
de entrada y lanzador son iguales salvo el factor. Perfil polo-consolidated,
CPU, consigna 1,333 m/s y presupuestos de búsqueda de 0,5 y 6 s.
Se liberó la cola entre los tres turnos. No se ejecutaron más escenarios.

| Ensayo | Pedido | Efectivo | Control inicial Hz | Intervalo p95 ms | Odometría local/global Hz | Resultado |
| --- | --- | --- | --- | --- | --- | --- |
| A · main | 1× | 0,948× | 21,61 | 69,75 | 29,98 / 30,00 | Corte del supervisor, 1/3 |
| B · parche | 1× | 0,996× | 20,00 | 54 | 30,00 / 30,00 | Bloqueo, 1/3 |
| C · parche | 2× | 1,911× | 19,99 | 63 | 29,99 / 29,95 | Bloqueo, 1/3 |

El control inicial mide recepciones de /cmd_vel en los 10 segundos simulados
desde la primera orden de avance. La odometría cubre desde esa orden hasta
el cierre. En C el p95 de edad local/global fue 30/27 ms. El escaneo se
mantuvo a 10 Hz. Ningún registro contiene SIM_ODOM_STOP. Durante la
navegación hubo pausas, por lo que el control inicial no representa la
frecuencia de órdenes durante todo el ensayo.

Durante los primeros 30 s simulados desde la activación del obstáculo,
las distancias recorridas fueron 13,29, 13,24 y 12,60 m. Las solicitudes
rechazadas por giro en U fueron 7, 20 y 12, respectivamente, y por bucle
0, 0 y 4. Ningún vehículo simulado ejecutó un giro en U. El síntoma se
reproduce sin optimizar. Una muestra por condición no demuestra
equivalencia ni permite estimar la fiabilidad. A se interrumpió por el
límite de 60 s de pared, sin veredicto terminal de la misión.

Los registros de la rama de visitas de tránsito usan WP38–40 y perfiles
distintos. No se combinan con esta muestra. Antes de nuevas corridas,
comparar fuera de Gazebo las poses, mapas y candidatos al primer rechazo.
No relajar la protección contra bucles, giros en U ni odometría inválida.

Pasaron 224 pruebas de la compilación original y 194 de la incremental,
la prueba C++ del decorador y 18 verificaciones del banco por intento.
Validación focalizada, sin suite completa ni pruebas físicas.

## Polo consolidado · odometría a 2× sin Gazebo (22/12/2026)

En el obstáculo medio se registró un freno con reloj local de 46,464 s
y odometría de 46,473 s. La recepción de odometría ya tenía un hilo propio.
El grupo de callbacks de tiempo aún dependía de los tres hilos del árbitro.
Al ocupar los tres se reprodujo exactamente la edad de −9 ms, pese a que
el banco ya había publicado el reloj correspondiente. Esto demuestra un
mecanismo posible. El registro original no mide la ocupación de los hilos.

El lanzador de Polo consolidado usa un prefijo solo para nav_command_server.
En Humble, polo_clock.py entrega la suscripción del TimeSource original a
un ejecutor propio, conservando el callback, QoS y remapeos. Se aplica a
todas las velocidades de ese perfil. Requiere tiempo simulado.
El cierre espera al pool interno de Humble antes de destruir recursos.
Revisar esa API interna al actualizar rclpy.

En Docker sin red, ROS 2 Humble y Cyclone DDS, se reprodujeron 286 pares
de tiempos de observación y sello de odometría del tramo 41–51 s de C.
Reloj sintético cada 3 ms simulados a 2×. Carga inducida mediante esperas
de 18 ms en los tres trabajadores cada 75 ms de pared.

| Muestras con edad negativa al recibir | Grupo compartiendo hilos | Hilo propio |
| --- | ---: | ---: |
| Sin carga adicional | 1/286 | 0/286 |
| Con carga, tres repeticiones | 47 + 42 + 45 de 858 | 0 de 858 |

Son muestras, no recuentos de frenadas. El ensayo no reproduce el orden
DDS original ni garantiza que el reloj llegue siempre antes que la odometría.
Queda verificar el perfil en una corrida normal de la batería.

En un contenedor aislado con el workspace compilado y cargado, ejecutar
`SALUS_ISOLATED_CLOCK_TEST=1 python3 -m pytest tools/nav2_sim_clock/test_polo_clock.py`.
Comprueba el avance con los tres hilos bloqueados, el rechazo del reloj
de pared, el freno al retroceder 9 ms, la aceptación a 250 ms y el freno
a 250 ms + 1 ns. Se intercepta el comando final sin actuar sobre hardware.

## Integración a 2× y repetición en Gazebo del 22/12/2026

La batería y Polo ya solicitaban 2×. Los mundos empty, free, obstacle_drag
y vector_keepout_long_range pasan de 1× a 2× manteniendo el paso de 3 ms.
Los mundos externos conservan su configuración. El selector de la batería
admite SALUS_TEST_RTF=1 para reproducir el ritmo anterior.

En el caso medio, semilla 6400, Cyclone y CPU, se usaron el mismo mundo
efectivo, la misma imagen, el build 2d223e2 y el mismo YAML de Nav2.
La segunda ejecución cargó el hilo dedicado de 55d3c48 mediante el lanzador.
Ambas completaron los tres objetivos sin omisiones ni giros en U.

| Caso medio a 2× | RTF efectivo | SIM_ODOM_STOP | Odometría local | Ciclos de control perdidos |
| --- | ---: | ---: | ---: | ---: |
| C · Antes | 1,820 | 1 | 29,97 Hz | 1 |
| D · Reloj dedicado | 1,948 | 0 | 29,97 Hz | 0 |

La segunda corrida cubrió el instante de 46,464 s donde ocurrió el freno
en C. Es una sola repetición, insuficiente para estimar fiabilidad.
La validación corresponde al perfil consolidado de Gazebo. No implica
validación en hardware ni demuestra que todos los mundos alcancen 2×.
