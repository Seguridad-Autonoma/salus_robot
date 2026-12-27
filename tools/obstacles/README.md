# Ensayos de obstáculos en Gazebo

Extensión de `tools/nav_eval.sh` para misiones coordinadas. El modo normal de evaluación observa metas individuales. Esta variante usa el lanzador consolidado de Polo, sus servicios de patrulla, el monitor de eventos y el contenedor sin red. Sólo ejecutarla en el host de simulación. No hay comandos al vehículo ni dependencias de Cockpit remoto.

Las pruebas unitarias se ejecutan con `python3 -m unittest discover -s tools/obstacles`
sin instalar las bibliotecas de análisis. En modo corto inmediato, una cola
ocupada devuelve 75 antes de cargar Shapely. Un ensayo admitido requiere
Shapely antes de crear la salida o iniciar Gazebo.

En un escritorio con GTK 4, python3-gi y python3-cairo, el visor incluido
en `tools/abrir-progreso-polo.sh` reutiliza la ventana de la sesión y cambia a la nueva cola
al preparar la primera ficha. La lista `queue.txt` de esa ficha distingue
los casos actuales de los anteriores de la misma carpeta. Para ejecutar sin
ventana, usar `SALUS_POLO_DISPLAY=false`. Cerrar el visor deja correr la cola.
El visor es opcional y se ejecuta fuera del contenedor.

Para campañas de varios perfiles, `tools/campana-polo.sh` usa el checkout
con `nav_eval.sh campaign` indicado por `POLO_REPO`. Esta rama incluye
las colas directas. El motor de campañas está en un checkout separado.
El lanzador admite `POLO_VENV` y comparte la misma ventana con las colas directas.
Para consultar una campaña existente, ejecutar
`tools/progreso-polo.py /ruta/a/la/campaña`.

Antes de comparar bloqueos junto a una pared, verificá [qué monitor se cargó](#monitor-de-colisión-y-rearranque).

## Qué valida cada perfil

La batería estándar conserva el perfil de referencia con el horizonte
deslizante desactivado. Si vas a medir continuidad entre tramos, seguí
[la activación y comprobación del horizonte](../../docs/SIMULACION_PATRULLA_POLO.md#cómo-verificar-el-horizonte-de-patrulla).
Verificá los parámetros y el despacho del tramo antes de atribuirle el resultado.

La dinámica de Gazebo, el monitor exterior y el reloj son independientes.
El backend estándar de este checkout no incorpora el modelo experimental
`pi84`. Si usás un banco que lo incluye, comprobá que `full.log` contenga
`Polo dynamics active: pi84`. El nombre del escenario y `case.json` indican
lo solicitado. Sin la marca del controlador, conservá la traza y excluí
el intento de la comparación con ese modelo.

## Velocidad y reloj

La batería pide **2×** sin variables de entorno. Para comparar a 1×, anteponé
`SALUS_TEST_RTF=1` al comando de la batería. El selector admite 1 o 2 y
queda registrado en `case.json` y en el mundo temporal. En Polo fuera de
la batería se usa `SALUS_POLO_SPEED=1`. Un factor explícito tiene prioridad.
El RTF efectivo depende de la carga. Conservá la cola compartida para ambas
velocidades.

Si la imagen es anterior al cambio de reloj, reconstruí la imagen de desarrollo
y generá un build Release nuevo. En una máquina compartida podés evitar
reemplazar la imagen de otros agentes con estos comandos desde la raíz
del checkout limpio, antes del paso de compilación de la campaña.

```bash
export SALUS_POLO_BUILD_IMAGE="salus-robot:sim-$(git rev-parse --short HEAD)"
docker build --build-arg USER_UID="$(id -u)" --build-arg USER_GID="$(id -g)" -t "$SALUS_POLO_BUILD_IMAGE" .
```

En Polo consolidado verificá en `full.log` el mensaje
`Polo simulation: dedicated /clock executor` y contá los eventos
`SIM_ODOM_STOP`. El observador externo tiene un reloj distinto al del árbitro.

## Preparar un equipo desde cero

Usá Linux x86_64 con Bash, Git, Python 3.10 o posterior con venv, util-linux
(flock), procps, Docker Engine y Compose v2 o posterior. El usuario debe poder
ejecutar Docker y escribir en la salida. Humble y Gazebo Fortress se ejecutan
dentro de la imagen. No hace falta instalar ROS en el host, descargar una
patrulla, configurar una cámara ni iniciar un simulador aparte. Se usa EGL
con NVIDIA si la prueba del lanzador funciona y llvmpipe en CPU en otro caso.
El modo de la batería desactiva RViz y no requiere X11.

En Ubuntu instalá los paquetes de host con
`sudo apt install git python3-venv util-linux procps` y seguí la
[instalación de Docker Engine con Compose](https://docs.docker.com/engine/install/ubuntu/).
Desde una terminal Bash, cloná el repositorio con una cuenta con acceso.
Si ya tenés el checkout limpio, empezá en su raíz y omití las dos primeras líneas.

```bash
git clone https://github.com/Seguridad-Autonoma/salus_robot.git
cd salus_robot
docker info >/dev/null
docker compose version
export SALUS_UID="$(id -u)" SALUS_GID="$(id -g)"
docker compose build ros2
```

En un host compartido con imagen preparada, comprobá
`docker image inspect salus-robot:humble-dev` y reutilizala si corresponde
a la revisión del Dockerfile y al UID/GID local. El build Release compila
el árbol versionado de src y no requiere el SDK del LiDAR físico.

## Crear una campaña

Conservá la misma terminal y ejecutá los bloques desde la raíz del repositorio.
En un host compartido, SALUS_ROOT debe apuntar a la raíz **común a todos
los usuarios de la cola**, aunque los checkouts estén en otras rutas. Usá
la ruta real del host en lugar del valor por defecto si difiere.

```bash
export SALUS_ROOT="${SALUS_ROOT:-$HOME/Desktop/SALUS}"
lock="$SALUS_ROOT/artifacts/pr-opt-20261217/trace391-cyclone/serial.lock"
umask 077
mkdir -p "$SALUS_ROOT/artifacts"
out=$(mktemp -d "$SALUS_ROOT/artifacts/obstacles-XXXXXXXX")
echo "$out"
python3 -m venv "$out/venv"
source "$out/venv/bin/activate"
python3 -m pip install -r tools/obstacles/requirements.txt
python3 -m pip freeze > "$out/versions.txt"
python3 -m unittest discover -s tools/obstacles
python3 tools/obstacles/fixture.py
python3 tools/obstacles/gallery.py "$out/mundos.png"
```

Guardá la ruta impresa. Para retomar, asignala de nuevo a `out`, restaurá
SALUS_ROOT y activá el entorno con `source "$out/venv/bin/activate"`.
La prueba offline genera los 23 mundos y verifica la correspondencia entre geometrías visuales y físicas. La galería muestra doce
ejemplos esquemáticos. Estos pasos no consumen la cola.

En un equipo nuevo y dedicado, **sólo durante la primera instalación**,
inicializá el archivo de coordinación si todavía no hay cola. En un equipo
compartido omití este bloque y verificá la ubicación existente con el equipo.
Nunca borres ni sustituyas un lock activo.

```bash
mkdir -p "$(dirname "$lock")"
( set -o noclobber; : > "$lock" )
```

## Compilar y lanzar

Verificá que el lock exista y sea escribible. El build necesita una carpeta
nueva, un commit local y una imagen disponible. Si falla, revisá build.log
y elegí otra carpeta vacía de campaña antes de recompilar.

```bash
set -o pipefail
test -f "$lock" && test -w "$lock"
bash tools/experiments/curved_restart/build_polo.sh "$out/build" 2>&1 | tee "$out/build.log"
bash tools/nav_eval.sh obstacles "$out/build" "$out/runs" libre 2>&1 | tee -a "$out/queue.log"
```

Abrí `$out/runs/index.html` en un navegador local. Verificá el estado
técnico en status y la clasificación en result.json de la carpeta libre-*.
Para comparar la esquina con y sin remolque o ejecutar la matriz completa,
elegí una de las siguientes órdenes. Cada invocación agrega intentos.

```bash
bash tools/nav_eval.sh obstacles "$out/build" "$out/runs" esquina_libre esquina_remolque 2>&1 | tee -a "$out/queue.log"
bash tools/nav_eval.sh obstacles "$out/build" "$out/runs" all 2>&1 | tee -a "$out/queue.log"
```

| Identificadores públicos | Comportamiento que se observa |
|---|---|
| libre, camion, camion_cerca | Control, desvío lateral y sensibilidad a 40 cm de desplazamiento |
| ancho85, ancho60 | Mismo obstáculo con anchos libres entre bordes de 8,5 y 6 m antes de estacionar |
| polo, wp22 | Aproximación de WP35–37 y control sintético recto con punto ocupado |
| esquina_libre, esquina_remolque | Giro a izquierda con destino libre u ocupado |
| medio, cierre | Rodeo con destino libre o bloqueo total observable |
| estrecho, doble | Paso entre dos cajas u obstáculos sucesivos |
| retirada, retirada_lateral | Retirada tras adoptar un desvío confirmado |
| repentino | Aparición al cruzar x = 12 m |
| reingreso_wp2_libre, reingreso_wp2_camion | Control y reinicio de tramo después de una obstrucción |
| reingreso_wp2_cara, reingreso_wp2_extremo, reingreso_wp2_retraido | Sensibilidad a la superficie visible y la posición lateral |
| reingreso_wp2_cierre | Barrera transversal sin salida |
| reingreso_wp2_cara_cierre | Camión en WP1 y barrera creada al acreditar WP2 |

## Monitor de colisión y rearranque

Por defecto, la batería usa el **monitor de la imagen**. El ensayo de
rearranque de [#434](https://github.com/Seguridad-Autonoma/salus_robot/pull/434)
requiere `SALUS_POLO_OUTER_DIR` incluso si el checkout ya incluye el cambio.
La selección es independiente del factor de reloj.

En Polo, si la pared lateral entra en `slow_zone`, una solicitud de 1,333 m/s
puede quedar en 1,00 m/s tras aplicar el factor 0,75. Si el robot ya se
detuvo, esa orden queda por debajo de los 1,20 m/s que exige el rearranque.
Esto puede ocurrir aunque el plan sea válido.

El [ensayo de Polo](../experiments/outer_slowdown/README.md#regla) puede
proponer 1,20 m/s en esa zona al retomar un giro tras haber avanzado.
Exige reposo, odometría reciente y retornos exteriores al giro, fuera de
la envolvente prevista. Un salto de más de 100 ms entre sellos de odometría
borra el avance previo. Aunque lleguen muestras recientes en reposo, hace
falta registrar avance otra vez. Los demás polígonos y el árbitro conservan
el veto.
La [variante de campo](../experiments/outer_slowdown/README.md#prueba-supervisada-de-campo)
exige además telemetría y dirección medidas. Su preparación automática en
[#435](https://github.com/Seguridad-Autonoma/salus_robot/pull/435) no cambia
el monitor de Gazebo.

Antes de atribuir un bloqueo a la zona exterior, buscá el polígono activo
en `full.log`. Por ejemplo, `critical_slow_zone` aplica el factor 0,4375 y
puede llevar 1,20 m/s a 0,525 m/s. El ensayo exterior conserva esa reducción.
Un rechazo por `clearance_degraded` durante la planificación exige revisar
el camino y su margen, aunque el robot también termine detenido.

Para comparar, usá el mismo build, mapa y factor de reloj. Prepará y
verificá el par de binarios según la [receta del ensayo](../experiments/outer_slowdown/README.md#reproducción).
Si ya tenés el build de la sección anterior, seguí la receta solo hasta
`check.sh`. Usá `OUT` para el directorio que contiene los binarios en
`outer/` y conservá `out` para la campaña. Ejecutá las dos colas desde
el mismo checkout limpio.

```bash
env -u SALUS_POLO_OUTER_DIR SALUS_TEST_RTF=2 bash tools/nav_eval.sh obstacles "$out/build" "$out/control" ancho60
SALUS_POLO_OUTER_DIR="${OUT:?}/outer" SALUS_TEST_RTF=2 bash tools/nav_eval.sh obstacles "$out/build" "$out/exterior" ancho60
```

En cada carpeta de intento comprobá tres cosas.

1. **Carga.** La variante deja las dos sumas en `outer.sha256` y el mensaje
   `Polo trial: slow_zone restart only 1.20` en `full.log`. El control con
   el monitor de la imagen carece de ambas marcas. Si faltan registros o
   se contradicen, revisá el arranque antes de comparar.
2. **Intervención.** `POLO_OUTER_RESTART` en `full.log` identifica una
   propuesta. La variante puede estar cargada sin intervenir. Usá el tiempo
   ROS de la marca para contrastar `/cmd_vel`, `/cmd_vel_safe`, `final` y
   la velocidad de `truth` en `archive/signals.jsonl`. Si el árbitro registra
   `BYPASS_RESTART` con `reason=restart_below_minimum`, la orden recibida
   quedó por debajo del mínimo para liberar la retención. Los sellos de
   `odom_local` son los que recibió el observador. Un hueco en esa serie
   es un indicio y requiere confirmación en el monitor.
3. **Resultado.** Revisá `status` y, en `result.json`, el RTF efectivo,
   los puntos acreditados y omitidos, la separación y la clasificación.
   Distinguí un rearranque observado de una misión completa. Si el intento
   no llegó al bloqueo, no demuestra que el rearranque esté resuelto.

## Diagnóstico y conservación

- Si aparece «En cola», esperá el turno. Un simulador externo también
  detiene el arranque. No cierres procesos ajenos.
- Si cambia src o se pierde la imagen registrada, creá otra campaña y
  recompilá. Revisá permisos y UID/GID si Docker no puede escribir.
- Si falta información, revisá tests.log, start.log, full.log, params,
  archive/signals.err y archive/r3.log. Un timeout o un disparador sin
  confirmar no demuestran que el robot haya resuelto el caso.
- Para reconstruir los informes usá `python3 tools/obstacles/report.py "$out/runs"`.
  Conservá runs completo con archive, no sólo el enlace temporal trial.
  No publiques artefactos privados en Git, CI ni adjuntos del PR.

El último argumento admite una lista ordenada con repeticiones. Cada intento toma y libera por separado `artifacts/pr-opt-20261217/trace391-cyclone/serial.lock`. Tras detectar inactividad dos veces, arranca su contenedor, guarda los logs y elimina únicamente su contenedor antes de liberar el turno. No ejecutar el lanzador interno directamente. No sustituir el lock ni lanzar trabajos paralelos por fuera de esa coordinación. El estado de salida del script describe la ejecución técnica. El veredicto está en cada result.json.

## Prueba corta sin esperar turno

```bash
SALUS_OBSTACLE_QUICK=true SALUS_POLO_RENDERER=nvidia \
  bash tools/nav_eval.sh obstacles "$out/build" "$out/runs" libre
```

El modo corto admite un solo caso y devuelve 75 si la cola está ocupada.
Para esperar un turno sin perder el límite corto, usar
`SALUS_OBSTACLE_QUICK=queued`. Ambos modos mantienen el bloqueo compartido
hasta retirar su contenedor. El observador
espera como máximo 60 s reales desde su inicio, aparte de la preparación
y limpieza. El estado `quick_timeout` identifica un corte anticipado.
Si la NVIDIA está suspendida, el selector cancela antes de solicitar EGL.
El modo normal conserva el orden de la cola y el plazo de 600 s.
La selección explícita de renderizado se respeta en ambos modos.

## Perfil y geometría

Se conserva la referencia consolidada con RTF solicitado 2, paso DART 3 ms, Cyclone en loopback, selección original de render, semilla 6400, sensores clean, ruedas 20 Hz y recuperación compartida. El build se acepta sólo si el árbol Git de src coincide. Registrar SHA del build, fixture y lanzamiento. El radio escrito en el YAML de base es 4 m. Las sobreescrituras de r3 dan 3 m en GridBased y DirectCandidate. Se comprueba el perfil en params. La velocidad deseada observada es 1,333 m/s. No juntar versiones, geometrías, perfiles incompletos o builds distintos.

Las cajas de matrix.json son [centro x, centro y, largo, ancho] en metros, altura 2 m. Pose inicial [x,y,yaw,v] nula, avance por +x, izquierda +y. El generador usa el datum de empty.world únicamente para la interfaz de patrulla. Cada sólido aparece en visual y collision. Los bordes son límites físicos aproximados, no datos de inflación ni mapas precargados. El recorte termina con el evento de crédito de P3. Los puntos posteriores permiten planificación de continuidad. WP22 y Polo públicos son aproximaciones anónimas. P1–P3 representan 21–23 o 35–37 según el caso.

Para reproducir el recorte privado usar `SALUS_POLO_LOCAL="$out/polo.json" bash tools/nav_eval.sh obstacles "$out/build" "$out/runs" polo_privado`. Requiere los 116 retornos discretizados y la ruta local fuera de Git. Las celdas son una aproximación al replay, sin garantía de contorno físico. No equivale a la vuelta de 51 puntos.

## Interpretación

- El margen principal usa la envolvente rectangular conservadora del chasis y las ruedas a cualquier giro permitido, x entre −0,24 y 1,194 m, y entre ±0,565 m. Batalla 0,94 m, vía 0,75 m, radio de rueda 0,24 m, ancho 0,16 m, tope 30°. Se guardan también el polígono Nav2 y su expansión de 0,05 m. Es distancia muestreada sobre pose física, sin sensor de contacto. Un cruce de envolvente impide declarar éxito. No se infiere ausencia de contacto entre muestras. No se cargan zonas prohibidas adicionales.
- Tiempo y distancia desde el primer |v| ≥ 0,1 m/s hasta la última muestra de Gazebo. Pausas de |v| < 0,05 durante al menos 0,5 s sin unir huecos mayores de 0,25 s. Incluye la transición posterior a P3 hasta el apagado. El RTF efectivo divide tiempo de simulación por pared en esa ventana. Un giro de retorno marca cos(yaw) < −0,7. Las inversiones de dirección excluyen ±3°, los cruces del eje excluyen ±0,5 m. La reincorporación mide el primer regreso a ±0,5 m tras la caja respecto al eje inicial. Indicadores descriptivos, especialmente en rutas no rectas.
- El cierre exige bloqueo observado, al menos cinco segundos sin desplazamiento apreciable al final, cobertura de señales y ausencia de intersección. Una pausa de seguridad no falla el caso. Los eventos distinguen una solicitud de replanificación de su aceptación. Una omisión requiere la evidencia específica del caso y no acredita el punto. La revisión visual complementa los criterios automáticos, en particular anticipación, persistencia y espera evitable.
- En retirada v2 se exige validación del desvío y correlación del último PLAN_ADOPTED por sello con un plan hacia P3 recibido durante la búsqueda. Se registra la respuesta de Gazebo. Sin confirmación el resultado queda inconcluso. El caso repentino crea una caja al cruzar x=12. La latencia del servicio limita la exactitud temporal. Los fallos de sensores se mantienen fuera de estos cambios geométricos.
- Cada directorio contiene el mundo, configuración, estado, salida Docker, parámetros, señales crudas y vista HTML. El cursor utiliza el último plan recibido. El visor dibuja la referencia geométrica, que no concede autoridad ni acredita objetivos. Un dato ausente no equivale a cero. Los ensayos son de simulación y no validan circulación real.

El primer barrido con soporte se estima offline mediante tres retornos dentro de una tolerancia de 0,12 m de las cajas y una pose anterior de hasta 0,1 s. Puede incluir retornos de otros objetos próximos. Es una cota observacional con barridos submuestreados. Los tiempos P1→P3 se calculan sobre el sello de los créditos, independientemente del arranque y apagado. La matriz se regenera al completar cada intento. Las fichas anteriores se recalculan si cambian el análisis, las señales, el perfil registrado o la plantilla.

La versión 3 del observador consulta de forma asíncrona al cliente de Gazebo para seguir registrando poses durante la retirada. El instante registrado de confirmación puede ser posterior al cambio físico. Si faltan más de 250 ms entre poses se invalida la instrumentación, incluso si llegó el crédito final. Se separan las versiones del observador en los casos dinámicos.

## Esquina con remolque

Los casos emparejados esquina_libre y esquina_remolque reproducen una recta de 40,85 m y un giro a la izquierda de unos 86°. WP20 es el origen. P1, P2 y P3 corresponden a los índices históricos 21, 22 y 23 del recorrido de 53 puntos. En el recorrido alternativo de 51 puntos la esquina se encuentra dos índices antes y la posición del objetivo difiere. El caso anterior wp22 es sólo un obstáculo sintético en recta. No usarlo para sacar conclusiones sobre esta esquina.

El ajuste de la cara visible del remolque es aproximado y el lado oculto se acota con una caja de 17 × 2,5 × 2 m. Los bordes se representan con cajas estáticas y el perfil no recibe sus coordenadas. La curva y la apertura de la calle son aproximaciones. La prueba parte en reposo antes del giro y la referencia se prolonga hasta WP24 para conservar el sentido de salida. Se mide hasta WP23, sin requerir crédito en el origen.

El control exige tres créditos en orden. Con el obstáculo se exige confirmar ocupación, omitir exclusivamente el segundo índice local por WAYPOINT_OCCUPIED y acreditar el sucesor. Acreditar el punto ocupado constituye un fallo. El tiempo entre ocupación y omisión usa los sellos ROS de los eventos y se conserva separado de la quietud física. Comparar con [la revisión de las esperas históricas](../../docs/migration-evidence/intent/early-occupied-waypoint-bypass.md) y [las pruebas previas de entrega de la ruta](../../docs/migration-evidence/intent/polo-bypass-handoff.md). Una estimación de demora de campo no constituye un umbral universal.

La etiqueta WP de las notas técnicas usa el índice desde cero. El historial gráfico de Cockpit suma uno. Por tanto la secuencia WP21 → WP22 ocupado → WP23 se muestra como Punto 22 → Punto 23 ocupado → Punto 24. La vista cenital de estos dos casos usa la numeración de Cockpit. Los eventos mantienen los índices locales sin conversión.

## Reingreso después de un destino ocupado

La serie `reingreso_wp2_*` amplía la matriz a 23 casos públicos. Los siete
comparten pose en reposo, perfil, semilla, entrada de 49,96 m y circuito.
Se cortó el final de la vuelta anterior conservando el predecesor para
reconstruir la orientación de entrada. No se ejecuta una vuelta completa.
El marco del mundo en metros es X = 74,59 − norte e Y = este − 8,73 con
WP2 como origen del marco de análisis. El giro de ejes suma 90° al yaw.
El campo map_deg del informe deshace esa rotación.

| Índice local | Histórico desde cero | Pantalla |
|---|---|---|
| 0 | WP76 | Punto 77, origen de aproximación |
| 1 | WP0 | Punto 1 |
| 2 | WP1 | Punto 2, posible ocupación |
| 3 | WP2 | Punto 3, final del desvío |
| 4 | WP3 | Punto 4, rumbo a contrastar |
| 5 | WP4 | Punto 5, fin medido |
| 6 | WP5 | Punto 6, continuidad de salida |

Con tramos densos de 20 m y horizonte de 60 m se espera 1–5, posible
reemplazo a 3 y reinicio 4–6 en la referencia. Con continuidad
anticipada, la misma ventana permite despachar 3–5 en un único tramo.
Ver [resultados y condiciones de comparación](../../docs/migration-evidence/wp2-continuity/README.md). El registro de la ventana de reemplazo
utiliza active_chunk_path, independiente del aviso de despacho. Se
necesita acreditar los objetivos según los eventos del ejecutor y contrastar la odometría, sin deducir visitas a
partir de una trayectoria propuesta. El veredicto exige todos los puntos
1–5 en libre y sólo permite omitir 2 en las variantes con camión.
`reentry.bypass` requiere ocupación directa y motivo `WAYPOINT_OCCUPIED`.
Es la única rama admisible en `cara`. Si falta la omisión, queda sin probar esa rama.
Una intervención después del desvío puede ser protectora y a la vez
impedir completar la misión. En cierre se exige bloqueo observado y reposo.

El desvío de tránsito puede activarse tras un aborto completo por
`NO_VALID_PATH` con evidencia persistente en la huella situada un metro
antes del punto. Al analizar `PERSISTENT_APPROACH_BLOCKED`, comprobar
por separado la aceptación del camino hacia el índice 3 bajo retención,
la resolución de la visita pendiente por odometría o al acreditar el
sucesor, y los créditos en orden de 3, 4 y 5. El 4 debe conservar la
tangente de ruta al reanudar en esa vuelta si es un punto normal de
orientación automática. Registrar la mayor pausa, el margen, los vetos
de giro, la ventana inicial y el factor efectivo.

Sólo en `camion` y `retraido`, `reentry.transit` verifica la alternativa
`PERSISTENT_APPROACH_BLOCKED`. El observador v4 registra `wp1_approach`
con odometría y mapas globales posteriores al aborto. Se exige una única
secuencia trazable, al menos un segundo de persistencia, despacho de [3],
freno al 100 % y velocidad ordenada cero durante la validación, camino
sano antes de liberar y omisión al acreditar el sucesor. Una omisión sin
evidencia falla aunque se llegue a WP4. Las trazas antiguas sin esa señal
no pasan automáticamente. Si se retira el obstáculo y se acredita WP1,
evaluar la continuidad por separado del ensayo estático que exige omisión.

La geometría local es una hipótesis de trabajo. Se emplea una caja de
13 × 2,5 × 2 m con extremo este a 6,60 m y centro norte a 13,37 m.
La variante retraída desplaza el extremo un metro hacia el oeste.
En cara, la caja central avanza 1,10 m al sur y conserva el punto a
0,15 m de la cara norte. En extremo se parte de cara y se desplaza
0,83 m al este. La diferencia entre volumen sólido y retornos de
superficie es relevante porque la detección usa celdas letales sobre
la huella ampliada. El centro de una caja puede quedar ocluido. La
isleta, el otro remolque y los límites alejados son aproximaciones
visibles al sensor. No hay costmap de campo para fijar esos contornos.
Cierre extiende una barrera entre los límites laterales. En la galería
estos seis casos se muestran en planta. Los límites y el rectángulo
de la isleta no equivalen a una medición de calle.

Después de la preparación indicada arriba, ejecutar desde la raíz

```bash
bash tools/nav_eval.sh obstacles "$out/build" "$out/runs" reingreso_wp2_libre reingreso_wp2_camion
bash tools/nav_eval.sh obstacles "$out/build" "$out/runs" reingreso_wp2_cara reingreso_wp2_extremo
bash tools/nav_eval.sh obstacles "$out/build" "$out/runs" reingreso_wp2_retraido reingreso_wp2_cierre
```

En cada result.json consultar reentry. La fidelidad depende de approach,
bypass, singleton y resumed. La acreditación de WP2 y el rumbo de salida
se revisan con wp2_pose, chunks y plans_wp3. El sello del controlador
distingue carga de publicación. decisions contiene los eventos SALUS_PLAN.
Una coincidencia de sello no demuestra seguimiento de toda la curva.
Los giros previstos por la propia ruta invalidan la heurística de rumbo
absoluto de los casos rectos. Por eso uturn y centerline_crossings se
dejan nulos y se registran por separado los vetos del planificador y la
trayectoria física. Tramo s mide WP0 a WP4 en esta familia. Inspeccionar
perfil, huecos de pose, margen conservador, tiempo detenido, intervención
y progreso por separado. La repetición del veto histórico nunca es el
objetivo de éxito.

### Cierre sobre el regreso tras el camión

Después de compilar, este comando solicita un solo turno en la cola compartida.

```bash
bash tools/nav_eval.sh obstacles "$out/build" "$out/runs" reingreso_wp2_cara_cierre 2>&1 | tee -a "$out/queue.log"
```

Usa la entrada y el camión de `reingreso_wp2_cara`. Al recibir
el crédito de WP2 (índice local 3), el observador solicita una sola vez
una barrera física de 1 × 35 × 2 m centrada en (65,5, −4,5) en Gazebo.
Cierra de borde a borde la vuelta entre WP3 y WP4. Es un control sintético.
El visor usa la confirmación de creación como inicio de presencia de la barrera.

Para aprobar se exige omisión por ocupación de WP1, despacho de WP2 a WP4
en el mismo tramo antes de omitir, llegada a WP2, detección de la barrera
por el LiDAR, bloqueo con intervención y quietud final sin cruzar ni solapar
la envolvente. Verificar `reentry.chunks`, `wall_created`, `wall_scan` y
`operator_at` en result.json. El límite de 320 s simulados deja tiempo
para los reintentos. Agotar el tiempo por sí solo no valida la parada.


### Paso de 2,40 m y visita previa

En `estrecho` se conservan la geometría y el resultado de cruce para poder
comparar campañas. El informe añade un control independiente de parada.
Requiere WP1 acreditado sin intento de omitirlo, ninguna omisión, detección
del obstáculo y toda la envolvente antes del paso. Exige además que se pida
intervención por margen y se observen al menos cinco segundos detenido
después, con las señales y el perfil completos. Una parada verificada sigue
contando como recorrido incompleto. En `ancho60` y `ancho85` se exige
completar el recorrido con los controles laterales y de retorno habituales.
