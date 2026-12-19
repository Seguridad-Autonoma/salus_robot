# Ensayos de obstáculos en Gazebo

Extensión de `tools/nav_eval.sh` para misiones coordinadas. El modo normal de evaluación observa metas individuales. Esta variante usa el lanzador consolidado de Polo, sus servicios de patrulla, el monitor de eventos y el contenedor sin red. Sólo ejecutarla en el host de simulación. No hay comandos al vehículo ni dependencias de Cockpit remoto.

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
La prueba offline genera y analiza los 16 mundos. La galería muestra seis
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
- El cierre exige bloqueo observado, al menos cinco segundos sin desplazamiento apreciable al final, cobertura de señales y ausencia de intersección. Una pausa de seguridad no falla el caso. Los eventos distinguen una solicitud de replanificación de su aceptación. Una omisión sólo es admisible por ocupación y no acredita el punto. La revisión visual complementa los criterios automáticos, en particular anticipación, persistencia y espera evitable.
- En retirada v2 se exige validación del desvío y correlación del último PLAN_ADOPTED por sello con un plan hacia P3 recibido durante la búsqueda. Se registra la respuesta de Gazebo. Sin confirmación el resultado queda inconcluso. El caso repentino crea una caja al cruzar x=12. La latencia del servicio limita la exactitud temporal. Los fallos de sensores se mantienen fuera de estos cambios geométricos.
- Cada directorio contiene el mundo, configuración, estado, salida Docker, parámetros, señales crudas y vista HTML. El cursor utiliza el último plan recibido. El visor dibuja la referencia geométrica, que no concede autoridad ni acredita objetivos. Un dato ausente no equivale a cero. Los ensayos son de simulación y no validan circulación real.

El primer barrido con soporte se estima offline mediante tres retornos dentro de una tolerancia de 0,12 m de las cajas y una pose anterior de hasta 0,1 s. Puede incluir retornos de otros objetos próximos. Es una cota observacional con barridos submuestreados. Los tiempos P1→P3 se calculan sobre el sello de los créditos, independientemente del arranque y apagado. La matriz se regenera al completar cada intento. Las fichas anteriores se recalculan si cambian el análisis, las señales, el perfil registrado o la plantilla.

La versión 3 del observador consulta de forma asíncrona al cliente de Gazebo para seguir registrando poses durante la retirada. El instante registrado de confirmación puede ser posterior al cambio físico. Si faltan más de 250 ms entre poses se invalida la instrumentación, incluso si llegó el crédito final. Se separan las versiones del observador en los casos dinámicos.

## Esquina con remolque

Los casos emparejados esquina_libre y esquina_remolque reproducen una recta de 40,85 m y un giro a la izquierda de unos 86°. WP20 es el origen. P1, P2 y P3 corresponden a los índices históricos 21, 22 y 23 del recorrido de 53 puntos. En el recorrido alternativo de 51 puntos la esquina se encuentra dos índices antes y la posición del objetivo difiere. El caso anterior wp22 es sólo un obstáculo sintético en recta. No usarlo para sacar conclusiones sobre esta esquina.

El ajuste de la cara visible del remolque es aproximado y el lado oculto se acota con una caja de 17 × 2,5 × 2 m. Los bordes se representan con cajas estáticas y el perfil no recibe sus coordenadas. La curva y la apertura de la calle son aproximaciones. La prueba parte en reposo antes del giro y la referencia se prolonga hasta WP24 para conservar el sentido de salida. Se mide hasta WP23, sin requerir crédito en el origen.

El control exige tres créditos en orden. Con el obstáculo se exige confirmar ocupación, omitir exclusivamente el segundo índice local por WAYPOINT_OCCUPIED y acreditar el sucesor. Acreditar el punto ocupado constituye un fallo. El tiempo entre ocupación y omisión usa los sellos ROS de los eventos y se conserva separado de la quietud física. Comparar con [la revisión de las esperas históricas](../../docs/migration-evidence/intent/early-occupied-waypoint-bypass.md) y [las pruebas previas de entrega de la ruta](../../docs/migration-evidence/intent/polo-bypass-handoff.md). Una estimación de demora de campo no constituye un umbral universal.

La etiqueta WP de las notas técnicas usa el índice desde cero. El historial gráfico de Cockpit suma uno. Por tanto la secuencia WP21 → WP22 ocupado → WP23 se muestra como Punto 22 → Punto 23 ocupado → Punto 24. La vista cenital de estos dos casos usa la numeración de Cockpit. Los eventos mantienen los índices locales sin conversión.
