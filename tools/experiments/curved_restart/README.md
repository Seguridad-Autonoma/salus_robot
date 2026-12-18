# WP36 · Simulación de la zona lenta en rearranque

Experimento aislado sin transporte ROS, sin acceso a actuadores y sin cambios
en los perfiles de navegación. Solo cambia la zona normal durante la retención
con vehículo detenido y arco validado. Se proyecta la semianchura de 1,18 m
a lo largo de 5,35 m de arco y se conserva el rectángulo junto al vehículo.
En recta se usa el rectángulo. Se conservan los factores 0,75 y 0,4375 y la
orden de salida de 1,2 m/s. El veto por aproximación es una aproximación
conservadora del modelo, sin ejecutar el nodo Nav2 Collision Monitor.

En Humble con salus_navigation compilado y el entorno cargado, desde la raíz
del repositorio, ejecutar sobre la captura privada del 16/12/2026 a las 23:36
de Córdoba. Usar el segmento que comienza en 1797474972544250178 ns.

```bash
export PYTHONPATH="$PWD/src/salus_navigation/test:$PYTHONPATH"
cd tools/experiments/curved_restart
python3 extract.py "$SEGMENT" > /tmp/wp36-commands.jsonl
python3 replay.py /tmp/wp36-commands.jsonl
python3 -m pytest -q test_zone.py
```

Las 241 órdenes positivas se emparejaron con el último escaneo previo según
tiempo de grabación. Cada prueba independiente parte de reposo. Se reconstruye
una grilla local de 10 cm con retornos del escaneo y se ejecutan la comprobación
de arco y la decisión de rearranque de SALUS. El entorno de prueba simula los
permisos, el estado de misión, la odometría y la salud de la ruta. Las celdas
sin retornos se modelan libres, por lo que esta grilla no sirve como autorización
real. Se rechazan escaneos de más de 250 ms por criterio del experimento.

El rectángulo permitió 0 primeras órdenes. La curva permitió 235. Las seis
restantes se retuvieron por antigüedad del escaneo. Los casos son muestras
de un solo episodio. Pasaron 31 pruebas de geometría, permisos y arco.

Antes de integrar, verificar en simulación dinámica el paso del primer comando
al avance sostenido, la reentrada del rectángulo, la dirección real frente a la
solicitada, los obstáculos móviles y el monitor original con todas sus fuentes.
No sustituir cmd_vel_safe por una orden calculada a partir de cmd_vel.

## Perfil actual y experimentos históricos

Desde el PR 401, build_polo.sh compila el código de la rama sin aplicar
parches. Ver docs/SIMULACION_PATRULLA_POLO.md. Para reproducir las variantes
descritas a continuación usar la revisión histórica dddd269.

## Arranque sostenido en Gazebo

El script build_polo.sh aplica gazebo-only.patch a una copia de las fuentes
del commit actual en un directorio de compilación exclusivo de Gazebo.
El lanzador añade este directorio al PYTHONPATH del contenedor.
En la configuración simulada del monitor se traslada únicamente slow_zone al
receptor de la salida. La huella, aproximación y reducción crítica siguen en
Nav2. Este montaje de ensayo no debe instalarse en hardware.

Breakaway retiene la tracción desde reposo hasta recibir 1,2 m/s durante
350 ms de reloj simulado. Es una hipótesis de resistencia, sin calibración
de par, pendientes o neumáticos. Launch limita la fase a tres segundos,
con odometría reciente, rumbo del mismo signo y tolerancia de curvatura
de 0,08 por metro. Solo mantiene la consigna si el monitor permite al menos
1,2 m/s. Tras alcanzar 1,2 m/s se comprueban 600 ms con histéresis a 1,15.
El primer permiso de arco se consume al arrancar. En la transición se revisa
el escaneo, el estado de navegación y el mapa local del
arco en cada ciclo. La pérdida de condiciones devuelve la evaluación normal.
No se comprobó equivalencia con el monitor completo ante obstáculos móviles.

En WP36 dos corridas rechazaron la ruta por separación antes de moverse.
En otra se interrumpió la consigna y el modelo quedó inmóvil. En la cuarta
la orden inicial se sostuvo 2,60 segundos de reloj del observador. Las ruedas
alcanzaron 1,20 m/s y la odometría global 1,284 m/s. La velocidad longitudinal
del modelo tuvo un máximo de 1,186 m/s en esa fase. No tomar la odometría
como prueba de que el vehículo físico llegó a 1,2 m/s.
Nav2 confirmó la llegada a WP37 y el ejecutor acreditó el punto en la cuarta corrida. Pasaron 38 pruebas focalizadas.

## Nueva retención por reducción normal

En el perfil experimental de Polo se reutiliza el bloqueo de colisión si la
odometría vigente indica reposo (hasta 0,05 m/s), el monitor independiente
permite al menos 1,2 m/s y únicamente el factor normal de 0,75 impide salir.
Se exige una meta activa, modo automático, localización habilitada y ruta
sana. No se sustituye una retención existente ni un permiso de salto.
El código no depende del índice, de la posición o de la causa de la parada.

Se invalida el permiso previo. Para liberar el freno se exige un plan nuevo,
mapas global y local posteriores al bloqueo, validación completa de la ruta
y el arco, curvatura coincidente y un barrido reciente. El permiso queda
vinculado a la meta y se consume al salir. Si la curva sigue ocupada o el
monitor limita la orden por debajo de 1,2 m/s, se mantiene la retención.

Para probarlo en una copia aislada, aplicar gazebo-only.patch y montar los
archivos como se indica arriba. Con el paquete modificado en el entorno de
Humble y los helpers de salus_navigation/test en PYTHONPATH, ejecutar
`python3 -m pytest -q check_rearm.py test_launch_model.py test_zone.py`
desde este directorio. Para la inyección aplicar después scan-gap.patch
solo en esa copia. El segundo parche descarta dos mensajes en el receptor
experimental una sola vez al entrar en reducción tras circular libremente.
El monitor de Nav2 sigue recibiendo /scan_clean. Los mensajes GAP missing
deben ser exactamente dos. Una llegada sin inyección o sin retención no
acredita la recuperación.

### Evidencia del 17/12/2026

Mundo de Polo, factor solicitado x1,5, penalización 3,50 y salida desde la
pose del bloqueo. Se conservó la misma resistencia estática simulada.
El primer control llegó a WP37 sin activar el inyector de cinco retornos.
Se sincronizó la inyección con los tres retornos de la reducción normal.
El cambio afecta solo al inyector.

- Kjw2i1hb. Dos barridos omitidos, órdenes de cero con edades de 285 y
  348 ms. El chasis quedó inmóvil cerca de (411,95 m, −186,27 m). La zona
  normal limitaba 1,333 a 0,99975 m/s. Nav2 informó falta de progreso y
  replanificó. La retención comenzó a los 55,395 s y se liberó a los 60,750 s
  de simulación al validar la secuencia 2. La consigna fue de 1,2 m/s
  durante aproximadamente 1,47 s simulados y luego subió a 1,333 m/s.
  Se superaron 1,2 m/s en odometría y velocidad física. A los 128,997 s
  se registraron el salto de WP36 y la llegada a WP37.
- qWJPhlLx. Tras aislar la lógica al reloj simulado de Polo y retirar
  un mensaje de depuración, dos barridos omitidos provocaron una parada
  unos cinco metros antes. Se interrumpieron dos salidas por nuevas
  observaciones de más de 250 ms, sin inyectar más pérdidas. Los permisos
  correspondieron a las secuencias 2, 3 y 4. La última salida superó 1,2 m/s
  tanto en odometría como en velocidad física.
  A los 139,950 s se registraron el salto de WP36 y la llegada autónoma a WP37.

El sistema depende de que Nav2 publique un nuevo plan y el controlador
emita una vista previa. Sin ellos no se libera la retención. Se ejecutaron
518 pruebas de salus_navigation y 38 del experimento con el parche aislado.

### Auditoría de dirección de Polo

Con Humble cargado, desde este directorio y sobre un ensayo finalizado
con full.log, watch.log, bypass.log y scan_clean.cdr, ejecutar

```bash
python3 audit_steering.py "$DIR" --laps 3 --wheelbase-m .94 --steering-deg 18
```

Usar la distancia entre ejes y el límite operativo automático verificados
en el controlador. El límite cinemático tan(18°)/0,94 es 0,34566 m⁻¹.
En las tres vueltas con UDP de 4 MiB, 2092 de 106381 muestras positivas
de /cmd_vel excedían ese valor. Son solicitudes previas al arbitraje, no
mediciones de dirección ni episodios independientes de saturación.

En la fase sostenida se compara la zona pedida con la unión de esa zona
y la correspondiente a la curvatura limitada. Se cuenta cada retorno una
vez. De las 15 órdenes de fase que superaron el límite, una superó además
0,4 m⁻¹ y quedó fuera de la envolvente del verificador. Las 14 restantes
no generaron reducciones adicionales al usar la unión. Se empareja el último
barrido recibido por el observador antes del log de fase. El receptor puede
haber visto otra muestra. Esta comparación no valida la trayectoria barrida
entre ambos arcos ni autoriza movimiento.

En WP44 (segunda vuelta) y WP32 (tercera) se registraron tres vencimientos
consecutivos de /path_health/evaluate por episodio. Las capturas de ambas
alternativas indicaban path_healthy unos 45–55 ms después del inicio de cada
planificador. La marca se toma antes de escribir la captura y responder.
Distinguir en futuros ensayos el tiempo dentro del callback de la demora
total observada por Nav2. No aumentar el plazo a partir de esta evidencia.

### Primer reintento por separación

Para aislar la espera del ejecutor, compilar en un directorio nuevo con
`bash tools/experiments/curved_restart/build_polo.sh "$build" --clearance-retry`.
El marcador `clearance-retry.enabled` distingue este build. En Gazebo el
primer reintento por rechazo terminal persistente de separación espera
como máximo 0,5 s de reloj monotónico si no hay parada por colisión.
Se mantienen la persistencia de 1,5 s, el freno, los controles de datos y
el reintento independiente antes de evaluar el desvío. El resto de las
esperas conserva su configuración. Comparar con un build sin la opción
manteniendo el mismo valor de `SALUS_POLO_SHORT_DIRECT` en ambos.

### Liberación asíncrona y zona curva

Una orden guardada antes de llegar la validación del arco puede haber
pasado solo por el rectángulo. El temporizador vuelve a contar los retornos
del barrido actual sobre la curva autorizada antes de usar esa orden.
Con tres o más retornos, un barrido ausente, vacío, vencido o en otro
marco, mantiene la retención. Se vuelve a comprobar la edad de la orden
tras recorrer el barrido. La validación del arco, el permiso de un uso y
el resto de los controles siguen siendo necesarios. Los casos de
`check_rearm.py` prueban ambas vías de liberación en el build aislado.

### Interrupción de la salida por pérdida de dos barridos

Para probar la pérdida justo después de la primera liberación, aplicar
`launch-scan-gap.patch` en la copia privada después de `gazebo-only.patch`,
sin combinarlo con `scan-gap.patch`. El receptor experimental descarta
dos barridos una sola vez. El monitor de Nav2 conserva su entrada.
Comprobar dos líneas `GAP missing`, la edad en `GAP invalid`, las órdenes
finales, la inmovilidad y el siguiente permiso antes de evaluar WP37.

Si el barrido deja de ser válido en la fase de salida, la retención
existente exige un plan posterior al bloqueo y una nueva validación del
arco. El temporizador puede consumir la autorización para esa misma
meta con una orden reciente y coincidente. Un cambio de meta o una
cancelación invalida la salida. Esta variante es exclusiva de Gazebo.

### Plan nuevo al entrar en retención de zona lenta

Solo en el montaje desechable de Gazebo con reloj simulado, Polo y
rearranque experimental. Al trabar el freno, nav_command_server publica
una vez el instante del bloqueo en /polo/slow_replan (builtin_interfaces/msg/Time,
QoS fiable, volátil, profundidad 1). PathHealthNode escucha mientras está
activa la evidencia de rearranque. Ignora tiempos futuros, de un segundo o
más, duplicados, ausencia de candidato y planes posteriores al bloqueo.

El aviso invalida el candidato anterior y pide REPLAN en la siguiente
evaluación ACTIVE. Se conserva el ciclo normal del árbol, sin cancelar la
misión ni liberar el freno. Si falta el aviso sigue disponible la recuperación
normal. Comparar SLOW_REPLAN requested y accepted, el primer SALUS_PLAN
posterior, el sello del nuevo plan, SLOW_RESTART released y el movimiento
físico. Una parada breve sin SLOW_RESTART held no activa este mecanismo.
