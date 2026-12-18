# CI de Pull Requests

Cada PR ejecuta `classify-changes` y termina con `ci-gate`. El primero valida el
repositorio, prueba el selector y calcula la selección sobre el diff de la rama.
El segundo exige éxito del clasificador y de cada job seleccionado. Solo acepta
`skipped` cuando el plan lo indica. Este es el nombre estable para una futura
regla de protección de rama.

## Cuándo se compila

Un PR que modifica únicamente el README de la raíz o Markdown directamente en
`docs/` puede terminar sin Docker. Los runbooks, las fichas de intención y
otros documentos anidados pueden ser entradas de pruebas y conservan el build.
Cualquier cambio adicional se evalúa con el selector conservador.

`build-unit` ejecuta `tools/test.sh`, que valida la estructura, compila el
workspace, ejecuta pruebas de herramientas, lint y tests de paquetes, y verifica
el harness. Los tiempos de compilación y pruebas se registran por separado.
Los smokes arrancan en paralelo con este job.

## Matriz de selección

| Cambio | Smokes seleccionados |
| --- | --- |
| `docs/**`, `README.md`, `AGENTS.md`, metadatos editoriales conocidos | ninguno, con build salvo la excepción anterior |
| `src/salus_control/**` | control, safety, integration |
| `src/salus_localization/**` | canonical localization, sensor selection, integration, canonical navigation |
| `src/salus_navigation/**` | safety, integration, canonical navigation |
| `src/salus_navigation_bt/**` | integration y canonical navigation |
| `src/salus_perception/**` | integration, canonical navigation |
| `src/salus_web/**` | integration; protocolo/gateway/lease Web quedan además cubiertos por el fast gate unitario |
| `src/salus_evaluation/**` | ninguno; actualmente no posee un runtime smoke, por lo que queda cubierto por build/lint/unit del fast gate |

La inclusión de navegación para cambios de localización valida que la pose
producida siga alimentando Nav2. La inclusión de navegación para percepción
valida la cadena de obstáculos más allá del smoke LiDAR aislado.
`salus_navigation` incluye el smoke de safety porque ese paquete posee el
arbitraje de seguridad.

## Full operational Cockpit: stress/reliability, no gate funcional

El escenario registrado `web_cockpit` conserva la composición completa
(`sim_operational.launch.py`, Nav2, zones, Snapshot y bridge WebSocket), pero
no participa en PR, FULL ni push a `main` sobre runners estándar.

La decisión está respaldada por #138. El mismo SHA y el mismo entry point
registrado de CI fallaron en un runner GitHub de 4 vCPU saturado cerca de 400%,
con ROS:wall degradado, mientras dos ejecuciones con el wrapper exacto
(`UDPv4`, timeout de 240 s e aislamiento normal) pasaron en un i7-13650HX con
margen de CPU, ROS:wall cercano a 1 y EKF/TF alrededor de 30 Hz.

Por tanto, un fallo del full operational Cockpit bajo una máquina sin margen no
se usa como evidencia suficiente de regresión funcional. El escenario no se
elimina: se ejecuta manualmente, o en infraestructura suficientemente
dimensionada, mediante:

```bash
python3 tools/run_registered_smoke.py web_cockpit --context manual
```

El contexto `manual` conserva script, entorno y hard-timeout del registro sin
convertir el escenario en gate obligatorio. La cobertura funcional Web
determinista permanece en `build-unit` (protocol, gateway, lease, state
projection y WebSocket server) y en el smoke `integration`.

## Fronteras que fuerzan FULL CI

Cualquiera de estas rutas fuerza la clasificación `FULL`. La matriz efectiva
depende del contexto: `pull_request` usa el universo `pr`, `push` a `main` usa
el universo `main` y `workflow_dispatch` usa el universo `full`. Por eso `FULL`
selecciona todos los escenarios habilitados para ese contexto, no toda la
matriz registrada:

- `src/salus_interfaces/**`;
- `src/salus_bringup/**`;
- `src/salus_description/**`;
- `src/salus_simulation/**`;
- `src/salus_hardware/**`;
- `.github/workflows/**`;
- `tools/**`;
- `Dockerfile`;
- `compose.yaml`;
- `dependencies.repos`;
- `entrypoint.sh`;
- `docs/package-map.yaml` (fuente de verdad de ownership y dependencias).

También se fuerza `FULL` si no hay lista de cambios disponible o aparece una
ruta que el selector no reconoce. Un path nuevo nunca se interpreta como seguro
por defecto. El diff desactiva la detección de renames para clasificar tanto la
ruta eliminada como la nueva; mover un archivo no puede ocultar su frontera de
origen.

## Grupos y resultados

Para PR y push a main se distribuyen los escenarios seleccionados por orden
alternado del registro en hasta dos runners. Un cambio estructural ejecuta
seis escenarios con tres compilaciones totales, contando la de build-unit.
El push conserva la cobertura sobre el commit integrado, incluso si fue directo.
El disparo manual de CI mantiene los 15 escenarios de `full` en jobs individuales.

`tools/run_ci_group.py` invoca el runner registrado en procesos independientes.
Cada escenario conserva dominio DDS, partición de simulación, presupuesto,
limpieza y evidencia propios. Si falla uno, los demás continúan y el grupo
termina en rojo. El resumen muestra el resultado y la duración por escenario.
Los artefactos se descargan por grupo. Para reproducir el plan completo de PR:

```bash
python3 tools/ci_select_smokes.py --context pr --full-reason local --json
python3 tools/run_ci_group.py --context ci control sensor_selection integration
python3 tools/run_ci_group.py --context ci localization_canonical safety navigation_canonical
```

## Aislamiento de las pruebas de paquetes

Los tests de descripción, entrega RTK, composición, localización, monitor de
colisión y navegación que eligen dominio por PID usan respectivamente los
intervalos 1–9, 10–19, 20–29, 30–39, 40–69 y 70–99. Así se separan entre
paquetes y evitan los puertos efímeros habituales de Linux. El cambio responde
al [fallo de Cyclone DDS en el puerto 41150](https://github.com/Seguridad-Autonoma/salus_robot/actions/runs/50392745732/job/155474988398).
Dos copias simultáneas del mismo test en un host todavía pueden coincidir.
Los smokes usan el asignador independiente de `run_smoke.sh` en otros runners.

## Caché y medición

El paso compartido de preparación restaura capas de BuildKit y objetos de
ccache. Solo el job build-unit de push a main guarda objetos tras pasar sus
pruebas. La clave separa arquitectura, Dockerfile, dependencias y configuración
de compilación. ccache comprueba contenido del compilador y entradas de cada
unidad. El límite local es 300 MB. Cada runner genera sus propios directorios
build, install y log. La configuración de Compose que activa ccache es exclusiva
de CI. Para invalidar la caché completa, incrementar la versión de la clave
en `.github/actions/prepare/action.yml`.

Comparar al menos 20 ejecuciones por tamaño de selección y distinguir caché
fría de caliente. Medir mediana y p90 hasta ci-gate, reintentos, aciertos
de ccache y suma de minutos de jobs. La muestra inicial del 8 al 18 de
diciembre de 2026 tuvo 46 ejecuciones verdes con mediana de 328 s y p90 de
595 s incluyendo reintentos. Si el agrupamiento introduce interferencia,
reproducir el escenario aislado antes de cambiar sus aserciones.

## Confiabilidad nocturna

El disparo programado conserva todos los escenarios nocturnos. En la ejecución
[50277227979](https://github.com/Seguridad-Autonoma/salus_robot/actions/runs/50277227979)
patrol_battery falló 10 de 10 veces. Se mantiene una prueba diagnóstica por
noche hasta investigar el retorno a HOME. Recuperar las diez repeticiones
cuando el caso aislado vuelva a pasar y comprobar la estabilidad. Routes y
snapshot conservan diez repeticiones para detectar fallos intermitentes.
Cada job informa cuántas pasaron y fallaron. Todo fallo conserva estado rojo.

Para aislar un escenario, elegir Nightly smoke reliability en Actions y
completar `scenario` y opcionalmente `repetitions`. Dejar ambos vacíos aplica
la matriz y presupuestos del registro. La selección se puede verificar sin ROS:

```bash
python3 tools/smoke_registry.py --nightly-matrix --nightly-scenario patrol_battery --nightly-repetitions-override 3
```
