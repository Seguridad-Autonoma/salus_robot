# CI de SALUS

El CI de PR busca fallos rápidos y comprueba las fronteras de mayor riesgo.
La validación local sigue incluyendo `./tools/build.sh`, `./tools/test.sh` y
los smokes afectados. El push a main verifica la suite completa de paquetes
sobre el commit integrado, incluso si fue un push directo. Un PR verde por sí
solo no habilita un despliegue.

| Contexto | Comprobaciones | Compilaciones del workspace |
| --- | --- | ---: |
| PR `ESSENTIAL` | Estructura, selector, sintaxis Python y 330 pruebas independientes de ROS al introducir este perfil | 0 |
| PR `FULL` | Las anteriores, build Humble limpio, pruebas de interfaces y plugins, arbitraje de comandos, safety e integration | 1 |
| Push a main | `build-unit` con la suite de paquetes y seis smokes en dos grupos | 3 |
| CI manual | `build-unit` y 15 escenarios individuales | 16 |

## Antes del merge

`classify-changes` valida el árbol sin dependencias importadas y ejecuta las
pruebas del selector. En PR también ejecuta `tools/ci_essential.sh` con
Python 3.10, pytest y PyYAML. Las pruebas de obstáculos también se ejecutan
en los PR sin instalar Shapely ni iniciar Gazebo. La lista explícita incluye lógica de control,
pérdida de enlace, parada remota, navegación, GNSS, web, incidentes, hardware
y evaluación. Al faltar un archivo o aparecer una dependencia ROS en esa
lista, falla la colección. Para reproducirla desde un entorno virtual limpio:

```bash
python3 -m pip install pytest==8.4.2 PyYAML==6.0.3
bash tools/ci_essential.sh
```

El selector `essential_path` en `tools/ci_select_smokes.py` decide por ruta.
La vía sin Docker solo se aplica si **todas** las rutas son conocidas. Incluye
documentación narrativa, evidencia de migración con excepciones, utilidades de
experimentos y módulos Python de web, incidentes, evaluación y una lista
acotada de rutas, patrulla y snapshots. En estos cambios la validación de
adaptadores ROS y las pruebas de sistema dependen del trabajo local y de main.

Un diff vacío, cualquier ruta desconocida, cambios en CI, launch, configuración,
compilación, interfaces, hardware, percepción, localización, control, arbitraje
o salud de ruta activan el job `smoke / essential-ros`. El diff sin detección
de renombres incluye el origen de los archivos movidos. El job compila una
vez, ejecuta `tools/ci_ros.sh` y reutiliza ese workspace para dos smokes.
Los errores de compilación, pruebas o escenarios bloquean el resultado final.
Para reproducir el perfil con las dependencias importadas:

```bash
./tools/build.sh
bash tools/ci_ros.sh
python3 tools/run_ci_group.py --context ci safety integration
```

`ci-gate` verifica el clasificador y los resultados esperados. En ambos
perfiles de PR se omite intencionalmente el job independiente `build-unit`.
El resumen indica si se requiere compilación dentro del grupo ROS.
En el contexto PR, `FULL` significa ambos smokes de PR. En main el conjunto
incluye también control, localización canónica, selección de sensores y
navegación canónica. Para validar un cambio de estas áreas antes de fusionar,
ejecutar localmente sus escenarios y adjuntar la evidencia al PR.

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

## Grupos y resultados

En main los seis escenarios se asignan por orden alternado del registro a
dos runners. El disparo manual conserva un job por escenario.

`tools/run_ci_group.py` invoca el runner registrado en procesos independientes.
Cada escenario conserva dominio DDS, partición de simulación, presupuesto,
limpieza y evidencia propios. Si falla uno, los demás continúan y el grupo
termina en rojo. El resumen muestra el resultado y la duración por escenario.
Los artefactos se descargan por grupo. Para reproducir los grupos de main:

```bash
python3 tools/ci_select_smokes.py --context main --full-reason local --json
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
