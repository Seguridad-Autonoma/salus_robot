# Probar la API de búsqueda Smac de Humble

Esta prueba sintética solo demuestra que las clases instaladas de Smac pueden
planificar sobre un `Costmap2D` en memoria sin crear `Costmap2DROS`, LiDAR o
TF. No es un plugin de navegación ni una prueba de paridad con el plugin
`SmacPlannerHybrid`. El valor `-1` para el umbral de colisión corresponde a
la ausencia de capa de inflación en esta cuadrícula sintética y no es una
configuración propuesta para el Rover.

Desde la raíz del repositorio, con Docker y la imagen de desarrollo disponible:

```bash
docker run --rm --network none \
  -v "$PWD:/work:ro" \
  -w /tmp --entrypoint bash salus-robot:humble-dev -lc \
  'source /opt/ros/humble/setup.bash; cmake -S /work/tools/experiments/smac_hybrid_api_probe -B /tmp/build && cmake --build /tmp/build && /tmp/build/smac_api_probe'
```

Resultado observado: `path_found=1 points=45 iterations=49`. Comparaciones con
el plugin completo, su umbral de colisión, casos históricos y lifecycle están
pendientes.

## Comparación sobre capturas locales

`historical_parity` acepta el archivo `val.json` del reproductor histórico y
escribe sus rutas en un JSON privado. Se ejecuta desde el directorio que
contiene las capturas; el resultado contiene coordenadas y no debe añadirse al
repositorio. Por ejemplo:

```bash
docker run --rm --network none \
  -v "$PWD:/work:ro" \
  -v /ruta/privada/de/capturas:/trial -w /trial \
  --entrypoint bash salus-robot:humble-dev -lc \
  'source /opt/ros/humble/setup.bash; cmake -S /work/tools/experiments/smac_hybrid_api_probe -B /tmp/build && cmake --build /tmp/build && /tmp/build/historical_parity val.json parity.json'
```

En 90 casos offline (24 capturas por tres variantes y seis pasillos por tres
variantes), la búsqueda de bajo nivel coincidió con el estado y los puntos del
plugin original del reproductor, con tolerancia absoluta de 1e-5. Ambos usan
el comprobador sin una capa de inflación activa y la misma huella. Este ensayo
no valida el valor de corte de la capa real, parámetros dinámicos, lifecycle,
concurrencia, tiempo de ejecución ni un planificador operativo.

## Medición offline alternada

`tools/prepare_planner_benchmark.py` genera `bench.json` dentro del directorio
privado, sin sobrescribir uno existente. Construye 32 rondas por cada una de
las 24 capturas; las dos primeras son de calentamiento y el orden base/margen
se alterna. Con el ejecutable anterior compilado, ejecutar
`historical_parity bench.json bench-out.json` desde ese directorio y después
`python3 tools/summarize_planner_benchmark.py /ruta/privada/de/capturas` desde
la raíz. El resultado contiene rutas privadas y permanece fuera del repositorio.

El tiempo experimental suma la copia y transformación de la cuadrícula más la
búsqueda de bajo nivel; la base mide la búsqueda. No incluye la captura del
costmap compartido, la gestión del plugin ni otros costos de integración y no
es una medición de Jetson. El resumen verifica los puntos contra la reproducción
previa, descarta el calentamiento y exige 30 muestras para cada caso/variante.

## Pasillos sintéticos anónimos

`corridor_fixtures.json` define seis anchos y cuatro geometrías: recto,
curvo, oblicuo y con estrechamiento. `generate_corridors.py` crea mapas de
muros continuos con inflación global aproximada a partir de obstáculos letales,
los dos pedidos emparejados por mapa y una solicitud de planificación R3.
No contiene mapas ni coordenadas registradas del Polo. Se requiere numpy:

```bash
docker run --rm --network none -v "$PWD:/work:ro" -v /tmp:/scratch \
  --entrypoint bash salus-robot:humble-dev -lc \
  'python3 /work/tools/experiments/smac_hybrid_api_probe/generate_corridors.py /scratch/salus-corridors-new'
```

Ejecutar `historical_parity corridors.json corridors-out.json` dentro del
directorio generado y evaluar las rutas con el verificador original. Generar
fixtures no demuestra transitabilidad ni sustituye Gazebo. Los escenarios
oblicuos y curvos son aproximaciones sintéticas; se deben añadir perturbaciones
de pose, cierre completo y obstáculos dinámicos para cubrir el plan.

## Prueba aislada del plugin oficial

`private_costmap_probe` configura dos `Costmap2DROS` con solo inflación y usa
el `SmacPlannerHybrid` original sobre una copia privada. No activa los mapas,
no agrega sensores y no publica comandos. Se ejecuta después de compilar el
mismo proyecto con el comando anterior. El nodo privado crea un listener TF y
un endpoint publicador aunque permanezca inactivo; no crea un broadcaster TF.
El experimento comprueba la copia con el origen desplazado, la huella y el
costo circunscrito de ambos mapas, disponibilidad del mutex de la fuente
mientras Smac busca y limpieza lifecycle. La observación de 250 ms sin mensajes
no prueba ausencia de publicación bajo otras condiciones. Los cambios de huella
concurrentes, cambios de resolución, interrupción/cancelación y la validez
concurrente de la captura siguen sin resolverse.

Para reproducir la comparación con inflación en el reproductor histórico,
ejecutar `enable_replay_inflation.py <reproduce.cpp> <copia-temporal.cpp>`;
compilar la copia con el `CMakeLists.txt` del reproductor suministrado y usar
`val.json` del directorio privado. No editar ni almacenar Nav2 o datos privados
en el repositorio. Consultar la ficha de intención para el resultado y los
límites de esta comparación.

## Banco de aceptación con Smac oficial

Los ejemplos anteriores de la API interna son históricos. Para la variante
actual, usar una carpeta privada con val.json, sus binarios originales,
el reproductor SALUS original y su CMakeLists en original/. Montar el
repositorio como /work:ro, la carpeta como /trial y ejecutar en /trial
en humble-dev con red deshabilitada. No versionar los archivos de incidentes.

```bash
set -e
source /opt/ros/humble/setup.bash
p=/work/tools/experiments/smac_hybrid_api_probe
colcon --log-base log build --base-paths /work/src --packages-up-to salus_navigation_costmap \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
mkdir aligned
cp original/CMakeLists.txt aligned/
python3 "$p/enable_replay_inflation.py" original/reproduce.cpp aligned/reproduce.cpp
cmake -S aligned -B aligned-build
cmake --build aligned-build
python3 "$p/prepare_reference.py" val.json
aligned-build/reproduce val-reference.json reference.json
cmake -S "$p" -B bench-build -DCMAKE_BUILD_TYPE=Release
cmake --build bench-build --target official_benchmark
bench-build/official_benchmark val.json integrated.json --integrated
python3 "$p/summarize_official_benchmark.py" . --results integrated.json --reference reference.json
python3 "$p/generate_corridors.py" lanes
python3 "$p/prepare_reference.py" lanes/corridors.json --corridors
cp lanes/corridors-reference.json lanes/official-corridors.json
python3 "$p/vary_starts.py" lanes
export PYTHONPATH=/work/src/salus_navigation:$PYTHONPATH
(cd lanes && ../aligned-build/reproduce official-corridors-varied.json varied.json)
python3 "$p/analyze_corridors.py" lanes --fixture corridors-varied.json --results varied.json
```

El modo integrado solo mide el total de createPlan. Omitir --integrated
para desglosar la captura, la preparación y la búsqueda con dos instancias
oficiales independientes. Registrar ambos resultados por separado.
El origen de la grilla se mueve entre casos. El banco no mide el controlador.

Desde la raíz, con el perfil georreferenciado y el build de Polo previo,
ejecutar con bash run_directed.sh PERFIL TRIAL CAPTURAS stopped true 0.25 5
para el desplazamiento lateral y rumbo indicados, o elegir approach o early
sin desplazamiento. run_polo.sh PERFIL TRIAL CAPTURAS 1 inicia la ruta
completa con obstáculos y RViz. El factor 2 es un objetivo de Gazebo, no
una medición del tiempo simulado. Detener únicamente el contenedor de
prueba identificado por el script cuando termine la vuelta. Para revertir,
omitir SALUS_PLANNER_CLEARANCE o establecerlo en false al iniciar Nav2.

Para verificar ambas matrices históricas con la huella original, dentro
del mismo entorno y después de exportar PYTHONPATH:

```bash
python3 "$p/verify_reference.py" val-reference.json --results reference.json
python3 "$p/verify_reference.py" val-reference.json --prepare-varied varied.json
aligned-build/reproduce varied.json varied-out.json
python3 "$p/verify_reference.py" varied.json --varied --results varied-out.json
```

La resolución se configura antes de cargar InflationLayer. Un cambio de
resolución entre archivos exige separar los ensayos. En los escenarios
dirigidos las medidas reales provienen de /simulation/ground_truth.
plot_trace.py asocia la última publicación de /plan en la ventana de 0,5 s
anterior a cada evento de aceptación. La asociación es temporal y puede
perder casos con transporte lento.
