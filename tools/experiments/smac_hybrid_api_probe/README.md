# Validación del adaptador con Smac oficial

Usar una carpeta privada con val.json, sus binarios originales,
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
export PYTHONPATH=/work/src/salus_navigation:$PYTHONPATH
python3 "$p/check_obstacles.py"
python3 "$p/generate_corridors.py" lanes
python3 "$p/prepare_reference.py" lanes/corridors.json --corridors
cp lanes/corridors-reference.json lanes/official-corridors.json
(cd lanes && ../aligned-build/reproduce official-corridors.json corridors-out.json)
python3 "$p/analyze_corridors.py" lanes
python3 "$p/vary_starts.py" lanes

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

## Diagnóstico del mapa privado

Compilar el objetivo `private_costmap_probe` y ejecutar el binario dentro
del mismo contenedor aislado. Compara huella, costo circunscrito y origen,
y comprueba disponibilidad del mutex del maestro durante la búsqueda.
El mapa privado inactivo anuncia endpoints ROS y escucha TF. La prueba
no comprueba escrituras simultáneas de huella. Los ensayos de la API
interna descartados quedan en el historial del commit 99a45f1.

## Cierre de la vuelta

Usar un directorio nuevo por prueba. Los observadores arrancan antes de la
misión. Verificar que reciben mapa, scan y ground truth. Para ejecutar sin
visor usar SALUS_TRIAL_RVIZ=false. Para la prueba visual conservar el valor
predeterminado y la sesión gráfica con DISPLAY y XAUTHORITY.

Desde la raíz, usar el directorio impreso por run_polo.sh como DIR.
El primer comando permite consultar el avance. El segundo se deja en
segundo plano mientras se completa la vuelta.

```bash
p=tools/experiments/smac_hybrid_api_probe
python3 "$p/audit_polo.py" "$DIR"
bash "$p/finish_polo.sh" "$DIR" > "$DIR/finish.log" 2>&1 &
```

El cierre comprueba nombre, red y montaje del contenedor. Espera la llegada
al índice 0 y exige el orden 1–50, 0 con un único salto por WAYPOINT_OCCUPIED
en el índice 20. Guarda audit.json y runtime.log y detiene solo ese contenedor
si se acredita la vuelta. Si vence el plazo o falla la auditoría, revisar los
registros. La cobertura por sí sola no acredita seguridad ni continuidad.
Inspeccionar también decisiones, eventos, intervalos de scan y movimiento.
