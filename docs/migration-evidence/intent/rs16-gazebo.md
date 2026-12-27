# Barrido RS16 opcional en Gazebo · #442

El arranque de simulación sigue usando `light`. Para evaluar cambios del
filtro, giros, bordes y oclusiones, elegir `rs16`. El perfil se configura
al arrancar. Para repetir una prueba solo hay que cambiar esa opción y
mantener el mismo mundo, punto de partida y renderizador.

```bash
./tools/sim.sh --rs16 --headless
./tools/sim.sh --rs16 --cockpit
SALUS_SIM_LIDAR_PROFILE=rs16 ./tools/polo/start.sh "$PERFIL_POLO" --obstacles
```

Los dos primeros comandos buscan la patrulla privada de Polo y usan el
mundo genérico cuando falta. Con `--generic` se fuerza ese mundo.
La cola de obstáculos también acepta `SALUS_SIM_LIDAR_PROFILE=rs16`
con una compilación actualizada. En ROS se puede reutilizar el mismo
`world:=...` con `sim_lidar_profile:=rs16`.

Una vez compilado el workspace, `./tools/smoke_lidar_sim.sh --rs16`
comprueba una escena con un obstáculo conocido, la nube normalizada,
los anillos, los tiempos y la detección hasta `/scan_preview`.
Sin la opción prueba el perfil ligero.

## Alcance

Se usa el LiDAR de Fortress sobre las superficies visibles del mundo.
El adaptador conserva la pose de montaje, usa cuatro instantes de captura
por vuelta y publica la nube de [26 bytes por punto](rs16-profiles.md).
La esquina de una caja, un poste y el terreno se muestrean desde la pose
de cada captura. Los tiempos no se interpolan. El modelo aproxima la
distorsión durante un giro, con discontinuidades entre sectores.
No reproduce cada disparo físico ni permite certificar latencias del equipo.
Ver [geometría, cadencia y descartes](../../../src/salus_simulation/README.md).

## Medición local del 26/12/2026

PC Intel i7-13650HX, Docker sin red exterior, ROS 2 Humble, Cyclone DDS
por loopback y Fortress sin interfaz gráfica. Se ejecutó una sola simulación
a la vez. El objetivo de física era 2× con paso de 3 ms. Se usó
`integration_sim.launch.py` con Nav2, sin RViz, en tres escenas.

- `obstacle_drag.world` incluido en el repositorio.
- Copia de Polo georreferenciada con los tres obstáculos de la prueba
  habitual, comenzando antes del primero.
- Mundo de la prueba anónima `wp22` de `tools/obstacles/fixture.py`.

Tras 20 mensajes de `/scan_clean`, el primer mapa local y la disponibilidad
del mando simulado se midieron 12 s de reloj ROS. Se solicitaron 0,65 m/s
con giro de +0,16 rad/s y cambio a −0,16 rad/s a los 6 s. Se comprobó
desplazamiento por la referencia de Gazebo, utilizada solo para observar.
Una ventana por combinación. Estas maniobras cortas no validan una patrulla
completa, los tiempos con NVIDIA o el consumo en la Jetson.

El factor de tiempo real divide el intervalo simulado por los segundos de
pared. La CPU agrega el tiempo de todos los procesos del contenedor,
incluida la sonda, según `cpu.stat`, dividido por los segundos simulados.
Así se compara el coste de ejecutar el mismo movimiento aun cuando cambia
la velocidad de la simulación.

Primera serie con renderizado por software, sin fijar el número de hilos
de Mesa. Ambos perfiles se probaron sobre la base `023293f`. En cada par
se indica primero el ligero y después el RS16.

| Escena | Factor real | Tiempo de pared (s) | CPU por segundo simulado (s) | Cambio de CPU | Edad p95 (ms) |
| --- | --- | --- | --- | --- | --- |
| Polo | 1,92 → 1,26 | 6,25 → 9,50 | 5,67 → 7,75 | +36,8 % | 81 → 150 |
| WP22 | 1,78 → 1,29 | 6,73 → 9,30 | 6,05 → 7,70 | +27,3 % | 96 → 156 |
| `obstacle_drag` | 1,89 → 1,05 | 6,33 → 11,45 | 5,85 → 7,91 | +35,2 % | 81 → 150 |

La escena `obstacle_drag` se utilizó con sus objetos en la posición inicial.
El robot simulado sí se movió. Se observó en las seis ventanas un publicador
por tópico en `/scan_3d_raw` y `/scan_3d`, 10 Hz en `/scan_clean`, intervalo
máximo entre sellos de 102 ms y 12 publicaciones de `/local_costmap/costmap`.
El filtro registró compensación completa durante los giros RS16.
La mediana de retornos XYZIRT fue 9606 en Polo, 13601 en WP22 y 9577 en
`obstacle_drag`. Las 2880 muestras del ligero incluyen valores sin retorno.

La edad se estima restando el sello del scan al último `/clock` observado al
recibirlo. El sello RS16 apunta al inicio del barrido y la nube se entrega
al completarlo, unos 100 ms después. La diferencia incluye la adquisición
y la planificación de callbacks. No mide el tiempo de reacción a un obstáculo
nuevo ni permite atribuir la diferencia al tiempo de cálculo del filtro.

### Repetición con el ajuste de CPU de los lanzadores

En Polo, con `LIBGL_ALWAYS_SOFTWARE=1` y `LP_NUM_THREADS=2`, se repitieron
ambas ejecuciones consecutivas en un único turno del simulador, sin la
suite de paquetes en paralelo. Es la comparación de referencia para el
modo CPU. El límite de dos hilos aplica a Mesa, no al contenedor completo.

| Perfil | Factor real | Tiempo de pared | CPU por segundo simulado | Edad p95 | Frecuencia |
| --- | --- | --- | --- | --- | --- |
| Ligero | 1,95× | 6,15 s | 5,83 s | 63 ms | 10 Hz |
| RS16 | 1,21× | 9,88 s | 7,58 s | 150 ms | 10 Hz |

El RS16 requirió un 60,5 % más de tiempo de pared y un 30,1 % más de CPU
por segundo simulado. En ambos casos se recibieron 12 mapas locales,
con un intervalo máximo entre sellos de scan de 102 ms. Una pareja previa
con dos hilos dio 11,08 s en ligero y 10,30 s en RS16. El ligero coincidió
con pruebas de paquetes en el mismo equipo, por lo que esa pareja se dejó
fuera de la referencia. El equipo es compartido y los valores son orientativos.

Para baterías de navegación conviene conservar el perfil ligero. Para
estudiar el barrido y la compensación en costmaps, conviene repetir los
casos seleccionados con RS16 y registrar el perfil junto con el renderizador.
