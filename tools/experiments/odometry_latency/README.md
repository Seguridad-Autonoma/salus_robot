# Cómo distinguir huecos de grabación y retrasos de odometría

Para [#439](https://github.com/Seguridad-Autonoma/salus_robot/issues/439).
Analizar en PC copias cerradas de segmentos SQLite de rosbag2, con ROS 2
Humble en el entorno. El lector abre los archivos en modo de solo lectura,
sin inicializar nodos ni reproducir mensajes. No mezclar segmentos.

```bash
python3 tools/experiments/odometry_latency/gaps.py /datos/*/*.db3
python3 -m pytest -q tools/experiments/odometry_latency/test_gaps.py
```

La salida es una línea JSON por segmento. Para cada hueco **mayor de 100 ms**
entre sellos de /odometry/local, contar los sellos distintos estrictamente
interiores de /odometry/local_global y de TF odom → base_footprint.
La [puerta de estacionamiento](../../../src/salus_localization/salus_localization/global_stationary_gates.py)
conserva la cabecera al retransmitir odometría. El [EKF local](../../../src/salus_localization/config/localization_local_real.yaml)
publica TF sin desplazamiento temporal. Verificar esas condiciones y la
autoridad única del EKF antes de interpretar otros perfiles.

- Un sello intermedio del retransmisor demuestra que ese consumidor tuvo
  otra muestra. Un sello TF indica actividad del EKF. Ninguno demuestra
  recepción oportuna por el árbitro.
- Cero testigos también puede significar pérdidas comunes del grabador.
  Revisar los conteos por tópico, incluidos los ausentes. Un salto atrás
  del sello local invalida el análisis del segmento.
- El corte de 100 ms sirve para investigar huecos. El watchdog se basa
  en la edad de la última muestra, con umbral de 250 ms.

## Comparación futura en equipo de campo detenido

Reservar una ventana con autorización explícita, robot inmovilizado,
E-stop accesible y actuadores aislados. El banco debe quedar separado de
la red ROS operativa, UART, GPIO, servicios y volúmenes de producción. Solo
datos de entrada copiados y salidas de mando interceptadas en memoria.
No reproducir una bolsa completa sobre el sistema operativo del robot.

1. Usar el reposo como referencia del sistema. Registrar por separado
   carga de fondo, inventario de Docker, modos de potencia, frecuencias
   y temperatura. Anotar la instrumentación en ambas condiciones.
2. Reproducir con tiempo relativo y sellos coherentes la misma secuencia
   de ruedas e IMU, transformaciones y carga de patrulla. Mantener RS16,
   Nav2, ruta, clientes, solicitudes de instantáneas y grabación idénticos.
   Para medir el EKF, alimentar sus entradas y dejarle generar la salida.
   Para medir solo el consumidor, reproducir la odometría en otro ensayo
   sin un segundo publicador. Las dos copias del 26/12 carecen de
   /wheel/odometry, del incidente y de datos crudos completos del RS16.
3. Comparar carga por proceso, tiempo de CPU y espera por hilo, cadencia
   real de publicaciones, temperatura y edades con una ventana de patrulla.
   Si la simulación no alcanza condiciones comparables, limitar el resultado
   al banco. No usar únicamente el porcentaje global de CPU como criterio.
4. Identificar el inicio de cada consulta sin asumir una fase fija. Verificar
   si un colector ya consulta el motor de fondo. Si no se puede separar de
   la exposición, etiquetar el control como «sin consulta añadida».
   Comparar bloques alternados de al menos 40 ciclos de 15 s por condición.
   Introducir una sola diferencia por vez, distinguiendo inventario de
   imágenes, listas de salud, diagnóstico y renderizado. No cambiar el
   monitor operativo ni abrir acceso al socket desde el contenedor ROS.
5. Enlazar por sello de origen las entradas, publicación DDS, extracción,
   callback y decisión. Usar reloj monótono para intervalos y comprobar
   que los relojes de origen sean comparables. Si received_timestamp es
   cero, la toma RMW incluye transporte y espera del lector. Contabilizar
   pérdidas, p50/p95/p99/máximo, episodios y órdenes por separado.
6. Comprobar con pausas controladas del EKF de prueba y del lector que la
   instrumentación distingue ambos fallos y conserva el freno al 100 %.
   Un incremento reproducible que sigue a la consulta y desaparece al
   retirarla refuerza la hipótesis. Una prueba negativa con menor carga
   deja abierta la causa del incidente.
