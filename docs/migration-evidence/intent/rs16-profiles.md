## #429 · Perfiles del RS16 y compatibilidad de /scan_3d

Trabajo local en agent/lidar-coverage-offline, base 89fae56. Staging independiente en Jetson bajo el workspace preparado para 7e10be1, imagen 3601eeb4be47. No se integró en main ni se activó en el servicio.

### Contrato

El arranque real general transmite un solo argumento de inicio `lidar_profile` al driver y a percepción. El script estándar lo recibe en `SALUS_LIDAR_PROFILE`. Se rechazan valores distintos de los dos admitidos. El script de campo observado llama directamente a real_mvp sin ese argumento. No se modificó.

| Perfil | Ejecutable del SDK | Bytes por punto | Compensación y anillos |
|---|---|---:|---|
| legacy, predeterminado | rslidar_sdk_node | 16 | Desactivados |
| enhanced | salus_rs16_xyzirt | 26 | Activados |

Los dos publican un único /scan_3d en lidar_link, PointCloud2, reliable y volatile, cola 30. Se mantienen x, y, z e intensity FLOAT32 en 0, 4, 8 y 12. Enhanced añade ring UINT16 en 16 y timestamp FLOAT64 en 18. Se mantienen la geometría de montaje, el alcance, /obstacles_cloud XYZ, /scan y /scan_clean LaserScan de 360 sectores en base_footprint. No se cambia la configuración de navegación, control o seguridad. La percepción puede cambiar las decisiones ante el mismo entorno.

### Consumidores

- En el grafo operativo observado, un publicador rslidar_points_destination_0 y un solo suscriptor scan_ground_filter, best effort. El filtro extrae XYZ por nombre. Los campos adicionales se leen con sus offsets y el paso declarado. Si los tiempos no son válidos se mantiene el procesamiento sin compensación.
- ros_observability_probe usa sello, marco y número de puntos. check_real_mvp_authority inspecciona el grafo. Las métricas de evaluación utilizan los resultados por etapa. Los lectores de simulación smoke_lidar_sim y smoke_obstacle_drag_sim leen XYZ por nombre.
- lidar_benchmark extrae XYZ con el mismo adaptador del filtro. Sus lecturas de 12 bytes corresponden a la salida XYZ. Los análisis offline lidar_coverage, raw_range y rs16_audit usan offsets y pasos de fila y punto.
- Se corrigió sdk_check/reference.py, que exigía 16 bytes por punto. Ahora valida ambos formatos y calcula la misma huella de los 16 bytes XYZI de cada retorno.
- No se encontró suscripción directa en Cockpit ni Nav2. El perfil de diagnóstico RViz usa PointCloud2. El backend GPU y la visualización RViz se revisaron por código y configuración, sin prueba gráfica ni ejecución GPU. La revisión alcanza las fuentes del proyecto y el grafo observado, sin garantías sobre consumidores externos desconectados.

### Construcción y prueba

Se usaron el SDK 7c4ea25 y rs_driver cd35885 de la caché compatible en copia independiente. El archivo sdk.meta de salus_hardware se aplica solo al proyecto rslidar_sdk en tools/prepare_real_runtime.sh. El segundo ejecutable usa la misma fuente del SDK con el formato XYZIRT y un encabezado privado con tiempos relativos del sensor anclados al primer bloque en tiempo ROS. En el cierre de la primera prueba se encontró una doble llamada a join en el SDK al detenerse el administrador y después el destructor. La compilación final protege el cierre del hilo en ambos ejecutables. Los archivos de dependencia originales no se editan.

Compilaron salus_hardware, salus_perception y salus_bringup. En PC pasaron 148 pruebas focalizadas, una omitida por ausencia de los repositorios externos del SDK en el contenedor. Se verificaron las revisiones externas en la Jetson. Banco profile_udp.py en Docker sin red externa, solo loopback, sin dispositivos ni metas, con los dos launches parciales instalados, TF de giro sintético y ocho segundos de paquetes MSOP y DIFOP reales capturados en reposo.

| Perfil en ARM | Nubes recibidas | Coincidencias XYZI con referencia | Escaneos limpios | Paso |
|---|---:|---:|---:|---:|
| legacy sin argumento | 79 | 78 | 79 | 16 bytes |
| enhanced | 79 | 78 | 79 | 26 bytes |

La única nube no comparable en cada corrida fue la inicial, que el generador del CDR de referencia excluye por ser parcial. Los 78 barridos comparables en enhanced conservaron los tiempos relativos de referencia dentro de 2 µs. Se observó compensación parcial con TF sintético. Cada perfil tuvo un solo publicador. Los cuatro procesos por perfil finalizaron limpiamente en la repetición final. Se verificaron los sellos de las salidas y los 360 sectores. No se exigió igualdad de las distancias tras la compensación.

Build ARM incremental en el staging preparado, con dependencias y workspace base en solo lectura y salidas separadas. Registros en experiment/profiles429.MLaSXqNN/{meta-build,packages,filters,legacy,enhanced}.log. Revisión de dependencias comprobada contra las tres esperadas. El servicio operativo 7e10be1 conservó el PID 7676, el inicio de contenedor y cero reinicios. No quedaron contenedores de ensayo. Sin cambios en navegación ni en la configuración del servicio.

Mantener #429 En desarrollo. Faltan la verificación completa de integración del stack y la validación en movimiento con una captura sincronizada. No se ha realizado un cambio de perfil en el servicio del robot.
