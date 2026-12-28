# Variantes de prueba del EKF global

[Decisiones y límites tras la prueba en sombra](../../../docs/migration-evidence/intent/gnss-restart-evidence.md).

Archivos parciales de parámetros para comparar en PC. Excluidos de la instalación por el COLCON_IGNORE del banco. Aplicar una sola variante al final de los parámetros del EKF global en un contexto aislado. Eliminarla para volver a la referencia. Se conserva el modo activo del guard y la configuración de todos los demás nodos.

| Variante | Q de X e Y en m²/s | Q de rumbo en rad²/s | Varianza inicial de rumbo en rad² |
|---|---:|---:|---:|
| Sin archivo | 0,05 | 0,06 | 1e−9 |
| [Solo X/Y](position.yaml) | 1,50 | 0,06 | 1e−9 |
| [Combinada](balanced.yaml) | 0,50 | 0,02 | 3,29 |
| [Primer ajuste](yaw.yaml) | 0,05 | 0,002 | 3,29 |

Las matrices siguen el orden de robot_localization. Las componentes restantes de proceso conservan los [valores de Humble 3.5.4](https://github.com/cra-ros-pkg/robot_localization/blob/3.5.4/src/filter_base.cpp#L110-L125). Revisar esos valores antes de reutilizarlas con otra versión. Conservar los archivos y resultados de cada comparación separados del perfil operativo.

## #463 · Selección para validar en sombra

El 27/12/2026 se eligió [la combinada de 0,50](balanced.yaml) para la próxima comprobación con el guard corregido en `a0a8b48`. El perfil operativo sigue intacto. La [comparación de las 13 salidas autorizadas](https://github.com/Seguridad-Autonoma/salus_robot/issues/463#issuecomment-8137022996) incluye el criterio de exclusión, las protecciones y los límites del banco.

| Perfil en PC | Mediana del pico de rumbo | Peor pico | Mayor σ X p95 por registro |
|---|---:|---:|---:|
| Actual | 5,54° | 13,64° | 0,19 m |
| Combinada con Q de X e Y de 0,40 | 0,96° | 2,81° | 0,45 m |
| Combinada con Q de X e Y de 0,50 | 0,52° | 2,41° | 0,50 m |

En cuatro repeticiones de un arranque en movimiento, la variante de 0,50 reunió las tres confirmaciones en unos 8,7 s frente a 22,2 s con 0,40. En otras capturas la referencia autorizó antes. Las variantes dieron resultados similares frente a los incrementos de giro del LiDAR. Aún falta medir el error de posición con una referencia independiente y revisar las pérdidas transitorias de autorización antes de plantear un cambio operativo.

## Ensayo inicial con GNSS y navsat_transform

**Primera propuesta, previa a la corrección del guard.** En el EKF global probé subir únicamente el ruido de proceso de X e Y de 0,05 a 1,5 m²/s. En la matriz de 15 × 15 son los índices planos 0 y 16. El ruido del rumbo sigue en 0,06 rad²/s. El resto del perfil, incluida la incertidumbre inicial, queda igual. Se conserva la configuración operativa mientras se verifica la incertidumbre de posición.

### Qué cambia con respecto al ensayo anterior

En una parada larga el filtro olvida parte de la orientación. Al volver a avanzar, la posición y el rumbo vuelven a relacionarse. Si el GNSS ubica al robot unos centímetros al costado de lo previsto, el EKF puede girar la pose para compensar esa diferencia. El rumbo corregido también cambia la posición de base que navsat_transform calcula a partir de la antena.

Al admitir más incertidumbre en la posición predicha, el filtro puede corregir más directamente X e Y y ajustar menos el rumbo. Sigue pudiendo usar el curso GPS para orientarse al encender. La pérdida de confianza en la orientación durante el reposo continúa. Tras 85,9 s la varianza de rumbo llegó a 5,90 rad² con el candidato y 5,42 con la referencia. El beneficio observado aparece al reanudar la marcha.

### Banco y alcance

PC, ROS 2 Humble, robot_localization 3.5.5. Perfil global real de salus_robot 9ced3bd. Misma localización que 53f0243. El banco arranca cada proceso desde cero en un contenedor sin red exterior. Usa reloj simulado a velocidad real, el datum seleccionado por SALUS y los marcos del robot. Se observan /odometry/global, curso, salida GNSS, mediciones admitidas, pausa y route_ready.

Se alimentan /odometry/local, /salus/imu/data, telemetría de rueda, navegación, fix y calidad RTK. Se ejecutan las protecciones de reposo, gps_course_heading, selector de orientación, navsat_transform_node, gnss_initialization_guard activo, ekf_node global y sus TF. Se reconstruye odom → base_footprint con la odometría local. Las salidas globales y las decisiones grabadas se reservan para comparación. El EKF local, Nav2 y los actuadores no se vuelven a ejecutar. Los segmentos de campo arrancan en movimiento, con la orientación real ya confirmada. Los encendidos desde reposo se prueban por separado con entradas sintéticas.

### Comparación a velocidad real

Pico absoluto en grados de la corrección de rumbo entre salidas globales durante los primeros 2,92 s después de que la rueda supere 0,03 m/s. Se resta el giro integrado en el intervalo. Las cinco salidas tenían autorización y cinco o seis posiciones admitidas sin un nuevo rumbo GPS en esa ventana.

| Inicio de marcha ART | Parada | Actual reproducido | Solo X/Y | X/Y y rumbo | Primer ajuste de rumbo |
|---|---:|---:|---:|---:|---:|
| 26/12 21:35:07 | 25,2 s | 14,35° | 2,42° | 2,41° | 2,40° |
| 27/12 20:42:24 | 30,2 s | 9,70° | 0,90° | 0,89° | 1,09° |
| 27/12 20:31:28 | 2,8 s | 6,35° | 0,42° | 0,37° | 0,35° |
| 27/12 20:33:12 | 85,9 s | 16,08° | 1,61° | 1,67° | 0,89° |
| 27/12 20:33:23 | 5,3 s | 1,24° | 0,54° | 0,54° | 0,58° |

Los dos primeros picos de campo fueron 15,90° y 10,18°. Al recomputar TF y GPS cambia el instante de las correcciones. Los tres últimos son otra ventana de la misma patrulla. Se excluyeron ensayos exploratorios acelerados y con el origen del YAML sin el override de SALUS. Ese origen desplazaba la comparación absoluta unos 13,5 m. Una ejecución acelerada perdió la estimación por timeout. El temporizador de navsat_transform y las comprobaciones de frescura requieren contrastar a velocidad real.

### Inicialización y protecciones

Segundos de avance hasta la primera autorización de ruta. Cinco segundos iniciales en reposo y luego recta a 1 m/s, RTK fijo a 2 Hz, IMU y telemetría a 10 Hz, odometría a 20 Hz. Se simula una demora de 20 ms y 30 ms para la posición. Los ensayos a demora cero podían invalidar muestras por redondeo de tiempos y quedaron excluidos.

| Error inicial | Actual | Solo X/Y | X/Y y rumbo | Primer ajuste de rumbo |
|---|---:|---:|---:|---:|
| 45° | 4,24 | 3,71 | 3,73 | 6,72 |
| 120° | 5,23 | 4,74 | 4,72 | 7,72 |
| 175° | 6,21 | 4,74 | 5,72 | 12,24 |

- En una recta limitada a seis metros con 175° iniciales, el primer ajuste de rumbo quedó en ALIGNING. Solo X/Y se autorizó con un error de 0,50°. En reposo sin curso las cuatro opciones quedaron esperando rumbo.
- Las cuatro retiraron autorización durante la reversa, la pérdida de RTK fijo y el corte corto de GPS. Se recuperaron con datos válidos. Con una misión activa simulada y pérdida prolongada llegaron a FAULT por límite de navegación sin referencia y mantuvieron la pausa al recuperar RTK.
- Un dato lateral equivocado de 1,25 m fue rechazado. Uno de 0,40 m pasó el guard en los cuatro ensayos. Con solo X/Y el error lateral máximo fue 39,4 cm y el de rumbo 2,90°, frente a 43,8 cm y 8,59° con el perfil actual. La protección no elimina todos los errores de posición.

### Conclusión del ensayo inicial

Solo X/Y fue la opción más sencilla que superó las comparaciones iniciales. El aumento es de 30 veces y todavía carece de calibración física. El percentil 95 de la desviación estándar que el filtro declara en X pasó de 0,15–0,19 m a 0,81–0,87 m en los dos registros principales. Esta cifra mide incertidumbre declarada, no distancia real al camino. La variante combinada quedó en 0,46–0,50 m con saltos similares. En seis curvas breves del 26 el RMS del incremento de rumbo frente a LiDAR fue 1,35° actual, 0,56° solo X/Y y 0,59° combinado. El LiDAR puede compartir odometría en la corrección temporal.

Validar en sombra con otra patrulla, referencia independiente de posición, giros y cortes GNSS. Comparar variación de posición, incertidumbre declarada, rechazos, TF y mando. Mantener #464 para verificar la compensación y #465 para el sesgo de la Pixhawk. Ninguna de estas pruebas demuestra una reducción del desvío físico o de las oscilaciones del volante. No se modificó la Jetson, el firmware ni el perfil activo.

## #464 · Mantener la compensación de la antena

Con el [perfil combinado de 0,50](balanced.yaml), conservar la geometría de
navsat_transform y el guard actual del banco. El [ensayo de antena](https://github.com/Seguridad-Autonoma/salus_robot/issues/464#issuecomment-8137552328)
midió la realimentación y comparó la propagación del rumbo al sello del fix
y la ponderación por la incertidumbre del brazo. Ninguna de las dos dio una
mejora consistente. En 687 correspondencias únicas de campo, el desfase
mediano entre fix y TF fue de 41 ms y el p95 de 86 ms. Los 100 ms del
banco numérico siguen siendo una hipótesis de sensibilidad.

Para repetir la comprobación geométrica, ejecutar las pruebas del
[banco aislado](../README.md). El caso de regresión contrasta un dato G
con su equivalente P para ambos sentidos de giro, aunque haya entrado
una corrección de rumbo más reciente que el sello solicitado. Si reaparece
el síntoma, conservar desde antes de frenar los fix originales, ambos TF,
la odometría local, la salida de navsat_transform y los datos admitidos por
el guard. Conservar privados los registros y el datum.
