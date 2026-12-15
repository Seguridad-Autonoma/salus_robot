# Separación de obstáculos en GridBased

Corte del 15/12/2026 sobre main 1e4a1e5. Validación local en curso. Las
mediciones son de desarrollo con ROS 2 Humble y Nav2 1.1.20. La bitácora
exploratoria se conserva en Git en 948d7c3. Esta ficha sustituye sus
referencias preliminares, en particular las obtenidas sin capa de inflación.

## Decisión y reversión

El [adaptador](../../../src/salus_navigation_costmap/README.md) usa
SmacPlannerHybrid oficial con API pública, R3, 64 ángulos y cost_penalty 3,5.
Se carga en una biblioteca separada de las capas. Si está habilitado
DirectCandidate se registra primero por compatibilidad con pluginlib.
El árbol, los intentos, el verificador, los contratos y las autoridades
de comando y TF se conservan. Solo GridBased ve los costos adicionales.

La opción planner_clearance_enabled queda desactivada por defecto en ambos
lanzamientos. En simulación usar SALUS_PLANNER_CLEARANCE=true. Para volver
al planificador anterior relanzar con la opción falsa. La corrección de
continuidad del ejecutor y el transporte de Polo son independientes de esa
opción. Para revertirlos también, recuperar la versión anterior del stack.

1. Copiar coherentemente la grilla y geometría del maestro bajo su mutex.
   Soltarlo antes de transformar y buscar. Reutilizar buffers y núcleo.
2. Sobre la copia, agrupar celdas letales por ocho vecinos. Aplicar preferencia
   a grupos cuya extensión entre centros en ambos ejes sea inferior a 6 m
   (diámetro de giro). Radio 2 m, factor 0,9 y semiancho con padding 0,43 m.
   El semiancho es una referencia de preferencia, el radio inscrito es 0,17 m.
3. Si el costo derivado en destino está entre 1 y 252, descontarlo y tomar
   el máximo con el original por celda. Nunca reducir el costo original.
   Conservar 253–255. Así se evitan dos pérdidas con destinos ya próximos
   a obstáculos. La regla es común a todos los escenarios.
4. Buscar una vez sobre un Costmap2DROS privado inactivo, sin percepción,
   con InflationLayer configurada como en el maestro (1,5 m y factor 1,4).
   Verificar la ruta sobre el original. La orientación de paredes y su
   fragmentación pueden afectar la clasificación de grupos.

En la prueba aislada la copia de 1200 × 1200 bloqueó 63 µs en una muestra.
Otro hilo adquirió el mutex durante la búsqueda. Coincidieron bytes, origen
móvil, huella con padding y costo circunscrito 61. Se probó configuración,
estado inactivo y limpieza. El segundo wrapper añadió dos hilos y un listener
TF. Se observaron dos suscriptores TF y cero publicadores TF. Anuncia un
endpoint de mapa, sin mensajes observados en 250 ms. Permanece inactivo.
Queda la limitación del endpoint anunciado si se exige aislamiento ROS total.

Se admiten cambios de origen y dimensiones. Ante cambios de resolución o
huella detectados se rechaza el plan y corresponde reconfigurar. Solo se
validó huella fija. No se cubren escrituras concurrentes de la huella ni
cancelación dentro de la búsqueda de Humble.

## Evidencia offline

[Procedimiento y generadores](../../../tools/experiments/smac_hybrid_api_probe/README.md).
Se usaron capturas privadas y poses publicadas próximas (hasta 125 ms).
Son reconstrucciones, sin afirmar coincidencia con la trayectoria del rover.
Inicializar la resolución a 0,25 m antes de configurar InflationLayer corrigió
1024 discrepancias de referencia. La transformación independiente se cotejó
por bytes. Las 1536 rutas del banco A/B coincidieron con su referencia
oficial a parámetros iguales. Las exploraciones de otras penalizaciones
quedan fuera de esta comparación.

| Conjunto | Base | Adaptador | Aceptadas perdidas |
| --- | ---: | ---: | ---: |
| Históricos nominales | 16/24 | 23/24 | 0 |
| Históricos perturbados | 217/288 | 268/288 | 0 |
| Pasillos nominales, 24 pares | Referencia | Mismos dictámenes | 0 |
| Pasillos perturbados, 288 pares | Referencia | Mismos dictámenes | 0 |

Se varió por separado el inicio longitudinal y transversal ±0,25/0,50 m
y el rumbo ±5/10°. Persiste el rechazo nominal del índice 10. En las
pruebas dirigidas se conservaron cuatro rutas saludables y el cierre
completo dio no_path en ambos casos.

En [WP49 final](../planner-clearance/wp49-rutas-offline.png), índice 7,
la longitud pasó de 30,445 a 30,517 m (+0,24 %) y el costo máximo de
111 a 96. La separación al centro letal pasó de 0,824 a 1,370 m y al borde
de 0,687 a 1,241 m. Se muestrea la carrocería sin padding cada 4 cm.
La medida no garantiza el volumen barrido entre muestras. Ver los
[mapas](../planner-clearance/wp49-costmaps-offline.png) y
[WP37 entre obstáculos](../planner-clearance/wp37-rutas-offline.png).

El [pasillo curvo de 3,5 m](../planner-clearance/pasillo-sintetico-offline.png)
tiene paredes de una celda, eje y = 20 + 4 sin(π (x−4)/32) y rumbos
tangentes +21,321° y −21,368°. La huella de búsqueda abarca 1,10 m delante,
0,17 m detrás y 0,43 m a cada lado. La prueba inicial sin capa correcta
dio clearance_degraded con costo 111. Con la capa corregida, extender la
preferencia a todas las paredes perdía 14 variantes de pasillos y se descartó.
La solución final conserva exactamente los segmentos de la base corregida
en curved-3.5 y la separación al borde de 0,750 m en ambas rutas.

## Rendimiento local

Release, orden A/B alternado, 32 vueltas con 2 descartadas, 720 solicitudes
medidas por configuración. Tiempo de createPlan bajo carga local concurrente.

| Serie | Mediana ms | p95 ms | Máximo ms |
| --- | ---: | ---: | ---: |
| Smac original | 7,509 | 11,084 | 14,493 |
| Adaptador integrado | 8,411 | 12,464 | 15,889 |
| Incremento | 12,01 % | 12,46 % | 9,63 % |

Se cumplen los límites de mediana 25 % y p95 30 %. En otro ensayo preliminar,
sin la misma carga, captura 0,078/0,122/0,223 ms, transformación y origen
0,305/0,583/0,864 ms, búsqueda 4,134/5,565/8,879 ms y total 4,550/6,082/9,811 ms
(mediana/p95/máximo). No sumar percentiles ni extrapolar a Jetson.

## Simulación y continuidad

[WP49 en Gazebo](../planner-clearance/gazebo-wp49.png) se reconstruyó con
165 celdas de altura supuesta 2 m. En ensayos previos a separar bibliotecas
con #378, llegada desde el tramo anterior 3/3, detenido 2/2, anticipación
con obstáculo adicional 5/5 y desplazamiento de 0,25 m y 5° 2/2. Hubo
52 transiciones stale_odometry en el ensayo detenido bajo carga. La línea
verde es ground truth. La asociación de planes usa publicaciones hasta
0,5 s antes de la aceptación y puede perder correspondencias.

La frenada entre tramos se reprodujo con #378. Tras éxito de Nav2 y
terminal_pose_not_reached faltaba reevaluar PENDING. El cambio 92e4b81
exige evidencia posterior al rechazo, mismo tramo, pose, mapa y TF vigentes,
ruta saludable y libre de colisión. Sin ella se conserva CANCEL_AND_BRAKE.
Pasaron seis casos y dos pruebas aisladas con la opción activada y desactivada.

Una patrulla anterior perdió scan tras 42 puntos. Se recibieron 37 nubes en
5 s sin salida normalizada. Hubo errores de memoria compartida de Fast DDS,
sin causalidad probada. [Polo](../../SIMULACION_PATRULLA_POLO.md) usa UDP
por loopback con red Docker aislada. Se preserva la parada ante datos vencidos.

## Estado de aceptación

Se compiló la combinación temporal de 948d7c3 con #378 (60b788a) y #379
(537ab5b), 15 paquetes, 1718 pruebas, 5 omitidas y cero fallos. Pasaron
8 pruebas auxiliares. No se fusionaron ramas ni se desplegó en hardware.

La primera prueba acelerada registró 49 llegadas y el
[salto de WP22](../planner-clearance/wp22-final.png) a los 467,499 s.
Se detuvo al cambiar de iteración antes de confirmar el índice 0 y queda
excluida. En la repetición normal sin visor se observó el salto a los
466,005 s. Pendientes el retorno acreditado, los cinco smokes conjuntos
y la repetición a factor objetivo 2 con RViz. Para cerrar revisar 50 llegadas,
único salto del índice 20, cero duplicados, retorno al 0, eventos de seguridad,
recuperaciones y movimiento efectivo. No usar el factor solicitado como
velocidad lograda ni la prueba acelerada para evaluar latencia.
