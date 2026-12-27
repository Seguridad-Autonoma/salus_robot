# RS16 · Validación de campo de #429

Estas herramientas se ejecutan a mano. No forman parte de los paquetes ROS,
del servicio ni del arranque del robot. El primer análisis usa dos segmentos privados
de la patrulla del 26/12/2026, con `enhanced` de campo en `96f1ae3`. La base
local es `4d30cb2`. Se verificó que `path_health.py`, `scan_filters.py` y
`nav2_core_real.yaml` coinciden entre ambas revisiones.

La [comparación de ambos filtros en movimiento](PATRULLA.md) usa una tercera
captura con XYZIRT. Las [decisiones de cierre](../../docs/migration-evidence/intent/rs16-profiles.md#cierre-de-la-etapa-rs16)
resumen las versiones, los límites y la configuración recomendada.

## Reconstrucción de los tres retornos breves

La geometría de los tres grupos basta para reproducir los avisos observados
en una reconstrucción reducida. Los registros carecen de nube 3D, imagen
sincronizada y mapa maestro exacto de cada decisión. No se puede clasificar
estos ecos como ruido ni afirmar qué habría ocurrido al circular sin ellos.

| Hora local UTC−3 | Centro x, y en base (m) | Giro en odometría | Resultado con el grupo | Orden de freno |
| --- | --- | --- | --- | --- |
| 20:56:22,943 | 1,51 y +0,70 | +2,84°/s | Colisión global en la primera muestra, coste 254 | +504 ms, durante 460 ms |
| 21:00:41,252 | 1,44 y +0,67 | −0,31°/s | Separación degradada con coste 194 en la tercera muestra y después colisión con coste 254 | +779 ms, durante 732 ms |
| 21:00:51,244 | 1,29 y +0,64 | +13,86°/s | Contacto en la tercera pose de las tres del arco local publicado | +180 ms, durante 2969 ms |

Los tiempos parten del sello de adquisición. Se usó la recepción en el
grabador para `/cmd_vel_final` porque el mensaje no tiene sello propio. La
duración mide desde la primera orden de freno al 100 % de fuente de seguridad
hasta la primera sin freno. Incluye la recuperación. No mide la duración física
de la detención ni el coste computacional del filtro.

- En el segundo episodio, `clearance_degraded` aparece a +699 ms y el primer
  `path_collision` a +905 ms. El freno ya estaba solicitado cuando se publicó
  el segundo aviso. En el tercero aparecen `COLLISION_PREDICTED` a +163 ms
  y `PREDICTED_COLLISION_LATCHED` alrededor de +180 ms.
- Los grupos ocupan los sectores 229–231, 229–231 y 232 y 234 en un scan de
  360 muestras. Todos sobreviven a `clean_ranges` aplicado sobre el `/scan`
  registrado, incluso sin recuperar haces mediante anillos. Esto solo separa
  la última limpieza. Las etapas 3D anteriores ya actuaron sobre ese scan.
- En cada ventana de ±2 s, los otros 39 barridos limpios no aportan ningún
  retorno dentro de 50 cm del centro compensando el movimiento en odom.
  Los mínimos respectivos son 3,85, 2,46 y 3,65 m. La selección es retrospectiva.
- Quitar solo esos 3, 3 y 2 retornos cambia el resultado a camino libre en
  las seis evaluaciones globales y quita el contacto en el arco corto.
  Sustituir el scan por el inmediatamente anterior o posterior tampoco
  reproduce los avisos. Los dos primeros casos no dan contacto en los arcos
  locales examinados. El tercero no requiere otro aviso de colisión global.

### Qué prueba la reconstrucción

Se abren los SQLite en modo inmutable. Se interpola TF al sello del scan,
se transforma a odom y map y se marca solo ese barrido sobre la cuadrícula
de la instantánea más próxima. Se usa la inflación de Humble y los parámetros
del robot. Se consulta el plan identificado por el sello original del
controlador con la política de salud de SALUS. Coinciden motivo, coste y
número de muestras tanto con el último TF común recibido como con la pose
más próxima al error transversal registrado en los 350 ms previos.
El instante del mapa se estima restando su edad al sello de salud. En los
dos primeros casos es compatible con que el grupo hubiera llegado.

El arco publicado lleva posiciones y cuaterniones identidad. Se reconstruye
la orientación con el rumbo inicial de TF y los incrementos entre posiciones,
asumiendo curvatura constante en cada predicción. Se consulta
`FootprintCollisionChecker` de Nav2 con la huella y los 5 cm de margen
configurados. En el arco corto el contacto en la tercera pose se mantiene
al usar la tangente entrante. Desaparece al congelar el rumbo inicial.

Esta comparación no reconstruye todas las capas ni la historia de borrado,
la fase exacta de consumo de scans o el resto del lazo cerrado. No distingue
un obstáculo transitorio de un reflejo ni demuestra una regresión del filtro.
No aplicar exclusiones laterales ni demoras de confirmación a partir de esto.

### Repetición privada

En un contenedor Humble sin red, con el workspace compilado y cargado, montar
los dos archivos SQLite originales en solo lectura. Usar rutas absolutas.

```bash
umask 077
tools/rs16_validation/replay.sh /datos/primero.db3 /datos/segundo.db3 > /tmp/rs16.json
python3 -B tools/rs16_validation/test_validation.py /tmp/rs16.json
python3 -B tools/rs16_validation/test_validation.py
```

El informe está limitado a los tres sellos originales. Cada fila de `arc`
contiene recepción en ms, número de poses y primera pose de contacto (1 en
adelante, 0 si no hay contacto) con el grupo, sin él, con el barrido previo,
con el posterior, con tangente entrante y con rumbo fijo, en ese orden.

## Captura manual de patrulla

Usar una ventana corta con giros habituales y preferentemente un tramo
despejado. Antes de iniciarla, con pedido expreso del operador, comprobar
en modo de lectura el servicio real, versión, espacio, perfil `enhanced`,
cadencia de `/scan_3d`, estado de la navegación y grabación frontal de
Cockpit. La captura no controla la patrulla. Desde este checkout en el PC,
solo al acordar el momento de inicio, ejecutar una vez

```bash
./tools/rs16_validation/next_patrol.sh --record 180
```

El lanzador envía el programa por stdin a un proceso separado de Docker
dentro del contenedor existente. Requiere acceso a `ssh jetson` y a Docker.
No instala software, no inicia ni reinicia servicios y no publica mandos.
Mantener la sesión abierta. El grabador tiene su propio límite de tiempo
(5 a 300 s) y rechaza una segunda copia simultánea. No ejecutarlo
automáticamente. Usa un directorio privado nuevo en `/ros2_ws/state`,
impreso al inicio, en el volumen persistente del servicio.

- Se registran la nube original XYZIRT de `/scan_3d`, ambos scans, soporte de
  anillos, TF dinámico y estático, odometría, IMU, mapas crudos publicados,
  plan, arco, alertas, órdenes y telemetría. Sin compresión. La publicación
  del mapa local puede ser más lenta que su actualización interna.
- Se usa la grabación frontal existente `rec_cam3` de MediaMTX. Se anotan
  los tiempos UTC y la cobertura que reporta su catálogo. No se cambia la
  cámara ni se duplica el vídeo. Si el segmento todavía está abierto, volver
  a consultar Cockpit tras su cierre y conservar la ventana antes de que
  expire. Verificar imagen, campo de visión del lateral izquierdo y desfase
  respecto de ROS. Compartir reloj de host no garantiza sincronía óptica.
- Se requieren 25 GiB libres al inicio. Se solicita cierre al alcanzar
  4 GiB de datos, bajar de 21 GiB libres o vencer el plazo. Son umbrales
  de parada con margen para la caché. La prioridad del grabador es reducida.
  Ver la [medición parcial del grabador](PATRULLA.md).
- Comprobar `record.log`, `window.json` y `bag/metadata.yaml`. El control de
  cierre comprueba presencia de temas y formato de una nube. Conservar también
  las capturas parciales. Analizar fuera de la Jetson los tiempos por punto,
  pérdidas, coincidencia de sellos y cobertura de TF y vídeo. No publicar bags,
  rutas ni imágenes de campo.
- Prueba local con red aislada y datos sintéticos en 10 s de proceso.
  Se recibieron 94 nubes, 94 scans limpios, 47 mapas locales y 28 globales.
  Se verificaron la detección de nube ausente, el aviso de vídeo no confirmado
  y las consultas de solo lectura a un catálogo simulado. No se probó hardware.

## [Comparación de la patrulla de las 22:33](PATRULLA.md)

La ventana de 180 s ya se capturó. No repetir la grabación para analizarla.
En un entorno Humble aislado con el workspace compilado y cargado, desde la
raíz del repo, usar el SQLite cerrado en solo lectura y una salida privada.
El directorio de salida debe existir. Conservar el NPZ con los mismos permisos
que la captura porque contiene la trayectoria. No subir ninguno de los dos.

```bash
umask 077
python3 -B tools/rs16_validation/paired_patrol.py /datos/bag_0.db3 /privado/patrol.npz
python3 -B tools/rs16_validation/patrol_metrics.py /privado/patrol.npz > /privado/metrics.json
# Solo para la grabación de referencia de las 22:33
python3 -B tools/rs16_validation/test_validation.py /privado/metrics.json
```

Los tiempos `*_ms`, `*_age` y `*_cpu` se expresan en milisegundos. Los
percentiles se dan como mediana, p95, p99 y máximo. Las edades incluyen
primero el número de muestras. Los recuentos de zona se ordenan por
`legacy`, `enhanced`, campo emparejado y diferencia de pertenencia entre
perfiles. Son pruebas geométricas sin proyección de frenado.

Estos comandos reproducen las métricas de nubes y scans. La revisión de vídeo,
el análisis de planes y la prueba de la capa de obstáculos son controles
adicionales de esa ventana, documentados en el informe.
