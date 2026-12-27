# RS16 · Patrulla del 26/12/2026 a las 22:33 (UTC−3)

**Mantendría el perfil actual sin ajustar umbrales.** En esta muestra no
identifiqué una frenada exclusiva de `enhanced`. Tampoco se observó una
reducción de marcas residuales al girar. La primera detención merece atención
por la diferencia entre la duración de la alerta y la recuperación de la ruta.

## Datos y alcance

- Servicio activo en `96f1ae3` con `enhanced`, mismo proceso y cero reinicios
  al terminar. Solo grabación pasiva. El grabador consumía aproximadamente
  el 20 % de un núcleo y 70 MiB de memoria residente en una lectura puntual.
- 180 s solicitados, 178,07 s de mensajes tras el descubrimiento, 37.728
  mensajes, 1.598 nubes XYZIRT, 1.752 scans limpios, 158 mapas locales y
  305 globales. Aproximadamente 233 m por odometría y 168 nubes en giro
  de al menos 10°/s. SQLite verificado. Datos y vídeo privados.
- 1.571 pares por sello exacto. En la grabación faltan las nubes de 181 scans
  limpios y el scan limpio de 27 nubes. Hubo 81 intervalos entre nubes y 28
  entre scans limpios mayores de 150 ms. Esto limita la reconstrucción.
  No permite localizar la pérdida en el sensor, DDS o el grabador.
- La comparación usa los mismos XYZ, TF estática capturada (avance 0,92 m),
  clasificador nativo, proyección equivalente en NumPy y limpieza.
  `legacy` omite tiempos y anillos. `enhanced` procesa TF en orden de
  recepción y usa evidencia de anillos del mismo barrido. Se compensaron
  437 nubes por completo y 1.065 parcialmente. Hubo 50 casos sin movimiento,
  41 con huecos de TF y 5 con cobertura insuficiente.
- Control frente al robot con tolerancia de 1 mm en todos los sectores.
  Coinciden 1.467 de 1.571 scans completos y 314.714 de 326.706 sectores con
  retorno en alguna salida. El orden de callbacks y la proyección pueden
  diferir. Se comparan los filtros sobre una captura común, sin repetir los
  drivers ni el control del vehículo en lazo cerrado.

## Frenadas y liberación

Tiempos en segundos desde el sello de la primera nube. Duración desde la
recepción de la orden de seguridad al 100 % en `/cmd_vel_final` hasta la
primera sin freno. Se contrastó con la velocidad en `/controller/drive_telemetry`.

| Inicio | Orden | Telemetría | Evidencia |
| --- | --- | --- | --- |
| +6,587 | 7,961 s | Detención | Ambos perfiles reproducen la alerta de separación, coste 146 en la tercera muestra. |
| +25,419 | 4,339 s | Detención | Punto de ruta ocupado, maniobra de desvío y punto omitido. Se ve un camión a la derecha. No se reconstruyó la decisión de ocupación con el otro perfil. |
| +46,520 | 0,402 s | Reducción | Ambos reproducen la alerta con coste 111. |
| +119,282 | 0,718 s | Reducción | Ambos dan coste 111 al inicio. Cambia la muestra del plan, 13 frente a 16. Faltan nubes para la última reevaluación. |

Se reprodujeron los seis avisos de separación con el plan activo, la pose
aproximada por el error transversal registrado y el mapa global publicado más
cercano al sello inferido (3–36 ms). Para comparar los perfiles se reconstruyó
por separado una cuadrícula reducida con un solo barrido e inflación de campo.
No hubo eventos de colisión predicha del controlador ni activación del indicador
de parada por colisión en las 861 muestras de telemetría.

- Los tres grupos históricos a la izquierda no reaparecieron en los 1.752
  scans limpios. Hubo dos barridos cercanos a la derecha a +7,799 y +7,900 s,
  ya con freno solicitado. Ambos perfiles los detectaron y dejaron de verlos
  a +8,002 s. En el primero aparecen dos sectores en `legacy` y tres en
  `enhanced`. Solo el segundo perfil alcanza ahí el umbral geométrico interior
  de reducción. Ninguno alcanza tres puntos en el rectángulo de aproximación.
- Antes del primer freno, ambos detectan retornos intermitentes a +5,501,
  +5,701 y +5,900 s, ausentes en los barridos intermedios. En el último,
  cuatro puntos del anillo 13 a unos 0,67 m de altura producen dos sectores
  (166 y 167), cerca de x = 2,25 m, y = −0,27 m. Sobreviven incluso sin
  recuperación por anillos. Retirar solo esos sectores en la copia reduce
  el coste de 146 a 0 en ambos perfiles. El siguiente barrido (+6,001 s)
  ya da paso. El vídeo frontal no permite identificar el objeto ni confirmar
  sincronía óptica. No se puede clasificar como ruido.
- Manteniendo fijos el plan y la pose de la primera alerta, el mapa global
  publicado a +6,152 s da coste 146 y el de +6,579 s ya da paso con coste 55.
  La orden persiste hasta +14,548 s con espera y reintento de ruta. Esa
  diferencia no implica que el LiDAR mantuviera una marca durante ocho segundos.

## Giros y coste

| Métrica | legacy | enhanced |
| --- | ---: | ---: |
| Distancia al retorno vecino en giro, mediana | 4,32 cm | 4,34 cm |
| Distancia al retorno vecino en giro, p95 | 22,75 cm | 23,46 cm |
| Celdas sin apoyo a 15 cm en giro, fase 0 | 19,60 % | 20,19 % |
| Misma medida, fase +100 ms | 19,89 % | 20,62 % |
| CPU por nube en PC, mediana | 1,90 ms | 2,86 ms |
| CPU por nube en PC, p95 | 3,17 ms | 4,97 ms |

Repetibilidad en odometría sobre 19.675 sectores comunes de 146 barridos
con vecinos a 70–130 ms. Se toma el vecino más próximo entre el anterior y
el posterior, hasta 15 m, con diferencias entre perfiles de hasta 50 cm
en los sectores comparados. No se dispone de una referencia de objetos reales.

Control adicional con ObstacleLayer de Nav2 aislada, ventana móvil de
30 m a 10 cm, sin inflación, zonas prohibidas ni borrado de huella.
A 5 Hz se toma el último barrido emparejado según recepción del scan limpio.
Se cuentan observaciones repetidas de celdas letales a menos de 10 m y ±80°
sin retorno cercano de ninguno de los perfiles en cinco barridos consecutivos
(±2). En 64 y 67 actualizaciones en giro, repetir con el scan real dio
20,23 % y 20,63 %. A 25 cm también sube ligeramente la fracción en ambos
desfases al pasar de legacy a enhanced. Oclusiones y objetos móviles pueden
contribuir. Esta métrica no cuenta obstáculos fantasma confirmados.

CPU del hilo de cálculo con orden alternado en PC, sin transporte ni conversión
común, unos 1,04 ms adicionales de media. En la Jetson, la diferencia entre
recepciones del grabador para nube y scan limpio fue de 40,7 ms de mediana y
74,9 ms p95. Incluye colas y entrega. Solo se ejecutó enhanced en el robot.
No hay una medida comparativa de latencia ni CPU de los dos perfiles en la Jetson.
