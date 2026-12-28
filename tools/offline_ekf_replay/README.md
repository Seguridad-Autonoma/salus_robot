# SALUS · Reproducción del EKF global tras una parada

Banco para [#463](https://github.com/Seguridad-Autonoma/salus_robot/issues/463).
Ejecuta la clase Ekf de 15 estados de robot_localization con las entradas del
perfil real protegido. Está excluido de colcon. Trabaja en PC sin nodo, DDS,
actuadores, TF ni escritura en las bolsas.

## Ejecutar en el contenedor Humble

Desde la raíz del repositorio, con el entorno ROS cargado, un directorio
temporal y segmentos SQLite ya cerrados del mismo incidente.

```bash
src=tools/offline_ekf_replay
out=$(mktemp -d)
cmake -S "$src" -B "$out"
cmake --build "$out"
EKF_REPLAY="$out/replay" python3 "$src/check_replay.py" -v

# BAG_DIR contiene únicamente segmentos consecutivos, una copia de cada uno.
python3 "$src/bag_input.py" "$BAG_DIR"/*/*.db3 > "$out/fixed"
python3 "$src/bag_input.py" --delay-ms 100 "$BAG_DIR"/*/*.db3 > "$out/antenna"
for input in fixed antenna; do
  "$out/replay" default 0.06 < "$out/$input" > "$out/$input-base"
  "$out/replay" default 0.002 < "$out/$input" > "$out/$input-trial"
  "$out/replay" dynamic 0.06 < "$out/$input" > "$out/$input-dynamic"
  "$out/replay" rest 0 < "$out/$input" > "$out/$input-rest"
done
```

Cada línea de salida corresponde a una entrada y contiene sello en ns, X e Y
relativas en m, rumbo en rad, varianza en rad², giro en rad/s, velocidad
longitudinal en m/s y varianzas X e Y en m². Conservar privados tanto los
segmentos como las series derivadas. En cada fila P o G medir la diferencia
de rumbo envuelta respecto de la fila anterior, descontando la velocidad
angular media de ambas filas multiplicada por el intervalo. Comparar el
máximo absoluto en los primeros 2,92 s desde la salida de reposo. Separar
toda actualización coincidente con un nuevo rumbo.

## Qué se reproduce

- Filas cronológicas con sello en ns, tipo, valores y triángulo superior
  de la covarianza por filas. V es /odometry/local_global (vx, vy, giro Z),
  P es /localization/gnss_guarded (X, Y), H es /localization/heading_guarded
  (rumbo). La restricción de dos dimensiones usa las siete variables y
  varianzas del adaptador ROS. No se fusiona otra IMU.
- S inicializa desde la primera /odometry/global (X, Y, rumbo, vx, vy, giro).
  Se conserva la covarianza plana de pose. El arranque aproxima la de velocidad
  y omite los términos cruzados no publicados y las aceleraciones. Dejar
  calentamiento antes de medir. No mezclar intervalos separados por reinicios.
- Sin opción de retardo se conservan todas las posiciones ya corregidas.
  Con retardo positivo en ms, G añade el instante de orientación, rumbo
  registrado interpolado y brazo de antena (0,66 m adelante, 0,20 m izquierda).
  Deshace la compensación estimada y la vuelve a aplicar con el rumbo del
  ensayo desde el comienzo del registro. El retardo es una hipótesis.
  Se conservan las decisiones del guard, el curso recibido y la marcha.
  No se simulan el controlador, las colas de ROS ni el desplazamiento físico.
- El segundo argumento es el ruido de proceso de rumbo en rad²/s, finito
  y no negativo. El modo default reproduce el perfil con 0,06. El modo
  dynamic escala todo el bloque de pose según la velocidad. El experimento
  rest cambia solo el ruido del rumbo mientras el giro y ambas velocidades
  protegidas son exactamente cero, con caducidad de 0,5 s. Es una referencia
  de diagnóstico, no un detector de reposo para operación.
- Un tercer argumento opcional fija la varianza inicial del rumbo, positiva
  en rad². Solo tiene efecto al arrancar sin una fila S o H inicial que
  ya contenga su propia covarianza. Para probar arranque en frío alimentar
  V primero, seguido de posiciones y rumbos. Los tests no requieren bolsas.

## Resultado y límites

El 26 y 27 de diciembre de 2026 se compararon el EKF de Humble 3.5.5 en PC
y los registros de campo. Los archivos ekf.cpp y filter_base.cpp de las
versiones 3.5.4 y 3.5.5 coincidieron. En otra prueba se ejecutó el nodo ROS
con el perfil real, reloj simulado, TF desactivado y los tópicos protegidos.
Con posiciones fijas reprodujo picos de 15,90° y 10,18°. Bajaron a 6,39° y
4,53° con ruido de rumbo de 0,002 rad²/s e incertidumbre inicial de 3,29 rad².

Al recalcular el brazo con 100 ms, el pico del núcleo pasó de 15,93° a 2,42°
el 26 y de 10,18° a 1,15° el 27. La opción dinámica por sí sola introdujo
desacuerdos en reposo de hasta 17,5° en esos casos. Bajar el ruido estático
también ralentiza la adquisición con rumbo inicial equivocado. El perfil real
queda intacto. El [ensayo con el guard y navsat_transform](gnss/README.md) amplía esta
comparación. Falta una validación de trayectoria independiente.
