# #438 · Distinguir publicación y recepción tardía de odometría

El [episodio del 26/12](https://github.com/Seguridad-Autonoma/salus_robot/issues/438)
dejó una muestra de 278,026 ms en la decisión. El grabador recibió esa misma
muestra después de la decisión. Los tiempos de la bolsa no identifican la hora
a la que navegación recibió la muestra siguiente.

Con horizonte real, en un exceso de edad se agregan los siguientes tiempos al
aviso ROLLING_ODOM_STOP. ROLLING_ODOM_NEXT conserva la siguiente muestra
tomada por el receptor y enlaza su decision_ns con ros_ns. El temporizador
existente de telemetría escribe ese dato fuera del hilo de recepción.
Se conserva un caso pendiente, sin crear una cola de observaciones. Puede
haber varios avisos para una retención larga y solo una muestra posterior.
La ausencia de muestras siguientes, el cierre del proceso o la limitación
de frecuencia de los avisos pueden dejar registros sin pareja.

| Campo en ns | Significado |
|---|---|
| stamp_ns | Sello de la odometría que usó navegación |
| dds_ns | Publicación según el middleware, cero si no está disponible |
| entry_ns | Entrada a la función C++ tras tomar la muestra, antes de adquirir el GIL, o retorno de take_message en Python |
| callback_ns | Entrada al callback Python que guarda la odometría |
| ros_ns | Decisión que compara la edad con 250 ms |

Correlacionar solo con reloj de sistema común, sin saltos, y marcas válidas.
La diferencia entre sello y publicación incluye edad previa al filtro.
El tramo entre DDS y entrada incluye transporte y espera de ejecución.
En Python también incluye la conversión de la muestra. El tramo entre
entrada C++ y callback incluye adquisición del GIL y deserialización.
La diferencia entre callback y decisión es el tiempo de conservación de la
muestra anterior, no una medida directa de espera de CPU.

En la siguiente muestra, si dds_ns precede a la decisión y entry_ns es
posterior, el dato ya se había publicado. Si entry_ns precede a la decisión
y callback_ns es posterior, examinar el despacho a Python. Si la publicación
es posterior, buscar un testigo independiente antes de concluir que faltó
producción. La profundidad 1 puede reemplazar muestras intermedias.
Comparar también stamp_ns con la decisión para saber si la muestra posterior
habría sido suficientemente fresca.

## Regresión

En Humble con red aislada, ejecutar test/test_odom_timing.py del paquete
salus_navigation. La prueba intercepta la salida y demora la publicación
o la toma de una muestra en sendos ensayos con Python y el híbrido real.
Verifica el freno al 100 %, la identidad de la primera muestra siguiente,
la ausencia de avance espontáneo y el orden de tiempos. En los cuatro
casos del banco se midieron edades de 278 a 280 ms. Son tiempos del ensayo,
no una reconstrucción de la carga del vehículo. Sin cambios en el umbral,
en la frecuencia del supervisor o en la profundidad de recepción.
