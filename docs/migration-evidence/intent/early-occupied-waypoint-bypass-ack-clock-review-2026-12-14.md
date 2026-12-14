# Revisión del ACK de preferencia y relojes

Fecha: 2026-12-14. Rama `agent/early-occupied-waypoint-bypass`, HEAD
`aee6194019c6032a714f5c5ba2a4c6bd25080708` más los cambios locales revisados.
Pruebas solo en Docker/Gazebo; no se conectó al Rover ni al servicio real.

## Semántica del timeout

`ROUTE_PREFERENCE_ACK_TIMEOUT` usa `_steady_now()`, que devuelve
`time.monotonic()`. No usa el reloj ROS ni `/clock`. `_tick_preference_dispatch`
pausa después de 1,5 s monotónicos si la preferencia publicada no recibió un ACK
que coincida con los puntos y el sello de publicación. La vista de entrada
adelantada también mide su espera de referencia con `_steady_now()` y mantiene
el mismo límite; no se desactivó el ACK ni se relajó esa comprobación.

## Lectura de los logs previos

El archivo `/tmp/salus-polo-ack-audit.nszLOTBw/ack.log` registra el evento de
preview en ROS 43,752 s, la primera ruta de preferencia para el sucesor en ROS
44,154 s y la pausa por `ROUTE_PREFERENCE_ACK_TIMEOUT` en ROS 45,702 s. El
auditor adjunto registra tiempos de pared. Entre la primera publicación de la
referencia del sucesor y la pausa pasaron 1,548 s ROS y 1,550 s de pared. En esa
ventana ambos relojes avanzaron prácticamente a la par. La diferencia aparente
de 1,95 s entre el evento inicial del preview y la pausa incluye unos 0,40 s
entre el evento inicial y la publicación de esa referencia; ese tiempo previo
no forma parte del plazo de espera de ACK que se reinicia al elegir la
referencia.

El resultado es coherente con un límite monotónico de 1,5 s, más el intervalo
de publicación/observación del evento. Ese registro muestra un ACK que no llegó
a coincidir con la referencia candidata y el nodo pausó la misión. El directorio
no conserva el binario ni el hash del ejecutor cargado; por eso este episodio
queda como diagnóstico de una espera sin ACK, no como evidencia de una regresión
del cambio actual ni como prueba de aceptación funcional.

## Repetición corregida con ACK

En `/tmp/salus-polo.JgQgKKFj/invalidation_audit.log`, los eventos usan el sello
ROS y el auditor conserva además tiempo de pared. Durante la restauración del
checkpoint, el ACK y el despacho del sucesor provisional se registraron ambos
en ROS 49,257 s; el evento reportó `waited_s=0,087`. El ACK y despacho del tramo
restaurado `[1,2]` se registraron en ROS 50,280 s, con `waited_s=0,111`. En
ambos casos el código recibió un ACK coincidente y despachó; no apareció
`ROUTE_PREFERENCE_ACK_TIMEOUT`. La identidad del código de esa corrida está
registrada en el informe de invalidación: SHA-256
`f9e54f40b2c32e514bdf57625652abdbd10d96ad4592c7a4d73da4cf406f0be0`.

Los valores `waited_s` son la medición monotónica del nodo. Los sellos ROS de
`ROUTE_PREFERENCE_APPLIED` y `ROUTE_CHUNK_DISPATCHED` no revelan por sí solos el
instante monotónico en que se publicó la preferencia; sirven para correlacionar
la secuencia, no para restar relojes distintos. El informe no convierte esos
valores en una medida ROS ficticia.

## Corrida fresca: parámetros y procedencia

Se inició otro contenedor desde este worktree, montado de solo lectura, con
imagen `salus-robot:humble-dev` y `--network none`. El build terminó con 14
paquetes. Dentro del mismo contenedor, `ros2 param get /route_executor`
devolvió `True` para:

- `early_occupied_bypass`;
- `experimental_waypoint_occupancy_evidence`;
- `require_route_preference_ack`.

El SHA-256 del ejecutor cargado fue
`f9e54f40b2c32e514bdf57625652abdbd10d96ad4592c7a4d73da4cf406f0be0`. Al tomar
la consulta, `/clock` marcaba ROS 14,013 s mientras la simulación aún
inicializaba. El contenedor se detuvo y eliminó inmediatamente después de la
consulta. Las salidas se guardaron en `/tmp/salus-polo.oQ08Sm9E/`.

Esta repetición confirma los parámetros y la procedencia del código cargado;
no se usa como una corrida de ruta ni como prueba del comportamiento de ACK.
