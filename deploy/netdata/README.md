# Netdata en la Jetson

Este directorio conserva el intervalo del colector Docker observado en la
Jetson el 26 de diciembre de 2026. Es una configuración opcional para un
agente Netdata existente. El arranque de SALUS no instala ni reinicia Netdata.

`go.d/docker.conf` consulta el Docker local cada 60 segundos. El estado de
los contenedores puede tardar un ciclo en reflejar cambios y omitir eventos
breves. El intervalo global, la CPU del host y los cgroups son independientes.
El agente necesita acceso autorizado al socket indicado en el archivo.
No se incluyen credenciales ni datos de los volúmenes.

## Estado de campo del 27/12/2026

Con el vehículo detenido se desactivó el módulo Docker en la Jetson.
El volumen persistente de Netdata no tenía archivo local
`/etc/netdata/go.d.conf`. Se creó únicamente con este contenido.

```yaml
modules:
  docker: no
```

Se conservó el perfil de 60 s de `go.d/docker.conf`. Al reiniciar sólo
`netdata_salus`, se dejó de actualizar el inventario y la salud de los
contenedores en `docker_local`. Las muestras históricas pueden seguir
disponibles en la API. Comprobar el avance de los timestamps de CPU, RAM,
red, disco y cgroups, además de la ausencia de las series activas del módulo.
El descubrimiento de contenedores por otros componentes puede continuar.

Para volver a los 60 s en una ventana autorizada, comprobar que
`go.d/docker.conf` sigue coincidiendo con el del repositorio. Retirar sólo
la opción añadida en `go.d.conf`, respetando cualquier otro ajuste posterior.
Si el archivo contiene únicamente el bloque anterior, se puede restaurar
su ausencia original. Reiniciar sólo Netdata y verificar las series activas.

## Instalación opcional del perfil de 60 s en un agente existente

Desde la raíz del repositorio en la Jetson, verificar el contenedor, la
persistencia de /etc/netdata y la configuración previa. Si el archivo ya
coincide, terminar aquí. Si hay personalizaciones, conservar una copia y
revisar las diferencias antes de integrar el intervalo en el trabajo local.

```bash
docker inspect netdata_salus --format '{{range .Mounts}}{{println .Destination .RW}}{{end}}'
docker exec netdata_salus sh -c 'test ! -f /etc/netdata/go.d/docker.conf || sha256sum /etc/netdata/go.d/docker.conf'
sha256sum deploy/netdata/go.d/docker.conf
```

Para un volumen persistente con escritura y sin archivo previo, ejecutar
durante una ventana de mantenimiento de la monitorización. Se interrumpe
brevemente la recogida de métricas. El bloque rechaza sobrescrituras.

```bash
docker exec -i netdata_salus sh -ec '
  f=/etc/netdata/go.d/docker.conf
  mkdir -p /etc/netdata/go.d
  test ! -e "$f" && test ! -L "$f" || exit 1
  set -C
  umask 022
  cat > "$f"
' < deploy/netdata/go.d/docker.conf &&
docker exec netdata_salus cat /etc/netdata/go.d/docker.conf | cmp - deploy/netdata/go.d/docker.conf &&
docker restart netdata_salus
```

En una instalación nueva también se puede montar el archivo en modo de
solo lectura en `/etc/netdata/go.d/docker.conf` al crear el agente.
No hace falta reiniciar Docker ni el servicio del robot.

## Comprobación y reversión

Cuando Netdata haya descubierto los contenedores, consultar los intervalos.
En el equipo de campo se observaron 60, 1 y 1 segundos respectivamente.
El nombre de la primera serie puede variar según la versión del agente.

```bash
curl -fsS http://localhost:19999/api/v1/charts | python3 -c '
import json, sys
charts = json.load(sys.stdin)["charts"]
for key in ("docker_local.images_count", "system.cpu", "cgroup_salus-robot-real-runtime.cpu"):
    print(key, charts.get(key, {}).get("update_every", "sin datos"))
'
```

Para volver atrás, restaurar la copia previa. Si el bloque creó el archivo,
eliminar únicamente ese archivo tras comprobar que su hash sigue coincidiendo
con el instalado. Si se usó un montaje, retirarlo al recrear solo el agente.
Reiniciar únicamente Netdata si se modificó el volumen y comprobar los intervalos.
Conservar las bases de métricas y las demás configuraciones.

## Medición de campo

Con Netdata 2.10.3 y Docker 29.1.3, dos ventanas de diez minutos dieron
62,83 % y 4,83 % de un núcleo para dockerd y containerd sumados, antes y
después de pasar de 1 a 15 s. En dos patrullas de cinco minutos del 26/12,
al pasar de 15 a 60 s, la media pasó de 5,85 % a 1,84 % de un núcleo y
las ráfagas de 20 a 5. Ver [comparación y límites](../../docs/OPTIMIZACIONES_JETSON.md#colector-docker-a-60-s-en-patrulla).
El trabajo de SALUS varió entre ventanas. Repetir la
medición en cada instalación y revisar las alertas de salud de contenedores.
