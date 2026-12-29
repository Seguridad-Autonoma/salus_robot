# salus_web

- Responsabilidad: bridge ROS/WebSocket, snapshots y herramientas del operador.
- No contiene: la aplicación Cockpit, lógica de misión ni transporte de video.
- Interfaces previstas: cliente de APIs ROS y protocolo WebSocket versionado.
- Estado: runtime ROS/WebSocket compatible con Cockpit portado en simulación,
  incluyendo lease exclusivo, telemetría compacta/full, zonas, navegación/misiones, control
  manual, waypoints, snapshots y catálogo RTK de sólo lectura. Sesiones,
  rosbag y la selección/edición RTK en caliente siguen diferidos.
- Prueba: `colcon test --packages-select salus_web`.
- Launch parcial:
  `ros2 launch salus_web web_bridge.launch.py ws_port:=8766`.

El bridge publica `robot_pose` dentro de la telemetría web usando posición de
`/gps/fix` y orientación ROS (yaw, grados) de `/odometry/local`. El tópico de
orientación se puede cambiar con `heading_odometry_topic`; si todavía no hay
fix GPS o el cuaternión es inválido, no se fabrica una pose u orientación.
- Smoke integrado: `./tools/run_smoke.sh ./tools/smoke_web_cockpit.sh`.
- `telemetry_profile:=compact` es el default operativo: agrega estado
  reemplazable a 2 Hz, pero mantiene eventos, acks y transiciones inmediatos.
  `full` conserva los deltas de diagnóstico. `/scan_preview` es un
  `LaserScan` reducido y reemplazable. El bridge solo prepara la vista con
  clientes de telemetría conectados. Nav Live recibe sus capturas por solicitud.
  Los clientes comparten la codificación de cada vista LiDAR. El estado del
  mando sigue siendo específico de cada conexión.
- Migración: la intención, superficie compatible y separación obligatoria están
  definidas en
  [web-cockpit-bridge.md](../../docs/migration-evidence/intent/web-cockpit-bridge.md).
  La política compacta está en
  [compact-telemetry-scan-preview.md](../../docs/migration-evidence/intent/compact-telemetry-scan-preview.md).
- `/salus/hardware/gnss_primary/rtk_status` (`GnssRtkStatus`) es la autoridad
  RTK tipada cuando aparece. La proyección `gps_status` conserva por separado
  calidad GNSS, adquisición/frescura RTCM y backend/estado de entrega. El
  string `/gps/rtk_status` queda como fallback de migración y no puede reemplazar
  un estado tipado ya recibido durante la vida del proceso.
  En el perfil real, `rtk_sources_config` recibe la misma configuración privada
  de NTRIP que usa el dueño de adquisición y proyecta exclusivamente `id` y
  `label` como `rtk_sources`; no expone endpoints, credenciales ni rutas.
  Los módulos puros no abren sockets ni acceden a ROS. El transporte y el
  adaptador ROS permanecen separados y la política multi-cliente está fijada
  por el ADR 0005.

## Biblioteca de rutas compartida

`list_routes`, `get_route`, `save_route` y `delete_route` administran definiciones
compartidas sin adquirir el lease de conducción. `routes_changed` notifica las
actualizaciones a todos los operadores. ID y revisión evitan sobrescrituras
simultáneas. `routes_file` (string, default vacío) selecciona el JSON escribible;
vacío usa `routes.json` junto al archivo de waypoints. En real se monta un
directorio estable en `/ros2_ws/state`, independiente de la caché de imagen.
Contrato, datos, errores y validación en
[shared-robot-route-library.md](../../docs/migration-evidence/intent/shared-robot-route-library.md).

## Camera video recordings (optional)

Set `recordings_config` to a JSON file following `config/recordings.example.json`.
This enables `recordings_status/list/start/stop`; manual changes require the
operator lease. A gateway-owned coordinator polls canonical route/patrol state
and the navigation server’s manual mode independently of Cockpit. It records all
three cameras during manual driving and keeps a 30 s tail after automatic
capture demand ends. Explicit recording intent is persisted independently. Video uses MediaMTX and signed HTTP downloads, never ROS or
WebSocket. Audio absence and actual media playback must be validated before
production activation. See the camera-recordings intent sheet for deployment,
parameters, retention and current evidence. Legacy rosbag/session commands remain
unsupported; these operations are a separate video capability.

## Private download interface during startup

The recording worker checks free space before scanning the video archive.
With at least 20 GiB free, disk maintenance skips directory enumeration.
Below that threshold the existing cleanup protects each camera's newest
segment, files modified within 120 seconds and symlinks. Cockpit still
checks for recent nonempty video when reporting recording status.

The optional recording download proxy retries an unavailable private bind address
at the existing two-second worker cadence. Gateway/WebSocket startup continues
while that interface is absent; no wildcard bind or navigation wait is introduced.
Other initial bind failures still raise. Closing stops retries and any recovered
proxy. See `docs/migration-evidence/web-recording-bind-recovery-20261111.md` for
stationary deployment evidence and rollback.

## Historial operativo

El historial registra cambios de control, patrullas, detenciones e incidentes
en SQLite cuando `history_path` apunta a una ruta escribible. Cockpit consulta
`history_list` y `history_patrol` sin adquirir control. El identificador estable
de la instancia se configura con `history_robot` (por defecto `salus`).
Ver [señales, tiempos y contrato](../../docs/migration-evidence/intent/operational-history.md).

### Activación de parada remota en simulación

`enable_remote_stop` es un parámetro booleano de arranque, deshabilitado
por defecto. La simulación integrada lo habilita y el mensaje `state`
lo anuncia como `remote_stop_enabled`. Indica configuración del puente.
La disponibilidad del servicio se comprueba al recibir una solicitud.

`{"op":"activate_remote_stop","client_req_id":"stop-1"}` solicita la parada
al servicio ROS `/salus_controller/activate_remote_stop` (tipo
`std_srvs/srv/Trigger`, QoS de servicios por defecto). La activación se
admite desde una conexión normal con independencia de la sesión de mando.
Las conexiones `nav-live` conservan el acceso de solo lectura. Un
`ack` con `ok: true` indica que el controlador aceptó la solicitud.
Para confirmar la detención se requiere telemetría del vehículo.


Después del enclavamiento, el puente solicita cancelar patrulla, ruta
y objetivo Nav2 y desactivar el modo manual. La cancelación sigue en
segundo plano y emite `remote_stop_cancellation` con `status`
(`completed` o `failed`) y `cancellation_failures`. El mensaje
`state` incluye `remote_stop_cancellation` con el último resultado o
`status: pending` mientras la cancelación sigue en curso.

`state.remote_stop_status` indica `idle`, `stopping`, `braking`,
`stopped`, `unknown`, `rearm_available` o `cancel_failed`. Con el mando adquirido y la parada confirmada,
`{"op":"rearm_remote_stop","client_req_id":"rearm-1"}` vuelve a consultar
la navegación antes de pedir al controlador que libere la parada.

Con `enable_remote_link_resume` se publica `state.remote_link_status`
(`idle`, `paused`, `resume_available` o `resuming`). La operación
`resume_remote_link` solo admite al dueño de la sesión de mando y
requiere el monitor, el servidor Nav2 y los ejecutores de ruta y patrulla.

### Diagnóstico de localización de solo lectura

El puente escucha /localization/gnss_guard/status (DiagnosticArray, reliable,
profundidad 10). En state y nav_telemetry, gnss_guard contiene state,
route_ready, pause_latched y reverse_pending cuando el guard está activo
y el informe tiene como máximo 0,5 s de antigüedad. Sin informe aplicable
el campo se omite o se envía null. El temporizador de telemetría borra el
último valor tras 0,5 s sin datos, también si se detiene el reloj simulado.
Los cambios se publican de inmediato. El ejecutor de rutas conserva la
decisión de admitir o rechazar una misión.

El campo gnss_guard también incluye heading_confirmed, rtk_float y
visual_course_deg (grados ENU o null). El último solo orienta el marcador en
manual con FLOAT. La pose conserva el yaw del EKF, que requiere confirmación
para mostrarse como fiable. Ningún campo visual concede autorización.

Con historial habilitado, los eventos `GNSS_FLOAT_*` de diagnósticos vigentes
del guard activo quedan asociados a la patrulla en curso. El puente registra
también cambios que no alteran la proyección visual. [Guía de auditoría](../../docs/migration-evidence/intent/float-navigation.md).
En FLOAT, `heading_confirmed` exige además admisión de FLOAT y `route_ready`.

## Medición local de telemetría y LiDAR

Con ROS Humble y el workspace compilado, ejecutar desde la raíz del
repositorio dentro del contenedor de desarrollo.

```bash
source install/setup.bash
python3 tools/benchmark_web_bridge.py
```

El ensayo usa un reloj simulado y no abre conexiones. Reproduce 3000 cambios
de estado con transiciones de E-stop sintéticas y mide por separado la
proyección de un barrido de 720 rayos. Informa la mediana de cinco corridas en
microsegundos de CPU por entrada, el número de salidas y un hash de los
mensajes JSON. Para comparar revisiones, usar el mismo script con ambos
entornos y verificar primero que los hashes coinciden. El resultado excluye
el transporte ROS, el envío por WebSocket y el resto del nodo.

### Avisos de grabación de incidentes

`incident_recording` es booleano, sin unidad, desactivado por defecto.
Los perfiles real y simulado pasan al puente el mismo valor que habilita
el grabador. Sólo al activarse escucha `/salus/incident/write_progress`
(`std_msgs/msg/Bool`, fiable, volátil, profundidad 1). El reloj monotónico
se revisa cada segundo, incluso si el reloj simulado se detiene. Tras 10 s
iniciales sin escritura, 5 s sin progreso posterior o un fallo explícito,
se emite `INCIDENT_WRITE_STALLED`. Sólo una escritura confirmada permite
`INCIDENT_WRITE_RESUMED`. El silencio también puede ser falta de entradas
o desconexión DDS. El puente vigila toda la sesión, incluidas las patrullas.

Cockpit recibe un `nav_event` por transición con `event.level`, `text`,
`timestamp` en milisegundos Unix y `code`. Telemetría muestra la alerta
de error y el evento de recuperación. `state.alerts` incluye el fallo
vigente al reconectar. Si hay historial se registran ambas transiciones.
No depende de abrir una sesión de control ni modifica la misión.

En el diagnóstico de rumbo, `gnss_guard.visual_propagated` distingue el
curso manual prolongado con IMU y odometría tras 0,6 s sin renovar el curso
FLOAT. Es falso sin referencia visual. No modifica `route_ready`.

Nav Live admite get_nav_snapshot con format=layers-v1. Ver [contrato y vigencia](../../docs/decisions/0021-nav-live.md).
