# salus_interfaces

- Responsabilidad: contratos ROS compartidos.
- No contiene: nodos, launches, lógica ni contratos legacy automáticos.
- Interfaces actuales: control/batería, arbitraje y navegación punto a punto:
  `MeasurementMetadata`, `TractionMeasurement`, `SteeringMeasurement`,
  `VehicleCommand`, `CapabilityState`, `SystemCapabilities`, `NavTelemetry`,
  `NavEvent`, `BrakeNav`, `SetManualMode`, `GetNavState`,
  `SetNavGoalLL`, `CancelNavGoal`, `SetRouteMissionLL`, `CancelRouteMission`,
  `GetRouteMissionState`, `SetPatrolMissionLL`, `CancelPatrolMission`,
  `GetPatrolMissionState`, `RequestReturnHome`, `SetNavigationProfile`,
  `SetZonesGeoJson`, `GetZonesState` y
  `PathHealth`, `NavSnapshotLayers`, `GetNavSnapshot`, `CameraPan`,
  `CameraStatus`, `CameraPtz`, `CameraPreset`, `CameraSavePreset` y
  `CameraPtzState`, `CameraFeatures` (más el `Trigger` estándar de zoom).
- `PathHealth` es un contrato interno de runtime: explica si Nav2 conserva,
  recalcula o detiene temporalmente un path; no es una API de Cockpit.
- `SetNavGoalLL.dispatch_deadline_steady_ns` limita el despacho de la
  meta en el reloj monotónico compartido por los nodos del mismo host.
  Cero conserva el comportamiento anterior. Ver
  [ADR 0018](../../docs/decisions/0018-route-retry-goal-dispatch-deadline.md).
- `SetRouteMissionLL.auto_yaw_policy` es aditivo: vacío conserva la política
  anterior de yaw automático; `route_tangent` usa la bisectriz en checkpoints
  interiores. Los yaws finitos proporcionados por el operador prevalecen.
- `EvaluatePathHealth` usa los contextos `ACTIVE`, `CANDIDATE`, `RESET` y `PROBE` y
  evita inferir la intención a partir del orden de llamadas del BT.
- `GetNavSnapshot` conserva la petición vacía y la respuesta PNG del contrato
  legacy. `NavSnapshotLayers` indica qué información se dibujó realmente; no
  solicita capas ni representa su mera recepción.
- Estado: los contratos listados conservan nombres, campos y constantes del
  sistema anterior bajo el namespace nuevo `salus_interfaces`.
- Las tres interfaces de medición son el primer contrato deliberadamente
  nuevo: separan hechos físicos, conversiones, odometría y localización según
  ADR 0008. Incorporarlas no activa adaptadores ni actuadores.
- `VehicleCommand` es la frontera canónica de salida a nivel vehículo. Envuelve
  `ackermann_msgs/AckermannDrive` para velocidad, aceleración, jerk, ángulo
  virtual Ackermann y velocidad de dirección, y añade habilitación, E-stop,
  freno normalizado, fuente y vigencia atómica. No contiene porcentajes del
  ESP32 ni activa todavía ningún backend.
- `SystemCapabilities` declara atómicamente el perfil efectivo y publica en
  `/system/capabilities` con reliable/transient-local/depth 1. El productor es
  el adaptador de perfil de `salus_hardware`; `salus_web` y herramientas de
  diagnóstico son consumidores. `ENABLED_BY_PROFILE` no equivale a salud
  comprobada y una avería nunca selecciona automáticamente otro perfil.
- `RtcmFrame` transporta un frame RTCM ya validado con timestamp, fuente lógica
  y secuencia local. Su `data` no debe replicarse en estados, diagnósticos ni
  logs.
- `GnssRtkStatus` separa la calidad GNSS de adquisición, antigüedad y entrega
  de correcciones. La calidad se deriva exclusivamente de telemetría del
  receptor: RTCM reciente nunca implica por sí solo `RTK_FLOAT` ni
  `RTK_FIXED`. `source_id` y `status_detail` no pueden contener credenciales,
  rutas de configuración ni payloads RTCM; `DIRECT_USB` es un backend declarado
  por contrato y no implica que exista un driver.
- Prueba: `colcon test --packages-select salus_interfaces`.
- Migración: el resto de los contratos continúa pendiente y se incorporará por
  corte funcional.


`SetNavGoalLL.optional_prefix` y `CheckRouteGuides` permiten revisar las guías
iniciales sin alterar el crédito de misión. El campo de respuesta
`approach_blocked` permite terminar reintentos de planificación sin conceder
una omisión ni modificar `skip_count`. Actualizar consumidores junto con
los contratos según [ADR 0019](../../docs/decisions/0019-polo-navigation-contract.md).

### Permiso para el salteo anticipado

`WaypointBypassPermit` se publica en `/route_executor/bypass_permit` durante
una retención solicitada mediante `/nav_command_server/hold_for_early_bypass`
(std_srvs/Trigger). La respuesta identifica una única retención. El permiso
no ordena movimiento. Solo es positivo si coincide el identificador, el motivo
está vacío y ambos relojes conservan vigencia. Caduca en 100 ms como máximo
y puede vencer antes por antigüedad de los datos. Los demás reinicios
conservan sus comprobaciones. Compilar juntos interfaz y consumidores.
