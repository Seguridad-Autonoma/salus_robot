# AGENTS

## Project status

- Project: `salus_robot`, clean-room successor to `ROS2_SALUS`.
- ROS distribution: Humble on Ubuntu 22.04.
- Current milestone: the integrated simulation includes control, localization,
  3D LiDAR, safety, Nav2, routes, patrol/HOME, Cockpit and simulated PTZ.
- Hardware adapters and final `sim.launch.py` / `real.launch.py` remain pending.
- Never claim hardware parity without bank, bag or robot evidence.

## Sources of truth

1. Public ROS contracts: `src/salus_interfaces`.
2. Runtime composition: `src/salus_bringup/launch`.
3. Ownership and dependency rules: `docs/package-map.yaml`.
4. Architectural decisions: `docs/decisions/`.
5. Migration status and evidence: `docs/migration-status.yaml`.

The old `ROS2_SALUS`, `cockpit`, and firmware repositories are external
references. Do not edit them from work scoped to this repository. Do not copy
legacy code unless the migration map classifies it and an ADR records any
architectural compromise.

## Iteraciones de prueba

Para una prueba puntual, revisar rama y cambios locales, conservar el trabajo
ajeno y verificar solo lo afectado. Si se pide un push a una rama de prueba,
revisar el diff y los commits a publicar, informar qué se probó y subir sin
esperar al CI. No exigir issue nuevo, PR ni suite completa para cada intento.
Mantener el seguimiento del trabajo acordado y los controles de integración.

Un pedido explícito cubre la operación indicada. Reutilizar los datos vigentes
de la sesión para el mismo equipo y alcance. Si falta información, preguntar
una sola vez por los puntos pendientes. Distinguir push, preparación en
staging, activación y flasheo. Ninguno autoriza movimiento.

Para parches puntuales seguir la sección de pruebas rápidas de la
[guía de desarrollo](docs/agent-development-workflow.md). La definición de
terminado y la validación completa se aplican al integrar. En la Jetson usar
`tools/prepare_real_runtime.sh` en staging independiente y conservar el
servicio activo hasta que se solicite activar la versión.

## Required workflow

Read [`docs/agent-development-workflow.md`](docs/agent-development-workflow.md)
before generating code. It is the source of truth for historical
characterization, pure-domain design, branch/PR handling, SOL/Terra handoffs,
tests, CI diagnosis and merge criteria.

For migration work:

1. Investigate the relevant legacy commits, tests and current runtime first.
2. Write or update an intent sheet under `docs/migration-evidence/intent/`.
3. Preserve public contracts unless an ADR approves a compatibility plan.
4. Implement pure policies/state machines before thin ROS adapters.
5. Add characterization tests before changing behavior.
6. Work on one `agent/*` branch and one bounded PR at a time.
7. Do not merge until local evidence and all required CI jobs are green.

## Repository rules

- Every ROS package starts with `salus_` and has one subsystem owner.
- Shared message/service/action definitions belong only in `salus_interfaces`.
- Complete real/sim compositions belong only in `salus_bringup`.
- Subsystem packages may expose partial launches for isolated tests.
- Hardware-specific code cannot be imported by simulation or core algorithms.
- Keep real and simulated backends behind the same documented contract.
- Do not vendor third-party sources under `src`; pin them in `dependencies.repos`.
- New parameters need type, default, unit, valid range, and operational meaning.
- New topics/services/actions need producer, consumer, type, QoS, and lifecycle.
- Avoid absolute host paths and hidden environment assumptions.

## Commands

```bash
./tools/up.sh
./tools/build.sh
./tools/test.sh
./tools/smoke_control_sim.sh
./tools/smoke_motion_sim.sh
./tools/smoke_localization_sim.sh
./tools/smoke_safety_sim.sh
./tools/smoke_navigation_core_sim.sh
./tools/smoke_navigation_zones_sim.sh
./tools/smoke_route_executor_sim.sh
./tools/smoke_patrol_battery_sim.sh
./tools/smoke_navigation_snapshot.sh
./tools/smoke_web_cockpit.sh
./tools/smoke_integration_sim.sh
./tools/sim.sh
./tools/cmd_vel_sim.sh straight
./tools/nav_eval.sh isolation artifacts/evaluations/isolation
./tools/nav_eval.sh matrix src/salus_evaluation/config/matrices/<matrix>.yaml artifacts/evaluations/matrix --jobs N
./tools/shell.sh
```

Para experimentos o tuning de navegación, leer primero
[`src/salus_evaluation/README.md`](src/salus_evaluation/README.md). Allí está la
guía de uso de `nav_eval.sh`, sus matrices y la evaluación paralela.

Run focused package tests while iterating, then the full repository validation.
Do not run a real launch against hardware without an explicit operator request
and an accessible E-stop.

## Jetson builds and deployment

- Prefer incremental staging builds with `tools/prepare_real_runtime.sh`.
  Reuse the compatible image, dependencies and prepared workspace. Check the
  deployed commit, checkout cleanliness and cache compatibility first. Keep
  staging separate from the active runtime. If it holds the only compatible
  workspace, copy or snapshot it before building. Use a clean build when
  the cache is incompatible or there is evidence it needs invalidation.
- Run Jetson builds in the background with a persistent log. Report the
  target commit, log path, cache reuse and latest observed status. Check once
  on request. Wait through completion only when the operator asks.
- Before restarting, verify the build succeeded for the target commit and
  preserve the deployed field changes, configuration and persistent data.
  Follow the real-hardware instructions above and verify the service after
  restarting. A documentation-only commit needs no rebuild or service
  restart on the Jetson.

## GitHub CI waiting

- After opening or updating a PR, check CI status once. If checks are
  pending, report the run link and end the turn.
- If the operator asks to wait for CI or merge when it passes, wait quietly
  and report the result. Fetch details or logs only to diagnose failed
  checks. Avoid repeated status output while checks are pending.

## Definition of done

- package README and `docs/package-map.yaml` agree;
- build and tests pass in the Humble container;
- public contracts and runtime wiring are documented;
- real/sim behavior and failure modes have tests;
- migration status and relevant ADRs are updated.
- the PR records intent, scope, evidence, limitations and hardware status;
- `ci-gate` and all selected build and smoke jobs are green according to
  [the CI selection rules](docs/ci-change-aware.md).

## Issues y tablero de SALUS

Usar el único [Project SALUS · Desarrollo y validación](https://github.com/orgs/Seguridad-Autonoma/projects/1)
de `Seguridad-Autonoma` para coordinar los repositorios. El tablero indica
prioridades y estado. El issue conserva el alcance, las decisiones y la evidencia.

1. **Al retomar trabajo**, consultar la tarjeta, el issue, los comentarios y los
   PR vinculados. Buscar por síntoma en la organización antes de crear otro.
   Los cierres administrativos del 21/12/2026 conservan antecedentes. Seguir
   sus enlaces al issue vigente. No asumir que el fallo se resolvió.
2. **Al registrar trabajo acordado**, usar el repositorio dueño del cambio
   (`salus_robot` para ROS, `ESP32_SALUS` para firmware clásico, `cockpit` para UI).
   Crear tareas separadas y enlazadas si tienen entregas independientes.
   Usar `[P1] Área · Resultado esperado`, contexto, criterios verificables y
   antecedentes. Añadir el issue al Project y verificar que aparece una sola vez.
   Las consultas puntuales y las ideas sin alcance no requieren tarjeta.
3. **Al avanzar**, mover la tarjeta según el estado real. Vincular el PR con
   `Refs Seguridad-Autonoma/repositorio#número` si quedan pruebas pendientes.
   Evitar el cierre automático al fusionar en esos casos. Registrar bloqueos,
   dependencia y próximo paso en el issue.
4. **Al entregar**, distinguir cambios locales, integración, despliegue y
   validación. Anotar versión, pruebas, resultado y limitaciones sin secretos.
   Cerrar y comprobar **Terminado** solo cuando se cumplan los criterios.
   Si se consolida o descarta una tarea, documentar el motivo y el destino.
   Informar al operador el enlace, estado y siguiente paso.

**Estados** · Pendientes → Próximos → En desarrollo → En validación → Terminado.
Pendientes incluye trabajo pospuesto. Próximos reúne lo seleccionado. Usar
En desarrollo durante la investigación o implementación y En validación cuando
falten comprobaciones de software, banco, simulación o campo.

**Prioridad** · P0 compromete la seguridad o impide operar. P1 impide completar
una patrulla correctamente. P2 mejora funcionamiento, rendimiento o estabilidad.
P3 corresponde a mejoras futuras u opcionales.

Respetar el alcance autorizado. Una tarjeta no habilita despliegues, movimiento
ni pruebas reales. En consultas de solo lectura no modificar GitHub. Si falta
acceso al Project, avanzar en lo permitido e informar qué quedó sin sincronizar.
