# Smoke scenario registry

`tools/smoke_scenarios.json` is the authoritative inventory for SALUS smoke scenarios.

Each entry records the stable scenario id, executable script, family, effective CI/nightly hard-timeout budgets, PR/FULL/main/nightly participation, nightly repetition metadata, ownership tags, and scenario-specific environment when applicable.

Consumers should read the registry through `tools/smoke_registry.py` rather than maintaining another scenario list. The change-aware PR selector derives its scenario ids from this registry, and the current nightly reliability runner derives its ordered scenario list and default repetition count from it.

PR y push a `main` comparten el fast gate determinista definido por
`participation.pr` y `participation.main`. Los escenarios pesados conservan
`participation.full` para ejecuciones manuales completas y su participación
nightly independiente.

Registry validation is part of the fast classifier tests. It verifies that registered scripts exist, selector-owned ids are registered, PR workflow smoke scripts match the PR registry, and nightly execution is registry-driven.

## PR/main matrix execution

El fast gate de PR/main está compuesto exactamente por `control`,
`localization_canonical`, `sensor_selection`, `safety`, `integration` y
`navigation_canonical`. Los escenarios desplazados siguen registrados y se
incluyen en el contexto `full` cuando `participation.full` está habilitado.

PR and main run up to two groups in parallel. Each group builds once and
executes its assigned scenarios sequentially with fail-fast disabled.
The manual full workflow retains one job per scenario.

`tools/run_ci_group.py` passes each ID to `tools/run_registered_smoke.py`,
which resolves the script, hard timeout and environment before delegating
to `tools/run_smoke.sh`. The runner records each result in the job summary
and uploads diagnostics under `smoke-<group>-artifacts`. Rerunning a failed
group repeats the group. For isolated reproduction, use the registered
runner with a single ID as described in [CI selection](ci-change-aware.md).

The full `web_cockpit` scenario is intentionally registered but has PR/FULL/main/nightly participation disabled. Evidence from #138 showed that its complete operational composition requires materially more CPU than the standard 4-vCPU GitHub runner can provide while preserving simulation time. It therefore acts as a resource/reliability stress workload rather than a deterministic functional gate.

Registered non-gating scenarios remain runnable without bypassing registry-owned execution metadata:

```bash
python3 tools/run_registered_smoke.py web_cockpit --context manual
```

`manual` uses the scenario's CI hard-timeout and environment metadata but does not require PR participation.

Each runner builds its own workspace. Runners can reuse compiled objects from the main branch through ccache.


## Nightly reliability matrix

Nightly reliability is planned from the same registry instead of a hand-maintained shell list. A lightweight plan job emits one matrix entry per nightly-enabled scenario, including its repetition count, hard-timeout metadata, and derived job budget.

Each `nightly / <id>` job:
- runs on a fresh runner with `fail-fast: false`;
- is limited to three concurrent reliability jobs;
- builds the workspace once for that scenario;
- repeats only that registered scenario;
- writes an incremental per-scenario JSON summary with completed/passed/failed/incomplete repetitions;
- uploads artifacts under a scenario-specific name.

This removes the former single 90-minute runner that owned all nightly repetitions and makes reliability attributable per scenario.


### Nightly hard-timeout budgets

Nightly hard timeouts remain scenario metadata rather than a workflow-wide override. Most current nightly scenarios retain the existing 120-second bound. `sim_operational` and `operational_persistence` use 180 seconds because historical healthy executions can consume roughly 90–130 seconds before cleanup, while the previous 120-second global hard wall produced kills around 133–134 seconds. The larger bound is limited to these heavy compositions and reflects their observed execution envelope; it does not add retries or relax functional assertions.

`routes` uses 250 seconds: its probe owns a 210-second deadline, failed route
cleanup has reached 20 seconds in local reports, and 20 seconds is reserved for
compose/runner staging outside the probe report. `patrol_battery` uses 270
seconds: its probe owns a 220-second deadline, failed patrol cleanup has reached
21 seconds, and the same 20-second staging allowance is rounded up to the next
10-second boundary. Report/diagnostic generation is part of harness cleanup;
GitHub artifact upload happens after the smoke wrapper and is covered by the
per-scenario reliability job timeout. These values preserve the internal probe
deadlines and do not change assertions, participation, or the global runner
timeout.

## Compiled workspace artifact experiment

CI v2 evaluated sharing an exact-SHA compiled `build/` + `install/` artifact between matrix runners instead of rebuilding the ROS workspace independently.

The experiment proved the transfer contract was technically viable:
- artifact size was about 4.36 MB;
- packaging took about 1 second;
- upload took about 7 seconds;
- representative downloads took about 2 seconds;
- restore was below 1 second;
- restored `--symlink-install` workspaces executed successfully in isolated smoke runners.

However, the architecture adds a serial producer barrier: every smoke must wait for the build job to finish before it can start. In the measured FULL runs (#105 run 249, `33315182497`, versus #108 experiment run 251, `33316089133`), approximate runner consumption dropped from 51.7 to 36.1 runner-minutes (about 30% lower), but workflow wall-clock increased from about 4.9 to 6.9 minutes (about 42% slower).

Because CI v2 currently prioritizes shorter developer feedback latency, PR/main CI keeps independent per-runner workspace builds. The exact-SHA artifact approach may be reconsidered later if runner cost becomes more important than wall-clock latency.


## Operational smoke contract ownership

CI v2 keeps the operational scenarios focused on their stated boundaries instead of repeating full functional suites.

Coverage ownership after decomposition:

- `sim_operational`: owns canonical full-system composition only. It launches `sim_operational.launch.py` and uses the operational integration probe to verify the composed graph, common source/readiness contracts, TF, required services, and key authorities.
- `routes`: owns route execution and navigation-profile application. `smoke_route_executor_sim.sh` continues to execute both `smoke_route_executor_sim.py` and `smoke_navigation_profiles.py`.
- `web_cockpit`: owns the full Cockpit WebSocket protocol, control lease, camera operations, scan preview, zones, waypoints, manual-safe-stop, snapshot, and safe-operation acknowledgements. It is preserved as a manual/provisioned stress-reliability scenario rather than a standard-runner PR/main gate.
- `operational_persistence`: owns only persistence of Cockpit waypoints and simulated camera presets across owner restart. It launches the minimal `persistence_contract.launch.py` composition containing Web + Camera, seeds state, restarts those owners, and verifies restoration.

The persistence contract intentionally does not require Gazebo, localization, Nav2, keepout, routes, or patrol. Failures in those systems therefore cannot invalidate a persistence assertion.

Other nightly hard-timeout metadata is left unchanged by this adjustment. The
`routes` and `patrol_battery` values above are the focused, evidence-based
exception; further tightening requires new external-duration measurements.
