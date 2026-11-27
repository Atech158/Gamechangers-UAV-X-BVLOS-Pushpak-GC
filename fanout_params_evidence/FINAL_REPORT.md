# Fan-out launch scheduler + real departure budget — offline, no flight authorization

Worktree: `/home/azureuser/uavx-wt-fanout`, branch `dev/fanout-params`. Base HEAD: `7510dcf6b99447380254dfa23b3a8618eefd8650`.
Working tree only — **no commit was made** (per instructions). No simulator was started; `test/params.yaml` (the
official evaluation-params file) and `search_sweep.py` / `fleet_search_plan.py` were not touched. Python used
throughout: `/home/azureuser/uavx-env/bin/python`.

## 1. Scheduler — `src/uavx/flight/fanout_launch.py::plan_fanout_launch` — VERIFIED (offline)

Wired, not a stub. For a 10-UAV official-pad fleet: takes real identities + per-vehicle role + destination +
speed/geofence/alt limits + `R_SAFE`/position-error + a `StoppingBudget` (the same measured OA-MEAS-BRAKE-03
fields the staged holding-point path already uses) + hold drift. `required_m = R_SAFE + 2*max(position_error,1) +
StoppingBudget.distance(speed, telemetry_age) + hold_drift_m` — never a hardcoded 22 or 38.4 (grep-clean). Grounded,
disarmed vehicles (`GROUNDED_ROLE`, REPORTED — ORGANIZER MEETING) are excluded from the airborne pairwise
requirement but still checked against the existing 2.7 m / 3.0 m physical floor. Launch order prefers role
`"relay"` first (comms), falling back to sysid order, and is never allowed to force an infeasible launch — a
vehicle for which no `candidates()` route (straight/left/right/custom) clears `required_m` against every
already-chosen trajectory and every grounded pad, after bounded `start_s` delay retries, is refused by name with a
reason, not silently dropped. Returns an order/kind/trajectory/`start_s` schedule and the achieved minimum
separation.

Verified against the real F10 manifest (`phase_reports/phase_2E/evidence/fleet_scaling/runs/F10/manifest.json`,
pads x=-356/-362, y spaced 6 m):
- All 10 pads marked grounded (no one launching): **not refused** for `R_SAFE` (`test_fanout_all_grounded_official_pads_never_refused_for_r_safe`); the 2.7 m physical floor is still enforced (`test_fanout_grounded_physical_floor_still_enforced`).
- Full 10-UAV fan-out to the configured `fleet_safety.holding_points`: every pad gets a feasible, time-clear route — see §6 below.

## 2. Real departure budget — `SwarmOrchestrator._departure_budget_failures` — VERIFIED (offline)

`src/uavx/swarm_orchestrator.py` line ~825-826 no longer appends `"STAGED_BUDGET_NOT_IMPLEMENTED"`. It now calls
`_departure_budget_failures`, which for every vehicle with a planned departure (fanout schedule's own trajectory
duration, or the staged holding-point straight-line distance) builds conservative terms — `climb_s = layer_alt /
CONSERVATIVE_CLIMB_RATE_MPS`, `departure_s`/`rtl_s` from path length / commanded speed, `arm_preflight_s` /
`landing_s` / `safety_slack_s` from the new named constants in `fanout_launch.py` (all PROVISIONAL, documented,
never 22/38.4-style magic numbers) — and `waiting_s` from the configured `search_sweep.max_search_sim_s` (0 if
unconfigured). Calls the existing `normal_operation_budget` (`usable = endurance_s*0.75 - 60`); refuses closed and
names the limiting term if exceeded. Abort timeouts (`climb_timeout_wall_s`, `recovery_timeout_wall_s`) are never
folded in. Shared by both `departure` sub-modes (see §6: the same config refuses identically under
`staged_holds`, proving this is not a fanout-only side effect).

## 3. Config + preflight/exec hook — VERIFIED (offline)

- `fleet_safety.departure: "fanout" | "staged_holds"` added to `FleetSafetyConfig` (default `"staged_holds"`),
  validated as a string in `from_dict` (never `float()`'d, matching `sourced_from`).
- `config/first_autonomous_10uav.yaml` sets `fleet_safety.departure: fanout` alongside the existing
  `staged_departure: true`.
- `SwarmOrchestrator._run_fleet_preflight` branches on `departure`: `"fanout"` calls the new
  `_plan_fanout_departure` (builds roles from `search_sweep.relays` via the existing
  `relay_plan.assign_roles`, destinations from the same configured/generated holding points the staged path uses,
  passes `self.parked_identities` through as `GROUNDED_ROLE` obstacles) instead of
  `validate_staged_geometry`/`generate_staged_holding`. The `staged_holds` branch is **byte-for-byte unchanged**.
  Effective `R_SAFE`/`R_COMM`/`T_MAX_BATTERY` and the predicted minimum separation and per-vehicle schedule are
  recorded in `safety_timeline["fanout_launch"]`; the budget result in `safety_timeline["departure_budget"]`.
  Fails closed (refusal is appended to `failures`) if planning or the budget refuses.

## 4. Execution — `SwarmOrchestrator._takeoff_fanout` / `_fly_fanout_vehicle` — REPORTED (offline-exercised only)

Smallest hook that is still real, not a stub: `_takeoff_fleet_multi` now dispatches to `_takeoff_fanout` instead of
`_takeoff_staged` when `departure == "fanout"`. Every scheduled vehicle runs **concurrently** (not the staged
executor's strict one-mover-at-a-time serial order): wait for its own `start_s`, climb over its own pad (reusing
the identical climb-task/`_takeoff_safety_tick`/`_interrupt_climb` machinery as the non-staged multi-UAV path),
then fly GUIDED through every remaining vertex of its planned trajectory via the existing `goto_location`
dispatch. Deliberately does **not** set `_staged_executor_active`, so the existing live predictive guard
(`_staged_live_guard`, via `_separation_tick`) stays active for continuous in-flight protection throughout —
needed because, unlike `_takeoff_staged`, fanout has no live abort/hold state machine of its own; the offline plan
is what proved the chosen routes clear. `staged_holds` execution (`_takeoff_staged`) is untouched. Recovery is
**not touched either**: `self.staged_departure` (the sequencer object) is never set for fanout, so the existing
`_recover_fleet_staggered` automatically falls through to the generic, already-hardened `LandingScheduler` path
(same as any non-staged multi-UAV recovery) rather than the staged-holds-specific formation return — verified by
reading, not by a live flight.
Offline-exercised in `test_fanout_executor.py` (fake `_dispatch`/`_takeoff_safety_tick`, real `asyncio`): concurrency
(vehicle b's takeoff is issued before vehicle a's departure finishes), `start_s` delay is honored on the real clock,
and a mid-flight stop request halts further commands to a still-departing vehicle. **Never run against a
simulator or real vehicle** — see §7/§8. Search-sweep handoff after reaching a fan-out destination was not wired:
exactly as `staged_holds` already does today, `_run_mission` still ends a fanout departure at
`STAGED_CYCLE_ONLY`/`shutdown()` before any search command (comment at swarm_orchestrator.py:~4723). Entering
`_run_search_sweep` without a rewrite of `search_sweep.py`/`fleet_search_plan.py` is possible in principle (it
free-flies from current position) but was left alone because it is the exact same pre-existing gap `staged_holds`
has, not something introduced or required by this task — see PLANNED below.

## 5. Tests E1-E5 — VERIFIED (offline, 262 passed)

`src/uavx/tests/test_fanout_launch.py` (18 cases, extended) and the new `src/uavx/tests/test_fanout_executor.py`
(3 cases) cover: E1 (two temporary evaluation-params YAML files, `R_SAFE=20/R_COMM=50` vs `R_SAFE=25/R_COMM=100`,
change separation, the relay graph, candidate choice **and** `plan_fanout_launch`'s own schedule/refusal — neither
touches `/home/azureuser/meity_grand_challenge/test/params.yaml`); E2 (all-grounded F10 pads never refused for
`R_SAFE`, physical floor still enforced); E3 (straight/left/right/custom candidate kinds, including an explicit
custom polyline); E4 (two pads whose straight paths cross mid-flight are resolved by a non-zero `start_s` delay on
one of them, checked with the existing continuous `closest_approach`); E5 (the full targeted regression below).

```
/home/azureuser/uavx-env/bin/python -m pytest -q \
  src/uavx/tests/test_fanout_launch.py src/uavx/tests/test_fanout_executor.py \
  src/uavx/tests/test_staged_departure.py src/uavx/tests/test_staged_geometry.py \
  src/uavx/tests/test_staged_live_guard.py src/uavx/tests/test_staged_executor.py \
  src/uavx/tests/test_staged_return.py src/uavx/tests/test_staged_return_executor.py \
  src/uavx/tests/test_staged_measurement.py src/uavx/tests/test_staged_configured_holds.py \
  src/uavx/tests/test_staged_exit_code.py src/uavx/tests/test_phase1_3_fleet.py \
  src/uavx/tests/test_phase2f_1b_fleet_safety.py src/uavx/tests/test_phase2h_1_relay_plan.py \
  src/uavx/tests/test_p1_4_fleet_search_executor.py src/uavx/tests/test_p1_4_fleet_search_plan.py \
  src/uavx/tests/test_p1_4_frame_coverage.py src/uavx/tests/test_p1_4_nav_stall_new_leg.py \
  src/uavx/tests/test_p1_5_mission_reporting.py src/uavx/tests/test_p1_6_airspace_reservation.py \
  src/uavx/tests/test_p1_6_nearest_free_searcher.py src/uavx/tests/test_p1_6_ten_uav_search_verification.py \
  src/uavx/tests/test_planner_budget_override.py
```
`262 passed in 25.43s` — log: `offline_regression.log`. `test_fanout_launch.py`/`test_fanout_executor.py` alone:
`fanout_unit.log` (18 passed). `test_staged_live_guard.py` and `test_planner_budget_override.py` were edited (two
assertions updated: both tested the literal, now-removed `"STAGED_BUDGET_NOT_IMPLEMENTED"` string/the
pre-existing-broken `enforce_plan_budget is False` expectation — see §8) and both still pass.
A full, unfiltered `src/uavx/tests/` run was started (background) to confirm no unrelated regression; it was
still running at report time under concurrent load from other sessions on this machine (consistent with
prior-session notes that the full suite takes about 11 minutes) — **UNKNOWN**, not claimed here; rerun before
relying on it:
`/home/azureuser/uavx-env/bin/python -m pytest src/uavx/tests/ -q`.

## 6. E6 — full ten-UAV preflight, `config/first_autonomous_10uav.yaml` — REPORTED: refuses closed, named

Constructed the real `SwarmOrchestrator` (offline: `__init__` only, no `initialize()`/connections) against
`config/first_autonomous_10uav.yaml` with its `evaluation_params_path` and the real F10 manifest, all 10 vehicles
selected (`uavsim_vehicles=1,...,10`), `fleet_safety.departure: fanout` as configured.

- **Planning and separation are NOT the blocker.** `plan_fanout_launch` schedules all 10 real pads
  (`fanout_schedule` has 10 entries), achieved minimum separation 36.58 m, which clears the actual required-m bound
  of 36.47 m (`R_SAFE=20` + `2*max(position_error_m=1.0, 1.0)=2.0` + the OA-MEAS-BRAKE-03 stopping margin ≈8.84 m
  + `hold_drift_m=5.630234`; `position_error_m` is `FleetSafetyConfig`'s own field, default 1.0 — the yaml only
  overrides the differently-named `position_uncertainty_m`, a `StoppingBudget` input, not `position_error_m`
  itself), and correctly puts the two configured relays (`search_sweep.relays: 2`) first in launch order
  (`order: 0, 1`, role `relay`) via `relay_plan.assign_roles`. The configured holding fan needed a wider
  `curve_offset_m` (120 m) and more/bigger `start_s` retries (40 steps of 5 s) than the function's small test
  defaults, because that fan was originally validated only for one-at-a-time serial departure, not concurrent
  routing — this is a tuning choice in `_plan_fanout_departure`, not a change to the fan itself.
- **The real budget check (§2) then refuses closed, for every one of the 10 vehicles**, e.g.:
  `ardupilot_iris_gimbal_0: departure budget 940 s exceeds usable 840 s (limiting term: waiting)`.
  File/line: `config/first_autonomous_10uav.yaml`, `flight_backend.search_sweep.max_search_sim_s: 720.0`
  (around line 73) plus `safety.battery.uav_max_flight_time_s: 1200.0` (around line 105, giving
  `usable = 1200*0.75 - 60 = 840 s`). Effective params for this run (from
  `/home/azureuser/meity_grand_challenge/test/params.yaml` via `evaluation_params_path`, recorded in
  `safety_timeline["fanout_launch"]`): `R_SAFE=20.0 m`, `R_COMM=100.0 m`, `T_MAX_BATTERY=1200.0 s`. Per-vehicle term
  breakdown (worst case, `ardupilot_iris_gimbal_6`): `arm_preflight=15, climb=20, departure≈85.8, waiting=720,
  rtl≈64.6, landing=30, safety_slack=30` → total ≈965.4 s. `waiting` (the configured 720 s search duration) is the
  limiting term in all 10 cases, not climb/departure/rtl, which stay under 90 s each.
- **This is not a fanout-scheduling defect**: re-running the identical config with `fleet_safety.departure` forced
  back to `staged_holds` (the existing, previously-shipped path) refuses in exactly the same way for the same
  reason (`ten_uav_preflight_staged_holds_comparison.log`) — the real budget check is shared code (§2), and this
  refusal is a property of `search_sweep.max_search_sim_s` vs. the endurance budget, which existed before this
  task (hidden only because the stub always failed/was bypassed, never actually computed).
- Full output: `ten_uav_preflight_fanout.log`, `ten_uav_preflight_staged_holds_comparison.log`. Pinned as a
  regression test: `test_fanout_ten_uav_preflight_schedules_every_pad_but_refuses_on_search_budget` and
  `test_staged_holds_ten_uav_preflight_also_refuses_on_search_budget` in `test_fanout_launch.py` (both pass).

**NEED SPOT FLIGHT is not reachable from this exact config** until `search_sweep.max_search_sim_s` is lowered (or
endurance/evaluation params change) — that is a mission-tuning decision outside this task's scope, not something
changed here. No simulator flight was started, as instructed.

## 7. Known limitations / BLOCKED / PLANNED

- PLANNED: search-sweep handoff after a fan-out departure (see §4) — same pre-existing gap as `staged_holds`, not
  newly introduced.
- PLANNED: `plan_fanout_launch`'s delay/candidate search is a bounded greedy retry per vehicle in launch order, not
  a joint optimizer; a layout that only works with a different launch order than relay-first/sysid is reported as
  refused rather than retried in another order.
- BLOCKED: real-hardware/simulator exercise of `_takeoff_fanout` (no simulator was started, per instructions).
- UNKNOWN: effect of concurrent fan-out departure on live RTF/compute load with 10 real SITL instances — not
  measurable offline.

## 8. Files changed (no commit)

`src/uavx/flight/fanout_launch.py` (new: `plan_fanout_launch`, `ScheduledLaunch`, `FanoutLaunchPlan`,
`GROUNDED_ROLE`, budget constants), `src/uavx/flight/fleet_safety.py` (`departure` field),
`src/uavx/swarm_orchestrator.py` (`_plan_fanout_departure`, `_departure_budget_failures`, `_takeoff_fanout`,
`_fly_fanout_vehicle`, preflight/takeoff wiring), `config/first_autonomous_10uav.yaml` (`departure: fanout`),
`src/uavx/tests/test_fanout_launch.py` (extended), `src/uavx/tests/test_fanout_executor.py` (new),
`src/uavx/tests/test_staged_live_guard.py` and `src/uavx/tests/test_planner_budget_override.py` (two assertions
updated — see §5). Existing uncommitted Part A wiring (`evaluation_params_path`, the two script runners,
`planner.enforce_plan_budget: true`) kept as found and extended, not replaced.

## 9. Organizer world update (24 Nov, upstream HEAD `1c84ba1`) — VERIFIED manifest-relative; geometry flagged

Context: the organizer's forest is now 1000x1000 (±500), GCS at `(-615, 0, 0)`, pads shifted -250 m in x
(sysid 1-6 x=-606, sysid 7-10 x=-612), `extra_out` = `14651+10*index`. `test/params.yaml` keys are unchanged
(`R_SAFE`/`R_COMM`/`T_MAX_BATTERY` only) and still ships `R_COMM: 50` upstream — **not edited**, per instructions.
`config/first_autonomous_10uav.yaml` was **not** repointed at the new world; its flight world is untouched pending
the owner's decision.

**VERIFIED: the scheduler and its preflight wiring are already manifest-relative, by construction, not by a new
change.** `plan_fanout_launch` (`src/uavx/flight/fanout_launch.py`) is grep-clean of any of `-356`/`-362`/`-365`/
`-606`/`-612`/`-615`/`250`/`500` — every pad, fence and destination is a caller-supplied argument. At the
orchestrator level, `_plan_fanout_departure`'s `fence` is `self.config.safety.geofence`, which
`flight/uavsim_binding.apply_uavsim_manifest_to_config` (existing code, not touched by this task) already
re-derives from `manifest.roi.mission_extent_enu` + `manifest.gcs.pose_enu` + every `vehicles[].spawn.enu` at
`SwarmOrchestrator.__init__` time, regardless of which manifest is bound. Proved, not just asserted, with three
new offline tests in `test_fanout_launch.py`, built from a `shifted_world_manifest()` fixture that transforms the
*same* real F10 manifest's own fields (not hand-invented numbers) to the organizer's new geometry:
- `test_fanout_generalizes_to_a_shifted_1000x1000_world_without_any_hardcoded_geometry` — E2 (all-grounded,
  never refused for R_SAFE) re-run on the shifted pads/fence, both derived from the manifest.
- `test_fanout_schedules_the_shifted_world_relative_to_its_own_forest_edge` — a real schedule, with destinations
  computed relative to *that manifest's own* `roi.mission_extent_enu` west edge, not a literal old- or new-world
  coordinate.
- `test_fanout_preflight_pipeline_generalizes_to_the_shifted_world_without_editing_the_yaml` — the real
  `SwarmOrchestrator`/`_run_fleet_preflight` pipeline, loading `config/first_autonomous_10uav.yaml` **unchanged**
  and only overriding the constructor's existing `uavsim_manifest=` parameter with the shifted manifest (with
  `fleet_safety.holding_points` cleared so the geofence-relative `generate_staged_holding` fallback is exercised
  instead of the one genuinely absolute piece of this config — see the flag list below). Confirms
  `orch.fleet_identities`/`orch.config.gcs`/`orch.config.safety.geofence` all move to the new world's numbers and
  `plan_fanout_launch` schedules inside the new fence, with no code change. All three pass (`fanout_unit.log`).

**REPORTED — flagged, not changed this turn** (per instructions, and because none of these are on a code path this
task added): every one of the following is still a hardcoded absolute coordinate that would need the owner's
explicit migration before switching the flight world, found by grep in this worktree and confirmed to exist
exactly as described:
- `config/first_autonomous_10uav.yaml`: `fleet_safety.holding_points` (ten absolute points near x=-140/-160 —
  the one piece `_plan_fanout_departure`/`_run_fleet_preflight` would use as-is if left set, overriding the
  otherwise-relative `generate_staged_holding` fallback), `flight_backend.search_sweep.extent`
  (`[-250.0, -130.0, -100.0, 100.0]`), `gcs.local_x_m: -365.0`, `safety.geofence.min_x_m: -400.0` (and the rest of
  the geofence block), `perception.coverage_extent` (`[-400.0, -200.0, -100.0, 100.0]`), and the
  `points_of_interest[0]` entry (`local_x_m: -300.0`). All of these are overridden at runtime by
  `apply_uavsim_manifest_to_config`/`SearchSweep.area()` from the bound manifest *except* `holding_points` and
  `coverage_extent`/POI `local_x_m`, which stay as configured.
- `src/uavx/competition.py`: `OFFICIAL_LIMITS.survey_area_m = (500.0, 500.0)` (line 36) — stale vs. the new
  1000x1000 forest; `check_manifest_area()` (line ~225) would report a disagreement against a new-world manifest.
  Confirmed present at those exact lines.
- `src/uavx/config.py` line 297 (`MeshConfig.gcs_pos: Tuple[...] = (-365.0, 0.0, 1.5)`) and line 595 (the same
  default read back from a raw dict), plus `src/uavx/mesh/mesh_network.py` line 49
  (`gcs_position: ... = (-365.0, 0.0, 1.5)`) — all three confirmed present. Each is only a *default* used before
  `apply_uavsim_manifest_to_config` overwrites `cfg.mesh.gcs_pos` from the manifest, so it is latent, not active,
  whenever a manifest is bound — but it is still a literal that would need updating if ever relied on directly.
- `src/uavx/flight/ardupilot_interface.py` line 81: `spawn_enu: Tuple[...] = (-356.0, 0.0, 0.2)` (the western
  apron default) — confirmed present; same latent-default caveat (overridden per-vehicle by the manifest binding
  in the real multi-UAV path).
- `src/uavx/swarm_orchestrator.py` line 5301: coverage fallback
  `extent = ... or roi.get("mission_extent_enu") or (-250.0, 250.0, -250.0, 250.0)` — confirmed present; the
  manifest's own `roi.mission_extent_enu` is tried first, so this literal only fires if that key is itself
  missing from the bound manifest.
- Port scheme: `src/uavx/flight/ardupilot_interface.py` line 80 defaults to `udpin:127.0.0.1:14650`; the
  `14650+10*index` comment also appears in `phase_reports/phase_2D*/evidence/**/forest_rescue*.yaml` (not
  `config/first_autonomous_10uav.yaml`, which has no such comment). The organizer's `extra_out` is now
  `14651+10*index` — **the base MAVLink port itself was not stated as changed**, only `extra_out`; this worktree
  has no evidence either way for the MAVLink port and the two should not be conflated.
- Webots `DEFAULT_*` constants: **could not check** — this worktree (`uavx-wt-fanout`) has no `webots/` directory
  at all (confirmed: `ls webots/` → no such file or directory). That tree lives in a different worktree/repo area
  (see `/home/azureuser/grokbot_runs/evidence/world_1km/FINAL_REPORT.md` for `webots/pushpak_webots/manifest.py`
  etc.) and is out of scope here.

None of the above were changed. `first_autonomous_10uav.yaml`'s flight world is untouched; `test/params.yaml`
(upstream, still `R_COMM: 50`) was not edited.
