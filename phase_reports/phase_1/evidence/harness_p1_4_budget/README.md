# P1.4 harness evidence — serial endurance budgeting (2026-11-27)

HEAD at capture: `e47756a51e628be9c3edaecd32236250d6a827d7` + working-tree changes
(src/uavx/flight/fleet_search_plan.py endurance budgeting, src/uavx/swarm_orchestrator.py
wiring, src/uavx/tests/test_p1_4_fleet_search_plan.py, src/uavx/tests/test_p1_4_fleet_search_executor.py).
Logical mock only (`~/uavx-wt-harness` @ 4be0b89, read-only); no simulator or physical UAV run.

## Method

The harness (`~/uavx-wt-harness/pushpak_harness`) puts its own `src` on `sys.path`, so it
cannot be pointed at this worktree's `src`/`config` directly. Copied read-only to
`/tmp/hx/pushpak_harness`, with `/tmp/hx/src -> ~/uavx-project/src` and
`/tmp/hx/config -> ~/uavx-project/config` as symlinks, so the harness exercises the
mission code unchanged while still reading production config.

```
cd /tmp/hx
~/uavx-env/bin/python -m pushpak_harness run --scenario coverage --seed 1 \
    --mission /tmp/hx_mission_routes.yaml --out /tmp/hxw_serial_cov1
~/uavx-env/bin/python -m pushpak_harness batch --scenario all --seeds 1-20 --jobs 4 \
    --out /tmp/hb_default_v2
~/uavx-env/bin/python -m pushpak_harness batch --scenario all --seeds 1-20 --jobs 4 \
    --mission /tmp/hx_mission_routes.yaml --out /tmp/hb_routes_v2
```

`/tmp/hx_mission_routes.yaml` is `config/default_mission.yaml` plus
`search: fleet_frame_routes: true` (the mission-code switch stays default OFF in the repo;
the harness `--mission` override is a local, uncommitted file used only to exercise the
opt-in path offline).

## Results (seeds 1-20, 7 scenarios x 20 seeds = 140 runs each)

| Scenario | Default mission (routes off) | `fleet_frame_routes: true` |
| --- | --- | --- |
| fleet_assignment | 20/20 pass | 20/20 pass |
| battery_rtl | 20/20 pass | 20/20 pass |
| coverage | 0/20 pass (safety violations + battery intervention) | **20/20 pass** |
| comm_loss | 0/20 pass | 0/20 pass |
| failure_recovery | 0/20 pass | 0/20 pass |
| full_campaign | 0/20 pass | 0/20 pass |
| target_verification | 0/20 pass | 0/20 pass |
| **Total** | **40 pass / 100 fail** | **60 pass / 80 fail** |

comm_loss, failure_recovery, full_campaign and target_verification fail for reasons outside
P1.4 scope (command_reject escalation, report-hold-on-outage, 7-10 UAV wave-2 route geometry
in the default fixture's 10-pad layout) and are already handed off in
[HARNESS_HANDOFF_P1_9.md](../../HARNESS_HANDOFF_P1_9.md); they are unchanged by this turn's
work in both modes.

## What changed this turn

`coverage` flips from a 20/20 fail (R_SAFE breach between uav5/uav6 under the default
layered search, plus `RECOVERY_OPERATOR_INTERVENTION` from an unbudgeted serial recovery
queue under `fleet_frame_routes`) to a 20/20 pass under `fleet_frame_routes: true`, with
`search_safety` and `confirmed_recovery` both green and zero separation violations. This
comes from honest, conservative serial (one-descent-at-a-time — `LandingScheduler` never
runs two descents concurrently, see `fleet_safety.py`) endurance budgeting:
`fleet_search_plan.budget_search_routes` trims whole tail lanes of each vehicle's route
until every vehicle's estimated launch+search+return+landing+reserve fits the configured
`safety.battery.uav_max_flight_time_s`, and reports every trimmed lane so coverage loss is
visible rather than silently flown past the battery margin. Seed 1 trims 18 of 20 planned
lanes; coverage recovers because the trimmed plan never runs any vehicle past its
configured reserve, not because any gate was loosened.

`coverage_seed1_fleet_frame_routes_on_result.json` has the per-vehicle detail
(`unflown_lane_count`, `coverage_fraction`) referenced above.

## Rejected: `wip/p1-4-budget-codex` concurrent-recovery-wave mechanism

Branch `wip/p1-4-budget-codex` (commits `751d428`, `6238918`) also proposed releasing
more than one vehicle for recovery at once (`LandingScheduler.next_release(...,
wave_candidates=...)` bypassing its own `active_descents` check) to let a 10-UAV serial
recovery fit the same endurance budget. Rejected: `next_release`'s existing docstring is
explicit that no more than one descent ever runs concurrently "whatever
`max_concurrent_descents` says" — a deliberately hardened floor from the Phase 2F safety
design, independent of its own config field. The proposed pairwise interrupted-return
revalidation at dispatch time does not change that this intentionally removes a hard
invariant to make an infeasible plan look feasible. Only the serial-only endurance
budgeting/lane-trimming logic from `751d428` was merged; the four previously-failing
10-UAV executor fixtures were fixed by giving the test-only config enough configured
endurance to be flyable under the honest serial budget (`uav_max_flight_time_s` scaled with
fleet size in `cfg_for`), not by loosening `budget_search_routes` or touching
`fleet_safety.py`.
