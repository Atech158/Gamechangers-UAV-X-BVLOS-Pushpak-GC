# Fanout parameters and manifest geometry — offline report

No simulator, lock, aircraft flight, commit or push was performed. The existing uncommitted changes were retained. All three ten-aircraft preflights below scheduled all ten and returned no failures. Fixtures are the recorded F10 500 m manifest, its 1 km shifted schema-v4 transformation, and that 1 km fixture translated by (+100, +75) m; the latter two are synthetic transformations, not live-world observations.

## Changes and merge points

- `src/uavx/flight/fanout_launch.py`: derives holds from manifest west edge, pad ordering and required separation; refuses missing, invalid or inadequate geometry. Uses a small floating-point tolerance only for numerical equality at the budget boundary.
- `src/uavx/swarm_orchestrator.py`: both fanout and staged preflight use the derived holds when unspecified; each still runs its own geometry validation. Budget reserves are 25% plus 60 s; the search cap remains an upper cap, and each search budget is usable minus fixed costs and serial recovery queue. `enforce_plan_budget` and departure fanout remain enabled.
- `src/uavx/config.py`, `src/uavx/flight/uavsim_binding.py`, and `config/first_autonomous_10uav.yaml`: the opt-in test POI is bound midway between manifest GCS and forest west edge, including consistent latitude/longitude. Missing GCS/extent or an absent overlay before planning fails closed. No fixed YAML holds or local X are restored. The evaluation parameters path remains configured.
- `src/uavx/competition.py`, `src/uavx/tests/test_fanout_launch.py`, `src/uavx/tests/test_phase2d_fix_competition.py`, and `src/uavx/tests/test_staged_geometry.py` include preserved prior work and associated tests; the fanout tests additionally cover shifted and translated geometry and overlay failures.
- Merge point: `_departure_budget_failures` assumes LandingScheduler's existing serial release in layer/sysid order and charges one landing interval per earlier UAV. If grouped-recovery waves are integrated, reconcile the estimate with the actual release logic, while preserving safety validation. No recovery, LandingScheduler or staged-return code was edited.
- The dynamic search allowances are preflight estimates; confirm the execution-side search-to-recovery handoff enforces each aircraft's allowance before a live mission. A passing preflight alone is not proof of safe flight or full search coverage.

## E6 per-UAV budgets

Seconds, rounded to 0.1. Fixed includes arm, climb, departure, transition, return, landing and safety slack. Planned search is capped at the configured 720 s maximum. Totals at 840 s reflect allocation of the remaining usable time, not extra spare endurance.

### F10 500 m

| UAV | Usable | Fixed | Recovery queue | Search budget | Planned search | Total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| ardupilot_iris_gimbal_0 | 840.0 | 227.4 | 0.0 | 612.6 | 612.6 | 840.0 |
| ardupilot_iris_gimbal_1 | 840.0 | 211.0 | 30.0 | 599.0 | 599.0 | 840.0 |
| ardupilot_iris_gimbal_2 | 840.0 | 208.0 | 60.0 | 572.0 | 572.0 | 840.0 |
| ardupilot_iris_gimbal_3 | 840.0 | 237.4 | 90.0 | 512.6 | 512.6 | 840.0 |
| ardupilot_iris_gimbal_4 | 840.0 | 245.8 | 120.0 | 474.2 | 474.2 | 840.0 |
| ardupilot_iris_gimbal_5 | 840.0 | 256.0 | 150.0 | 434.0 | 434.0 | 840.0 |
| ardupilot_iris_gimbal_6 | 840.0 | 257.7 | 180.0 | 402.3 | 402.3 | 840.0 |
| ardupilot_iris_gimbal_7 | 840.0 | 238.5 | 210.0 | 391.5 | 391.5 | 840.0 |
| ardupilot_iris_gimbal_8 | 840.0 | 210.2 | 240.0 | 389.8 | 389.8 | 840.0 |
| ardupilot_iris_gimbal_9 | 840.0 | 214.1 | 270.0 | 355.9 | 355.9 | 840.0 |

Preflight failures: none

### Shifted 1 km

| UAV | Usable | Fixed | Recovery queue | Search budget | Planned search | Total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| ardupilot_iris_gimbal_0 | 840.0 | 284.0 | 0.0 | 556.0 | 556.0 | 840.0 |
| ardupilot_iris_gimbal_1 | 840.0 | 224.4 | 30.0 | 585.6 | 585.6 | 840.0 |
| ardupilot_iris_gimbal_2 | 840.0 | 209.9 | 60.0 | 570.1 | 570.1 | 840.0 |
| ardupilot_iris_gimbal_3 | 840.0 | 253.6 | 90.0 | 496.4 | 496.4 | 840.0 |
| ardupilot_iris_gimbal_4 | 840.0 | 286.0 | 120.0 | 434.0 | 434.0 | 840.0 |
| ardupilot_iris_gimbal_5 | 840.0 | 321.6 | 150.0 | 368.4 | 368.4 | 840.0 |
| ardupilot_iris_gimbal_6 | 840.0 | 333.5 | 180.0 | 326.5 | 326.5 | 840.0 |
| ardupilot_iris_gimbal_7 | 840.0 | 253.6 | 210.0 | 376.4 | 376.4 | 840.0 |
| ardupilot_iris_gimbal_8 | 840.0 | 211.8 | 240.0 | 388.2 | 388.2 | 840.0 |
| ardupilot_iris_gimbal_9 | 840.0 | 227.8 | 270.0 | 342.2 | 342.2 | 840.0 |

Preflight failures: none

### Translated schema-v4 1 km

| UAV | Usable | Fixed | Recovery queue | Search budget | Planned search | Total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| ardupilot_iris_gimbal_0 | 840.0 | 284.0 | 0.0 | 556.0 | 556.0 | 840.0 |
| ardupilot_iris_gimbal_1 | 840.0 | 224.4 | 30.0 | 585.6 | 585.6 | 840.0 |
| ardupilot_iris_gimbal_2 | 840.0 | 209.9 | 60.0 | 570.1 | 570.1 | 840.0 |
| ardupilot_iris_gimbal_3 | 840.0 | 253.6 | 90.0 | 496.4 | 496.4 | 840.0 |
| ardupilot_iris_gimbal_4 | 840.0 | 286.0 | 120.0 | 434.0 | 434.0 | 840.0 |
| ardupilot_iris_gimbal_5 | 840.0 | 321.6 | 150.0 | 368.4 | 368.4 | 840.0 |
| ardupilot_iris_gimbal_6 | 840.0 | 333.5 | 180.0 | 326.5 | 326.5 | 840.0 |
| ardupilot_iris_gimbal_7 | 840.0 | 253.6 | 210.0 | 376.4 | 376.4 | 840.0 |
| ardupilot_iris_gimbal_8 | 840.0 | 211.8 | 240.0 | 388.2 | 388.2 | 840.0 |
| ardupilot_iris_gimbal_9 | 840.0 | 227.8 | 270.0 | 342.2 | 342.2 | 840.0 |

Preflight failures: none

## Offline verification

- `/home/azureuser/uavx-env/bin/python -m pytest -q src/uavx/tests/test_fanout_*.py src/uavx/tests/test_staged_*.py`: 127 passed. After adding one missing-GCS assertion, the fanout file was rerun: 25 passed.
- `test_p1_4_*.py test_p1_5_*.py test_p1_6_*.py test_phase2d_fix_competition.py`: 134 passed. The fanout suite also exercises evaluation-parameter parsing and application.
- Additional evaluation-related suites: 41 passed, 2 failed in `test_phase2e_targets_and_integration.py` because the sandbox denied binding the camera receiver socket (`[Errno 1] Operation not permitted`); reporting therefore did not start.
- Logical harness: copied its package to `/tmp/fanout_harness`, linked `src` and `config` to this worktree, and used a temporary default mission with `search.fleet_frame_routes: true`. Seed 1: fleet_assignment PASS, coverage PASS, battery_rtl FAIL (battery recovery interruption resulted in `DISARMED_ATTENTION_REQUIRED`, so recovery checks failed). This is logical mock evidence, not a flight. A 20-seed batch was not run; only the requested small sample was run.
- `git diff --check`: clean.

## Live-run blocker

The configured live manifest `/tmp/uavsim/rescue/manifest.json` is absent. The evaluation parameters file configured by the mission exists, but an actual current run manifest and an explicitly authorized live/simulator execution are needed before any intended run can be evaluated. No simulator was started and no flight is claimed.
