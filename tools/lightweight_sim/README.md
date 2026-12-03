# Lightweight simulator prototype

**Incomplete diagnostic prototype. OFFLINE lightweight-sim, NOT runtime acceptance.**
It runs the real `SwarmOrchestrator` and `ChainExecutor`, with the production
planner and orchestrator checks, using a mocked ArduPilot backend and a virtual
event loop. Synthetic camera output is **SYNTHETIC - not YOLO validation**.

```
python3 -m tools.lightweight_sim run --num-uavs 14 --speedup 20 --out /tmp/lightsim_run6 --max-sim-s 4800
python3 -m pytest -q tools/lightweight_sim/tests
```

`--src PATH` loads `PATH/src` and its `config/l_chain_14uav.yaml`; it requires a
compatible checkout. `--pois FILE` accepts a JSON array of objects with `id`,
`x`, `y`, and `spawn_s` (local ENU metres and seconds). These objects are only
passed to the mock camera, not the planner. No targets are supplied by default.
The discrete-event clock runs as fast as possible: `--speedup` is recorded,
not enforced. It cannot model wall-clock stalls or scheduling latency.

The backend uses speed from the orchestrator's mission limit (5 m/s in
`config/l_chain_14uav.yaml`) and a 2.916 m/s² acceleration/braking parameter
from that file's `fleet_safety.a_min_mps2` (a conservative measured stopping
budget, not an autopilot acceleration measurement). The 2.5 m/s climb and
1.5 m/s descent limits are assumptions informed by the fixture in
`src/uavx/tests/test_phase2d_compliance.py:172`; those fixture values are not
verified aircraft parameters. Airborne battery drain is linear against the
`T_MAX_BATTERY` loaded via `uavx.competition.evaluation_params_path()`: it uses
`PUSHPAK_EVAL_PARAMS` when set, otherwise `~/meity_grand_challenge/test/params.yaml`. Disarmed vehicles on their own pad recharge linearly, using
the experimental project assumption of 300 simulated seconds from empty to full
(`config/campaign_default.yaml`); this is not a measured battery charge rate. The mock adds a 16 s takeoff initiation delay to the existing climb model (about 26 s to 25 m) and disarms 3 s after touchdown. The mission pre-arm and heartbeat lease gates run on simulated time. Pad coordinates come
from `scripts/diag/profile_l_chain.py`.

`log.json` contains 1 s samples and chain events; `summary.json` is calculated
from the samples, including deadline margins using the production deadline
formula, with the start estimated from first observed airborne state.
Separation is sampled between airborne vehicles; close approaches between
samples and parked vehicles are not included. Link lines are range-only and
are not a record of production connectivity decisions. `report.html` is a
self-contained map, sampled trails, links and battery plot. See RESULT.md and
BLOCKER.md for material limitations and the actual run.
