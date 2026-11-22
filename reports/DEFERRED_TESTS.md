# Deferred Tests Ledger (execution queue)

| | |
|---|---|
| Created | 2026-11-22, development-only mode |
| Purpose | Every implemented-but-unverified change and every pending verification, in **dependency order**, for the testing workstream to run once testing is authorised |
| Relationship | `TEST_AND_EVIDENCE_REGISTER.md` (2026-11-17/18) remains the record of tests **already run**. Its open items are carried here (§5) and cross-referenced. When a DT entry is executed, record the result here **and** add a row to the register |
| Rules | Status is one of NOT RUN, BLOCKED, RUNNING, PASS, FAIL. Nothing is PASS from code inspection. Evidence location is filled only when results exist |
| Branch state | All entries marked "uncommitted" are in the working tree of `main` at base `21ae30f`. **No commit or branch has been authorised** in development-only mode (commit requires approval; `github-backup-every-task` is suspended meanwhile) |

## Execution order (tiers)

| Tier | Scope | Infrastructure | Gate |
|---|---|---|---|
| **T0** | Offline regression on the main VM (pytest), smallest blast radius first | techfest-Main, no simulator | Owner authorises testing |
| **T1** | Disarmed live checks on a GPU worker under `SIM_LOCK` | A released GPU worker | Owner releases a worker; per-run authorisation |
| **T2** | Armed flights | GPU worker | Verbatim flight authorisation per run |
| **T3** | Performance experiments | GPU worker | Owner releases a worker; isolated from the baseline |

**Run T0 completely before any T1; stop on the first FAIL in a tier and report.**

---

## T0: offline regression (main VM, no simulator)

### DT-001: full offline suite with the uncommitted 2H-1 changes

| Field | Value |
|---|---|
| Feature | Whole `src/uavx` stack after the 2H-1 edits to `search_sweep.py` and `swarm_orchestrator.py` |
| Implementation | Relay settings added to `SearchSweep` (default 0); relay planning, role, endurance check and hold added to `_run_search_sweep` |
| Files | `src/uavx/flight/search_sweep.py`, `src/uavx/swarm_orchestrator.py`, `src/uavx/flight/relay_plan.py` (new) |
| Commit / branch | Uncommitted (working tree on `main`, base `21ae30f`) |
| Static review | DONE (`phase_reports/phase_2H/STEP_2H_1_RELAY_REPORT.md` §2; `py_compile` only) |
| Test type | Regression (unit + mocked integration) |
| Procedure | `cd ~/uavx-project && ~/uavx-env/bin/python -m pytest -q src/uavx/tests 2>&1 \| tee phase_reports/phase_2H/evidence/pytest_full_after_2H_1.txt` |
| Expected | The 1,317 existing tests pass with 1 xfailed (the 2G-3 baseline), plus the new 2H tests (DT-101, DT-102) |
| Acceptance | rc 0; no previously passing test fails; the xfail is still only the legacy MAVSDK `instance_id` one |
| Risk | **HIGH** if it fails: the orchestrator change touches the live search path. With `relays: 0` the path must be behaviourally unchanged |
| Dependencies | None |
| Status | **NOT RUN** |
| Evidence | — |

### DT-101: relay planner unit tests

| Field | Value |
|---|---|
| Feature | `flight/relay_plan.py`: chain stations, roles, 3-D connectivity, path profile, settings validation |
| Files | `src/uavx/tests/test_phase2h_1_relay_plan.py` (16 tests, expected values derived by hand) |
| Commit / branch | Uncommitted |
| Static review | DONE: each expectation hand-checked; two wrong expectations and a wrong area corrected before writing (2H-1 report) |
| Test type | Unit |
| Procedure | `~/uavx-env/bin/python -m pytest -q src/uavx/tests/test_phase2h_1_relay_plan.py` |
| Expected | 16 passed |
| Acceptance | All pass. On a failure, check the hand derivation in the test docstrings **before** changing code |
| Risk | MEDIUM (pure geometry) |
| Dependencies | None |
| Status | **NOT RUN** |
| Evidence | — |

### DT-102: relay roles in the mocked mission

| Field | Value |
|---|---|
| Feature | Orchestrator integration of 2H-1: CHECK-phase rejection, relay hold, degraded relay, `relays: 0` unchanged |
| Files | `src/uavx/tests/test_phase2h_1b_relay_mission.py` (7 tests: 6 mocked-mission tests and 1 G4 plan check on the real committed 2-UAV manifest `phase_2E/.../F2/manifest.json`), `config/uavsim_2uav_search_relay.yaml`, `src/uavx/flight/relay_plan.py` (`plan_search_with_relays`, `relay_summary`), `scripts/search_plan_check.py` |
| Commit / branch | Uncommitted |
| Static review | DONE (2026-11-22): the CHECK-phase relay logic moved into one shared function used by both the orchestrator and the G4 checker, so the check plans what is flown; with `relays: 0` it calls `sweep.plan()` unchanged. Also checked: rejection message text, empty-searcher path, endurance arithmetic (≈ 662 > 165 sim-s), frozen-relay leg timeout, JSON-safe connectivity |
| Test type | Mocked integration (SafeFake / HopFake) |
| Procedure | `~/uavx-env/bin/python -m pytest -q src/uavx/tests/test_phase2h_1b_relay_mission.py` |
| Expected | 7 passed. V1 relays at the station from `relay_plan` at its own layer; V0 flies all lanes of x[-250, -130] y[-100, 100]; both recover `CONFIRMED_LANDED_DISARMED` |
| Acceptance | All pass. The mission path sends no `land`, `arm`, `set_mode` or `goto_local`; commands go to own sysids only |
| Risk | **HIGH** (live search path) |
| Dependencies | DT-101 |
| Status | **NOT RUN** |
| Evidence | — |

### DT-105: G4 plan check unchanged for 2G configs after the refactor

| Field | Value |
|---|---|
| Feature | `scripts/search_plan_check.py` now plans through `plan_search_with_relays` |
| Procedure | `~/uavx-env/bin/python -m pytest -q src/uavx/tests/test_phase2g_2_revisit.py -k plan_check` |
| Expected | The 3 existing plan-check tests pass unchanged (1-UAV run-01 manifest: 4 lanes, PASS; geofence FAIL; legacy-path FAIL) |
| Risk | MEDIUM: G4 is a flight gate |
| Dependencies | None (part of DT-001) |
| Status | **NOT RUN** |

### DT-103: script syntax and asset checksums (static, allowed now but recorded)

| Field | Value |
|---|---|
| Feature | `experiments/gimbal_collision_primitives/*.sh`, `reports/zen5_benchmark/scripts/*`, `reports/post_resize_benchmark/scripts/*` |
| Procedure | `bash -n <script>`; `sha256sum -c experiments/gimbal_collision_primitives/SHA256SUMS` |
| Expected | No syntax errors; checksums OK |
| Static review | `bash -n` already done for these scripts on 2026-11-22 (not a functional test) |
| Risk | LOW |
| Status | **NOT RUN** (the checksum verification; syntax already checked) |

---

## T1: disarmed live checks (GPU worker, `SIM_LOCK`, no arming)

### DT-201: re-run the disarmed rehearsal G1–G5 (`2G1_REHEARSAL_01`)

| Field | Value |
|---|---|
| Feature | 2G search runbook rev 2 steps G1–G5: lock, camera bridge and G3 frame check, G4 plan check, telemetry init, ≥ 120 s pre-arm RTF |
| Files | `phase_reports/phase_2G/RUNBOOK_2G_LIVE_SEARCH_1UAV.md`; partial evidence `phase_reports/phase_2F/evidence/live/2G1_REHEARSAL_01/` (uncommitted) |
| Commit / branch | Runbook `21ae30f`; partial run evidence uncommitted |
| Static review | Runbook reviewed in 2G-3 |
| Test type | Live, disarmed |
| Procedure | Runbook rev 2 §0–§3 then G1–G5 with `NV=1`; NEVER-ARMED cleanup |
| Expected | G3 verdict PASS (≥ 5 frames, 640×480, correct topic); G4 PASS; telemetry route PASS; RTF recorded |
| Acceptance | Every applicable gate PASS. **RTF ≥ 0.50 is the unchanged flight gate.** A10-class hardware measured about 0.74 for 1 UAV on the ground (`reports/post_resize_benchmark`) |
| Risk | MEDIUM |
| Dependencies | DT-001; a worker; **a new authorisation**: the earlier one named `pushpak-spot`, now deleted; the worker identity changed |
| Status | **BLOCKED** (worker reserved for Grokbot; authorisation references a deleted VM). Previous attempt stopped by the user at §0 |
| Evidence | — |

### DT-202: gimbal primitive-collision variant, static and disarmed validation (V2–V6)

| Field | Value |
|---|---|
| Feature | EXPERIMENTAL `gimbal_small_3d` variant (6 boxes replace 3 meshes) |
| Files | `experiments/gimbal_collision_primitives/` (uncommitted) |
| Static review | DONE: 100% vertex coverage, max overshoot ≤ 24.5 mm, worst-case ground clearance 14.9 mm (`static_geometry_check.json`); `bash -n` OK; an array/env name bug fixed in `run_ab.sh` |
| Test type | Live, disarmed, isolated clone (never the official checkout) |
| Procedure | `reports/GIMBAL_COLLISION_OPTIMIZATION_PLAN.md` §3 V2–V6, after `prepare_variant_checkout.sh` |
| Expected / acceptance | Identical names and topics; rest pose ±1 mm and ±0.1°; only leg–ground contacts; gimbal step response ±0.5°; camera rate and pixel statistics ±1% |
| Risk | LOW for the baseline (isolated) |
| Dependencies | A worker; T0 not required (assets only) |
| Status | **BLOCKED** (worker) |

### DT-203: gimbal A/B RTF benchmark (1, 2, 4, 10 UAVs)

| Field | Value |
|---|---|
| Procedure | `run_ab.sh GAB_PILOT "1 2 4 10" 1`, then `GAB_01 … 2` (plan §4) |
| Expected | **No improvement claimed.** The profile predicts < 1% |
| Acceptance | A difference is real only if > 2× the within-arm spread and of the same sign in every pair |
| Dependencies | DT-202 |
| Status | **BLOCKED** (worker) |

### DT-204: relay plan check on a live manifest (disarmed)

| Field | Value |
|---|---|
| Feature | 2H-1 relay planning against a live 2-UAV manifest; no movement |
| Procedure | On the worker after `uavsim up` with 2 UAVs: `~/uavx-env/bin/python scripts/search_plan_check.py --config config/uavsim_2uav_search_relay.yaml --manifest /tmp/uavsim/rescue/manifest.json` (tool written 2026-11-22; offline version covered by DT-102) |
| Expected | Relay = sysid 2 (pad nearest the GCS); station near (−277, 0) at its layer; no problems |
| Dependencies | DT-101, DT-102; a worker |
| Status | **NOT RUN** |

### DT-205: recover the Zen 5 2-UAV evidence

Not a test; a blocked evidence task.

| Field | Value |
|---|---|
| Procedure | Copy `~/gpu_worker/bench/zen5/runs/Z5_20261122/02_N2_r1` from the Zen 5 worker; analyse with `reports/zen5_benchmark/scripts/analyze.py` |
| Status | **BLOCKED** (worker reserved for Grokbot; it may have been rebuilt) |

---

## T2: armed flights (verbatim authorisation per run)

| ID | Flight | Procedure | Acceptance | Depends on | Status |
|---|---|---|---|---|---|
| DT-301 | First autonomous single-UAV search flight | 2G runbook rev 2 G6–G10; `FIRST_SEARCH_FLIGHT_ACCEPTANCE_CHECKLIST.md` items 1–8 | All 8 items | DT-001, DT-201 PASS (RTF ≥ 0.50) | **BLOCKED** |
| DT-302 | First live 2-UAV short hop (2F-1c) | `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` | As in the runbook. Ground RTF for 2 UAVs was 0.49 on the A10, so the unchanged 0.50 gate is still expected to block (decision needed) | DT-001, DT-201 | **BLOCKED** |
| DT-303 | 2-UAV search with one relay | `config/uavsim_2uav_search_relay.yaml` on the 2G runbook pattern (a runbook delta is still to be written) | Relay ON_STATION; searcher SEARCH_COMPLETE; reports from inside relay coverage within 10 s; both recovered | DT-101, DT-102, DT-204, DT-302 | **BLOCKED** (runbook delta not written) |

---

## T3: performance experiments (isolated)

**E1–E11** in `reports/rtf-root-cause-analysis/FUTURE_PROFILING_EXPERIMENTS.md` are tracked there:
- E1 off-CPU split;
- E2 contact count;
- E3 broadphase attribution;
- E4 allocator;
- E5 camera loss point;
- E6 pinning;
- E7 / E9 hardware;
- E10 10-UAV;
- E8 / E11 physics changes.

All **NOT RUN / BLOCKED** (worker). They do not gate T0–T2.

---

## §5. Carried over from `TEST_AND_EVIDENCE_REGISTER.md`

| Register ID | State there | Disposition here |
|---|---|---|
| L-2E-S3b | NOT COMPLETE (stopped during return; unscored) | Superseded by DT-301 for detection while flying. Scoring S3b from the existing logs (`phase_2E/evidence/tools/score_s3.py`) is offline: queue as **DT-104 (NOT RUN, T0, LOW)** |
| L-2E-S3c | NOT RUN (landing on the final 2E code) | Superseded by the 2F/2G recovery path; covered by DT-301 item 8 |
| L-2F-1c | NOT RUN | = DT-302 |
| §3 "never run" categories | — | Multi-UAV flight → DT-302 / DT-303; search flight → DT-301; two camera streams → DT-303; real GCS link, comms-failure and UAV-failure injection, 10 m/s, a 30-minute mission → **not yet planned**, pending development of K8 / K9 / K15 features |

### DT-104: score run S3b from existing logs (offline)

| Field | Value |
|---|---|
| Procedure | `~/uavx-env/bin/python phase_reports/phase_2E/evidence/tools/score_s3.py phase_reports/phase_2E/evidence/live/S3b` (check its argument format first) |
| Expected | A score file `08_score.txt` for S3b |
| Risk | LOW |
| Status | **NOT RUN** |
