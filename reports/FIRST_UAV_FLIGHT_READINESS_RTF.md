# First Controlled UAV Flight: Readiness, Revision 10, Worker Sync and RTF

| | |
|---|---|
| Date | 2026-11-20 |
| Scope | Runbook revision 10; worker verification and source sync; RTF monitor and the flight RTF rule. **No simulator session, no flight, no Azure change** |
| Labels | VERIFIED, REPORTED, PLANNED, BLOCKED, UNKNOWN. Offline tests are not live evidence |

## Summary

Revision 10, the worker sync and the RTF monitor are done and tested.

**One decision is needed before a flight can be authorized.** With **2 UAVs on the ground**, this worker's simulator runs at about **0.33× real time** (VERIFIED twice). Under the new rule ("RTF below 0.50 before takeoff: do not arm") a 2-UAV flight will stop before takeoff. Historically:
- 2 UAVs airborne reach 0.63;
- 1 UAV reaches 0.52–0.54 on the ground and 0.84 airborne.

## 1. Revision 10 changes (runbook `RUNBOOK_2F_1C_LIVE_2UAV.md`)

| Item | Change |
|---|---|
| `EXTENDED_SYS_STATE` init in the flight procedure | **New §6b**, mandatory before §7. The step validated live in Appendix A, as one block: a recorder writing `30_record_T0.csv` (path in `recorder.csv_path`), then per vehicle `send_verified … 'long SET_MESSAGE_INTERVAL 245 1000000'`, then `route --command 511` PASS. Any failure records BLOCKED and the run does not continue. **New class `TELEMETRY_INIT`** (only this command): authorized by `FLIGHT_AUTHORIZATION.txt` (or `APPENDIX_A_AUTHORIZATION.txt`) naming the `RUN_ID`, refused after a mission start, accepted by **both** cleanup-gate paths. Appendix A commands stay refused on the flight (NORMAL) path |
| D1: `CMD` assignment | `mrec` and `send_verified` moved into the §1 helpers with **explicit arguments**: `send_verified V EXP_MASTER EXP_SYSID 'CMD' [REC_CSV]`. A wrong argument count records and sends nothing. Leftover shell variables can no longer change the target or command (tested) |
| D2: recorder-stop file name | Every recorder start writes `recorder.csv_path`; the §12 stop block checks the end marker in **that** file |
| D4: tlog copy-back | The copy-back block also copies `*.tlog` separately, before the receipt |
| RTF | **New §6c**: `scripts/rtf_monitor.py` and the flight RTF rule (§4) |
| Unchanged | Probe (`c3ffdb4c…`), §7 logic, freshness, sysid and port rules, J5 and J5-U. The checksums for `helpers.sh` and `cleanup_gate.sh` changed: `d87f1369…`, `83948404…` |

## 2. Worker identity and hardware (read-only, 2026-11-20)

| Item | Value | Evidence |
|---|---|---|
| VM | `pushpak-spot`; resource `/subscriptions/<masked>/resourceGroups/Techfest/providers/Microsoft.Compute/virtualMachines/pushpak-spot`; vmId `53fbe637…`; CentralIndia | IMDS |
| Size and pricing | **Standard_NC8as_T4_v3**, priority **Spot**, eviction policy **Deallocate** | IMDS |
| CPU | AMD EPYC 7V12, **8 vCPU** (8 cores, 1 thread per core, 1 socket) | `lscpu` |
| GPU | **Tesla T4**, 16 GiB, driver 580.178.04, idle | `nvidia-smi` |
| RAM | 56,239 MiB total, about 55,000 MiB available | `free -m` |
| State | **Running** (booted shortly before; not started by this task) | `uptime` |
| Docker and simulator | Docker 29.9.3; `meity_uav_challenge` (image `fffd75d1…`) **up and idle**; **0** Gazebo, ArduPilot or MAVProxy processes; Gazebo `gz` 8.15.0 | `docker ps`, `pgrep` |
| Where simulation runs | **On `pushpak-spot` only.** The main VM (`techfest`) runs no Gazebo, ArduPilot or MAVProxy (its one `pgrep` hit was the checking shell itself); its only container is Label Studio. All live runs used SSH alias `pushpak-spot` (private VNet address), and IMDS on that host names `pushpak-spot` | `pgrep`, `docker ps` on both |

## 3. Worker synchronization (runbook §3, non-destructive)

| Check | Result |
|---|---|
| Before | Stale: 6 of the 11 runbook flight files missing (step C–E modules, the 2-UAV config, the liveness checker); the others older (`02_worker_before.txt`) |
| Method | The §3 block **verbatim**: dry run, then `rsync -a` of `src`, `scripts` and `config` only, **no delete**. The official organizer repository (`meity_grand_challenge`) and the image are untouched |
| Dry run | **0 deletions** |
| Transfer | 27 files: flight modules, step D/E modules and tests, the 2-UAV config, `check_mission_liveness.py`, `rtf_monitor.py`, `secret_scan.py` |
| Verification | The 11 runbook files are identical ("worker source == main VM source"). **All 167 files** in `src`, `scripts` and `config` pass `sha256sum -c` on the worker. **0** worker-only files. `rtf_monitor.py` `435c221f…` on both |
| Worker offline tests | `src/uavx/tests` on the worker: **1056 passed, 5 skipped, 1 xfailed**, rc 0 (Python 3.14.10, pytest 9.1.1). Skip reasons not captured (UNKNOWN). Root-level `tests/` is not synced by design |
| Preflight CLI | `run_swarm_mission.py --help` lists `--deadline-epoch`; `rtf_monitor.py --help` works |
| Evidence | `phase_reports/phase_2F/evidence/worker_sync_20261120/` |

The main VM commit at sync time was `b3fcce9` for `src` and `config`. `scripts/` held the then-uncommitted `rtf_monitor.py`, committed in this task's push.

## 4. RTF monitoring

**How RTF is read reliably:** Gazebo publishes global world statistics on **`/stats`** (`gz.msgs.WorldStatistics`; VERIFIED in `libgz-sim8.so.8` of the official image). The monitor takes `sim_time` and divides its progress by the **host's monotonic clock**. That is the global simulator pace, independent of any vehicle's message rate. Gazebo's own `real_time_factor` field is logged alongside for comparison.

Cross-check from evidence: the SITL lockstep clock (`SYSTEM_TIME.time_boot_ms`) gave **0.334** for both vehicles in run `2F1c_20261120T163226Z`, steady across 15-s segments. Vehicle message rates (1 Hz telemetry arriving every 3 s of wall-clock time) are a *consequence* of RTF, not its measure.

**`scripts/rtf_monitor.py`** (read-only; it never sends anything):
- **Input:** `docker exec $C bash -lc 'gz topic -e -t /stats' | python3 -I scripts/rtf_monitor.py --out … --status … --fail-file …`. It runs on the worker host from §6c until §13.
- **Columns, once per second:** timestamp; sim time; instantaneous RTF; **5-s rolling RTF**; **15-s average RTF**; **minimum RTF**; Gazebo's RTF; **CPU %**; **GPU util %** and memory; **RAM used and available**; **active UAVs** (`arducopter` processes); gate.
- **Gate:** FAIL when the 5-s rolling RTF stays below **0.50 for 15 s**. It is latched. It prints `PERFORMANCE_GATE FAIL …` with current, 15-s average and minimum RTF, UAVs, CPU and GPU, and writes `80_RTF_GATE_FAIL.json`.
- **Robustness:** paused samples are ignored; a simulator restart resets the history; no GPU means UNKNOWN, never a crash.

**Flight RTF rule as written into §6c** (no new vehicle commands):
1. **Before takeoff,** immediately before §9: if `rtf_avg_15s` < 0.50 or the gate is FAIL, **do not start the mission and do not arm**. Report the figures and wait for the user.
2. **In flight,** on `PERFORMANCE_GATE FAIL`: start nothing further and **send no vehicle command**. Report immediately: RTF, 15-s average, minimum, UAV count, CPU and GPU, each vehicle's phase and armed state. Then wait.
   - The mission's own automatic safety logic continues.
   - The single verified SIGINT is used only where §10 or §11 already require it or the user instructs it. SIGINT recovery is UNVERIFIED live.
3. **Never** freeze the simulator, stop containers or kill processes because of RTF; escalate under §11 J.

The live `/stats` stream format is UNVERIFIED until the next simulator session. The parser was tested against the documented text format.

## 5. Tests

| Suite | Result |
|---|---|
| `tests/test_phase2f_rev10.py` (new) | **27 passed**. D1 argument count and no-leak; `TELEMETRY_INIT` with flight authorization; `REQUEST_MESSAGE` still needs the Appendix A authorization; unauthorized telemetry init; refused after mission start; gate NORMAL accepts telemetry-init records but refuses Appendix A commands; never-armed permits a stopped flight run; missing or wrong authorization and a rewritten command refused; D2 stop block (2 file cases plus a missing-marker refusal); D4 tlog copy; **§6b functional** (both vehicles PASS; a vehicle-1 failure blocks and never touches vehicle 2); section order; RTF parser; RTF 0.334 fails after 15 s and latches; 0.633 passes; a short dip does not fail; a dip over 15 s fails; restart and pause; global-time only, nothing sent; host metrics; §6c rule text |
| Phase 2F gate, probe and `EXTENDED_SYS_STATE` tests | 45 + 44 + 23 passed |
| Full offline suite (main VM) | **1207 passed, 1 xfailed**, rc 0 (runbook §0 updated to 1207) |
| Worker offline suite | 1056 passed, 5 skipped, 1 xfailed |
| Shell syntax | **30 of 30** runbook bash blocks; embedded helpers and gate pass; the probe parses |
| Secret scan | Clean (see the commit) |

Two test-harness issues were found and fixed while writing the tests; neither was a runbook defect:
- a fake recorder left as a zombie child;
- a JSON integer compared with a string.

## 6. Remaining blockers

1. **RTF versus the flight rule (decision needed).** 2 UAVs on the ground: about 0.33 (Phase 2E F2 0.331; Appendix A 0.334), so the pre-takeoff rule says **do not arm**. Options for the user:
   - (a) a **single-UAV** first flight (ground 0.52–0.54, marginal; airborne 0.84). This needs a 1-UAV variant of the runbook, which is not written;
   - (b) apply the 0.50 threshold to **airborne** RTF only, with a lower pre-takeoff floor;
   - (c) improve simulator performance first. The main Gazebo thread is the bottleneck (Phase 2E: 73–81 % of one core).
2. `FLIGHT_AUTHORIZATION.txt`: the user's verbatim flight authorization must exist before §6b.
3. All mission-path safety behaviour (steps B–E, SIGINT recovery) is mock-only; the first flight is its first live exercise.
4. Live `/stats` format: UNVERIFIED until the next session (the monitor fails safe: no samples means no PASS).
5. D-B1 (no protection after an abrupt mission death) and D-B3 (accepted limitation) unchanged; the official `uavsim down` SIGKILLs MAVProxy internally.
6. The worker is running with its container idle.

## 7. Readiness

| Question | Answer |
|---|---|
| First controlled flight | **BLOCKED** until the RTF decision (item 1). As written, a 2-UAV flight would stop before arming. Everything else (revision 10, worker sync, monitor, tests) is ready |
