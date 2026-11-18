# Phase 2F: Appendix A (Disarmed SITL Validation) Readiness

| | |
|---|---|
| Date | 2026-11-18 |
| Scope | Read-only preparation for runbook revision 6 Appendix A: `uavsim up` with the official 2-UAV scenario, **no mission process**, **both vehicles disarmed** throughout. **Nothing here was executed against the simulator.** No live telemetry was taken |
| Checks performed | Main VM (read-only). The worker over SSH, read-only only: identity, IMDS fields, `docker ps -a`, image list, process, port and tmux listings, file hashes, tool versions. No container was started, no simulator run, no Azure action |
| Labels | VERIFIED, REPORTED, PLANNED, BLOCKED, UNKNOWN |

## Verdict

**Appendix A can be proposed for separate approval.** The technical prerequisites on the worker are present (§1). The missing items are procedural and are listed in §5. Appendix A has **not** been run.

**The two-UAV flight is NOT GO.**

## 1. Worker state (VERIFIED, read-only, 2026-11-18 ~18:48 UTC)

| Item | Finding |
|---|---|
| Reachability | `ssh -o BatchMode=yes pushpak-spot true`: **rc 0**. SSH alias `pushpak-spot`: user `azureuser`, key `~/.ssh/pushpak_spot`, `IdentitiesOnly yes`, private VNet address `172.16.x.x`, host key present in `known_hosts` |
| **The worker is RUNNING** | Up 1 h 14 min at the time of the check. **This task did not start it.** It accrues Spot charges while running. Deallocating it needs the user's decision |
| Identity (IMDS) | Name `pushpak-spot`, CentralIndia, `Standard_NC8as_T4_v3`, priority **Spot**, **evictionPolicy Deallocate** (the disk survives an eviction). Hostname `pushpak-spot` |
| Scheduled events (eviction notice) endpoint | Returned an empty body: UNKNOWN. The runbook does not monitor it |
| GPU | Tesla T4, idle (0 MiB) |
| Official image | `theamanansari/meity-uav-challenge@sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b`. Matches the main-VM record and the pinned digest in `04_start_gpu_container.sh` |
| Container `meity_uav_challenge` | `Exited (143) 9 days ago`. The §4.0 check would PASS on this state |
| Simulator processes, ports 14650/14660/14750/14751/5760/5770 | 0 processes; no listeners |
| tmux sessions | None |
| `~/gpu_worker/bench/scripts/04_start_gpu_container.sh` | sha prefix `138510c2…`, equal to the reviewed repository copy |
| `~/gpu_worker/bench/2f1c/` | Absent (expected; §1 of the runbook creates it) |
| Worker Python and tools | `~/uavx-env` Python 3.14.10; pymavlink 2.4.49 (needed by `vehicle_probe.py`); `taskset`, `ss`, `pgrep`, `tmux`, `mpstat`, `pidstat`, `rsync` present |
| **Worker source** | **Stale.** `swarm_orchestrator.py` sha `4631a7c6…` ≠ main `29609949…`; `fleet_safety.py`, `recovery_supervisor.py`, `command_delivery.py` and `check_mission_liveness.py` are absent. Appendix A runs no mission, so this does not block Appendix A. The 2F-1c run needs the runbook §3 non-destructive sync. **Never `02_sync_source.sh`** |

## 2. Official scenario, ports and configuration

| Item | Value | Status |
|---|---|---|
| Scenario asset | `phase_reports/phase_2E/evidence/live/scenarios/official_2uav.yaml`, sha `9ff6c3bf…f55e`. It differs from the official 1-UAV file only in `count: 1 → 2`; it points to `/tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm` | VERIFIED |
| Official parm | `phase_reports/phase_2D/evidence/gazebo-iris-gimbal.official.parm`, sha `82fca059…26282f`. **Not** the workspace copy (`2ce0d349…`) | VERIFIED |
| Official repository (main VM) | `~/meity_grand_challenge` HEAD `d42d39e`, 4 local changes. The worker's copy was not inspected | VERIFIED (main VM) |
| MAVLink endpoint | `14650 + 10·index`, giving **14650** (vehicle 0) and **14660** (vehicle 1). This is the mission's link | VERIFIED (official `forest_rescue.yaml`, `mavros.launch.py`) |
| extra_out | `127.0.0.1:1475{index}`, giving **14750** and **14751**. This is the probe and recorder link | VERIFIED (official scenario files) |
| SITL TCP (MAVProxy master) | `5760 + 10·N`, giving **5760** and **5770** | VERIFIED (official `registry/backends/ardupilot/adapter.py`) |
| sysid | `first_sysid + index`, giving **1** and **2** | VERIFIED (official `allocator.py`) |
| Vehicle names and pads | `ardupilot_iris_gimbal_0` at (−356, −15) and `_1` at (−356, −9) | REPORTED (F2 manifest). Checked live by runbook §7 |
| EXTENDED_SYS_STATE on extra_out | — | **UNKNOWN.** This is the central question Appendix A answers |

## 3. Commands that would start the simulator (identified, NOT executed)

From runbook revision 6, in order:
1. **§1** run identity, `env.sh` and `helpers.sh`, plus **§2** asset staging. Main VM, plus `ssh` or `rsync` to the worker.
2. **§4.0 + §4**: `prestart_check`, then `bash $A/04_start_gpu_container.sh`. This **starts the Docker container**; its `docker rm -f` runs only after `PRESTART_OK`.
3. **§5**: `docker cp` of the scenario and parm, then the in-container sha check, then:

   ```bash
   timeout 420 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim up $SC --team pushpak_2f1c --seed 1308"
   ```

   This **starts Gazebo, ArduPilot SITL and MAVProxy**.
4. **§6** affinity keeper. **§7** identity assertions and the `vehicle_probe.py state` pre-check.
5. Appendix A steps 1–7. **§8 and §9 (preflight and mission start) are NOT part of Appendix A.**
6. Cleanup via the **§13 NEVER-ARMED** path. Or, if anything is BLOCKED, §11 J.

Optionally, before step 3, `./bin/uavsim plan $SC` inside the container. The official CLI describes it as "validate and show the allocation, start nothing". It needs the container, so it happens after step 2.

## 4. Appendix A execution checklist (PLANNED; for the approved session only)

**Before the session:**
- [ ] The user's **separate written authorization** of Appendix A, naming: disarmed only, no mission, the worker, and the time window.
- [ ] A human re-review of revision 6 (the assistant's re-review is not independent). Decide whether to fix RV6-1 to RV6-3 first. Recommended: fix **RV6-2** before Appendix A, since it directly concerns Appendix A step 5.
- [ ] Confirm the worker is in the intended state. It is **running now**; decide whether to keep it running until the session or deallocate it (user decision).
- [ ] Main VM: the §0 suite check (expect 1068 passed, 1 xfailed) and the sha checks.
- [ ] One operator named; a tmux session on the worker.

**During the session (stop at the first failure):**

| Step | Pass criterion | Stop criterion |
|---|---|---|
| §4.0 | `PRESTART_OK` | Any refusal (nothing is removed) |
| §4 | `Setup complete`; 0 simulator processes | Container fails to start |
| §5 `up` | `up rc=0`; manifest copied; in-container sha matches | `up` fails, or the manifest is missing: §13 NEVER-ARMED, or §11 J if there is no manifest |
| §6 | Affinity verified | Mismatch: §13 NEVER-ARMED |
| §7 | `IDENTITY OK`; probe verdict TRUE; foreign `{}`; positions ≤ 2 m from the pads | **EXTENDED_SYS_STATE absent** (verdict UNKNOWN): record it as the key finding, then §13 NEVER-ARMED. **Do not continue to step 4** |
| A1 ports | A second probe gets `BLOCKED_PORT_IN_USE`; recorder end marker present; ports free afterwards | Otherwise stop |
| A2 streams | Each of HEARTBEAT, EXTENDED_SYS_STATE ON_GROUND, GLOBAL_POSITION_INT, GPS fix ≥ 3, and SYS_STATUS present and fresh. A 60 s `record` gives the per-message intervals | Missing streams: record them and stop |
| A3 positions | ≤ 2 m from the pads; foreign `{}` | Otherwise stop |
| A4 command delivery | Only through the revision 6 capture-verify-send block, both vehicles disarmed. The target shows `custom_mode` 9 within 10 s; the other vehicle is unchanged; both stay disarmed; the previous mode is restored | **Any NO SEND; any wrong-vehicle change; any arming: FAIL, stop, record** |
| A5 gate | NEVER-ARMED gate PERMIT, run **before** A4 (see RV6-2), and REFUSE in the separate `gate_test` directory | Otherwise record |
| A6 tlogs | Located; growing; whether the A4 commands appear in them | Not found: UNKNOWN (record) |
| Cleanup | §13 NEVER-ARMED PERMIT, then `uavsim down`, then 0 processes. Write `13_cleanup_done.txt` | Refusal: §11 J |

**Evidence required:**
- the run directory: `00_*`, `01_up.txt`, `manifest.json`, `04_prestart_check.txt`, `04_container_start.txt`, `11_*`, `20_*`, `21_*`;
- the A1–A6 outputs: probe JSON, `30_record*.csv`, the `A4_pre_send_*` pane captures, the operator log;
- `13_cleanup_gate.txt`, `07_down.txt`, `13_cleanup_done.txt`;
- the consoles and the tlog listing;
- the §14 copy-back with sha manifests;
- a short Appendix A report that re-labels items to "VERIFIED (live, disarmed)" **only** where the evidence shows them.

## 5. Missing prerequisites and authorizations

| # | Item | Status |
|---|---|---|
| 1 | Separate user authorization of Appendix A | **Not given** |
| 2 | Human (organisationally independent) re-review of revision 6 | PLANNED |
| 3 | RV6-2 fix (Appendix A send log versus the never-armed gate) | PLANNED, recommended before Appendix A |
| 4 | Decision on the worker's running state (cost) | User decision |
| 5 | Worker source sync (runbook §3) | Not needed for Appendix A; needed for 2F-1c |
| 6 | MAVProxy pane text, tmux `=name` support, scrollback depth | UNKNOWN until A4. The block refuses safely if any of them is missing |
| 7 | Eviction-notice monitoring | UNKNOWN; not part of the runbook |

**Recommendation:** propose Appendix A to the user for separate approval once item 2 is done and item 3 is decided.

**Do not run Appendix A, and do not mark the two-UAV flight GO.**
