# Phase 2F: Appendix A Live (Disarmed) Validation, Run `2F1c_20261119T160152Z`

| | |
|---|---|
| Date | 2026-11-19, 16:01–16:07 UTC |
| Authorization | "Appendix A disarmed simulator validation only. No arming, takeoff, movement, waypoint mission or autonomous flight." Explicitly also: "Do not issue ARM, TAKEOFF, waypoint, movement or LAND commands." Recorded verbatim in `APPENDIX_A_AUTHORIZATION.txt` |
| Runbook | `RUNBOOK_2F_1C_LIVE_2UAV.md` revision 7 at commit `15b8c92`. Blocks executed verbatim (extracted from the runbook) |
| Worker | `pushpak-spot`, `Standard_NC8as_T4_v3`, Spot, eviction policy Deallocate (IMDS) |
| Evidence | `phase_reports/phase_2F/evidence/live/2F1c_20261119T160152Z/`: the main-VM records, `worker/` (copied back, two frozen snapshots with verified receipts) and `main_vm_session/` (command outputs, IPs masked) |
| **Result** | **BLOCKED at runbook §7.** A live tool defect (§3) prevented the independent probe from running. The simulator is still running under the §11 J hold; cleanup needs the user's J5 authorization |

**No vehicle command of any kind was sent.** No mission process was started. Nothing was armed, and no MAVLink was sent by any tool. `manual_commands.log` does not exist.

## 1. Steps performed and results

| Step | Check | Result |
|---|---|---|
| Preflight (main VM) | Git HEAD `15b8c92` = `techfest/main`, working tree clean | **PASS** |
| | §0: step E checksums | **PASS**, 10/10 OK |
| | §0: offline suite | Not re-run; tree identical to the run at 1103 passed, 1 xfailed (`00_suite_note.txt`). Deviation: Appendix A runs no mission code |
| Worker state | Identity from IMDS; the VM had just booted; container `Exited (143)`; 0 simulator and 0 mission processes; telemetry ports free; no tmux | **PASS** |
| §1 run identity | `env.sh`, `helpers.sh` (sha `8a9ba4a8…`, equal on both hosts), run directories | **PASS** |
| §2 assets | Scenario `9ff6c3bf…`, official parm `82fca059…`, keeper `43bbb45a…`, container script `138510c2…`, `vehicle_probe.py` `893764dd…`, `cleanup_gate.sh` `648987b0…`: equal on the main VM and the worker. Only the fleet count differs from the official 1-UAV scenario | **PASS** |
| §3 source sync | **Not run (deviation).** Appendix A starts no mission, so it needs no mission source. The worker source remains stale | — |
| §4.0 pre-start (live) | Container exited; 0 simulator processes host-wide; ports free; `MISSION_PROCESS_CHECK_OK` (RV6-3); `PRESTART_OK 16:02:34Z` | **PASS** |
| §4 container | Script sha OK, then `docker rm -f` and run (only after `PRESTART_OK`); `=== [postCreate] Setup complete ===`; 0 simulator processes | **PASS** |
| §5 bring-up | In-container scenario and parm shas correct; RV6-3 re-check `MISSION_PROCESS_CHECK_OK`; T0 16:03:48Z; `uavsim up` **rc 0 in 30 s**; manifest copied | **PASS** |
| §6 affinity | Gazebo main thread on CPU 2; its 28 other threads and both `arducopter` processes on CPUs 3–7; keeper running | **PASS** |
| **§7 identity and probe** | Names and sysids printed correctly. **Then the assertion script crashed** (`TypeError: unhashable type: 'list'`) and **`vehicle_probe.py state` crashed** in `load_manifest` (`'list' object has no attribute 'rsplit'`), exit 1, **before binding any port**. No probe verdict | **FAIL: tool defect (§3)** |
| A1 ports | Not run (probe unusable) | NOT RUN |
| A2 streams (incl. EXTENDED_SYS_STATE) | Not run (probe unusable) | NOT RUN |
| A3 positions | Not run (probe unusable) | NOT RUN |
| A4 command routing | **Not run.** The documented command is `mode LAND`, which the authorization explicitly forbids ("Do not issue … LAND commands"), and a substitute would be improvisation. It was also blocked by §7 | NOT RUN (authorization conflict) |
| A5 cleanup gate | The NEVER-ARMED gate, run in the documented `if` block: **REFUSED** (`unresolved safety condition(s) recorded in $RUN/BLOCKED`). Nothing was stopped. The PERMIT case could not be tested | Fail-closed behaviour **VERIFIED live** |
| A6 tlogs | Located: `/tmp/uavsim/rescue/ardupilot_iris_gimbal_{0,1}/mav.tlog`, timestamped this session. **Growing**: +16.3 KB in 10 s each. Command content not checked (A4 not run) | PARTIAL |
| §11 J (blocked run) | `blocked` recorded; J1 hold. Two J2 frozen snapshots (`70_snapshot_1795104336`, 24 files; `70_snapshot_1795104415`). Each copied back, `sha256sum -c` passed on the main VM, receipt delivered, `copyback_verified_latest` OK on the worker | **VERIFIED live** (RV6-1 mechanism) |

## 2. Observations (live)

| Item | Observation | Evidence class |
|---|---|---|
| Vehicles and sysids | Manifest: `ardupilot_iris_gimbal_0` sysid 1, SITL `tcp:127.0.0.1:5760`, MAVLink `udp:127.0.0.1:14650`, extra_out `127.0.0.1:14750`, spawn (−356, −15); `ardupilot_iris_gimbal_1` sysid 2, `5770`, `14660`, `14751`, (−356, −9). Each MAVProxy pane shows `Detected vehicle 1:1` / `online system 1` and `2:1` / `online system 2` respectively | **VERIFIED** (manifest and console text) |
| Heartbeats | MAVProxy connected to each vehicle (`online system N`), parameters received (1,423), EKF3 initialised and origin set. The tlogs grow continuously | REPORTED by the console; the independent heartbeat age was **not** measured |
| Armed state | Both panes show `Mode STABILIZE` and **no `ARMED` message**. No arm command was sent by anyone (operator log; no manual-command records; no mission) | **Consistent with disarmed, but UNKNOWN by the runbook's standard**: no independent HEARTBEAT `base_mode` reading |
| Ground state (EXTENDED_SYS_STATE) | Not observed | **UNKNOWN** |
| MAVProxy pane text (for the R4 send block) | The panes contain `--master tcp:127.0.0.1:5760` / `5770` and `"--sysid" "1"` / `"2"`. The revision 7 R4 patterns would match | VERIFIED (text present) |

## 3. Defect found: the manifest endpoint format (blocks Appendix A)

**Live manifest format.** `endpoints.extra_out` is a **list**, `["127.0.0.1:14750"]`, not a string. Other endpoint keys:
- `protocol`, `sysid`, `sitl_instance`, `fdm_udp`;
- `sitl_tcp`, `mavlink`, `mavlink_udp`;
- `mavproxy`, `home`.

Two places assume a string:
1. **The §7 assertion script** (runbook) builds a set from the `extra_out` values. That raises `TypeError` because a list is unhashable.
2. **`vehicle_probe.py load_manifest`** (embedded tool, unchanged since revision 4) calls `rsplit` on the value. It raises `AttributeError`, and the probe exits 1 **before binding a port**: fail-closed, as designed.

**Consequence.** Every probe-dependent step fails: §7, A1–A3, the A4 disarmed check, and both §13 cleanup gates, whose final probe would also crash. The earlier assumption "REPORTED from the F2 manifest" was wrong for the current official UAVSim. This is the first live evidence of it.

**Proposed fix** (PLANNED; needs a runbook revision 8, regression tests and approval; **not** done here):
- In both places, accept `extra_out` as a string **or** a list with exactly one element.
- Refuse an empty or multi-element list (fail-closed).
- Add a test using the live manifest captured here.

The tool's sha will change.

## 4. Deviations from the procedure

- §3 was not run (no mission in Appendix A).
- The §0 suite was not re-run (the code tree is identical to the 1103-passed run).
- A4 was not executed: the authorization forbids LAND commands.
- The run directory uses the runbook's standard `2F1c_` prefix.

## 5. Current state (escalation, §11 J3)

- **Simulator RUNNING** on `pushpak-spot`: container `meity_uav_challenge` up, 6 simulator processes, the affinity keeper running.
- Both vehicles idle in STABILIZE with no `ARMED` message seen. Their state is not independently verified.
- **No mission process.** The recorder never started, and the ports are not held by our tools.
- `BLOCKED` records the reason. The NEVER-ARMED cleanup was refused.
- **The Spot worker is accruing charges** while the simulator runs. Eviction policy is Deallocate.
- **To end the run cleanly** (J5, simulator only), the user writes, for example: "I authorize a simulator-only teardown of run 2F1c_20261119T160152Z". That text is recorded verbatim in `SHUTDOWN_AUTHORIZATION.txt`, and then the J5 block is run. All its other gate conditions are already met:
  - the latest snapshot's receipt is verified;
  - there is no mission process;
  - the recorder is stopped.

  The run then stays FAIL.

## 6. Readiness

| Question | Answer |
|---|---|
| Appendix A | **BLOCKED.** Re-run after (1) the manifest-format fix (revision 8, tested) and (2) a decision on step 4's command: authorize `mode LAND` on disarmed vehicles for A4, or approve an alternative disarmed-safe mode change in a reviewed revision |
| First UAV flight test | **Not ready.** It needs a passed Appendix A (ground-state telemetry, probe and gates live-verified), the worker source sync, and its own separate authorization |
| Two-UAV mission | **NOT GO** |
