# Phase 1.1: First-Flight Readiness (Webots-compatible)

Date 2026-11-24. **Nothing here has been flown. No live step in this file is authorized.**
It adapts `phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` rev 11 and `phase_2G/RUNBOOK_2G_LIVE_SEARCH_1UAV.md`; their rules still apply (one SIGINT, never SIGKILL, never stop the simulator with a vehicle up). Gazebo-only steps are replaced as shown in section 3.

> **Update 2026-11-24 (decisions made):** E-D1 is implemented as autopilot LAND (`E_D1_LINK_FAILSAFE_REPORT.md`) and is ON in both files; it replaces 'operator only' below. The overlay parm must be loaded. Before any flight run `scripts/verify_link_failsafe.py` disarmed. The 20 m rule applies whenever two UAVs are airborne, takeoff and landing included; 2+ vehicles without enforcement are refused. The drill adds roughly 15 to 60 s per vehicle before arming, so set the deadline accordingly.

## 1. Configurations

| | One UAV | Two UAVs |
|---|---|---|
| File | `config/first_flight_1uav.yaml` | `config/first_flight_2uav.yaml` |
| Vehicles | lowest manifest index (sysid 1) | sysids **1 and 6** (pads 30 m apart) |
| Layers | 20 m | 20 m and 25 m |
| Profile | hold 10 s, one 40 m east leg, dwell 20 s, return to own pad, land, confirm | same, one descent at a time |
| Base file | `uavsim_1uav_short_hop.yaml` | `uavsim_2uav_short_hop.yaml` |

Limits, geofence, layers, hop and timeouts equal the base files; a test asserts this. Camera, search, relay and rotation are off.

Sysids 1 and 6 because official pads are 6 m apart. Sysids 1 and 2 would fly 6 m apart horizontally (about 7.8 m in 3D), inside the 20 m rule. The scenario must spawn sysids 1 to 6; 2 to 5 stay parked and are never connected.

## 2. Automatic gates (all must pass before the first arm command)

Existing: verified sysid on every link, battery at least 60 %, disarmed and on the ground, own pad is the recovery target, pad inside the geofence, valid layers, launch plan, verified speed limit.

Added, enabled in both files, failing closed on anything unknown:

| Gate | Rule |
|---|---|
| `strict_prearm` | manifest marks the vehicle ready; heartbeat, position and GPS at most 5 s old; GPS fix 3D; live position within 5 m of its pad; battery received, valid and at least 60 % |
| `min_prearm_rtf` | at least **0.50** over 15 wall seconds, on each vehicle's own autopilot clock |
| `enforce_min_separation` | pads and legs at least 22 m apart (20 m plus position error); in flight, under 20 m stops progression and starts recovery |
| `require_link_failsafe` | **off**, following decision E-D1; see section 6 |

The in-process RTF gate is additional. The external monitor is still mandatory, including in flight.

## 3. Procedure (only after the Webots workstream reports its gates PASS, and with authorization)

Variables: `RUN` (new evidence directory on the worker, mirrored to the main VM during the run), `MAN` (the manifest written by this bring-up), `PY`, `N` (1 or 2).

| Step | Gazebo runbook | Webots |
|---|---|---|
| Bring-up and readiness | §4, §5 | Webots workstream's accepted launcher; binary and image hashes must equal its accepted pins |
| CPU affinity | §6 | not applicable unless that workstream requires it |
| RTF | §6c reads `gz /stats` | `webots/scripts/rtf_monitor.py --evidence-dir …`; stop below 0.50 |
| Identity probe | §7 | same probe against `MAN`; exactly one owner of each UDP port at a time |
| Evidence stream | recorder on 14750+i | `webots/scripts/mavlink_evidence.py` |

Before the mission:

```bash
git -C "$PRJ" rev-parse HEAD; git -C "$PRJ" status --short          # must be the authorized commit
sha256sum "$PRJ/config/first_flight_${N}uav.yaml" "$MAN" | tee "$RUN/00_inputs.sha256"
(cd "$PRJ" && "$PY" -m pytest -q -p no:cacheprovider src/uavx/tests/test_phase1_1_first_flight.py) | tee "$RUN/01_tests.txt"
```

Mission (**armed flight: needs authorization**), started like runbook §9 so its PID and exit code are recorded:

```bash
cd "$PRJ"; cp "$MAN" "$RUN/manifest.json"; DEADLINE=$(( $(cat "$RUN/T0") + 720 ))     # T0 taken before bring-up
if [ -e "$RUN/mission.pid" ]; then echo "STOP: a mission was already started for this run"; else
( PYTHONDONTWRITEBYTECODE=1 bash -c 'echo $$ > "$1/mission.pid"; exec "$2" -u scripts/run_swarm_mission.py \
    --config "config/first_flight_$4uav.yaml" --sim-mode sitl --flight-backend ardupilot \
    --uavsim-manifest "$1/manifest.json" --duration 600 --smoke-test --log-dir "$1/run" \
    --deadline-epoch "$3"' launcher "$RUN" "$PY" "$DEADLINE" "$N" > "$RUN/mission_console.txt" 2>&1
  echo "exit=$? at $(date -u +%FT%TZ)" > "$RUN/mission_exit.txt" ) &
fi
"$PY" scripts/check_mission_liveness.py "$RUN/run/mission_liveness.json"      # read-only, repeat every 10 s
```

## 4. Abort and cleanup

| Situation | Action |
|---|---|
| Any gate fails | Nothing is armed. Report and stop; no retry without a decision |
| Abort in flight | One `kill -INT` to the verified PID in `mission.pid`. Progression stops and staggered recovery runs |
| SSH session drops | SIGHUP is now handled like SIGINT (ignored under `nohup`) |
| Deadline | Automatic stop and recovery; recovery is never cut short |
| Exit 3 or 4 | Not a pass. Exit 3: a vehicle may be airborne, do **not** stop the simulator |
| Exit 5 | Mission software failed. Read `recovery_status`; anything except `CONFIRMED_LANDED_DISARMED` is treated as exit 3 |
| Cleanup | Only after a fresh **independent** probe shows every vehicle landed and disarmed, then the launcher's own clean shutdown |

## 5. Mission-process crash

| Failure | Behaviour |
|---|---|
| Exception in mission code (takeoff, hop, safety start) | Recorded; staggered recovery through the same command gate; exit 5 (mock-tested) |
| Exception while supervising a climb | That climb is interrupted (hold, or land if on the ground), then recovery (mock-tested) |
| Exception inside recovery | No second recovery; exit 5, operator |
| Process killed, host dies, eviction | **Vehicles hover.** Liveness goes STALE (exit 2) within 10 s; operator procedure §11 D. **BLOCKED**, see section 6 |

## 6. User decisions required

1. **E-D1 (process death).** Keep operator-only (current), or approve the autopilot link failsafe: load `config/uavsim_link_failsafe_overlay.parm`, set `companion_heartbeat_sysid: 250` and `require_link_failsafe: true`. The mission then refuses to arm unless the autopilot reports it will land on loss of this process. It lands **in place**, possibly in the forest. Overlay use with Webots SITL is unverified. I recommend it for simulator flights.
2. Whether the 20 m rule applies during takeoff and landing. The official pads are 6 m apart, so a fleet on neighbouring pads cannot meet it there. The two-UAV file assumes it applies always.
3. A scenario spawning at least six vehicles for the two-UAV test.
4. Verbatim authorization per flight, naming commit, config sha, simulator pins, run ID and vehicle.

## 7. Acceptance criteria

One UAV, all required: exit 0; termination `SHORT_HOP_COMPLETE`; leg `ARRIVED`; `recovery_status` `CONFIRMED_LANDED_DISARMED`, agreed by an independent probe; landing within 2 m of its own pad; no safety event, geofence or speed violation; speed governor ACTIVE; RTF at least 0.50 before arming and monitored throughout; commands only to sysid 1; complete telemetry log, liveness FINISHED, summary, tlog and hashes mirrored to the main VM. **UNKNOWN is a fail.**

Two UAVs, additionally: the one-UAV flight has passed; minimum recorded separation at least 20 m; no overlapping descents; each ledger holds only its own vehicle's commands; vehicle clocks agree within 1 %; sysids 2 to 5 stay disarmed.

Any camera check is a separate, later test: the baseline has the camera off.

## 8. First live test

`config/first_flight_1uav.yaml`, sysid 1, one attempt. Template (fill in, do not reuse the WACC-01 text):

> I authorize ONE single-UAV autonomous simulator flight, run `<RUN_ID>`, on `<worker>`, in `<simulator and accepted binary/image hashes>`, vehicle ardupilot_iris_gimbal_0 (sysid 1) only, commit `<sha>`, config/first_flight_1uav.yaml sha `<sha256>`, following phase_reports/phase_1/PHASE_1_1_FIRST_FLIGHT_READINESS.md. Process death is handled by: `<operator only | link-failsafe overlay>`. One attempt, no retry.
