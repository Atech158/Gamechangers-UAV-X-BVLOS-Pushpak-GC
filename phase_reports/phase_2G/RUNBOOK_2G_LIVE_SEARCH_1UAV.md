# Runbook 2G-L1: First Live Single-UAV Autonomous Search (PREPARED; NOT EXECUTED; NOT AUTHORIZED)

| | |
|---|---|
| Revision | 2 (2026-11-21). Rev 2 (step 2G-3): camera-gap handling in G7/G8/G10; radio-range expectation for G8/G10; first-flight checklist `FIRST_SEARCH_FLIGHT_ACCEPTANCE_CHECKLIST.md`; checksums regenerated. Rev 1: initial |
| Base procedure | `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` **revision 11 with `NV=1`** (the validated 2F-1s path). Every 2F gate, helper and embedded tool is reused **unchanged**. This runbook only adds or replaces the steps marked **G** |
| Mission | `config/uavsim_1uav_search_sweep.yaml`. One UAV (sysid 1), layer 20 m. Search area `[-250, -130, -100, 100]` ENU: 4 north-south lanes, 37.4 m apart, 1,038 m, about 208 sim-s at 5 m/s. Revisits **off** (`revisit: 0`). Camera pipeline **on** (ArUco detection and GCS reporting). Then the existing staggered return to its own pad, landing and confirmed disarm |
| Pre-arm RTF gate | **0.50, unchanged** (2F §6c). The last measured 1-UAV ground RTF was 0.451–0.483, so **as things stand this run stops before arming**, by design |
| Status | No step of this runbook has been run. A live run needs the user's verbatim authorization (§G-AUTH) and the preconditions in §G0 |

Labels: VERIFIED (offline, this commit), PLANNED, UNVERIFIED (never live), BLOCKED.

## G0. Preconditions (stop if any fails)

- [ ] The user's verbatim authorization (§G-AUTH) naming the `RUN_ID`, written to `$RUN/FLIGHT_AUTHORIZATION.txt` before 2F §6b.
- [ ] The worker is reachable, and the simulator lock is free and taken by this run (§G1).
- [ ] Full offline suite at this commit: **1317 passed, 1 xfailed** (2F rev 11 count 1245 + 29 step 2G-1 + 30 step 2G-2 + 13 step 2G-3). Any other count means STOP.
- [ ] File checksums match `phase_reports/phase_2G/evidence/SHA256SUMS_2G_L1`:
  ```bash
  # [MAIN VM]
  cd /home/azureuser/uavx-project && sha256sum -c phase_reports/phase_2G/evidence/SHA256SUMS_2G_L1   # every line OK
  ```
- [ ] 2F §0 items still apply. The step-E checksum deviation of `swarm_orchestrator.py` is expected and explained: 2F-1s and steps 2G-1/2G-2 changed it, see `phase_reports/phase_2G/STEP_2G_*`.

## G1. Run identity, lock, assets, sync (2F §1–§3 with three additions)

```bash
# [MAIN VM]
export NV=1 RUN_ID=2G1_SEARCH_01            # a NEW run id; the 2F1s authorization was single-use
# then run 2F §1, §0 (suite + shas), §2 and §3 exactly as written (they read NV and RUN_ID)
```

**Additions** (one block on the worker, before 2F §4):
```bash
# [WORKER] G1: exclusive simulator access (other sessions share pushpak-spot) and the two new tools staged
source ~/gpu_worker/bench/2f1c/env.sh
if ( set -C; echo "SESSION_LOCK_OWNER=phase2g owner=run $RUN_ID since=$(date -u +%FT%TZ)" > ~/gpu_worker/bench/SIM_LOCK ) 2>/dev/null; then
  cd $PRJ && sha256sum config/uavsim_1uav_search_sweep.yaml src/uavx/flight/search_sweep.py scripts/check_camera_frames.py \
    scripts/search_plan_check.py scripts/uavsim_camera_bridge.py | tee $RUN/G1_worker_sha.txt   # must equal SHA256SUMS_2G_L1
else
  echo "STOP: SIM_LOCK held: $(head -1 ~/gpu_worker/bench/SIM_LOCK). Start nothing."
fi
```
- §3's sync copies `src`, `scripts` and `config` without deleting, so the new files arrive with it. **Never `02_sync_source.sh`.**
- Release the lock only in §G9, after cleanup.
- If the lock is held, do nothing else: no container, no simulator.

## G2. Container, bring-up, affinity, RTF monitor: 2F §4.0, §4, §5, §6, §6c UNCHANGED

- **Same scenario as 2F-1s:** `official_1uav.yaml` (sha `198d1dee…`), official parm `82fca059…`, seed 1308.
- **No organizer asset is changed.**

## G3. Camera bridge start and frame validation (NEW; before §6b)

The bridge is ours (`scripts/uavsim_camera_bridge.py`).
- It runs inside the container under ROS 2 Humble.
- It subscribes to **exactly** the manifest topic of the vehicle and forwards frames to `127.0.0.1:15800` (host network).
- If nobody listens it drops frames, and it reconnects every second.
- It sends nothing to any vehicle.

```bash
# [WORKER] G3: paste as ONE block
source ~/gpu_worker/bench/2f1c/env.sh; cd $PRJ
TOPIC=$($PY -I -c 'import json,sys; v=json.load(open(sys.argv[1]))["vehicles"][0]; print([s["ros"]["topic"] for s in v["capabilities"]["sensors"] if s.get("id")=="camera"][0])' $RUN/manifest.json)
VN=$($PY -I -c 'import json,sys; print(json.load(open(sys.argv[1]))["vehicles"][0]["name"])' $RUN/manifest.json)
echo "camera topic $TOPIC vehicle $VN" | tee $RUN/G3_camera.txt
case "$TOPIC" in "/$VN/"*) ;; *) blocked "G3: manifest camera topic $TOPIC does not name vehicle $VN";; esac
docker cp scripts/uavsim_camera_bridge.py $C:/tmp/uavx_phase2e/uavsim_camera_bridge.py
docker exec -d $C bash -lc "source /opt/ros/humble/setup.bash; python3 /tmp/uavx_phase2e/uavsim_camera_bridge.py --topic $TOPIC --uav-id $VN --port 15800 > /tmp/uavx_phase2e/bridge_$RUN_ID.log 2>&1"
sleep 5
docker exec $C bash -c 'pgrep -fc "[u]avsim_camera_bridge.py"' | tee -a $RUN/G3_camera.txt        # must print 1
taskset -c 0,1 $PY -I scripts/check_camera_frames.py --manifest $RUN/manifest.json --vehicles 1 --port 15800 \
  --seconds 60 --min-frames 5 | tee $RUN/G3_camera_check.json; echo "camera check exit ${PIPESTATUS[0]}" | tee -a $RUN/G3_camera.txt
```

**PASS** (VERIFIED offline, `tests/test_phase2g_2_revisit.py`, `check_camera_frames`):
- at least 5 frames from `$VN` on exactly `$TOPIC`;
- 640×480, size = step × height;
- strictly increasing simulation stamps;
- no foreign vehicle or topic, and no protocol error.

At ground RTF 0.48 the camera's 10 Hz simulated rate is about 4–5 frames per wall second, so 60 s is ample.

**FAIL:**
1. Stop the bridge: `docker exec $C bash -c 'for p in $(pgrep -f "[u]avsim_camera_bridge.py"); do kill $p; done'` (SIGTERM, our process only).
2. Record it with `blocked "G3 camera check failed"`.
3. Go to 2F §13 **NEVER-ARMED**.

The checker has exited before the mission starts, so port 15800 is free for the mission's receiver; the bridge reconnects to it.

## G4. Manifest compatibility and search-plan verification (NEW; read-only)

```bash
# [WORKER] G4
source ~/gpu_worker/bench/2f1c/env.sh; cd $PRJ
$PY -I scripts/search_plan_check.py --config config/uavsim_1uav_search_sweep.yaml --manifest $RUN/manifest.json \
  > $RUN/G4_search_plan.json; echo "plan check exit $?" | tee -a $RUN/G4_search_plan.txt
$PY -I -c 'import json,sys; o=json.load(open(sys.argv[1])); v=list(o["vehicles"].values())[0]; print(o["verdict"], o["problems"], "lanes", v["lanes"], "alt", v["altitude_m"], "first pass", v["first_pass_flight_est_sim_s"], "/", v["usable_endurance_sim_s"], "min margin", v["min_geofence_margin_m"], "topic", v["camera_topic"])' $RUN/G4_search_plan.json | tee -a $RUN/G4_search_plan.txt
```

The checker builds the plan **exactly as the mission does** (same loader, manifest binding, selection, altitude plan and `SearchSweep.plan`).

**PASS** requires:
- **identity:** one vehicle (sysid 1);
- **camera topic** attributed to it;
- **layer** within the ceiling (40 m);
- **geofence:** every waypoint inside the bound geofence less 10 m. VERIFIED on the run-01 manifest: minimum margin 150 m;
- **budget:** sweep estimate within `max_search_sim_s` (600);
- **endurance:** first-pass flight estimate (climb allowance + hold + sweep + return + landing reserve) within endurance × 0.75. Run-01 manifest: 348 against 900 sim-s.

Then 2F §7 runs unchanged (identity, sysid, endpoints, landed and disarmed). Any FAIL: STOP, then **NEVER-ARMED** cleanup (§G9).

## G5. Telemetry init, identity probe, pre-arm RTF: 2F §6b, §7, §6c rule 1 UNCHANGED

The pre-arm check reads `80_rtf_status.json`. **If `rtf_avg_15s` < 0.50 or the gate is FAIL: do not start the mission, do not arm.** Report the figures and go to **NEVER-ARMED** cleanup. The 0.50 threshold is not changed by this runbook.

## G6. Mission start (replaces the command in 2F §9; the rest of §9 applies)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; cd $PRJ
DEADLINE=$(( $(cat $RUN/T0) + 1500 ))                        # T0 + 25 min (see the note below)
if [ -e $RUN/mission.pid ]; then echo "STOP: $RUN/mission.pid already exists; a mission was already started for this run"; else
( PYTHONDONTWRITEBYTECODE=1 bash -c 'echo $$ > "$1/mission.pid"; exec taskset -c 0,1 "$2" -u scripts/run_swarm_mission.py \
    --config config/uavsim_1uav_search_sweep.yaml --sim-mode sitl --flight-backend ardupilot \
    --uavsim-manifest "$1/manifest.json" --duration 1200 --smoke-test --log-dir "$1/run" \
    --deadline-epoch "$3"' launcher "$RUN" "$PY" "$DEADLINE" > $RUN/mission_console.txt 2>&1
  echo "exit=$? at $(date -u +%FT%TZ)" > $RUN/mission_exit.txt ) &
fi
sleep 3
MPID=$(mission_pid_verified) && echo "mission pid VERIFIED: $MPID" || echo "mission pid NOT VERIFIED (reason above)"
oplog "search mission started, pid file $(cat $RUN/mission.pid), verified '${MPID:-NO}', deadline_epoch $DEADLINE"
```

- **Deadline T0 + 1500 s wall:**
  - bring-up and the G3–G5 checks take about 250 s;
  - the first-pass flight is about 348 sim-s, which is ≤ 700 s wall at RTF ≥ 0.50 (the gate);
  - staggered recovery takes about 60 sim-s.

  At the deadline, progression stops and recovery follows. Recovery is never cut short (2F §10).
- Start the recorder, samplers, console pane and liveness pane exactly as 2F §9 and §12.
- Add these console patterns: `Search strip`, `Search sweep finished`, `Search sweep rejected`, `SEARCH_`, `CAMERA_STALE`, `CAMERA_RESUMED`, `CAMERA_FIRST_FRAME`. A `CAMERA_STALE` line calls for no action. Record it with `oplog`; the flight continues by design.
- **Every 2F §10 decision-table time shifts by +13 min:** T0+12:00 → T0+25:00, T0+12:30 → T0+25:30, T0+16:30 → T0+29:30. The S1–S7 states and actions are unchanged.

**Expected wall bounds** (VERIFIED code): each leg times out after max(60 s, distance / (5 m/s × 0.25)); a 200 m lane is about 160 s wall. A leg timeout, an undelivered command or the 600 sim-s budget ends the sweep with a `hold`, then recovery.

## G7. What the mission does (VERIFIED code and mock; UNVERIFIED live)

| Phase | Behaviour | End |
|---|---|---|
| CHECK | Plan as in G4; a rejected plan sends no waypoint | `SEARCH_PLAN_REJECTED` → recovery |
| HOLD | 5 sim-s at 20 m over the pad | — |
| SEARCH | 8 waypoints through the command gate; a lane counts as searched only if it was **imaged**: a frame arrived within 3 sim-s of its far end and no camera gap overlaps it (step 2G-3). A camera gap (no frame for 3 sim-s) logs `CAMERA_STALE` and **never stops the flight**. Detection and reporting run in parallel | all reached and imaged: `SEARCH_COMPLETE`; all reached but some flown blind: `SEARCH_INCOMPLETE_IMAGING`; budget: `SEARCH_BUDGET_EXHAUSTED`; timeout or undelivered command: `SEARCH_PARTIAL`; deadline, signal or safety event: that reason |
| RECOVERY | Existing staggered return to its own pad, descent, strict confirmation (disarmed, ≤ 0.5 m, fresh data) | exit 0 / 3 / 4 as in 2F |

The safety tick runs throughout: geofence, battery (20% return, 10% critical), failsafe supervisor, deadline. Revisits are off; enabling them is a separate, later authorization.

## G8. Detection and GCS reporting checks (after S7)

```bash
# [WORKER] G8: read-only
source ~/gpu_worker/bench/2f1c/env.sh
R=$RUN/run/reporting
$PY -I -c 'import json,sys; s=json.load(open(sys.argv[1])); d=s["detection_to_gcs"]; print("reports", d.get("reports_created"), "compliant", d.get("compliant"), "camera", s["camera"], "targets", list(s["targets"].get("targets", {}))[:20] if isinstance(s.get("targets"), dict) else s.get("targets"))' $R/reporting_summary.json | tee $RUN/G8_reporting.txt
for f in $R/evidence_uav/*.jpg; do g=$R/evidence_gcs/$(basename $f); [ -f "$g" ] && cmp -s "$f" "$g" && echo "OK $(basename $f)" || echo "MISMATCH $(basename $f)"; done | tee -a $RUN/G8_reporting.txt
grep -c "frames_received\|Camera frame receiver listening" $RUN/mission_console.txt | tee -a $RUN/G8_reporting.txt
```

What to record:
- reports created;
- camera events from `fleet_diagnostics.search.camera_events` in the summary JSON (expected: one `CAMERA_FIRST_FRAME`, no `CAMERA_STALE`) and `lanes_not_imaged` (expected `[]`);
- per-report latency status under the hop model (assumed 250 kB/s; **not a radio measurement**).
  - **Expected LATE:** the search area is 115–235 m from the GCS at (−365, 0), beyond the 100 m radio range (official file: 50 m). A lone UAV holds its reports and delivers them over its pad on return. This is VERIFIED offline (`test_phase2g_3_camera_e2e.py`: delivered with identical evidence, about 30 s, LATE).
  - Meeting the 10 s requirement needs a relay vehicle. That is not a defect of this run;
- UAV evidence equal to GCS evidence, byte for byte;
- camera frames received and accepted.

**Scoring:**
- The official scenario's site positions are hidden, and the stack never reads them.
- Detection accuracy can only be scored **after** the run against the organizer's post-run data, if available (UNKNOWN).
- No ground truth is read at runtime.
- 0 reports is a valid outcome if no site was inside the 4 lanes' footprint at the time.

## G9. Return-to-home, landing confirmation, cleanup (2F §12–§14 plus bridge and lock)

- **Landing evidence:** 2F §12 "After the run" (stop the recorder, then the `state` probe and analysis with `--layers 1=20`).
- **NORMAL gate:** 2F §13 unchanged. It requires exit 0, `Recovery confirmed…`, `CONFIRMED_LANDED_DISARMED`, nobody airborne, and a fresh independent probe TRUE.
- **Expected end:** `SEARCH_COMPLETE`.
  - `SEARCH_BUDGET_EXHAUSTED` or `SEARCH_PARTIAL` with confirmed recovery still exit 0 and pass the gate, but they are **not** a search success; record them as such.
- **Before `uavsim down`** (inside the permitted gate block, after `CLEANUP_PERMITTED`), and in every NEVER-ARMED path, stop the bridge:
  ```bash
  docker exec $C bash -c 'for p in $(pgrep -f "[u]avsim_camera_bridge.py"); do kill $p; done'; sleep 1
  docker exec $C bash -c 'pgrep -fc "[u]avsim_camera_bridge.py"'      # must print 0 (bridges survive uavsim down)
  ```
- **After cleanup, release the lock:** `grep -q "owner=run $RUN_ID" ~/gpu_worker/bench/SIM_LOCK && rm -f ~/gpu_worker/bench/SIM_LOCK`.
- **Exit 3 or 4, or any BLOCKED:** 2F §11 J, unchanged. Keep the lock and escalate.
- **Copy-back:** 2F §14. It also brings back `G*.txt`, `G*.json`, `$RUN/run/reporting/` (summary, events, evidence) and the bridge log (`docker cp $C:/tmp/uavx_phase2e/bridge_$RUN_ID.log $RUN/consoles/`).

## G10. Acceptance (first live search)

All of these are required:
1. G3 camera check PASS and G4 plan check PASS.
2. Pre-arm RTF ≥ 0.50 (unchanged rule).
3. Armed on sysid 1 only; 0 commands to any other sysid (command ledger).
4. `SEARCH_COMPLETE`: all 8 waypoints reached, coverage fraction 1.0, `lanes_not_imaged` `[]`, no `CAMERA_STALE`.
5. No geofence, speed or altitude violation in `safety_timeline`.
6. Camera frames received throughout SEARCH.
7. Every created report reached the GCS with matching UAV/GCS evidence and no integrity failure. LATE is expected out of radio range (G8); 0 reports is valid if no site was in the 4 lanes.
8. Exit 0, `CONFIRMED_LANDED_DISARMED`, landing within 1 m of its own pad.
9. Cleanup through the NORMAL gate; bridge stopped; lock released; evidence copied back.

## G-AUTH. Authorization text required from the user (template; not an authorization)

> I authorize ONE single-UAV autonomous search flight in the simulator, run <RUN_ID>, on the Azure worker pushpak-spot, using the official UAVSim 1-UAV scenario and vehicle ardupilot_iris_gimbal_0 (sysid 1) only. Procedure: phase_reports/phase_2G/RUNBOOK_2G_LIVE_SEARCH_1UAV.md revision 1 on top of Phase 2F runbook revision 11 with NV=1. Mission: config/uavsim_1uav_search_sweep.yaml (take off to 20 m, sweep the 4-lane area [-250,-130,-100,100] once with the camera on, report detections to the GCS model, return to its own pad, land, confirm disarmed), revisits off. Conditions: the camera bridge and both G3/G4 checks must pass; all existing gates, limits and timeouts apply; the 0.50 pre-arm RTF rule applies unchanged; deadline T0+1500 s; no manual flight command; cleanup only through the documented gates. A blocked-run teardown needs my separate authorization.

## Remaining requirements before an authorized live search flight

1. **The RTF gate:** with 0.50 unchanged, the run proceeds only if the worker actually measures ≥ 0.50 on the ground (last 0.451–0.483). Options, all the user's decision:
   - re-measure (Spot host variance is about ±9%);
   - a faster-CPU worker;
   - an evidence-based change to the gate (not proposed here).
2. The user's verbatim authorization (§G-AUTH) with a new `RUN_ID`.
3. A worker sync (2F §3) of this commit, and a re-check of the worker's checksums.
4. A free simulator lock (shared worker).
5. Live UNVERIFIED items, which the first run will exercise:
   - the bridge-to-receiver path on the fleet path, never live since 2F;
   - detection while moving at 5 m/s, never live (2E detected only at hover);
   - the search waypoint flow and arrival tolerance (3 m);
   - leg-timeout sizing at the live RTF.
