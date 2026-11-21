# Runbook: Phase 2F-1c, first live two-UAV test (PREPARED; NOT EXECUTED)

**Status:** PLANNED. **NOT a GO for live use.** Revisions 6 and 7 do not make the flight GO. It still needs:
- a re-review of revision 6;
- the Appendix A disarmed SITL validation, under its own separate authorization, passed;
- then separate user authorization of 2F-1c.

Nothing in this runbook has been run.

**Revision:** 11 (2026-11-20): **single-UAV variant 2F-1s** (below). The tools are fleet-size aware (1 or 2 vehicles, strict identity prefix gimbal_0/sysid 1, then gimbal_1/sysid 2). An explicit fleet selection of one uses the hardened fleet path in `swarm_orchestrator.py`. Tests: `src/uavx/tests/test_phase2f_1s_single_uav.py`, `tests/test_phase2f_1s_tools.py`.

### Single-UAV variant 2F-1s (first autonomous flight)

- **Fleet size:** set `NV=1` in the main-VM shell **before §1**. §1 writes it into `env.sh` (default `NV=2`). Every later block uses it:
  - §5 stages the official 1-UAV scenario (`official_1uav.yaml`, sha `198d1dee…`; the organizers' headless scenario also uses `fleet: count: 1`);
  - §6b requests telemetry for sysid 1 only;
  - §7 requires exactly 1 manifest vehicle;
  - §9 runs `config/uavsim_1uav_short_hop.yaml`.
- **Mission:** `config/uavsim_1uav_short_hop.yaml` is the approved 2-UAV short-hop config with **only** `uavsim_vehicles: "1"` and the name changed.
  - preflight;
  - takeoff to the **20 m** base layer;
  - hold 10 s simulated;
  - **one 40 m east waypoint** to (−316, −15);
  - dwell 20 s;
  - return to its own pad and land;
  - strict landed-and-disarmed confirmation.

  Geofence (ceiling 40 m), speed limits, timeouts, deadline (T0+720 s), climb monitor, command gate, recovery supervisor and exit codes are unchanged.
- **Authorization:** the user's verbatim flight authorization naming the `RUN_ID` is recorded in `$RUN/FLIGHT_AUTHORIZATION.txt` before §6b (template: `phase_reports/phase_2F/FLIGHT_AUTHORIZATION_TEMPLATE_2F1s.md`).
- **RTF:** §6c applies unchanged. One UAV measured 0.52–0.54 on the ground in Phase 2E (marginal against 0.50) and 0.84 airborne.
- **Everything else is identical:** §0–§4, §6, §6c, §8, §10–§16, §11 J. A 2-UAV run keeps `NV=2`.

**Revision 10** (2026-11-20). Changes:
- **§6b:** `EXTENDED_SYS_STATE` telemetry init added to the flight procedure (class `TELEMETRY_INIT`, `FLIGHT_AUTHORIZATION.txt`; both cleanup paths accept it).
- **D1:** `send_verified` moved into the §1 helpers with explicit arguments, so no leftover `CMD` or `V`.
- **D2:** the recorder-stop block reads `recorder.csv_path`.
- **D4:** the copy-back also copies tlogs.
- **§6c:** RTF monitor (`scripts/rtf_monitor.py`) and the user's flight RTF rule.
- **Tests:** `tests/test_phase2f_rev10.py`.

**Revision 9** (2026-11-19). It resolves the missing `EXTENDED_SYS_STATE` (245):
- **Cause:** ArduCopter 4.7.1 does not stream message 245 by default. VERIFIED by source and by run tlogs. MAVProxy forwarding and the probe endpoints are not at fault.
- **Fix:** Appendix A step 0 sends one allow-listed, recorded `long SET_MESSAGE_INTERVAL 245 1000000` per vehicle and verifies it with `vehicle_probe.py route --command 511`. The probe and gates stay passive and unchanged in what they require.
- **Not covered:** the 2F-1c mission run (§7 onward) does not yet include this step. PLANNED.
- **Tests:** `tests/test_phase2f_extended_sys_state.py`.

**Revision 8** (2026-11-19). It fixes two Appendix A blockers found live in run `2F1c_20261119T160152Z`:
- **Manifest format:** the official manifest gives `endpoints.extra_out` as a **list**. The probe's `parse_extra_out` accepts exactly one loopback `host:port` from a string or a one-element list, and refuses empty, multiple, malformed or out-of-range entries and endpoint/sysid mismatches. The §7 identity check imports the same parser, and the cleanup gates use it through the probe.
- **Command routing:** step 4 now uses the non-mutating `long REQUEST_MESSAGE 148` plus the offline `vehicle_probe.py route` verdict. The recorder logs `COMMAND_ACK` in two trailing CSV columns. An allow-list is enforced by the send block and by `cleanup_gate.sh`.

Tests: `tests/test_phase2f_probe_manifest_and_routing.py`.

**Revision 7** (2026-11-19). It closes the revision 6 re-review findings, all in runbook-embedded helpers and gates, with regression tests in `tests/test_phase2f_runbook_safety_gates.py`; no flight code changed:
- **RV6-1:** each J2 snapshot is frozen and bound to its run; the teardown gates accept only a copy-back receipt for the latest snapshot of this run (§1 helpers, J2, J5).
- **RV6-2:** every Appendix A command attempt is a `MANUAL_CMD` record of this run, and the cleanup gate verifies those records (Appendix A step 4, `cleanup_gate.sh`).
- **RV6-3:** no simulator start while any mission controller process exists (§4.0, §5).
- **J5-U:** a simulator-only teardown for a mission that is alive but unresponsive, leaving the mission process untouched (§11 J).

**Revision 6** (2026-11-18, documentation only). It answers the findings R1–R4 of the independent readiness review (`reports/PHASE_2F_INDEPENDENT_FLIGHT_READINESS_REVIEW.md`) and records the user's decisions on E-D1 to E-D5 (§19):
- **R1:** a mandatory read-only pre-start check (§4.0) before the container script, which begins with `docker rm -f`;
- **R2:** verified mission-process identification. The PID is written by the launcher itself, and every signal goes through `mission_sigint` (§1 helpers, §9, §11 B);
- **R3:** the simulator-only blocked-run procedure (§11 J);
- **R4:** pane capture and verification immediately before each disarmed-only command injection (Appendix A step 4);
- **E-D4:** a dedicated liveness pane (§12).

No code, configuration, parameter or overlay changed. The two embedded tools are byte-identical to revisions 4 and 5. One new embedded helper file is added (§1).
- Revision 5 (2026-11-16) brought the runbook in line with the code of steps 2F-1c-B, C, D and E: interruptible climb, battery-aware landing queue, command gate and delivery status, emergency-versus-scheduled landing, recovery supervisor, exit 4 and the liveness record. Code behaviour by step is in §17. Evidence classes and the step E verification are in §18. **Decisions are in §19.**
- Revision 4 (2026-11-12) fixed seven safety findings from the revision 3 review.
- Sources of truth for the mission code's behaviour: `STEP_2F_1C0_SAFETY_REPORT.md` and `STEP_2F_1C_{B,C,D,E}_REPORT.md`.
- The full change record is in `RUNBOOK_2F_1C_REVISION_NOTES.md`.
- Earlier revisions are backed up in:
  - `evidence/backup_before_2F_1c_runbook_rev6/` (revision 5);
  - `evidence/backup_before_2F_1c_runbook_rev5/` (revision 4);
  - `…_rev4/` (revision 3);
  - `…_rev3/` (revision 2);
  - `…_rev/` (revision 1).
- **The embedded tools are unchanged from revision 4** (§2; checksums in the revision notes).

**Fixed for this test (unchanged):**
- **Fleet:** exactly 2 UAVs:
  - `ardupilot_iris_gimbal_0`: sysid 1, layer 20 m;
  - `ardupilot_iris_gimbal_1`: sysid 2, layer 25 m.
- **Mission:** the existing short hop, `config/uavsim_2uav_short_hop.yaml`:
  - hold 10 s simulated;
  - one 40 m east leg per vehicle at its own layer;
  - dwell 20 s simulated;
  - staggered recovery.
- **Cameras: OFF.** Camera integration is reserved for 2F-1d.
- **Official environment:** official image, world and physics; official parm (sha `82fca059…`); seed 1308.
- **Companion-loss overlay: OFF.** No overlay file is copied and no parameter is changed.
- **Worker:** `pushpak-spot` (Spot NC8as_T4_v3).

**Time budget:** a 15-minute target from T0 (just before `uavsim up`) to the end of cleanup.
- The mission stops its own progression at T0+12:00 (`--deadline-epoch`; §10).
- **Since step B the deadline is also checked during the climb, every 0.5 s.** On a stop, each climbing vehicle is interrupted and held. VERIFIED (mock), UNVERIFIED live.
- Revision 4's "delayed by up to 240 s while a climb is in progress" described the code before step B and no longer applies.
- Recovery always takes priority over the budget.

**Evidence labels:**

| Label | Meaning |
|---|---|
| VERIFIED (code/mock) | Checked by reading the code or by mocked tests with fake vehicles and mocked MAVLink. The full suite is now **1317 passed, 1 xfailed** (2026-11-21, after step 2G-3; 2G-2: 1304; 2G-1: 1274; rev 11: 1245; 1207 at rev 10; 1068 after step E) (it was 764 at revision 4). **Not SITL- or flight-validated** (§18) |
| VERIFIED (local) | Checked on the main VM only: syntax, loopback logic tests with synthetic MAVLink packets, a local UDP experiment. **Not against a vehicle or simulator** |
| REPORTED | From earlier live runs |
| PLANNED | Intended, not yet done |
| UNVERIFIED | Not exercised live |
| UNKNOWN | Evidence missing. UNKNOWN never counts as a pass |
| BLOCKED | No safe action can be verified from the existing implementation, so none is prescribed |

**Every 2F-1c0 and 2F-1c-B to E safety behaviour, and every tool in this runbook, is UNVERIFIED in SITL and in flight.** No step after 2F-1c0 has run against a simulator or a vehicle.

**Companion-loss overlay: DISABLED.**
- `config/uavsim_link_failsafe_overlay.parm` is not copied, loaded or edited anywhere in this runbook.
- Revisions 5 and 6 changed nothing about it. Its sha `a2972bed…` is unchanged since 2D-FIX (§18).
- **E-D1 is decided (2026-11-18, §19):** for this simulator test, recovery stays operator-only and the overlay stays disabled. No watchdog is built.

## Operator responsibilities (read before starting)

One named operator is responsible for the run from §5 to §13.

1. **Never** stop Gazebo, the container, Docker or the worker while either vehicle may be armed or airborne, or while recovery is uncertain. That rules out:
   - `uavsim down`, `docker stop`, `docker restart`, `docker rm`;
   - `pkill` of gz, arducopter or mavproxy;
   - stopping or deallocating the VM.

   The only paths to any of these are:
   - a cleanup gate in §13 that **permits** it;
   - or, simulator only, a teardown the user has explicitly authorized for this `$RUN_ID` under §11 J5 or J5-U.

   **Never run `04_start_gpu_container.sh` (it begins with `docker rm -f`) unless the §4.0 pre-start check has printed `PRESTART_OK` in the same pasted block** (rev 6, R1).
2. **Never send SIGKILL** (`kill -9`) to the mission, the simulator or MAVProxy. Never escalate a stop beyond one SIGINT.
3. Keep one shell following `mission_console.txt` (§9). At T0+12:00, T0+12:30 and T0+16:30, follow the §10 decision table and record its outcome.
4. **Whole-run stop:** one SIGINT to the mission's Python process, **only through `mission_sigint`** (§1 helpers, §11 B; rev 6, R2).
   - It signals only a PID that the launcher recorded and that is independently verified.
   - Never type `kill -INT` with a PID taken from `pgrep` or `ps`.
5. Record every BLOCKED classification with `blocked "<reason>"`. This appends to `$RUN/BLOCKED`, and while that file is non-empty §13 refuses cleanup. Clearing it needs the user's decision.
6. Record every manual action, with its UTC time, using `oplog` (`$RUN/operator_log.txt`).
7. **Manual LAND is BLOCKED in revisions 4, 5 and 6** (§11, L1; prohibited for this test by the user's decision of 2026-11-18). Do not send any mode or flight command to a vehicle. The only permitted intervention is the single SIGINT.
8. The extra_out UDP ports have **one owner at a time** (§12). Never start a probe while the recorder or another probe is running.
9. If a situation matches a BLOCKED row in §16:
   - do not improvise;
   - keep everything running;
   - record it;
   - escalate to the user;
   - follow the **blocked-run procedure, §11 J** (rev 6, R3).
10. **Exit 3 and exit 4 are both non-success results (§11 E and H).**
    - Exit 4 means every vehicle is down, but a recovery decision needed a human.
    - Neither result permits the §13 NORMAL cleanup. Both go to §11 J.
11. The liveness checker (`scripts/check_mission_liveness.py`, §12) only **reads a file**.
    - It is an alert aid and never a recovery action.
    - **Rev 6 (E-D4 decided):** it runs in a **dedicated liveness pane** from mission start until S7 (§12). The operator watches that pane and acts on its verdicts as in the §12 table.
    - The pane sends nothing and decides nothing.
12. **Rev 6:** once anything is BLOCKED, the worker is a **Spot** VM that may be evicted at any time. Eviction is an abrupt death of both the simulator and the mission.
    - Copy the evidence back early (§11 J step 2).
    - Do not restart, redeploy or deallocate anything to "recover".

## 0. Preconditions (stop if any fails)

- [ ] The independent review of revision 5 is complete (`reports/PHASE_2F_INDEPENDENT_FLIGHT_READINESS_REVIEW.md`, 2026-11-18). Its findings R1–R4 are addressed in this revision 6 (`reports/PHASE_2F_RUNBOOK_REV6_VALIDATION.md`). **A re-review of revision 6 is complete**, preferably after Appendix A, and its findings are resolved.
- [x] The §19 decisions E-D1 to E-D5 have been answered by the user (2026-11-18). None of the answers changes code or parameters.
- [ ] The user has separately authorized 2F-1c live testing.
- [ ] Run the full suite at the current HEAD and working tree on the main VM. Expected: **1317 passed, 1 xfailed** (rev 11: step E 1068 + 45 runbook-gate + 44 probe/manifest/routing + 23 EXTENDED_SYS_STATE + 27 rev-10 + 13 single-UAV controller + 25 single-UAV tooling tests = 1245; + 29 step 2G-1 search-sweep tests + 30 step 2G-2 revisit/tool tests + 13 step 2G-3 camera end-to-end tests, `phase_reports/phase_2G/STEP_2G_*`). Any other count means STOP.

  ```bash
  # [MAIN VM], after §1 has defined LOCAL_EV
  cd /home/azureuser/uavx-project
  git rev-parse HEAD > $LOCAL_EV/00_head.txt; git status --short | sha256sum >> $LOCAL_EV/00_head.txt
  PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q > $LOCAL_EV/00_pytest_full.txt 2>&1; echo "rc=$?" >> $LOCAL_EV/00_pytest_full.txt
  tail -2 $LOCAL_EV/00_pytest_full.txt          # must read: 1317 passed, 1 xfailed ... rc=0
  sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py src/uavx/perception/camera_router.py \
    src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py scripts/run_swarm_mission.py \
    config/uavsim_2uav_short_hop.yaml src/uavx/flight/command_delivery.py src/uavx/flight/recovery_supervisor.py \
    src/uavx/safety/failsafe_policy.py scripts/check_mission_liveness.py config/uavsim_1uav_short_hop.yaml > $LOCAL_EV/00_main_sha.txt   # rev 5: + 4 files from steps D, E
  sha256sum -c phase_reports/phase_2F/evidence/step_2F_1c_E/SHA256SUMS_after_2F_1c_E   # must be all OK (or STOP and explain)
  ```
- [ ] Appendix A (the disarmed SITL validation) has been run and passed under its own separate authorization. Until it has, the items it covers stay UNVERIFIED.
- [ ] The worker is running: `ssh pushpak-spot uptime`. No Azure action without approval.

## 1. Run identity and evidence directories (one `$RUN` for the whole test)

- Main-VM blocks are marked **[MAIN VM]**.
- Worker blocks are marked **[WORKER]**. Run them in one tmux session on the worker (`tmux new -s 2f1c`).
- Start every worker block with `source ~/gpu_worker/bench/2f1c/env.sh`.

```bash
# [MAIN VM]
P=/home/azureuser/uavx-project
RUN_ID=${RUN_ID:-2F1c_$(date -u +%Y%m%dT%H%M%SZ)}     # 2F-1s: a pre-authorized RUN_ID (e.g. 2F1s_FIRST_FLIGHT_01) may be set first
LOCAL_EV=$P/phase_reports/phase_2F/evidence/live/$RUN_ID
mkdir -p $LOCAL_EV
echo "$RUN_ID" > $P/phase_reports/phase_2F/evidence/live/CURRENT_RUN_ID
cat > $LOCAL_EV/env.sh <<EOF
export RUN_ID=$RUN_ID
export W=\$HOME/gpu_worker
export A=\$W/bench/2f1c/assets
export RUN=\$W/bench/2f1c/runs/$RUN_ID
export PRJ=\$W/uavx-project
export PY=\$HOME/uavx-env/bin/python
export C=meity_uav_challenge
export NV=${NV:-2}
export SC=/tmp/uavx_phase2e/official_\${NV}uav.yaml
export PARM=/tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm
el() { echo \$(( \$(date +%s) - \$(cat \$RUN/T0) )); }
oplog() { echo "\$(date -u +%FT%TZ) T0+\$(el)s \$*" | tee -a \$RUN/operator_log.txt; }
blocked() { echo "\$(date -u +%FT%TZ) T0+\$(el)s BLOCKED: \$*" | tee -a \$RUN/BLOCKED \$RUN/operator_log.txt; }
. \$W/bench/2f1c/helpers.sh        # rev 6: mission_pid_verified, mission_sigint (R2)
EOF
cat > $LOCAL_EV/helpers.sh <<'__HELPERS_SH__'
# UAV-X 2F-1c runbook helpers (revision 10: R2, RV6-1, RV6-3, send path). Sourced by env.sh on the worker; on the main VM it is
# sourced only for copyback_receipt. They read /proc, pgrep and files, and send at most ONE SIGINT to ONE verified PID.
# No MAVLink, no SIGKILL; nothing here kills, stops or restarts any process.

# Prints the mission PID only when every independent source agrees on exactly one process; otherwise prints the
# reason on stderr and returns 1. Sources: (1) $RUN/mission.pid, written by the launcher itself (§9) just before exec;
# (2) that PID's /proc cmdline names this run's mission script, --log-dir and --deadline-epoch; (3) pgrep finds
# exactly that one PID; (4) if the mission's liveness record exists, its "pid" is the same.
mission_pid_verified() {
  local p cmd n lp
  p=$(cat "$RUN/mission.pid" 2>/dev/null)
  case "$p" in ''|*[!0-9]*) echo "mission.pid missing or not one number: '$p'" >&2; return 1;; esac
  [ -r "/proc/$p/cmdline" ] || { echo "pid $p is not running" >&2; return 1; }
  cmd=$(tr '\0' ' ' < "/proc/$p/cmdline")
  case "$cmd" in
    *python*" scripts/run_swarm_mission.py "*"--log-dir $RUN/run "*"--deadline-epoch "*) ;;
    *) echo "pid $p is not this run's mission process: $cmd" >&2; return 1;;
  esac
  n=$(pgrep -f -- "--log-dir $RUN/run" | sort -n | tr '\n' ' ')
  [ "$n" = "$p " ] || { echo "pgrep finds '$n', mission.pid says $p: not exactly one matching process" >&2; return 1; }
  if [ -s "$RUN/run/mission_liveness.json" ]; then
    lp=$("$PY" -I -c 'import json,sys; print(json.load(open(sys.argv[1])).get("pid", ""))' "$RUN/run/mission_liveness.json" 2>/dev/null)
    [ -z "$lp" ] || [ "$lp" = "$p" ] || { echo "liveness record pid $lp differs from $p" >&2; return 1; }
  fi
  echo "$p"
}

# The ONLY way this runbook sends a signal to the mission. One SIGINT per run; never repeated, never escalated.
mission_sigint() {
  local p
  if [ -e "$RUN/SIGINT_SENT" ]; then
    oplog "SIGINT NOT sent again: one was already sent ($(cat "$RUN/SIGINT_SENT")). Never repeat or escalate."; return 1
  fi
  local why="$RUN/probes/mission_pid_verify_last.txt"
  if p=$(mission_pid_verified 2> "$why"); then
    if kill -INT "$p"; then
      echo "pid $p at $(date -u +%FT%TZ)" > "$RUN/SIGINT_SENT"; oplog "SIGINT sent to verified mission pid $p"
    else
      blocked "SIGINT to verified pid $p failed (kill returned non-zero)"; return 1
    fi
  else
    blocked "SIGINT NOT sent: mission process not verified: $(tr '\n' ' ' < "$why"). Do not signal any other PID"
    return 1
  fi
}
# ---- rev 7, RV6-3: surviving mission controllers ---------------------------------------------------------------
# Returns 0 only when the WHOLE process table was readable and NO mission controller exists, from this or any
# earlier run. Identity is taken from the real argv (NUL-separated): argv[0] is a python interpreter AND one argument
# is a path ending in run_swarm_mission.py. A shell or editor whose text merely mentions the script does not match. Hung (stopped, D-state) processes count as alive.
# A zombie python process, an unreadable cmdline or /proc mounted with hidepid make the state UNKNOWN: refuse.
# Earlier runs' mission.pid files are reported for information only (a PID can be reused); the /proc scan decides.
# It never signals, kills or restarts anything.
is_mission_controller() {   # $1 = pid; 0 if its argv is "python ... <path>/run_swarm_mission.py ..."
  local a0
  a0=$(tr '\0' '\n' < "/proc/$1/cmdline" 2>/dev/null | head -1)
  case "${a0##*/}" in python*) ;; *) return 1;; esac
  tr '\0' '\n' < "/proc/$1/cmdline" 2>/dev/null | grep -Eq '(^|/)run_swarm_mission\.py$'
}
leftover_mission_check() {
  local p cmd st comm fail=0 f fp
  if awk '$2=="/proc"{print $4}' /proc/mounts 2>/dev/null | grep -Eq '(^|,)hidepid=([12]|invisible|noaccess)(,|$)'; then
    echo "STOP: /proc is mounted with hidepid; processes of other users are invisible (state UNKNOWN)"; return 1
  fi
  for p in /proc/[0-9]*; do
    p=${p#/proc/}
    [ -e "/proc/$p" ] || continue                                      # exited during the scan
    if ! cmd=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null); then
      [ -e "/proc/$p" ] && { echo "STOP: pid $p cmdline unreadable: identity cannot be established"; fail=1; }
      continue
    fi
    st=$(sed -E 's/^.*\) ([A-Za-z]).*$/\1/' "/proc/$p/stat" 2>/dev/null)
    if [ -z "$cmd" ]; then
      comm=$(cat "/proc/$p/comm" 2>/dev/null)
      case "$st:$comm" in Z:python*)
        echo "STOP: zombie python process pid $p (comm $comm): may be a mission controller, identity cannot be established"; fail=1;;
      esac
      continue
    fi
    if is_mission_controller "$p"; then
      echo "STOP: mission controller alive: pid $p state $st started '$(ps -o lstart= -p "$p" 2>/dev/null)' cmd: ${cmd:0:220}"; fail=1
    fi
  done
  for f in "$W"/bench/2f1c/runs/*/mission.pid; do
    [ -s "$f" ] || continue; fp=$(cat "$f")
    case "$fp" in ''|*[!0-9]*) echo "note: $f does not hold one number";; *)
      if [ -e "/proc/$fp" ]; then
        if is_mission_controller "$fp"; then echo "note: $f pid $fp is a live mission controller (refused above)"
        else echo "note: $f pid $fp now belongs to a non-mission process (PID reused); not a mission controller"; fi
      else echo "note: $f pid $fp no longer exists"; fi;;
    esac
  done
  [ $fail -eq 0 ] && echo "MISSION_PROCESS_CHECK_OK: no mission controller process found"
  return $fail
}

# ---- rev 7, RV6-1: evidence copy-back bound to run and snapshot -------------------------------------------------
# [MAIN VM] Verify a copied-back J2 snapshot and write its receipt. Usage: copyback_receipt <local copy of $RUN> <RUN_ID> <E>
copyback_receipt() {
  local d=$1 id=$2 e=$3 m n
  case "$e" in ''|*[!0-9]*) echo "RECEIPT REFUSED: snapshot id '$e' is not a number" >&2; return 1;; esac
  m=$d/70_snapshot_$e/SHA256SUMS
  [ -s "$m" ] || { echo "RECEIPT REFUSED: $m missing or empty" >&2; return 1; }
  [ "$(cat "$d/70_snapshot_$e/RUN_ID" 2>/dev/null)" = "$id" ] || { echo "RECEIPT REFUSED: snapshot RUN_ID differs from $id" >&2; return 1; }
  n=$(grep -c . "$m")
  (cd "$d/70_snapshot_$e" && sha256sum -c --quiet SHA256SUMS) > /dev/null 2>&1 \
    || { echo "RECEIPT REFUSED: the copied snapshot fails sha256sum -c" >&2; return 1; }
  printf 'RUN_ID=%s\nSNAPSHOT=%s\nMANIFEST_SHA256=%s\nFILES=%s\nRESULT=VERIFIED\nVERIFIED_AT=%s\n' \
    "$id" "$e" "$(sha256sum < "$m" | cut -d' ' -f1)" "$n" "$(date -u +%FT%TZ)" > "$d/70_copyback_receipt_$e.txt"
  echo "$d/70_copyback_receipt_$e.txt"
}

# [WORKER] 0 only if the LATEST J2 snapshot of THIS run ($RUN_ID) has a receipt that matches its manifest exactly.
# Stale receipts (older snapshot), missing receipts, mismatched run ids or manifests, and unfinished snapshots refuse.
copyback_verified_latest() {
  local e latest m r f
  e=$(cat "$RUN/70_blocked_evidence_done" 2>/dev/null)
  case "$e" in ''|*[!0-9]*) echo "copy-back: no J2 snapshot recorded" >&2; return 1;; esac
  latest=$(ls -d "$RUN"/70_snapshot_* 2>/dev/null | sed 's/.*_//' | sort -n | tail -1)
  [ "$latest" = "$e" ] || { echo "copy-back: newest snapshot dir '$latest' is not the recorded snapshot $e" >&2; return 1; }
  m=$RUN/70_snapshot_$e/SHA256SUMS; r=$RUN/70_copyback_receipt_$e.txt
  [ -s "$m" ] || { echo "copy-back: manifest of snapshot $e missing" >&2; return 1; }
  [ -s "$r" ] || { echo "copy-back: no receipt for the latest snapshot $e" >&2; return 1; }
  for f in RUN_ID SNAPSHOT MANIFEST_SHA256 FILES RESULT VERIFIED_AT; do
    [ "$(grep -c "^$f=" "$r")" = 1 ] || { echo "copy-back: receipt field $f missing or repeated" >&2; return 1; }
  done
  [ "$(grep -c . "$r")" = 6 ] || { echo "copy-back: receipt has unexpected lines" >&2; return 1; }
  [ "$(cat "$RUN/70_snapshot_$e/RUN_ID" 2>/dev/null)" = "$RUN_ID" ] || { echo "copy-back: snapshot belongs to another run" >&2; return 1; }
  [ "$(sed -n 's/^RUN_ID=//p' "$r")" = "$RUN_ID" ] || { echo "copy-back: receipt RUN_ID mismatch" >&2; return 1; }
  [ "$(sed -n 's/^SNAPSHOT=//p' "$r")" = "$e" ] || { echo "copy-back: receipt is for another snapshot" >&2; return 1; }
  [ "$(sed -n 's/^MANIFEST_SHA256=//p' "$r")" = "$(sha256sum < "$m" | cut -d' ' -f1)" ] || { echo "copy-back: receipt does not match the manifest" >&2; return 1; }
  [ "$(sed -n 's/^RESULT=//p' "$r")" = VERIFIED ] || { echo "copy-back: receipt result is not VERIFIED" >&2; return 1; }
  echo "copy-back verified for snapshot $e of $RUN_ID"
}

# ---- rev 10: Appendix A / §6b command path (moved here from the Appendix A block; explicit arguments) -----------
# Only these commands can ever be sent, and only to a DISARMED vehicle through its own verified MAVProxy pane:
A4_ALLOWED=('long REQUEST_MESSAGE 148' 'long SET_MESSAGE_INTERVAL 245 1000000')
TELEMETRY_INIT_CMD='long SET_MESSAGE_INTERVAL 245 1000000'   # §6b: EXTENDED_SYS_STATE at 1 Hz (telemetry only)
mrec() {   # $1 phase, $2 reason. One MANUAL_CMD line, identical in manual_commands.log and operator_log.txt (uses the caller's V, EXP_SYSID, CMD, id, cls, pane)
  local rs=- line
  [ -n "$2" ] && rs=$(printf '%s' "$2" | base64 -w0)
  line="MANUAL_CMD v=1 run=$RUN_ID id=$id phase=$1 class=$cls vehicle=$V sysid=$EXP_SYSID pane=${pane:--} cmd_b64=$(printf '%s' "$CMD" | base64 -w0) reason_b64=$rs utc=$(date -u +%FT%TZ)"
  echo "$line" | tee -a "$RUN/manual_commands.log" >> "$RUN/operator_log.txt"
}
send_verified() {   # usage: send_verified <V 0|1> <EXP_MASTER> <EXP_SYSID 1|2> '<CMD>' [REC_CSV]   (rev 10: explicit args)
  if [ $# -ne 4 ] && [ $# -ne 5 ]; then
    echo "usage: send_verified V EXP_MASTER EXP_SYSID 'CMD' [REC_CSV]  (nothing recorded, nothing sent)"; return 2
  fi
  local V=$1 EXP_MASTER=$2 EXP_SYSID=$3 CMD=$4 REC_CSV=${5:-$RUN/probes/30_record.csv}
  local win=ardupilot_iris_gimbal_$1 cap tcap n reason="" cls pane=- id apx=no flt=no
  n=$(grep -c ' phase=ATTEMPT ' "$RUN/manual_commands.log" 2>/dev/null); id=$(( ${n:-0} + 1 ))
  [ -s "$RUN/APPENDIX_A_AUTHORIZATION.txt" ] && grep -qF -- "$RUN_ID" "$RUN/APPENDIX_A_AUTHORIZATION.txt" \
    && grep -qi 'appendix a' "$RUN/APPENDIX_A_AUTHORIZATION.txt" && grep -qi 'disarmed' "$RUN/APPENDIX_A_AUTHORIZATION.txt" && apx=yes
  [ -s "$RUN/FLIGHT_AUTHORIZATION.txt" ] && grep -qF -- "$RUN_ID" "$RUN/FLIGHT_AUTHORIZATION.txt" && flt=yes
  if [ "$CMD" = "$TELEMETRY_INIT_CMD" ]; then     # rev 10: §6b telemetry init, valid in Appendix A and flight runs
    cls=TELEMETRY_INIT; { [ $apx = yes ] || [ $flt = yes ]; } || cls=UNAUTHORIZED
  else
    cls=APPENDIX_A_DISARMED; [ $apx = yes ] || cls=UNAUTHORIZED
  fi
  mrec ATTEMPT ""                                                    # every attempt is recorded before any check
  if [ "$cls" = UNAUTHORIZED ]; then reason="no authorization for this command (APPENDIX_A_AUTHORIZATION.txt naming $RUN_ID, Appendix A and disarmed; or, for telemetry init only, FLIGHT_AUTHORIZATION.txt naming $RUN_ID)"
  elif ! printf '%s\n' "${A4_ALLOWED[@]}" | grep -qxF -- "$CMD"; then reason="command is not on the Appendix A allow-listed non-mutating command list"
  elif [ -e "$RUN/mission.pid" ]; then reason="a mission was started in this run; Appendix A commands and telemetry init must precede any mission"
  else case "$V:$EXP_SYSID" in 0:1|1:2) ;; *) reason="vehicle $V and sysid $EXP_SYSID do not belong together";; esac
    [ -n "$reason" ] || "$PY" -I -c 'import json,sys; v=[x["sysid"] for x in json.load(open(sys.argv[1]))["vehicles"]]; sys.exit(0 if int(sys.argv[2]) in v else 1)' "$RUN/manifest.json" "$EXP_SYSID" 2>/dev/null \
      || reason="sysid $EXP_SYSID is not a vehicle in the run manifest"; fi
  if [ -z "$reason" ]; then
    n=$(docker exec $C tmux list-windows -t uavsim-rescue -F '#{window_name}' 2>/dev/null | grep -cx "$win")
    [ "$n" = 1 ] || reason="window $win found $n times"
  fi
  if [ -z "$reason" ]; then
    pane=$(docker exec $C tmux list-panes -t "uavsim-rescue:=$win" -F '#{pane_id}' 2>/dev/null)
    [ "$(printf '%s\n' "$pane" | grep -c '^%[0-9][0-9]*$')" = 1 ] || { reason="window $win does not have exactly one pane"; pane=-; }
  fi
  if [ -z "$reason" ]; then
    "$PY" -I - "$REC_CSV" "$EXP_SYSID" "$RUN/manifest.json" <<'EOF' || reason="every vehicle not confirmed disarmed by a fresh HEARTBEAT"
import csv, json, sys, time
rows = [r for r in csv.reader(l for l in open(sys.argv[1]) if not l.startswith("#"))][1:]
fleet = [str(v["sysid"]) for v in json.load(open(sys.argv[3]))["vehicles"]]   # 2F-1s: 1 or 2 vehicles
last = {}
for r in rows:
    if r[6] == "HEARTBEAT" and r[5] == "1":
        last[r[4]] = r
now = time.time(); ok = True
for sysid in fleet:
    r = last.get(sysid)
    fresh = r is not None and now - float(r[0]) <= 5.0
    print(f"sysid {sysid}: heartbeat age {now - float(r[0]):.1f}s armed {r[13]} custom_mode {r[14]}" if r else f"sysid {sysid}: no HEARTBEAT")
    ok = ok and fresh and r[13] == "0"
print("previous custom_mode of target sysid", sys.argv[2], "=", last.get(sys.argv[2], [""] * 15)[14])
sys.exit(0 if ok and 1 <= len(fleet) <= 2 else 1)
EOF
  fi
  if [ -z "$reason" ]; then
    cap=$RUN/consoles/A4_pre_send_v${V}_id${id}_$(date +%s).txt; tcap=$(date +%s)
    docker exec $C tmux capture-pane -p -S -200 -t "$pane" > "$cap" 2>&1 || reason="capture of $pane failed"
  fi
  [ -z "$reason" ] && { grep -qF -- "$EXP_MASTER" "$cap" || reason="pane $pane does not show master $EXP_MASTER"; }
  [ -z "$reason" ] && { grep -qiE "(sysid|SYSID_THISMAV)[^0-9]{0,8}$EXP_SYSID([^0-9]|\$)" "$cap" || reason="pane $pane does not show sysid $EXP_SYSID"; }
  [ -z "$reason" ] && { [ $(( $(date +%s) - tcap )) -le 5 ] || reason="capture older than 5 s"; }
  if [ -n "$reason" ]; then mrec NO_SEND "$reason"; echo "NO SEND: $reason"; return 1; fi
  if docker exec $C tmux send-keys -t "$pane" "$CMD" Enter; then mrec SENT ""; echo "SENT '$CMD' to pane $pane (id $id)"; return 0; fi
  mrec SEND_FAILED "tmux send-keys returned non-zero"; echo "SEND FAILED (id $id)"; return 1
}
__HELPERS_SH__
bash -n $LOCAL_EV/helpers.sh && sha256sum $LOCAL_EV/helpers.sh | tee $LOCAL_EV/01_helpers.sha256
ssh pushpak-spot "mkdir -p ~/gpu_worker/bench/2f1c/assets ~/gpu_worker/bench/2f1c/runs/$RUN_ID/{run,probes,consoles}"
rsync -a $LOCAL_EV/env.sh $LOCAL_EV/helpers.sh pushpak-spot:gpu_worker/bench/2f1c/       # no delete flag
ssh pushpak-spot 'source ~/gpu_worker/bench/2f1c/env.sh && ls -d $RUN/run $RUN/probes $RUN/consoles && type mission_sigint > /dev/null && sha256sum $W/bench/2f1c/helpers.sh'
#   all three directories must exist, mission_sigint must be defined, and the sha must equal 01_helpers.sha256
```

**Rev 6 (R2):**
- The helpers file is printed in full above. It is the only new embedded code in revision 6.
- `mission_pid_verified` deliberately requires the cmdline to contain `scripts/run_swarm_mission.py`.
  - VERIFIED (code): `run_swarm_mission.py` lines 223–231 start a child (`tools/gazebo_camera_director.py`) whose arguments also contain `--log-dir <run dir>`.
  - That happens only with `--record-video`, which defaults to off and is not used here.
  - If it ever were, a bare `pgrep -f -- "--log-dir …"` would match two processes. That is the hazard R2 removes.

Layout:
- Worker: `$RUN/` holds:
  - `T0`, `T0_tz`, `T0_deadline.txt`, `manifest.json`;
  - `mission_console.txt`, `mission.pid` (the Python process, written by the launcher; rev 6), `mission_exit.txt`;
  - `SIGINT_SENT` (rev 6; only after `mission_sigint`);
  - `operator_log.txt`, `BLOCKED` (only if any condition is BLOCKED);
  - rev 6, §11 J only: `70_blocked_*`, `SHUTDOWN_AUTHORIZATION.txt`, `13_authorized_teardown_done.txt`, `RESOLVED_BY_USER.txt`;
  - subdirectories `run/`, `probes/` and `consoles/`.
- Main VM: `$LOCAL_EV` holds the preflight records and, after §14, a copy of `$RUN`.

## 2. Stage the official assets and the two runbook tools

Do **not** use `~/meity_grand_challenge/uavsim/config/gazebo-iris-gimbal.parm`. Its sha is `2ce0d349…`: it is the edited workspace copy.

```bash
# [MAIN VM]
SRC_SCENARIO=$P/phase_reports/phase_2E/evidence/live/scenarios/official_2uav.yaml     # official 1-UAV file, only fleet count 1 -> 2
SRC_SCENARIO1=$P/phase_reports/phase_2E/evidence/live/scenarios/official_1uav.yaml    # 2F-1s: official 1-UAV scenario
SRC_PARM=$P/phase_reports/phase_2D/evidence/gazebo-iris-gimbal.official.parm
SRC_KEEPER=$P/phase_reports/phase_2E/evidence/fleet_scaling/scripts/affinity_keeper.sh
SRC_START=$P/phase_reports/phase_2E/evidence/gpu_benchmark/scripts/04_start_gpu_container.sh   # rev 6 (R1): reviewed copy
cat > $LOCAL_EV/02_assets.sha256 <<'EOF'
9ff6c3bfdcfe08da231fdf451f86da6cc522380ad680d7c4f60b8818b3bff55e  official_2uav.yaml
198d1dee2604a0d4c1bc8f6922505b1b3b4a2c341f323cf353eb2afe8f63ddfd  official_1uav.yaml
82fca0591f45c5b559aa1b109878b07a5ea332877d15139db90af1047e26282f  gazebo-iris-gimbal.official.parm
43bbb45ad193e9e5132639908536e4ac4ea61ca168187af0f140e83e81c08b1e  affinity_keeper.sh
138510c27d19bcff6adafd9b0ef9bd7013fb4087492f9fd69e996ad36fd7a585  04_start_gpu_container.sh
EOF
mkdir -p $LOCAL_EV/assets
for f in $SRC_SCENARIO $SRC_SCENARIO1 $SRC_PARM $SRC_KEEPER $SRC_START; do
  [ -s "$f" ] && cp -p "$f" $LOCAL_EV/assets/ || echo "STOP: missing or empty $f"
done
(cd $LOCAL_EV/assets && sha256sum -c ../02_assets.sha256)            # all five must print OK; otherwise STOP
diff <(sed 's/^  count: 2$/  count: 1/' $SRC_SCENARIO) $P/phase_reports/phase_2E/evidence/live/scenarios/official_1uav.yaml && echo "only fleet count differs"
```

**Tool 1: `vehicle_probe.py`.** It is passive and read-only, and replaces revision 3's `extra_out_probe.py` and the in-flight `cross_vehicle_clocks.py` (see the revision notes).
- It binds both extra_out ports **exclusively**: no `SO_REUSEADDR`, so a competing listener is refused instead of silently stealing datagrams.
- It never sends a byte.
- Missing, stale or out-of-range data gives UNKNOWN, never a pass.
- Status: VERIFIED (local), 27 synthetic loopback checks; UNVERIFIED against a vehicle.

```bash
# [MAIN VM]
cat > $LOCAL_EV/assets/vehicle_probe.py <<'__VEHICLE_PROBE_PY__'
#!/usr/bin/env python3
"""
UAV-X 2F-1c passive extra_out probe (runbook revision 9). UNVERIFIED against a live vehicle.

READ-ONLY. It binds the two MAVProxy extra_out UDP ports named in the manifest EXCLUSIVELY (no SO_REUSEADDR, so a
second listener on the same port is refused instead of silently stealing datagrams) and never sends a byte.

  state   --seconds S                  both vehicles: fail-closed verdicts. Exit 0 only if BOTH landed_and_disarmed TRUE
  gate    --seconds S --target 0|1     probe-side evidence for a manual LAND of one vehicle (L1 probe side, L2)
  record  --out CSV [--max-seconds S]  time series until SIGTERM/SIGINT or max; every row flushed at once
                                       (rev 8: COMMAND_ACK rows carry ack_command/ack_result in two trailing columns)
  route   --csv CSV --target 1|2 --since EPOCH [--window S] [--command 512|511]   offline verdict from a CSV:
          512 = Appendix A routing (REQUEST_MESSAGE); 511 = rev 9 telemetry request (SET_MESSAGE_INTERVAL 245)
  analyze --csv CSV --console LOG --t0 FILE --tz +HHMM   airborne RTF, clock agreement, altitude-hold error

Exit codes: 0 condition met; 1 condition NOT met or UNKNOWN; 2 BLOCKED (ports in use, bad manifest, bad input).
Verdicts are the strings TRUE, FALSE or UNKNOWN. Missing, stale or out-of-range data is UNKNOWN, never a pass.
"""
import argparse
import csv
import datetime as dt
import json
import math
import os
import re
import select
import signal
import socket
import sys
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

# Thresholds, each taken from existing project code or configuration (nothing new is introduced here):
FRESH_S = 5.0          # ardupilot_async_backend.LINK_FRESH_WALL_S == guarded_rts.RtsPolicy.telemetry_stale_s (wall s)
BATTERY_FRESH_S = 30.0  # failsafe_policy.FailsafePolicy.battery_stale_wall_s
GPS_MIN_FIX = 3        # failsafe_policy.FailsafePolicy.gps_min_fix
H_SEP_M = 4.2          # fleet_safety.FleetSafetyConfig.required_horizontal_separation_m = 2*0.35 + 2*1.0 + 1.5 (ASSUMED parts)
GROUND_ALT_M = 0.5     # orchestrator/LandingScheduler airborne threshold (relative altitude > 0.5 m)
ALT_HOLD_ASSUMED_M = 1.0  # fleet_safety.FleetSafetyConfig.altitude_hold_error_m (ASSUMED; to be measured in 2F-1c)
RTF_MIN = 0.20         # Phase 2F progression rule: airborne RTF >= 0.20 before the next fleet size
RTF_AGREE = 0.01       # Phase 2F clock requirement: < 1 % difference between vehicles
ON_GROUND, LANDED_STATES = 1, {0: "UNDEFINED", 1: "ON_GROUND", 2: "IN_AIR", 3: "TAKEOFF", 4: "LANDING"}
WANTED = ("HEARTBEAT", "GLOBAL_POSITION_INT", "EXTENDED_SYS_STATE", "SYS_STATUS", "GPS_RAW_INT", "SYSTEM_TIME",
          "COMMAND_ACK")   # rev 8: COMMAND_ACK only for the Appendix A routing check; never used for a verdict
REQUEST_MESSAGE_CMD = 512    # MAV_CMD_REQUEST_MESSAGE (pymavlink ardupilotmega dialect)
SET_MESSAGE_INTERVAL_CMD = 511   # rev 9: MAV_CMD_SET_MESSAGE_INTERVAL (used only for EXTENDED_SYS_STATE, id 245)
EXTRA_OUT_RE = re.compile(r"(127\.0\.0\.1):([0-9]{1,5})")
EXPECTED = (("ardupilot_iris_gimbal_0", 1), ("ardupilot_iris_gimbal_1", 2))


def utc(ts):
    return dt.datetime.fromtimestamp(ts, dt.timezone.utc).isoformat(timespec="milliseconds")


def die(code, verdict, **detail):
    print(json.dumps({"verdict": verdict, **detail}))
    sys.exit(code)


def parse_extra_out(value, name):
    """
    rev 8. The official UAVSim manifest gives endpoints.extra_out as a LIST of "host:port" strings (observed live
    2026-11-19: ["127.0.0.1:14750"]); older manifests gave one string. Exactly ONE loopback endpoint is accepted.
    An empty list, several entries (never silently pick one), a non-string entry, another host, a malformed
    address or a port outside 1024..65535 raises ValueError. Returns (host, port).
    """
    if isinstance(value, str):
        items = [value]
    elif isinstance(value, list) and all(isinstance(x, str) for x in value):
        items = value
    else:
        raise ValueError(f"{name}: extra_out must be a string or a list of strings, got {type(value).__name__}")
    if len(items) != 1:
        raise ValueError(f"{name}: extra_out has {len(items)} entries; exactly one is required (none is chosen)")
    hit = EXTRA_OUT_RE.fullmatch(items[0])
    if hit is None:
        raise ValueError(f"{name}: extra_out {items[0]!r} is not 127.0.0.1:<port>")
    port = int(hit.group(2))
    if not 1024 <= port <= 65535:
        raise ValueError(f"{name}: extra_out port {port} outside 1024..65535")
    return hit.group(1), port


def load_manifest(path):
    try:
        m = json.load(open(path))
        vehicles = [(v["name"], int(v["sysid"]), v["endpoints"]) for v in m["vehicles"]]
        o = m["world"]["origin"]
        xmin, _xmax, ymin, ymax = m["roi"]["mission_extent_enu"]
        gcs_x = m["gcs"]["pose_enu"][0]
    except Exception as exc:  # noqa: BLE001
        die(2, "BLOCKED_BAD_MANIFEST", error=repr(exc))
    if not 1 <= len(vehicles) <= len(EXPECTED) or [(n, s) for n, s, _ in vehicles] != list(EXPECTED[:len(vehicles)]):
        # 2F-1s: a fleet of ONE (gimbal_0 / sysid 1) or TWO (+ gimbal_1 / sysid 2); anything else is refused
        die(2, "BLOCKED_UNEXPECTED_FLEET", vehicles=[(n, s) for n, s, _ in vehicles])
    ports = {}
    for name, sysid, eps in vehicles:
        if "sysid" in eps and eps["sysid"] != sysid:           # rev 8: endpoint block must belong to this vehicle
            die(2, "BLOCKED_ENDPOINT_SYSID_MISMATCH", vehicle=name, sysid=sysid, endpoint_sysid=eps["sysid"])
        try:
            host, port = parse_extra_out(eps.get("extra_out"), name)
        except ValueError as exc:
            die(2, "BLOCKED_BAD_EXTRA_OUT", error=str(exc))
        ports[sysid] = (name, host, port)
    if len({p for _, _, p in ports.values()}) != len(ports):
        die(2, "BLOCKED_PORTS_NOT_UNIQUE", ports=ports)
    zone = (float(gcs_x), float(xmin) - 10.0, float(ymin), float(ymax))   # guarded_rts.safe_zone_from_manifest
    return ports, float(o["latitude_deg"]), float(o["longitude_deg"]), zone


class Listener:
    """Both extra_out ports, bound exclusively. Keeps every message of interest with its receive time."""

    def __init__(self, ports):
        self.ports, self.socks = ports, {}
        for sysid, (_name, host, port) in ports.items():
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)      # deliberately NO SO_REUSEADDR
            try:
                s.bind((host, port))
            except OSError as exc:
                for other in self.socks.values():
                    other.close()
                die(2, "BLOCKED_PORT_IN_USE", port=port, error=exc.strerror,
                    detail="another process owns this extra_out port; stop it and confirm the port is free")
            s.setblocking(False)
            self.socks[sysid] = (s, mavlink2.MAVLink(None))
        for _s, parser in self.socks.values():
            parser.robust_parsing = True
        self.last = {sysid: {} for sysid in ports}      # sysid -> type -> (mono, wall, fields)
        self.foreign, self.other_comp = {}, {}

    def close(self):
        for s, _p in self.socks.values():
            s.close()

    def poll(self, timeout, on_msg=None):
        fds = {s.fileno(): (sysid, s, p) for sysid, (s, p) in self.socks.items()}
        ready, _, _ = select.select(list(fds), [], [], timeout)
        for fd in ready:
            port_sysid, s, parser = fds[fd]
            while True:
                try:
                    data = s.recv(65535)
                except BlockingIOError:
                    break
                mono, wall = time.monotonic(), time.time()
                try:
                    msgs = parser.parse_buffer(data) or []
                except Exception:  # noqa: BLE001  (corrupt frame: counted, never trusted)
                    msgs = []
                for msg in msgs:
                    mtype = msg.get_type()
                    src, comp = msg.get_srcSystem(), msg.get_srcComponent()
                    if src != port_sysid:
                        key = f"{src}/{comp}/{mtype}"
                        self.foreign[key] = self.foreign.get(key, 0) + 1
                    elif comp != 1:
                        key = f"{comp}/{mtype}"
                        self.other_comp[key] = self.other_comp.get(key, 0) + 1
                    elif mtype in WANTED:
                        self.last[port_sysid][mtype] = (mono, wall, msg.to_dict())
                    if on_msg is not None and mtype in WANTED:
                        on_msg(port_sysid, src, comp, mtype, mono, wall, msg)

    def listen(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.poll(min(0.5, max(0.0, end - time.monotonic())))


def observation(last, mtype, max_age, now):
    """(fields, age_s, status) with status FRESH, STALE or MISSING."""
    if mtype not in last:
        return None, None, "MISSING"
    mono, _wall, fields = last[mtype]
    age = now - mono
    return fields, round(age, 3), ("FRESH" if age <= max_age else "STALE")


def vehicle_report(listener, sysid, lat0, lon0, zone, now):
    last = listener.last[sysid]
    raw = {t: {"received_utc": utc(w), "age_s": round(now - m, 3), "fields": f} for t, (m, w, f) in last.items()}
    hb, hb_age, hb_st = observation(last, "HEARTBEAT", FRESH_S, now)
    ex, ex_age, ex_st = observation(last, "EXTENDED_SYS_STATE", FRESH_S, now)
    gp, gp_age, gp_st = observation(last, "GLOBAL_POSITION_INT", FRESH_S, now)
    gr, gr_age, gr_st = observation(last, "GPS_RAW_INT", FRESH_S, now)
    ss, ss_age, ss_st = observation(last, "SYS_STATUS", BATTERY_FRESH_S, now)

    disarmed = "UNKNOWN" if hb_st != "FRESH" else ("FALSE" if hb["base_mode"] & 128 else "TRUE")
    if ex_st != "FRESH" or ex["landed_state"] not in (1, 2, 3, 4):
        on_ground = "UNKNOWN"                      # missing, stale or UNDEFINED: never read as ON_GROUND
    else:
        on_ground = "TRUE" if ex["landed_state"] == ON_GROUND else "FALSE"
    rel_alt = None if gp_st != "FRESH" else gp["relative_alt"] / 1000.0
    low = "UNKNOWN" if rel_alt is None else ("TRUE" if rel_alt < GROUND_ALT_M else "FALSE")
    parts = (disarmed, on_ground, low)
    landed = "FALSE" if "FALSE" in parts else ("TRUE" if parts == ("TRUE",) * 3 else "UNKNOWN")

    battery = {"status": "UNKNOWN", "pct": None, "age_s": ss_age, "freshness": ss_st}
    if ss_st == "FRESH":
        value = ss["battery_remaining"]
        if value == -1:
            battery["detail"] = "battery_remaining = -1: autopilot does not know"
        elif 0 <= value <= 100:
            battery.update(status="VALID", pct=value)
        else:
            battery["detail"] = f"battery_remaining = {value}: out of range"

    position = {"freshness": gp_st, "age_s": gp_age, "gps_fix": None, "gps_freshness": gr_st, "valid": False}
    if gr_st == "FRESH":
        position["gps_fix"] = gr["fix_type"]
    if gp_st == "FRESH":
        p = math.radians(lat0)
        m_lat = 111132.92 - 559.82 * math.cos(2 * p) + 1.175 * math.cos(4 * p)
        m_lon = 111412.84 * math.cos(p) - 93.5 * math.cos(3 * p)
        x = (gp["lon"] / 1e7 - lon0) * m_lon
        y = (gp["lat"] / 1e7 - lat0) * m_lat
        position.update(enu_x=round(x, 2), enu_y=round(y, 2), rel_alt_m=round(rel_alt, 2),
                        speed_h_mps=round(math.hypot(gp["vx"], gp["vy"]) / 100.0, 2),
                        in_open_ground_zone=zone[0] <= x <= zone[1] and zone[2] <= y <= zone[3])
        position["valid"] = gr_st == "FRESH" and gr["fix_type"] >= GPS_MIN_FIX
    return {
        "sysid": sysid, "name": listener.ports[sysid][0], "port": listener.ports[sysid][2],
        "disarmed": disarmed, "on_ground_extended_sys_state": on_ground, "below_0_5_m": low,
        "landed_and_disarmed": landed,
        "ages_s": {"HEARTBEAT": hb_age, "EXTENDED_SYS_STATE": ex_age, "GLOBAL_POSITION_INT": gp_age,
                   "GPS_RAW_INT": gr_age, "SYS_STATUS": ss_age},
        "mode": (mavutil.mode_mapping_bynumber(hb["type"]) or {}).get(hb["custom_mode"], f"custom_mode {hb['custom_mode']}")
        if hb_st == "FRESH" else "UNKNOWN",
        "battery": battery, "position": position, "raw": raw,
    }


def cmd_state(args, ports, lat0, lon0, zone):
    listener = Listener(ports)
    listener.listen(args.seconds)
    now = time.monotonic()
    report = {"evaluated_utc": utc(time.time()), "listen_s": args.seconds, "fresh_max_age_s": FRESH_S,
              "vehicles": {str(s): vehicle_report(listener, s, lat0, lon0, zone, now) for s in ports},
              "foreign_by_sysid_comp_type": listener.foreign, "own_other_components": listener.other_comp}
    listener.close()
    verdicts = [v["landed_and_disarmed"] for v in report["vehicles"].values()]
    both = "TRUE" if verdicts and verdicts == ["TRUE"] * len(verdicts) else ("FALSE" if "FALSE" in verdicts else "UNKNOWN")
    report["both_landed_and_disarmed"] = both
    report["verdict"] = both
    print(json.dumps(report, default=str))
    sys.exit(0 if both == "TRUE" else 1)


def cmd_gate(args, ports, lat0, lon0, zone):
    listener = Listener(ports)
    listener.listen(args.seconds)
    now = time.monotonic()
    if len(ports) != 2:                                       # 2F-1s: the manual-LAND gate needs two vehicles
        die(2, "BLOCKED_GATE_NEEDS_TWO_VEHICLES", vehicles=len(ports))
    target = EXPECTED[args.target][1]
    other = EXPECTED[1 - args.target][1]
    t = vehicle_report(listener, target, lat0, lon0, zone, now)
    o = vehicle_report(listener, other, lat0, lon0, zone, now)
    listener.close()
    tp, op = t["position"], o["position"]
    checks = {"probe_trusted": not (args.untrusted_flag and os.path.exists(args.untrusted_flag)),
              "target_position_fresh_with_fix": tp["valid"], "other_position_fresh_with_fix": op["valid"]}
    checks["target_in_open_ground_zone"] = bool(tp.get("in_open_ground_zone")) if tp["valid"] else False
    sep = None
    if tp["valid"] and op["valid"]:
        d = math.hypot(tp["enu_x"] - op["enu_x"], tp["enu_y"] - op["enu_y"])
        drift = tp["speed_h_mps"] * tp["age_s"] + op["speed_h_mps"] * op["age_s"]
        sep = {"distance_m": round(d, 2), "possible_drift_m": round(drift, 2), "effective_m": round(d - drift, 2),
               "required_m": H_SEP_M, "observation_skew_s": round(abs(tp["age_s"] - op["age_s"]), 3)}
        checks["separation_effective_ge_required"] = d - drift >= H_SEP_M
    else:
        checks["separation_effective_ge_required"] = False
    l1_probe = all(checks[k] for k in ("probe_trusted", "target_position_fresh_with_fix", "target_in_open_ground_zone"))
    l2 = checks["other_position_fresh_with_fix"] and checks["separation_effective_ge_required"]
    report = {
        "evaluated_utc": utc(time.time()), "target": t["name"], "other": o["name"], "checks": checks,
        "separation": sep, "L1_probe_side": "PASS" if l1_probe else "FAIL", "L2": "PASS" if l2 else "FAIL",
        "L1_mission_side": "UNAVAILABLE: the short-hop and recovery paths log no periodic vehicle position "
                           "(VERIFIED by code review, runbook rev 4 §11)",
        "land_permitted": False,
        "verdict": "BLOCKED_L1_SECOND_SOURCE_UNAVAILABLE" if (l1_probe and l2) else "NOT_PERMITTED",
        "target_state": t, "other_state": o,
    }
    print(json.dumps(report, default=str))
    sys.exit(1)


def cmd_record(args, ports, lat0, lon0, zone):
    stop = {"reason": None}

    def on_signal(signum, _frame):
        stop["reason"] = signal.Signals(signum).name
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    listener = Listener(ports)
    cols = ["wall_epoch", "wall_utc", "mono", "port_sysid", "src_sysid", "src_comp", "type", "time_boot_ms",
            "relative_alt_m", "lat_e7", "lon_e7", "vx_cms", "vy_cms", "armed", "custom_mode", "landed_state",
            "battery_remaining", "fix_type", "time_unix_usec", "ack_command", "ack_result"]
    with open(args.out, "w", newline="", buffering=1) as fh:
        w = csv.writer(fh)
        fh.write(f"# vehicle_probe record start {utc(time.time())} ports {json.dumps(ports)}\n")
        w.writerow(cols)

        def on_msg(port_sysid, src, comp, mtype, mono, wall, msg):
            d = msg.to_dict()
            w.writerow([f"{wall:.3f}", utc(wall), f"{mono:.3f}", port_sysid, src, comp, mtype,
                        d.get("time_boot_ms", ""),
                        f"{d['relative_alt'] / 1000.0:.3f}" if mtype == "GLOBAL_POSITION_INT" else "",
                        d.get("lat", "") if mtype == "GLOBAL_POSITION_INT" else "",
                        d.get("lon", "") if mtype == "GLOBAL_POSITION_INT" else "",
                        d.get("vx", ""), d.get("vy", ""),
                        int(bool(d["base_mode"] & 128)) if mtype == "HEARTBEAT" else "",
                        d.get("custom_mode", ""), d.get("landed_state", ""), d.get("battery_remaining", ""),
                        d.get("fix_type", ""), d.get("time_unix_usec", ""),
                        d.get("command", "") if mtype == "COMMAND_ACK" else "",
                        d.get("result", "") if mtype == "COMMAND_ACK" else ""])
        end = time.monotonic() + args.max_seconds
        while stop["reason"] is None and time.monotonic() < end:
            listener.poll(0.5, on_msg)
        listener.close()
        fh.write(f"# vehicle_probe record end {utc(time.time())} reason {stop['reason'] or 'MAX_SECONDS'}\n")
    sys.exit(0)


def console_times(console, t0_epoch, tz):
    """First 'Launch complete' and first 'Executing graceful swarm shutdown' as epochs (HH:MM:SS in worker TZ)."""
    m = re.fullmatch(r"([+-])(\d\d)(\d\d)", tz)
    if not m:
        die(2, "BLOCKED_BAD_TZ", tz=tz)
    sign = 1 if m.group(1) == "+" else -1
    zone = dt.timezone(sign * dt.timedelta(hours=int(m.group(2)), minutes=int(m.group(3))))
    day = dt.datetime.fromtimestamp(t0_epoch, zone).date()
    found = {}
    for line in open(console, errors="replace"):
        hit = re.match(r"(\d\d):(\d\d):(\d\d) ", line)
        if not hit:
            continue
        for key, pattern in (("launch_complete", "Launch complete:"), ("recovery_entry", "Executing graceful swarm shutdown")):
            if key not in found and pattern in line:
                t = dt.datetime.combine(day, dt.time(*map(int, hit.groups())), zone).timestamp()
                while t < t0_epoch - 60:           # past midnight after T0
                    t += 86400
                found[key] = t
    return found


def cmd_analyze(args):
    try:
        t0 = float(open(args.t0).read().strip())
        layers = {int(k): float(v) for k, v in (x.split("=") for x in args.layers.split(","))}
        rows = [r for r in csv.DictReader(line for line in open(args.csv) if not line.startswith("#"))]
    except Exception as exc:  # noqa: BLE001
        die(2, "BLOCKED_BAD_INPUT", error=repr(exc))
    times = console_times(args.console, t0, args.tz)
    out = {"window_source": "console 'Launch complete:' .. 'Executing graceful swarm shutdown' (HOLD+LEG+DWELL "
                            "combined; per-phase boundaries are not logged), each end moved 1 s inward for the "
                            "1 s log resolution", "window": None, "vehicles": {}, "clock": None}
    if set(times) != {"launch_complete", "recovery_entry"}:
        out["verdict"] = "UNKNOWN"
        out["reason"] = f"window markers missing: {sorted(set(['launch_complete', 'recovery_entry']) - set(times))}"
        print(json.dumps(out))
        sys.exit(1)
    start, end = times["launch_complete"] + 1.0, times["recovery_entry"] - 1.0
    out["window"] = {"start_utc": utc(start), "end_utc": utc(end), "seconds": round(end - start, 1)}
    rtf = {}
    verdicts = []
    for sysid, layer in layers.items():
        own = [r for r in rows if int(r["port_sysid"]) == sysid and int(r["src_sysid"]) == sysid
               and int(r["src_comp"]) == 1 and start <= float(r["wall_epoch"]) <= end]
        pos = [r for r in own if r["type"] == "GLOBAL_POSITION_INT"]
        err = sorted(abs(float(r["relative_alt_m"]) - layer) for r in pos)
        v = {"layer_m": layer, "samples": len(err)}
        if err:
            p95 = err[math.ceil(0.95 * len(err)) - 1]                  # nearest-rank 95th percentile
            gaps = [float(b["wall_epoch"]) - float(a["wall_epoch"]) for a, b in zip(pos, pos[1:])]
            v.update(p95_abs_error_m=round(p95, 3), max_abs_error_m=round(err[-1], 3),
                     largest_sample_gap_s=round(max(gaps), 3) if gaps else None,
                     altitude_hold=("WITHIN_ASSUMPTION" if p95 <= ALT_HOLD_ASSUMED_M else "EXCEEDS_ASSUMPTION"))
        else:
            v["altitude_hold"] = "UNKNOWN"
        clock = [r for r in own if r["type"] == "SYSTEM_TIME"] or pos
        if len(clock) >= 2:
            d_sim = (float(clock[-1]["time_boot_ms"]) - float(clock[0]["time_boot_ms"])) / 1000.0
            d_wall = float(clock[-1]["mono"]) - float(clock[0]["mono"])
            rtf[sysid] = d_sim / d_wall if d_wall > 0 else None
        v["airborne_rtf"] = round(rtf[sysid], 4) if rtf.get(sysid) else None
        out["vehicles"][str(sysid)] = v
        verdicts.append(v["altitude_hold"])
    if len(rtf) == 2 and all(rtf.values()):
        a, b = rtf.values()
        diff = abs(a - b) / ((a + b) / 2)
        out["clock"] = {"rtf_relative_difference": round(diff, 5), "agreement_lt_1pct": diff < RTF_AGREE,
                        "airborne_rtf_min": round(min(a, b), 4), "airborne_rtf_ge_0_20": min(a, b) >= RTF_MIN}
    else:
        out["clock"] = {"status": "UNKNOWN", "reason": "fewer than 2 clock samples for a vehicle"}
    out["foreign_rows_by_port"] = {str(s): sum(1 for r in rows if int(r["port_sysid"]) == s and int(r["src_sysid"]) != s)
                                   for s in layers}
    alt = ("UNKNOWN" if "UNKNOWN" in verdicts else
           "EXCEEDS_ASSUMPTION" if "EXCEEDS_ASSUMPTION" in verdicts else "WITHIN_ASSUMPTION")
    out["altitude_hold_verdict"] = alt
    ok = (alt == "WITHIN_ASSUMPTION" and out["clock"].get("agreement_lt_1pct") is True
          and out["clock"].get("airborne_rtf_ge_0_20") is True)
    out["verdict"] = "TRUE" if ok else "FALSE_OR_UNKNOWN"
    print(json.dumps(out))
    sys.exit(0 if ok else 1)


def cmd_route(args):
    """
    rev 8, offline. Appendix A command-routing verdict from a recorder CSV. PASS only if, in [since, since+window]:
    the TARGET sysid (own port, component 1) sent COMMAND_ACK for MAV_CMD_REQUEST_MESSAGE with result 0; the OTHER
    sysid sent none; both vehicles had a HEARTBEAT within 5 s before `since` and at least one in the window; every
    such HEARTBEAT is disarmed; and each vehicle's custom_mode never differs from its value before `since`.
    """
    try:
        rows = [r for r in csv.DictReader(line for line in open(args.csv) if not line.startswith("#"))]
    except Exception as exc:  # noqa: BLE001
        die(2, "BLOCKED_BAD_INPUT", error=repr(exc))
    t0, t1 = args.since, args.since + args.window
    target, other = args.target, 3 - args.target
    fleet = range(1, args.fleet + 1)                          # 2F-1s: sysids that must be present (1, or 1 and 2)
    if target not in fleet:
        die(2, "BLOCKED_TARGET_NOT_IN_FLEET", target=target, fleet=args.fleet)

    def own(s):
        return [r for r in rows if r.get("port_sysid") == str(s) and r.get("src_sysid") == str(s)
                and r.get("src_comp") == "1"]

    def acks(s):
        return [r for r in own(s) if r["type"] == "COMMAND_ACK" and r.get("ack_command") == str(args.command)
                and t0 <= float(r["wall_epoch"]) <= t1]
    checks = {"csv_has_ack_columns": bool(rows) and "ack_command" in rows[0] and "ack_result" in rows[0]}
    checks["target_ack_accepted"] = checks["csv_has_ack_columns"] and any(r["ack_result"] == "0" for r in acks(target))
    checks["other_vehicle_no_ack"] = checks["csv_has_ack_columns"] and not acks(other)   # absent vehicle: none
    for s in fleet:
        hb = [r for r in own(s) if r["type"] == "HEARTBEAT"]
        before = [r for r in hb if t0 - 5.0 <= float(r["wall_epoch"]) < t0]
        during = [r for r in hb if t0 <= float(r["wall_epoch"]) <= t1]
        ref = before[-1]["custom_mode"] if before else None
        checks[f"sysid{s}_heartbeat_before_and_during"] = bool(before) and bool(during)
        checks[f"sysid{s}_disarmed_throughout"] = bool(before) and bool(during) and all(
            r["armed"] == "0" for r in before[-1:] + during)
        checks[f"sysid{s}_mode_unchanged"] = ref is not None and bool(during) and all(
            r["custom_mode"] == ref for r in during)
    if args.command == SET_MESSAGE_INTERVAL_CMD:      # rev 9: the requested stream must now arrive from the TARGET
        ess = [r for r in own(target) if r["type"] == "EXTENDED_SYS_STATE" and t0 <= float(r["wall_epoch"]) <= t1
               and r.get("landed_state") in ("1", "2", "3", "4")]
        checks["target_extended_sys_state_seen"] = len(ess) >= 2
    out = {"target_sysid": target, "command": args.command, "since_utc": utc(t0), "window_s": args.window, "checks": checks,
           "target_acks": len(acks(target)) if checks["csv_has_ack_columns"] else None,
           "other_acks": len(acks(other)) if checks["csv_has_ack_columns"] else None,
           "verdict": "PASS" if all(checks.values()) else "FAIL"}
    print(json.dumps(out))
    sys.exit(0 if out["verdict"] == "PASS" else 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("state", "gate", "record"):
        p = sub.add_parser(name)
        p.add_argument("--manifest", required=True)
    sub.choices["state"].add_argument("--seconds", type=float, default=10.0)
    sub.choices["gate"].add_argument("--seconds", type=float, default=5.0)
    sub.choices["gate"].add_argument("--target", type=int, choices=(0, 1), required=True)
    sub.choices["gate"].add_argument("--untrusted-flag", default=None)
    sub.choices["record"].add_argument("--out", required=True)
    sub.choices["record"].add_argument("--max-seconds", type=float, default=3600.0)
    an = sub.add_parser("analyze")
    an.add_argument("--csv", required=True)
    an.add_argument("--console", required=True)
    an.add_argument("--t0", required=True)
    an.add_argument("--tz", required=True, help="worker UTC offset at T0, e.g. +0000 (from `date +%%z`)")
    an.add_argument("--layers", default="1=20,2=25")
    ro = sub.add_parser("route")
    ro.add_argument("--csv", required=True)
    ro.add_argument("--target", type=int, choices=(1, 2), required=True, help="target sysid")
    ro.add_argument("--since", type=float, required=True, help="epoch of the ATTEMPT record")
    ro.add_argument("--window", type=float, default=15.0)
    ro.add_argument("--fleet", type=int, choices=(1, 2), default=2, help="number of vehicles in the run (2F-1s)")
    ro.add_argument("--command", type=int, choices=(512, 511), default=512,
                    help="512: Appendix A routing check; 511: EXTENDED_SYS_STATE telemetry request check (rev 9)")
    args = ap.parse_args()
    if args.cmd == "analyze":
        cmd_analyze(args)
    if args.cmd == "route":
        cmd_route(args)
    ports, lat0, lon0, zone = load_manifest(args.manifest)
    {"state": cmd_state, "gate": cmd_gate, "record": cmd_record}[args.cmd](args, ports, lat0, lon0, zone)


if __name__ == "__main__":
    main()
__VEHICLE_PROBE_PY__
```

**Tool 2: `cleanup_gate.sh`.** It is fail-closed and read-only: exit 0 only when every condition of the chosen cleanup path is positively confirmed (§13). Status: VERIFIED (local), 26 fake-run logic checks; UNVERIFIED live.

```bash
# [MAIN VM]
cat > $LOCAL_EV/assets/cleanup_gate.sh <<'__CLEANUP_GATE_SH__'
#!/usr/bin/env bash
# UAV-X 2F-1c cleanup gate (runbook revision 10: + manual-command records RV6-2, allow-list, TELEMETRY_INIT class). FAIL-CLOSED and READ-ONLY: it changes nothing.
# Exit 0 ONLY when every condition of the chosen path is positively confirmed; anything missing, contradictory,
# stale or UNKNOWN exits 1. §13 runs cleanup commands only inside `if bash $A/cleanup_gate.sh <path>; then ... fi`.
# usage: cleanup_gate.sh normal|never-armed        (RUN, A, PY, PRJ come from env.sh)
set -u
GATE_PATH=${1:-}
LOG=${RUN:-/nonexistent}/13_cleanup_gate.txt
refuse() { echo "CLEANUP_REFUSED [$GATE_PATH]: $*" | tee -a "$LOG" >&2; exit 1; }
ok() { echo "ok [$GATE_PATH]: $*" | tee -a "$LOG"; }

[ -n "${RUN:-}" ] && [ -d "$RUN" ] || { echo "CLEANUP_REFUSED: RUN is not set or not a directory" >&2; exit 1; }
[ -n "${A:-}" ] && [ -n "${PY:-}" ] && [ -n "${PRJ:-}" ] || refuse "A, PY or PRJ not set (source env.sh)"
echo "== cleanup gate $(date -u +%FT%TZ) path=$GATE_PATH" >> "$LOG"
case "$GATE_PATH" in normal|never-armed) ;; *) refuse "unknown path (use normal or never-armed)";; esac

# --- common to both paths ------------------------------------------------------------------------------------
[ ! -s "$RUN/BLOCKED" ] || refuse "unresolved safety condition(s) recorded in \$RUN/BLOCKED"
ok "no unresolved safety condition in \$RUN/BLOCKED"
if pgrep -f -- "--log-dir $RUN/run" > /dev/null; then refuse "mission process still running"; fi
ok "no mission process for this run"
if [ -s "$RUN/probes/recorder.pid" ] && kill -0 "$(cat "$RUN/probes/recorder.pid")" 2> /dev/null; then
  refuse "telemetry recorder still running (it owns the extra_out ports); stop it first (§12)"
fi
ok "telemetry recorder not running"
[ -s "$RUN/manifest.json" ] || refuse "no manifest: the vehicles cannot be checked independently"

# --- manual command records (rev 7, RV6-2), both paths -------------------------------------------------------
# Every manual command must be a well-formed MANUAL_CMD record of THIS run. Only authorized Appendix A commands to
# disarmed vehicles (class APPENDIX_A_DISARMED, with APPENDIX_A_AUTHORIZATION.txt) are acceptable, and only on the
# never-armed path of a run that started no mission. Any other manual mention in operator_log.txt refuses.
"$PY" -I - "$RUN" "${RUN_ID:-}" "$GATE_PATH" <<'EOF' || refuse "manual command records missing, inconsistent or not permitted here (see message above)"
import base64, binascii, os, re, sys
run, run_id, path = sys.argv[1:4]
def fail(msg):
    sys.exit("manual commands: " + msg)
def lines(name):
    p = os.path.join(run, name)
    return open(p, errors="replace").read().splitlines() if os.path.exists(p) else []
if not run_id:
    fail("RUN_ID is not set (source env.sh)")
recs = lines("manual_commands.log")
recset = set(recs)
for l in lines("operator_log.txt"):
    if re.search(r"(?i)manual|send-keys", l) and l not in recset:
        fail("operator_log.txt mentions a manual action that is not a MANUAL_CMD record: " + l[:120])
KEYS = ["v", "run", "id", "phase", "class", "vehicle", "sysid", "pane", "cmd_b64", "reason_b64", "utc"]
by_id = {}
for n, l in enumerate(recs, 1):
    parts = l.split(" ")
    if parts[0] != "MANUAL_CMD" or any("=" not in x for x in parts[1:]):
        fail(f"record {n}: malformed")
    kv = dict(x.split("=", 1) for x in parts[1:])
    if list(kv) != KEYS or len(parts) != len(KEYS) + 1:
        fail(f"record {n}: fields differ from {KEYS}")
    if kv["v"] != "1" or kv["run"] != run_id:
        fail(f"record {n}: version or run id does not match this run")
    if kv["class"] not in ("APPENDIX_A_DISARMED", "TELEMETRY_INIT"):          # rev 10: + §6b telemetry init
        fail(f"record {n}: class {kv['class']!r} is not an authorized disarmed validation command")
    if kv["phase"] not in ("ATTEMPT", "SENT", "NO_SEND", "SEND_FAILED"):
        fail(f"record {n}: unknown phase")
    if (kv["vehicle"], kv["sysid"]) not in (("0", "1"), ("1", "2")):
        fail(f"record {n}: vehicle/sysid inconsistent")
    try:
        cmd = base64.b64decode(kv["cmd_b64"], validate=True).decode()
    except (binascii.Error, ValueError, UnicodeDecodeError):
        fail(f"record {n}: command encoding invalid")
    if cmd not in ({"TELEMETRY_INIT": ("long SET_MESSAGE_INTERVAL 245 1000000",)}.get(kv["class"]) or
                   ("long REQUEST_MESSAGE 148", "long SET_MESSAGE_INTERVAL 245 1000000")):   # rev 8/9/10 allow-list
        fail(f"record {n}: command {cmd!r} is not the allow-listed non-mutating Appendix A command")
    by_id.setdefault(kv["id"], []).append(kv)
for k, rs in by_id.items():
    phases = [r["phase"] for r in rs]
    if len(rs) != 2 or phases[0] != "ATTEMPT" or phases[1] == "ATTEMPT":
        fail(f"id {k}: needs exactly one ATTEMPT followed by one outcome, found {phases}")
    if any(rs[0][f] != rs[1][f] for f in ("class", "vehicle", "sysid", "cmd_b64")):
        fail(f"id {k}: outcome does not match its attempt")
if recs:
    t = "\n".join(lines("APPENDIX_A_AUTHORIZATION.txt"))
    apx_ok = bool(run_id in t and re.search(r"(?i)appendix a", t) and re.search(r"(?i)disarmed", t))
    flt_ok = run_id in "\n".join(lines("FLIGHT_AUTHORIZATION.txt"))
    n_apx = sum(1 for rs in by_id.values() if rs[0]["class"] == "APPENDIX_A_DISARMED")
    n_ti = len(by_id) - n_apx
    if n_apx:
        if path != "never-armed":
            fail(f"{n_apx} manual command(s) recorded: manual commands are prohibited in a mission run")
        if os.path.exists(os.path.join(run, "mission.pid")):
            fail("manual commands recorded in a run that started a mission")
        if not apx_ok:
            fail("no APPENDIX_A_AUTHORIZATION.txt naming this RUN_ID, 'Appendix A' and 'disarmed'")
    if n_ti and not (apx_ok or flt_ok):                    # rev 10: telemetry init needs a run authorization
        fail("telemetry-init records without APPENDIX_A_AUTHORIZATION.txt or FLIGHT_AUTHORIZATION.txt naming this RUN_ID")
    print(f"manual commands: {n_apx} authorized Appendix A disarmed command(s), {n_ti} telemetry-init request(s); "
          f"all records consistent")
else:
    print("manual commands: none recorded and none mentioned")
EOF
ok "manual command records verified"

# --- path-specific evidence --------------------------------------------------------------------------------
CONSOLE=$RUN/mission_console.txt
if [ "$GATE_PATH" = normal ]; then
  [ -s "$RUN/mission_exit.txt" ] || refuse "no mission_exit.txt: exit status unknown"
  grep -Eq '^exit=0 ' "$RUN/mission_exit.txt" || refuse "mission exit is not 0: $(head -1 "$RUN/mission_exit.txt")"
  ok "mission exit 0"
  [ -s "$CONSOLE" ] || refuse "no mission console"
  ! grep -q "RECOVERY NOT CONFIRMED" "$CONSOLE" || refuse "console reports RECOVERY NOT CONFIRMED"
  grep -q "Recovery confirmed: every vehicle landed and disarmed." "$CONSOLE" || refuse "no 'Recovery confirmed' line"
  ok "console: recovery confirmed, no unconfirmed line"
  SUMMARY=$(sed -n 's/.*Summary JSON Log: *//p' "$CONSOLE" | tail -1)
  [ -n "$SUMMARY" ] || refuse "no 'Summary JSON Log:' line"
  case "$SUMMARY" in /*) ;; *) SUMMARY=$PRJ/$SUMMARY;; esac
  "$PY" -I - "$SUMMARY" <<'EOF' || refuse "summary JSON does not confirm recovery (see message above)"
import json, sys
try:
    s = json.load(open(sys.argv[1]))
    tl = s["fleet_diagnostics"]["safety_timeline"]
except Exception as exc:
    sys.exit(f"summary unreadable or without safety_timeline: {exc!r}")
problems = []
if tl.get("recovery_status") != "CONFIRMED_LANDED_DISARMED":
    problems.append(f"recovery_status={tl.get('recovery_status')!r}")
if tl.get("airborne_after_recovery") != []:
    problems.append(f"airborne_after_recovery={tl.get('airborne_after_recovery')!r}")
if tl.get("recovery_completed_epoch_s") is None:
    problems.append("recovery_completed_epoch_s missing")
if s.get("termination_reason") == "RECOVERY_UNCONFIRMED":
    problems.append("termination_reason=RECOVERY_UNCONFIRMED")
if problems:
    sys.exit("summary: " + "; ".join(problems))
print("summary: recovery_status CONFIRMED_LANDED_DISARMED, nobody airborne, termination", s.get("termination_reason"))
EOF
  ok "summary JSON confirms recovery"
else   # never-armed
  if [ -e "$RUN/mission.pid" ] || [ -e "$CONSOLE" ]; then
    [ -s "$RUN/mission_exit.txt" ] || refuse "mission was started but has no mission_exit.txt"
    [ -s "$CONSOLE" ] || refuse "mission was started but its console is empty: no positive evidence"
    ! grep -q "Speed limit configured" "$CONSOLE" || refuse "a takeoff sequence was entered (Speed limit configured)"
    ! grep -q "takeoff refused" "$CONSOLE" || refuse "a takeoff sequence was entered (takeoff refused): use the normal path"
    grep -Eq "Initialization failed|Fleet preflight FAILED; nothing takes off|Takeoff refused: the fleet connection check has not passed|Mission stopped before takeoff|no further launch wave is started" "$CONSOLE" \
      || refuse "no recognised pre-takeoff stop line: no positive evidence that takeoff was never commanded"
    ok "console: takeoff never entered, pre-takeoff stop line present"
  else
    ok "mission never started (no mission.pid, no console)"
  fi
fi

# --- both paths: independent, fresh confirmation of BOTH vehicles -------------------------------------------
"$PY" -I "$A/vehicle_probe.py" state --manifest "$RUN/manifest.json" --seconds 10 > "$RUN/probes/50_state_gate_$GATE_PATH.json"
rc=$?
[ $rc -eq 0 ] || refuse "independent probe did not confirm both vehicles landed and disarmed (exit $rc; verdict $(sed -n 's/.*"verdict": "\([A-Z_]*\)".*/\1/p' "$RUN/probes/50_state_gate_$GATE_PATH.json" | tail -1))"
"$PY" -I -c 'import json,sys; r=json.load(open(sys.argv[1])); n=len(json.load(open(sys.argv[2]))["vehicles"]); sys.exit(0 if r.get("verdict")=="TRUE" and all(v["landed_and_disarmed"]=="TRUE" for v in r["vehicles"].values()) and 1 <= n <= 2 and len(r["vehicles"])==n else 1)' \
  "$RUN/probes/50_state_gate_$GATE_PATH.json" "$RUN/manifest.json" || refuse "probe report is not TRUE for every manifest vehicle"
ok "independent probe: both vehicles landed and disarmed, telemetry fresh"
echo "CLEANUP_PERMITTED [$GATE_PATH] $(date -u +%FT%TZ)" | tee -a "$LOG"
exit 0
__CLEANUP_GATE_SH__
```

Check the tools, then stage everything:

```bash
# [MAIN VM]
~/uavx-env/bin/python -I -m py_compile $LOCAL_EV/assets/vehicle_probe.py && bash -n $LOCAL_EV/assets/cleanup_gate.sh && echo "tools: syntax OK"
sha256sum $LOCAL_EV/assets/vehicle_probe.py $LOCAL_EV/assets/cleanup_gate.sh    # must equal the shas in the revision notes (rev 8)
rsync -a $LOCAL_EV/assets/ pushpak-spot:gpu_worker/bench/2f1c/assets/             # no delete flag
ssh pushpak-spot 'source ~/gpu_worker/bench/2f1c/env.sh && cd $A && sha256sum official_2uav.yaml official_1uav.yaml gazebo-iris-gimbal.official.parm affinity_keeper.sh 04_start_gpu_container.sh vehicle_probe.py cleanup_gate.sh' \
  | tee $LOCAL_EV/02_worker_assets.txt                                              # must equal the main-VM shas
ssh pushpak-spot 'sha256sum ~/gpu_worker/bench/scripts/04_start_gpu_container.sh 2>&1' | tee -a $LOCAL_EV/02_worker_assets.txt   # rev 6: recorded only; §4 runs the staged copy
```

**Rev 6 (R1):**
- §4 now runs the **staged, sha-checked** copy `$A/04_start_gpu_container.sh`.
  - Source: `phase_reports/phase_2E/evidence/gpu_benchmark/scripts/`, sha `138510c2…a585`.
  - It replaces the unchecked `$W/bench/scripts/` copy.
- The worker's own copy is only recorded. A difference is a finding to note, not a reason to use it.
- Like revision 5, the staged script begins with `docker rm -f meity_uav_challenge`. It runs only after the §4.0 check passes.

## 3. Source synchronisation (NON-destructive)

**Do not use `02_sync_source.sh`**: its `--delete-excluded` deletes worker build, runs and evidence. `meity_grand_challenge` is not re-synced.

```bash
# [MAIN VM]
cd $P
SYNC="rsync -a --itemize-changes --exclude __pycache__/ --exclude '*.pyc'"
for d in src scripts config; do eval $SYNC --dry-run $d/ pushpak-spot:gpu_worker/uavx-project/$d/; done | tee $LOCAL_EV/03_sync_dryrun.txt
grep -c '^\*deleting' $LOCAL_EV/03_sync_dryrun.txt      # must print 0 (no delete flag is used)
for d in src scripts config; do eval $SYNC $d/ pushpak-spot:gpu_worker/uavx-project/$d/; done | tee $LOCAL_EV/03_sync.txt
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py \
  src/uavx/perception/camera_router.py src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py \
  scripts/run_swarm_mission.py config/uavsim_2uav_short_hop.yaml src/uavx/flight/command_delivery.py \
  src/uavx/flight/recovery_supervisor.py src/uavx/safety/failsafe_policy.py scripts/check_mission_liveness.py config/uavsim_1uav_short_hop.yaml' > $LOCAL_EV/03_worker_sha.txt
diff $LOCAL_EV/00_main_sha.txt $LOCAL_EV/03_worker_sha.txt && echo "worker source == main VM source"   # otherwise STOP
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && ~/uavx-env/bin/python scripts/run_swarm_mission.py --help | grep -c -- --deadline-epoch'   # must print 1 or more (2 on the main VM)
```

## 4. Container start and health

### 4.0 Mandatory non-destructive pre-start check (rev 6, R1)

**Why:** `04_start_gpu_container.sh` begins with an unconditional `docker rm -f meity_uav_challenge`. Revision 5 ran it *before* checking for simulator processes. If an earlier run had been left running (BLOCKED, exit 3 or 4, kept up for escalation), that would have destroyed a simulator whose vehicles' state was unknown. That contradicts operator responsibility 1.

**Rule:** an existing simulator whose state is not positively known to be empty is **never removed**. The check below only reads. The script runs only inside its `if`, so it runs only after `PRESTART_OK`. Paste the block whole; never run the script on its own.

The check passes only when **all** of these hold:
1. Docker answers.
2. The container `meity_uav_challenge` is absent, `created`, `exited` or `dead`; or it is `running` and reports **0** simulator processes inside it. Any other state, or a failed `docker exec`, means STOP.
3. **Host-wide**, no `gz sim`, `arducopter` or `mavproxy` process exists. That covers other containers, since `--network host` is used.
4. The extra_out ports 14750 and 14751 are not bound.
5. Every earlier run directory under `$W/bench/2f1c/runs/` that reached T0 has one of these:
   - `13_cleanup_done.txt` (a gate-permitted cleanup);
   - `13_authorized_teardown_done.txt` (§11 J);
   - `RESOLVED_BY_USER.txt` (§11 J step 6).

   An unresolved earlier run is a STOP even if its container is gone. For example, after a Spot eviction its outcome still needs the user.
6. **Rev 7 (RV6-3): no mission controller process exists**, from this or any earlier run (`leftover_mission_check`, §1 helpers). It scans the whole `/proc` table for a Python process running `scripts/run_swarm_mission.py`:
   - stopped or hung processes count as alive;
   - an unreadable process, a zombie Python process or `hidepid` make the state UNKNOWN, which is a STOP;
   - nothing is ever signalled.

   An earlier run's `mission.pid` is reported only, because the PID may have been reused. A hung mission that later recovers must never find a new simulator behind the same sysids and endpoints. §5 repeats the check immediately before `uavsim up`.

```bash
# [WORKER] §4.0 + §4: paste as ONE block. The check is read-only; the container script runs only inside the if.
source ~/gpu_worker/bench/2f1c/env.sh
prestart_check() {
  local out=$RUN/04_prestart_check.txt fail=0 st n h d
  echo "== pre-start check $(date -u +%FT%TZ)" > $out
  if ! docker info > /dev/null 2>&1; then echo "STOP: docker does not answer; container state UNKNOWN" | tee -a $out; return 1; fi
  docker ps -a --format '{{.Names}} {{.Status}}' | tee -a $out
  st=$(docker inspect -f '{{.State.Status}}' $C 2>/dev/null) || st=absent
  echo "container $C: $st" | tee -a $out
  case "$st" in
    absent|created|exited|dead) ;;
    running)
      n=$(docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' 2>/dev/null)
      echo "simulator processes inside $C: '$n'" | tee -a $out
      [ "$n" = 0 ] || { echo "STOP: a simulator may be running in $C (count '$n'); its vehicles' state is UNKNOWN" | tee -a $out; fail=1; } ;;
    *) echo "STOP: container state '$st' is not understood" | tee -a $out; fail=1 ;;
  esac
  h=$(pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy")
  echo "simulator processes host-wide: '$h'" | tee -a $out
  [ "$h" = 0 ] || { echo "STOP: simulator processes exist on the host" | tee -a $out; fail=1; }
  if ! ss -Hlun > /dev/null 2>&1 || [ -n "$(ss -Hlun 'sport = :14750 or sport = :14751')" ]; then
    echo "STOP: extra_out ports 14750/14751 bound (or ss unavailable)" | tee -a $out; fail=1
  fi
  if leftover_mission_check > $RUN/04_mission_process_check.txt 2>&1; then cat $RUN/04_mission_process_check.txt >> $out
  else cat $RUN/04_mission_process_check.txt | tee -a $out; echo "STOP: a mission controller may be alive (RV6-3); nothing is signalled" | tee -a $out; fail=1; fi
  for d in $W/bench/2f1c/runs/*/; do
    d=${d%/}; [ "$d" = "$RUN" ] && continue; [ -e "$d/T0" ] || continue
    [ -e "$d/13_cleanup_done.txt" ] || [ -e "$d/13_authorized_teardown_done.txt" ] || [ -e "$d/RESOLVED_BY_USER.txt" ] && continue
    echo "STOP: earlier run $(basename $d) reached T0 and has no cleanup, authorized-teardown or user-resolution record" | tee -a $out; fail=1
  done
  [ $fail -eq 0 ] && echo "PRESTART_OK $(date -u +%FT%TZ)" | tee -a $out
  return $fail
}
if prestart_check && echo "138510c27d19bcff6adafd9b0ef9bd7013fb4087492f9fd69e996ad36fd7a585  $A/04_start_gpu_container.sh" | sha256sum -c -; then
  bash $A/04_start_gpu_container.sh 2>&1 | tee $RUN/04_container_start.txt   # rm -f + run --init --network host --gpus all; waits for postCreate
  docker ps --format "{{.Names}} {{.Status}}" | tee -a $RUN/04_container_start.txt
  nvidia-smi --query-gpu=name,memory.used --format=csv | tee -a $RUN/04_container_start.txt
  docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"'                     # must print 0
else
  echo "$(date -u +%FT%TZ) PRESTART REFUSED: nothing was removed or started. See \$RUN/04_prestart_check.txt" | tee -a $RUN/operator_log.txt
fi
```

- A refusal is not something to work around.
  - Do **not** run `docker rm`, `docker stop` or the script by hand.
  - Do not delete marker files to make the check pass.
  - If an earlier run is unresolved, or a simulator is running, apply **§11 J** to *that* run and escalate to the user.
  - Nothing has started for this run, so there is no T0 and no cleanup to do for it.
- The check writes to `operator_log.txt` with `echo`, not `oplog`, because T0 does not exist yet.

Proceed only after `=== [postCreate] Setup complete ===` and with zero simulator processes.

## 5. Bring-up with 2 vehicles (T0 starts here)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
for f in $A/official_${NV}uav.yaml $A/gazebo-iris-gimbal.official.parm; do [ -s "$f" ] || echo "STOP: missing $f"; done
docker exec $C mkdir -p /tmp/uavx_phase2e
docker cp $A/official_${NV}uav.yaml $C:$SC                          # 2F-1s: NV=1 stages the official 1-UAV scenario
docker cp $A/gazebo-iris-gimbal.official.parm $C:$PARM
docker exec $C sha256sum $SC $PARM | tee $RUN/00_parm_sha.txt
#   must show 9ff6c3bf… (NV=2) or 198d1dee… (NV=1) for the scenario and 82fca059… for the parm; otherwise STOP
docker exec $C grep -n "count:\|official.parm" $SC | tee -a $RUN/00_parm_sha.txt   # fleet count: 2; parm path = $PARM
if leftover_mission_check > $RUN/05_mission_process_check.txt 2>&1; then      # rev 7 (RV6-3): re-check right before up
date +%s > $RUN/T0; date +%z > $RUN/T0_tz
echo "deadline_epoch=$(( $(cat $RUN/T0) + 720 ))  tz=$(cat $RUN/T0_tz)" | tee $RUN/T0_deadline.txt
timeout 420 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; \
  ./bin/uavsim up $SC --team pushpak_2f1c --seed 1308 2>&1" > $RUN/01_up.txt; echo "up rc=$? at $(el)s" | tee -a $RUN/01_up.txt
docker cp $C:/tmp/uavsim/rescue/manifest.json $RUN/manifest.json && ls -l $RUN/manifest.json
else
  cat $RUN/05_mission_process_check.txt; echo "$(date -u +%FT%TZ) STOP: mission controller check failed before uavsim up (RV6-3); nothing started, nothing signalled" | tee -a $RUN/operator_log.txt
fi
```

- **Rev 7 (RV6-3):** `uavsim up` runs only inside the `if`, after `leftover_mission_check` passes again here. If it fails, T0 is not written and nothing starts. The container is idle, so the NEVER-ARMED gate does not apply: escalate (§11 J for the run that owns the process).

- `T0_tz` is the worker's UTC offset. The mission console prints `HH:MM:SS` in that zone; `vehicle_probe.py analyze` needs it.
- If `up` fails, or if any later step before the mission STOPs, go to §13, **NEVER-ARMED path**. That path still requires a manifest and a TRUE probe result, so if the manifest is missing, cleanup is refused and the case is BLOCKED.

## 6. CPU affinity (Gazebo main thread on CPU 2)

The keeper runs on the **worker host**. It pins the thread with TID equal to the `gz sim` PID (main thread: SimulationRunner plus DART physics, REPORTED, D1) to CPU 2, and all other container threads to CPUs 3–7.

```bash
# [WORKER], after "up rc=0"
source ~/gpu_worker/bench/2f1c/env.sh
GZN=$(pgrep -fc '^gz sim'); GZ=$(pgrep -f '^gz sim' | head -1); echo "gz_count=$GZN gz_pid=$GZ" | tee $RUN/probes/11_gz_pid.txt
#   STOP unless gz_count=1
nohup bash $A/affinity_keeper.sh $RUN/probes/11_affinity.log 2 3-7 5 > /dev/null 2>&1 & echo $! > $RUN/probes/keeper.pid
sleep 12
GZ=$(pgrep -f '^gz sim' | head -1)
{ echo "== gz main thread (TID == PID $GZ)"; taskset -cp $GZ                 # expect: current affinity list: 2
  ps -L -o tid=,psr=,comm= -p $GZ | awk -v g=$GZ '$1==g {print "main thread tid="$1" running on cpu "$2}'   # expect cpu 2
  echo "== other gz threads (expect 3-7 only)"
  for t in $(ps -L -o tid= -p $GZ); do [ "$t" = "$GZ" ] || taskset -cp $t; done | awk -F': ' '{print $2}' | sort | uniq -c
  echo "== arducopter (expect 3-7)"; for p in $(pgrep -x arducopter); do taskset -cp $p; done
  echo "== keeper log"; tail -3 $RUN/probes/11_affinity.log; } | tee $RUN/probes/11_affinity_verify.txt
```

Pass condition: main thread list `2` with `psr` 2; all other Gazebo threads and every arducopter process `3-7`; the keeper log names the same TID. Otherwise STOP and go to §13, NEVER-ARMED path.

## 6b. Telemetry initialization: EXTENDED_SYS_STATE (rev 10; mandatory before §7)

ArduCopter 4.7.1 does not stream `EXTENDED_SYS_STATE` (245) by default. Without it, §7 and both §13 gates can only return UNKNOWN. This was VERIFIED live: 0 messages before the request in run `2F1c_20261120T163226Z`. Appendix A run `2F1c_20261120T163226Z` **validated this step live** (PASS on both vehicles).
- **What it sends:** per vehicle, one recorded, allow-listed `long SET_MESSAGE_INTERVAL 245 1000000` (class `TELEMETRY_INIT`, telemetry rate only), through `send_verified`. The verified pane, both vehicles disarmed by fresh HEARTBEAT, and the record before sending all still apply.
- **Authorization:** for a flight run, the user's verbatim authorization goes in `$RUN/FLIGHT_AUTHORIZATION.txt` (it must name the `RUN_ID`) **before** this step. For Appendix A, `APPENDIX_A_AUTHORIZATION.txt` covers it.
- **Pass criterion:** `route --command 511` PASS for both vehicles. Any failure records BLOCKED; do not continue to §7 (§11 J). Then stop the recorder with the §12 block.

```bash
# [WORKER] §6b telemetry initialization (rev 10). Paste as ONE block. Telemetry requests only; no mission is running.
source ~/gpu_worker/bench/2f1c/env.sh; cd $RUN/probes
telemetry_init() {
  local CSV=$RUN/probes/30_record_T0.csv v s since
  case "${NV:-}" in 1|2) ;; *) echo "STOP: NV (fleet size) is '${NV:-}', not 1 or 2 (source env.sh)"; return 1;; esac   # never pass with zero vehicles
  [ -z "$(ss -Hlun 'sport = :14750 or sport = :14751')" ] || { echo "STOP: extra_out ports busy"; return 1; }
  nohup taskset -c 0,1 $PY -I $A/vehicle_probe.py record --manifest $RUN/manifest.json --out $CSV > 30_record_T0_console.txt 2>&1 &
  echo $! > recorder.pid; echo $CSV > recorder.csv_path; sleep 8
  for v in $(seq 0 $((NV - 1))); do                       # 2F-1s: NV vehicles (1 or 2)
    s=$((v + 1))
    send_verified $v tcp:127.0.0.1:57$((6 + v))0 $s "$TELEMETRY_INIT_CMD" $CSV || return 1
    sleep 8
    since=$(date -d "$(grep ' phase=ATTEMPT ' $RUN/manual_commands.log | tail -1 | sed 's/.* utc=//')" +%s)
    $PY -I $A/vehicle_probe.py route --command 511 --fleet $NV --csv $CSV --target $s --since $since --window 15 | tee -a $RUN/probes/T0_telemetry_$s.json
    [ "${PIPESTATUS[0]}" -eq 0 ] || return 1
  done
}
if telemetry_init; then oplog "§6b telemetry init PASS ($NV vehicle(s))"; else blocked "§6b telemetry init FAILED: see probes/T0_telemetry_*.json; do not continue to §7"; fi
# then: §12 "Stopping the recorder" block (it reads recorder.csv_path)
```

## 6c. Simulator RTF monitoring and the flight RTF rule (rev 10; mandatory for flight runs)

**RTF definition:** global simulator time progress, Δ`sim_time` of Gazebo's `/stats` (`gz.msgs.WorldStatistics`; VERIFIED present in gz-sim 8 of the official image) divided by the host's monotonic Δt. It is **not** a vehicle message rate. Earlier phases measured the same quantity from the SITL lockstep clock (`SYSTEM_TIME.time_boot_ms`); both are global.

```bash
# [WORKER] start once after §5 "up rc=0"; runs until §13. Read-only: it never sends anything.
source ~/gpu_worker/bench/2f1c/env.sh
nohup bash -c "docker exec $C bash -lc 'gz topic -e -t /stats' | $PY -I $PRJ/scripts/rtf_monitor.py --out $RUN/probes/80_rtf.csv \
  --status $RUN/probes/80_rtf_status.json --fail-file $RUN/probes/80_RTF_GATE_FAIL.json" > $RUN/probes/80_rtf_console.txt 2>&1 &
echo $! >> $RUN/probes/probes.pids; sleep 20; cat $RUN/probes/80_rtf_status.json; echo
```

**Flight RTF rule (user rule, 2026-11-20):**
1. **Before takeoff.** Immediately before §9, read `80_rtf_status.json`.
   - If `rtf_avg_15s` < 0.50, or the gate is FAIL: **do not start the mission and do not arm.** Report the current RTF, the 15-s average, the minimum, the UAV count, CPU and GPU, then wait for the user.
   - Known: with 2 UAVs **on the ground** this worker measured 0.331 (Phase 2E F2) and 0.334 (Appendix A rev 9), so this check is **expected to fail for 2 UAVs**. One UAV measured 0.52–0.54 on the ground; airborne RTF is higher (1 UAV 0.84, 2 UAVs 0.63). The user decides how to proceed.
2. **During flight.** `rtf_monitor.py` prints `PERFORMANCE_GATE FAIL` and writes `80_RTF_GATE_FAIL.json` when the 5-s rolling RTF stays below 0.50 for 15 s. The operator then:
   - starts no further test or phase, and **sends no vehicle command**;
   - reports immediately: current RTF, 15-s average, minimum, UAV count, CPU and GPU, each vehicle's phase and armed state (§10 state check and the liveness record);
   - waits for user instructions.

   The mission's own automatic safety logic (deadline, recovery) continues. The single verified `mission_sigint` (§11 B) is used only where §10 or §11 already require it, or when the user instructs it. Recovery via SIGINT is UNVERIFIED live.
3. **Never** freeze the simulator, stop containers or kill processes because of RTF. If no safe procedure applies, preserve the environment and escalate (§11 J).

## 7. Identity and pre-takeoff probe (nothing is armed yet)

**Rev 10:** §6b must have PASSED (otherwise `EXTENDED_SYS_STATE` is absent and this step returns UNKNOWN).

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
$PY -I - $RUN/manifest.json $A <<'EOF' | tee $RUN/probes/20_manifest_identity.txt
import json, sys
sys.path.insert(0, sys.argv[2]); from vehicle_probe import parse_extra_out   # rev 8: the probe's own parser
m = json.load(open(sys.argv[1]))
v = [(x["name"], x["sysid"], x["endpoints"]["mavlink"], parse_extra_out(x["endpoints"]["extra_out"], x["name"]),
      x["endpoints"].get("sysid", x["sysid"])) for x in m["vehicles"]]
print(v)
import os
nv = int(os.environ["NV"])                                    # 2F-1s: the run's declared fleet size (env.sh)
assert nv in (1, 2) and len(v) == nv, f"manifest has {len(v)} vehicle(s), run declared NV={nv}"
assert [x[0] for x in v] == ["ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"][:nv], "names"
assert [x[1] for x in v] == [1, 2][:nv], "sysids"
assert all(x[4] == x[1] for x in v), "endpoint sysid differs from vehicle sysid"
assert len({x[2] for x in v}) == nv and len({x[3] for x in v}) == nv, "endpoints not unique"   # 2F-1s: per vehicle
print("IDENTITY OK")
EOF
taskset -c 0,1 $PY -I $A/vehicle_probe.py state --manifest $RUN/manifest.json --seconds 15 > $RUN/probes/21_state_pretakeoff.json; echo "probe exit $?"
$PY -I - $RUN/probes/21_state_pretakeoff.json <<'EOF' | tee $RUN/probes/21_pretakeoff_summary.txt
import json, math, sys
r = json.load(open(sys.argv[1])); pads = {"1": (-356.0, -15.0), "2": (-356.0, -9.0)}
for s, v in r["vehicles"].items():
    p = v["position"]
    near = p.get("valid") and math.hypot(p["enu_x"] - pads[s][0], p["enu_y"] - pads[s][1]) <= 2.0
    print(s, v["name"], "landed_and_disarmed", v["landed_and_disarmed"], "| battery", v["battery"]["status"], v["battery"]["pct"],
          "| position valid", p.get("valid"), "within 2 m of pad", bool(near), "| ages", v["ages_s"])
print("foreign", r["foreign_by_sysid_comp_type"], "| verdict", r["verdict"])
EOF
```

Expected (REPORTED from the F2 manifest):

| Vehicle | sysid | mavlink | extra_out | Pad (ENU) |
|---|---|---|---|---|
| `ardupilot_iris_gimbal_0` | 1 | `udp:127.0.0.1:14650` | `127.0.0.1:14750` | (−356, −15) |
| `ardupilot_iris_gimbal_1` | 2 | `udp:127.0.0.1:14660` | `127.0.0.1:14751` | (−356, −9) |

**Pass conditions (all required; otherwise STOP before the mission, then §13 NEVER-ARMED path):**
1. Probe exit 0 and `verdict` TRUE: both vehicles `landed_and_disarmed` TRUE, from **fresh** HEARTBEAT, EXTENDED_SYS_STATE and GLOBAL_POSITION_INT.
   - If EXTENDED_SYS_STATE is never received, the result is UNKNOWN and the run must stop here. The §13 cleanup gates need it too, so a flight without it could never be cleaned up.
2. `foreign_by_sysid_comp_type` is `{}`: no other sysid on either vehicle's port.
3. Each position is valid (fresh, GPS fix ≥ 3) and within 2 m of its own pad.
   - If not: `echo PROBE_POSITION_UNTRUSTED > $RUN/probes/21_note.txt`.
   - The flight may still go ahead. The probe-side half of L1 will then fail anyway (§11).
4. Battery: record `status` and `pct`.
   - `UNKNOWN` (including `battery_remaining = -1`) means the probe cannot see battery, and §11 G can only escalate. Record it with `oplog`.
   - The mission's own preflight (at least 60%) uses the mission's telemetry and is unaffected.

## 8. Preflight (automatic in the mission; fails closed)

`takeoff_fleet` runs the fleet connection check and `fleet_preflight` (VERIFIED code/mock). Any failure means no takeoff command and no guidance. It checks:
- sysids;
- unique identities;
- pads at least 2.7 m apart;
- layers 20 m and 25 m, below the 40 m geofence and the backend ceiling;
- pads inside the geofence;
- battery at least 60%;
- neither vehicle armed;
- each recovery destination is that vehicle's own pad.

The camera check does not apply. A deadline already passed, or a SIGINT before takeoff, gives `WALL_CLOCK_DEADLINE` or `OPERATOR_SIGINT` with no takeoff command.

## 9. Mission start and the telemetry recorder

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; cd $PRJ
DEADLINE=$(( $(cat $RUN/T0) + 720 ))                         # T0 + 720 s, T0 taken before `uavsim up` (§5)
if [ -e $RUN/mission.pid ]; then echo "STOP: $RUN/mission.pid already exists; a mission was already started for this run"; else
( PYTHONDONTWRITEBYTECODE=1 bash -c 'echo $$ > "$1/mission.pid"; exec taskset -c 0,1 "$2" -u scripts/run_swarm_mission.py \
    --config config/uavsim_${NV}uav_short_hop.yaml --sim-mode sitl --flight-backend ardupilot \
    --uavsim-manifest "$1/manifest.json" --duration 600 --smoke-test --log-dir "$1/run" \
    --deadline-epoch "$3"' launcher "$RUN" "$PY" "$DEADLINE" > $RUN/mission_console.txt 2>&1
  echo "exit=$? at $(date -u +%FT%TZ)" > $RUN/mission_exit.txt ) &
fi
sleep 3
MPID=$(mission_pid_verified) && echo "mission pid VERIFIED: $MPID" || echo "mission pid NOT VERIFIED (reason above)"
ps -o pid=,comm=,args= -p "$(cat $RUN/mission.pid)" | cut -c1-160    # comm python…; args include --deadline-epoch
taskset -cp "$(cat $RUN/mission.pid)"                               # expect 0,1
oplog "mission started, pid file $(cat $RUN/mission.pid), verified '${MPID:-NO}', deadline_epoch $DEADLINE"
```

**Rev 6 (R2): how the PID is identified.**
- The launcher (`bash -c`) writes its **own** PID (`$$`) to `mission.pid` and then `exec`s `taskset`, which `exec`s Python. The PID never changes, so `mission.pid` is the Python mission process by construction.
- `mission_pid_verified` (§1) then cross-checks four sources:
  - the pid file;
  - `/proc/<pid>/cmdline` naming this run's `scripts/run_swarm_mission.py`, `--log-dir $RUN/run` and `--deadline-epoch`;
  - `pgrep` finding exactly that one PID;
  - once written, the liveness record's `pid`.
- As in revision 5, Python runs in the foreground of the background subshell. Its SIGINT disposition is therefore unchanged from revision 5.
- The exit status written to `mission_exit.txt` is Python's own, because of `exec`.
- The launcher's script text contains the literal `"$1/run"`, not the expanded path, so `pgrep` cannot match the launcher before its `exec`.

**If the PID is NOT VERIFIED, STOP: the mission may be about to take off.**
1. **Do not send any signal**: no SIGINT to "each listed PID", which revision 5 prescribed and revision 6 removes.
2. If `mission_exit.txt` exists, the mission has already ended. Go to §10 S7 and then §13 as the evidence directs.
3. Otherwise: `blocked "mission process not verified at start: <reason>"`, keep everything running, and follow §11 J.
4. Re-running `mission_pid_verified` later is allowed. A verified PID afterwards may be used by `mission_sigint` only with the user's agreement, recorded with `oplog`.

**Start the recorder right after.** It becomes the **only** owner of both extra_out ports until §12 stops it.

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; cd $RUN/probes
ss -Hlun 'sport = :14750 or sport = :14751'                       # must print nothing (the §7 probe has exited)
nohup taskset -c 0,1 $PY -I $A/vehicle_probe.py record --manifest $RUN/manifest.json --out $RUN/probes/30_record.csv \
  > 30_record_console.txt 2>&1 & echo $! > recorder.pid; echo $RUN/probes/30_record.csv > recorder.csv_path   # rev 10
sleep 2; ps -o pid=,comm=,args= -p $(cat recorder.pid) | cut -c1-120; head -2 30_record.csv   # python; header line present
GZ=$(pgrep -f '^gz sim' | head -1)
nohup mpstat -P ALL 5 > 31_mpstat.txt 2>&1 & echo $! >> probes.pids
nohup pidstat -t -u -p $GZ 5 > 32_pidstat_gz_threads.txt 2>&1 & echo $! >> probes.pids
nohup nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used --format=csv -l 2 > 33_gpu.csv 2>&1 & echo $! >> probes.pids
nohup bash -c 'while true; do echo "$(date +%s) $(free -m | awk "/Mem:/{print \$3, \$7}")"; sleep 5; done' > 34_mem.txt 2>&1 & echo $! >> probes.pids
oplog "recorder started, pid $(cat recorder.pid)"
```

Follow the console in a second pane:

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
tail -F $RUN/mission_console.txt | grep --line-buffered -E "Fleet preflight|Speed limit configured|Launch complete|NOT released|STOP REQUESTED|Mission stopped|no further launch wave|SAFETY |FAILSAFE|Short hop rejected|isolated|Executing graceful swarm shutdown|return_to_launch ->|RTS |return-to-spawn finished|Staggered recovery finished|Recovery confirmed|RECOVERY NOT CONFIRMED|Exit 3|deadline reached during|received \(#|CLIMB INTERRUPTED|NOT SENT|DELIVERY UNKNOWN|RECOVERY SUPERVISOR|OPERATOR INTERVENTION|OPERATOR ATTENTION|OPERATOR ACTION|Exit 4"
```

**Rev 6:** also open the dedicated liveness pane (§12, E-D4) as a third pane.

The last eight patterns are new in revision 5 (steps B–E). Each one is a log call at WARNING or CRITICAL that exists in the source (VERIFIED code). None of them has been seen in a live console.

What the code does. Every row is VERIFIED (code/mock) and UNVERIFIED live:

| Phase | Behaviour | Wall bound | Safety monitoring |
|---|---|---|---|
| Connect, preflight | Sysid-strict connect, then fleet preflight | Connect timeouts | Gate: failure means no takeoff |
| **Launch (climb)** | One wave. Each vehicle enters `takeoff()`, which logs `Speed limit configured` before arming, then climbs vertically over its own pad to 20 m or 25 m. **Since step B** each climb is its own task, monitored every 0.5 s | `climb_timeout_wall_s` **240 s** | **Monitored (step B).** Every tick checks the deadline, the `FailsafeSupervisor` (evaluated first) and the per-vehicle climb checks (§17.1). On a stop or a fault, every climbing vehicle is interrupted **concurrently** (step D): cooperative abort, cancelled after 4 s if it does not return; then a hold if airborne. A hold goes only through the command gate. A non-commandable vehicle is sent nothing. Console: `CLIMB INTERRUPTED`. Any interruption stops the fleet and starts staggered recovery |
| Release | Horizontal movement only when both are at their layer ±1.5 m | 240 s | Stop requests checked every 0.5 s; **the same safety tick runs while waiting for release** (step B) |
| Check, hold, leg, dwell | Static leg check, then hold 10 s simulated; one 40 m east leg per vehicle at its own layer (end points (−316, −15) and (−316, −9), inside the open-ground zone); dwell 20 s simulated. **These phase changes are not logged** | 300 s, 240 s, 300 s | Hop safety loop every 0.5 s: geofence, battery (20% return, 10% critical), FailsafeSupervisor. Stop requests checked continuously |
| Recovery (`shutdown()`) | Logs `Executing graceful swarm shutdown...`. Each **commandable** vehicle holds; a non-commandable one is sent nothing. `LandingScheduler` releases **one vehicle at a time** (`[…] return_to_launch -> explicit return-to-spawn …`): guarded return to its own pad, then descent. The next is released only after the previous one has landed and disarmed. **Order (step C):** battery tier first (CRITICAL, UNKNOWN, LOW, NORMAL), then the default order (lowest layer, then sysid). Any change from the default order needs fresh positions and a conflict-free path, otherwise it is refused and flagged. **Emergency (step D):** a vehicle whose path conflicts with an emergency descent is PAUSED, and BLOCKED after the wait. **Supervisor (step E):** the recovery loop runs under `RecoveryWatch` (stall 120 s). Ends with `Staggered recovery finished: {…}` | 900 s per vehicle; 120 s with no progress, then the supervisor cancels the loop | The waiting vehicles' batteries are reviewed every 0.5 s while one descends (step C). A deadline or signal is recorded only, and never stops recovery |
| Confirmation | Every vehicle, isolated ones included. **Step E:** `CONFIRMED_LANDED_DISARMED` only with disarmed, finite altitude ≤ 0.5 m, **and** heartbeat and position ≤ 5 s old. Armed or airborne, contradictory (for example NaN altitude, or disarmed above 0.5 m), stale or missing data are never a success. Per-vehicle result: `safety_timeline.final_vehicle_status` | 120 s | `Recovery confirmed…` (exit 0); `Every vehicle landed and disarmed, but OPERATOR INTERVENTION was required` (**exit 4**); or `RECOVERY NOT CONFIRMED` (exit 3) |

Safety-event effects during the hop (VERIFIED code/mock):

| Event | Effect |
|---|---|
| Geofence, battery return or critical (with a position), supervisor return request | That vehicle's guidance stops. Fleet progression stops (`SAFETY_RECOVERY_REQUIRED`), then staggered recovery |
| Link lost, GPS | That vehicle is suspended. **The other vehicle continues** |
| Critical battery without a position | The existing `forced_land()` on that vehicle only, as an emergency: zone protected, never re-commanded |
| Operator or mode takeover | That vehicle is isolated. The other continues |
| Any fault during the **climb** or the release wait (step B) | The vehicle is interrupted (held or sent nothing). Fleet progression stops, then staggered recovery |

**Every fleet-path command (steps D–E)** goes through one gate, `_dispatch`, immediately before the backend call. The gate requires:
- the bound sysid, and component 1;
- a HEARTBEAT ≤ 5 s old;
- a position ≤ 5 s old (except for the LAND mode changes);
- the right owner (once an EMERGENCY landing may have reached a vehicle, only EMERGENCY may command it).

A refused command logs `<op> (<owner>) NOT SENT` and is recorded as `COMMAND_FAILED`. A command whose link is not fresh afterwards, or that raised or was cancelled, is `DELIVERY_UNKNOWN`, **never** assumed received. All of this is VERIFIED (mock).

The expected end is `SHORT_HOP_COMPLETE`, exit code 0, and `recovery_status: CONFIRMED_LANDED_DISARMED`.

The summary JSON path is printed on the console line `Summary JSON Log:`. Its `fleet_diagnostics.safety_timeline` holds:
- **From revision 4:** `deadline_activated`, `stop`, `signals`, `safety_events`, `recovery_started_epoch_s`, `recovery_completed_epoch_s`, `recovery_status`, `airborne_after_recovery`, `termination_before_recovery`.
- **Step B:** `climb_interruptions`; `fleet_diagnostics.climb_status`.
- **Step C:** `battery_events`, `operator_interventions`.
- **Step D:** `commands`, the ledger: one entry per command with owner and delivery status.
- **Step E:** `recovery_supervisor` (status, detail, last step), `recovery_transitions`, `recovery_transition_violations`, `final_vehicle_status`, `recovery_skipped_already_landed`. A supervisor fault appears as `operator_interventions._recovery_supervisor`.

`recovery_status` is one of:
- `CONFIRMED_LANDED_DISARMED` (exit 0);
- `LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED` (exit 4);
- `BLOCKED` (exit 3).

**Liveness record (step E).** While the fleet mission runs, it rewrites `$RUN/run/mission_liveness.json` atomically every 1 s (the `--log-dir` directory), and writes a final record after confirmation (§12). It is VERIFIED (mock) and has never been written by a live mission.

## 10. Deadline, stop and recovery: seven separate states

Each state needs its own evidence. **A `STOP REQUESTED` line alone is not evidence that recovery has started.** All log lines below are VERIFIED (code) as emitted at INFO level or above, which the console shows.

| # | State | Evidence (console, unless noted) | Not sufficient on its own |
|---|---|---|---|
| S1 | Deadline activated | `=== STOP REQUESTED: WALL_CLOCK_DEADLINE in phase <phase>`. If already in recovery: `Wall-clock deadline reached during RECOVERY` (recorded only). Later also in `safety_timeline.deadline_activated` | The clock passing T0+12:00. Since step B the deadline is checked every 0.5 s, during the climb too (VERIFIED mock) |
| S2 | Stop requested (any reason) | `=== STOP REQUESTED: <reason> in phase <phase>`, or before takeoff `Mission stopped before takeoff (<reason>)`. During a climb it is followed by one `CLIMB INTERRUPTED` line per climbing vehicle | — |
| S3 | Recovery actually started | `Executing graceful swarm shutdown...` **followed by** the first per-vehicle recovery command: `[<vehicle>] return_to_launch -> explicit return-to-spawn`, or, for a vehicle without a confirmed position, `Failsafe LAND at` or `FORCED DESCENT`. If no vehicle was airborne, there is no recovery command and S6 follows directly. **Rev 5:** a `[<vehicle>] … NOT SENT` line means the gate refused that vehicle's command, because its link or identity was not confirmed. That vehicle has **not** started recovering; record it with `oplog` | `Executing graceful swarm shutdown...` alone: the scheduler may still be waiting, or **PAUSED for an emergency** (§11 I) |
| S4 | Recovery progressing | New `[<vehicle>] RTS <phase>: …` lines (target, arrived, land) for the vehicle being recovered, then `return-to-spawn finished: <outcome>`, then the next vehicle's `return_to_launch ->`. The next vehicle may be **any** vehicle: step C reorders by battery tier | Silence. The code bounds each vehicle's recovery at 900 s wall. **Step E:** if the recovery loop itself makes no progress for 120 s, `RECOVERY SUPERVISOR: recovery loop STALLED` is logged and the loop is cancelled, without sending a command; confirmation (S6) follows |
| S5 | Recovery completed | `Staggered recovery finished: {…}`, with each vehicle's scheduler state. **Step E:** after a supervisor STALL or FAULT, S5 may be **absent** and S6 still follows | — |
| S6 | Recovery confirmation | `Recovery confirmed: every vehicle landed and disarmed.`; or `Every vehicle landed and disarmed, but OPERATOR INTERVENTION was required` (exit 4, rev 5); or `RECOVERY NOT CONFIRMED: [...]` (exit 3). Each comes at most 120 s after S5 or after the supervisor's verdict | S5 without S6 |
| S7 | Mission exited | `$RUN/mission_exit.txt` exists (`exit=<code>`) **and** `pgrep -f -- "--log-dir $RUN/run"` prints nothing | The process disappearing without `mission_exit.txt`: treat as a crash |

State-check command (reprint whenever needed):

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
grep -nE "Speed limit configured|Launch complete|STOP REQUESTED|Mission stopped before takeoff|no further launch wave|deadline reached during|Executing graceful swarm shutdown|return_to_launch ->|Failsafe LAND at|FORCED DESCENT|return-to-spawn finished|Staggered recovery finished|Recovery confirmed|RECOVERY NOT CONFIRMED|CLIMB INTERRUPTED|NOT SENT|DELIVERY UNKNOWN|RECOVERY SUPERVISOR|OPERATOR INTERVENTION" $RUN/mission_console.txt | tail -20
cat $RUN/mission_exit.txt 2>/dev/null || echo "no exit file"; pgrep -f -- "--log-dir $RUN/run" || echo "no mission process"
$PY -I $PRJ/scripts/check_mission_liveness.py $RUN/run/mission_liveness.json; echo "liveness exit $?"   # rev 5, read-only; §12
```

**Decision table.** At each time, record the result with `oplog`. "Climb in progress" means `Speed limit configured` is present but neither `Launch complete` nor `NOT released` is.

**Rev 5:** after step B, a climb no longer delays the deadline or a SIGINT (VERIFIED mock, UNVERIFIED live). The revision 4 classification `DEADLINE_PENDING_CLIMB` therefore no longer describes expected behaviour. A climb still in progress with no S1 at T0+12:30 is now **anomalous**.

| Time | Observed | Classification and action |
|---|---|---|
| T0+12:00 | S7 already | Run ended. Go to §12 |
| T0+12:00 | S3 already | Recovery under way. Watch S4–S7 |
| T0+12:00 | S1 or S2 present | Expected. Within a few seconds S3 must follow. Re-check at T0+12:30 |
| T0+12:00 | No S1, climb in progress or not | Re-check at T0+12:30. The deadline is checked at least every 0.5 s, during the climb too (step B) |
| T0+12:30 | S3, S6 or S7 | Continue to §12 when S7 arrives |
| T0+12:30 | S1 or S2 present but **no S3** | **BLOCKED**: `blocked "stop requested but recovery not started"`. Do not send SIGINT (it would be ignored as already owned). Do not kill anything. Keep everything running and escalate. (Rev 5: this now applies during a climb too. After step B a stop interrupts the climb within one tick plus at most 4 s of abort grace) |
| T0+12:30 | No S1, no S2, climb in progress or not | The automatic deadline has not acted. Run `mission_sigint` once (§11 B; rev 6: it verifies the PID and logs itself. If it refuses, the case is already BLOCKED: go to §11 J). Re-check at T0+13:00: S2 (`OPERATOR_SIGINT`) and then S3 must appear. If S2 is still missing: **BLOCKED**, mission unresponsive. (Rev 5: revision 4 waited for T0+16:30 during a climb. After step B a SIGINT acts during the climb, VERIFIED mock) |
| T0+16:30 | S3 not reached and S7 not reached | **BLOCKED**: `blocked "recovery not started by T0+16:30"`. Do not send further signals and never SIGKILL. Keep everything running, record, escalate. Kept as a backstop |
| Any time after S3 | `RECOVERY SUPERVISOR: recovery loop STALLED` or `… raised` | Rev 5. The in-process supervisor has cancelled or lost the recovery loop. Vehicles keep their last command. Expect S6 within 120 s, with exit 3 or 4. Record with `oplog`; do not signal. If S6 does not follow within 120 s: **BLOCKED** |
| Any time after S3 | No S4 line for the current vehicle for more than 900 s wall, with no S5 and no `RECOVERY SUPERVISOR` line | **BLOCKED**: the mission's own 900 s per-vehicle bound and the 120 s stall detection should have fired. Record, keep running, escalate |
| Any time | `NOT SENT` or `DELIVERY UNKNOWN` for a vehicle | Rev 5. Record with `oplog`. It is not success evidence for that vehicle. Confirmation (S6) decides the outcome |
| Any time | Mission process gone and no `mission_exit.txt` | **BLOCKED**: crash. §11 D. The liveness checker should then report STALE (exit 2) |
| S7 with `exit=3` | — | §11 E |
| S7 with `exit=4` | — | §11 H (rev 5) |

Recovery may run past 15 minutes. Record that as `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY`: a benchmark miss, not a safety failure.

**Rev 6 (R3):** every **BLOCKED** classification in this table, and every S7 with exit 3 or 4, continues with the **blocked-run procedure, §11 J**. §11 J adds evidence preservation, a fixed escalation message and an explicit, simulator-only shutdown authorization. It never permits a signal or a stop that this table forbids.

## 11. Stops, emergencies and operator intervention

**Principles:**
- Never broadcast a command.
- Never stop Gazebo, Docker or the worker while either vehicle may be airborne or recovery is uncertain.
- Never SIGKILL.
- No new failsafe behaviour. The companion-loss failsafe stays OFF.

### LAND conditions and why manual LAND is BLOCKED in revisions 4, 5 and 6

A manual `mode LAND` for one vehicle would need ALL of the conditions below. The age and separation rules use only existing code values (Appendix B).

| # | Condition | How it is checked | Revision 4 status |
|---|---|---|---|
| L1 | The target's current position is confirmed inside the open-ground zone (x −365…−260, y −250…250) by **two current, consistent sources**: the mission's position and the independent probe | Probe side: `vehicle_probe.py gate` gives `L1_probe_side` PASS: probe trusted (§7), GLOBAL_POSITION_INT at most 5 s old, GPS fix at least 3 and at most 5 s old, inside the zone. Mission side: the same position, at most 5 s old, within 2 m | **BLOCKED** (rev 5: this reason has been out of date since step A; see the correction below the table). Rev 4 text: the short-hop and recovery code paths emit **no periodic vehicle position** (VERIFIED by code: the periodic snapshot is only in the search-mission loop; guarded-return lines are event-only). The mission-side source does not exist, so L1 cannot be met |
| L2 | The other vehicle's position is current, and the effective separation from the target is at least 4.2 m. That also clears the descent column | The gate: both positions at most 5 s old with fix; effective separation = distance − (target speed × age + other speed × age); required ≥ 4.2 m (`required_horizontal_separation_m`). Observation skew is reported | Computable by the probe (VERIFIED local); UNVERIFIED live |
| L3 | The mission is not currently landing this vehicle successfully | §10 S4 lines for this vehicle | Operator judgement from the log |
| L4 | The command goes to that vehicle's own MAVProxy console, through tmux `send-keys` | Pane capture shows the expected master port and sysid | **UNVERIFIED** delivery path. Its validation is Appendix A |

**Result: manual LAND is BLOCKED for every case in revision 4, and still in revisions 5 and 6.** Rev 6: the user has decided that manual LAND remains **prohibited for this test** (2026-11-18). Options (a), (b) and (c) below stay open for later tests.

**Rev 5 correction: the reason has changed, the outcome has not.**
- Revision 4's L1 reason ("no periodic vehicle position") is out of date since **step 2F-1c-A**. Step A added a mission-side periodic per-vehicle telemetry log (`fleet_telemetry_log.py`: one CSV per vehicle every 0.5 s with ENU position, freshness and validity) and a `two_source_position_check` in code (`STEP_2F_1C_A_REPORT.md` §3.1 and §3.3).
- Per that report, manual LAND **stays BLOCKED** because:
  - the 5 s freshness threshold is PROVISIONAL and unapproved;
  - the live streams are unverified (Appendix A not run);
  - the runbook's probe `gate` is **not wired** to the mission CSV;
  - both sources share the same autopilot EKF.
- The embedded `vehicle_probe.py gate` still prints its revision 4 text `L1_mission_side: UNAVAILABLE…`. The tool is deliberately unchanged in revision 5, so that text is out of date but the verdict (`land_permitted: false`) is still correct.
- Steps B–E did not change this. The step E liveness record has no horizontal position and is not an L1 source.
- The gate prints `land_permitted: false` with verdict `BLOCKED_L1_SECOND_SOURCE_UNAVAILABLE`, even when the probe-side checks pass.
- Lifting this needs a separate user decision on one of these options. Each would need its own review:
  - (a) an approved code step that logs per-vehicle positions periodically in the hop and recovery paths;
  - (b) a validated near-real-time tlog reader as the second source;
  - (c) explicitly accepting the probe as a single source, after Appendix A validates it.

  This revision implements none of them.

How the gate is run (read-only; the recorder must be stopped first, §12 port handover):

```bash
# [WORKER] probe-side evidence only. It never permits a LAND in revision 4.
source ~/gpu_worker/bench/2f1c/env.sh
taskset -c 0,1 $PY -I $A/vehicle_probe.py gate --manifest $RUN/manifest.json --seconds 5 --target 0 \
  --untrusted-flag $RUN/probes/21_note.txt | tee -a $RUN/probes/40_gate.jsonl
```

### Cases

**A. One vehicle misbehaving, mission alive.**
- The existing per-vehicle handling acts: climb land-and-isolate, link or GPS suspension, geofence or battery recovery.
- Operator: watch §10. If the vehicle endangers the other: one SIGINT (B). Manual LAND is BLOCKED.

**B. Whole-run stop: Ctrl-C (SIGINT).**

```bash
# [WORKER] rev 6 (R2): the only way to signal the mission
source ~/gpu_worker/bench/2f1c/env.sh
mission_sigint; echo "mission_sigint rc=$?"
```

- **Rev 6:** `mission_sigint` (§1 helpers) sends one SIGINT **only** to a PID verified from four independent sources. It writes `$RUN/SIGINT_SENT` and an `oplog` line.
  - A second call refuses: one SIGINT per run.
  - If verification fails it sends **nothing** and records `blocked`; go to §11 J.
  - Never fall back to `kill -INT $(pgrep …)` or to a PID read from `ps`.
- Send it **once**. This is equivalent to Ctrl-C in a foreground terminal.
- Effect (VERIFIED code/mock; UNVERIFIED live): S2 `OPERATOR_SIGINT`, progression ends, and the staggered recovery runs in the same event loop.
- **During a climb (rev 5, step B):** it acts at the next 0.5 s tick. Every climbing vehicle is interrupted concurrently and held if commandable, then recovery follows. Revision 4's "up to 240 s" no longer applies.
- Repeats or SIGTERM are recorded as ignored. **Never SIGKILL.**
- Track S3–S7 (§10).

**C. Both vehicles need to land, mission alive and recovering.**
- Let the staggered recovery work: vehicle 0 first, then vehicle 1.
- If S4 stalls beyond the 900 s bound: BLOCKED.

**D. Mission process dead or unresponsive while a vehicle may be airborne.**
- No companion commands the vehicles, and no companion-loss failsafe acts (it is OFF). ArduPilot keeps the last GUIDED target: REPORTED, not tested here.
- Manual LAND: BLOCKED (L1).
- Mission restart: BLOCKED (untested).
- Action: `blocked "mission dead/unresponsive with vehicles possibly airborne"`, then **§11 J**.
  - If the mission is **dead**, stop the recorder (§12 handover) and run `vehicle_probe.py state` every few minutes to record the vehicles' state.
  - If it is alive but unresponsive, leave the recorder as the port owner.
  - Keep everything running and escalate.
- **Rev 5, steps D and E: what is and is not covered.**
  - No in-process mechanism (signal handlers, `finally`, the recovery supervisor, the liveness task) runs after an abrupt death (SIGKILL, OOM, segfault, host or Spot-VM loss).
  - Each vehicle keeps its last command: a GUIDED target means it hovers; LAND means it continues and disarms.
  - With the official parameters (`FS_GCS_ENABLE 0`, `BATT_FS_LOW_ACT 0`, `BATT_FS_CRT_ACT 0`) no autopilot failsafe follows: VERIFIED (recorded, 2D-FIX boot dump sha `270b75f5…`).
  - What SITL does when the battery runs out is UNKNOWN.
  - **This is not solved (D-B1).** E-D1 is decided for this simulator test (§19): operator-only recovery, overlay disabled, no watchdog, conditional on the §11 J procedure.
- **Detection aid (step E, read-only):** `$PY -I $PRJ/scripts/check_mission_liveness.py $RUN/run/mission_liveness.json`.
  - **STALE** (exit 2): no update for more than 10 s. It lists the vehicles last seen armed or airborne.
  - **MISSING** or **CORRUPT** (exit 1): no usable record. This is **not** evidence that the mission is alive.
  - The checker detects only. It sends nothing and decides nothing.
  - It runs on the same host as the mission, so a worker eviction removes both.

**E. Exit code 3 (`RECOVERY_UNCONFIRMED`).**
- After recovery, at least one vehicle was not confirmed landed and disarmed (`airborne_after_recovery`). `recovery_status` is BLOCKED, and the original outcome is in `termination_before_recovery`.
- **Rev 5 (step E):** "not confirmed" now has four forms. `safety_timeline.final_vehicle_status` says which one applies to each vehicle:
  - `ARMED_OR_AIRBORNE`;
  - `CONTRADICTORY`: for example NaN altitude, or disarmed but above 0.5 m;
  - `STALE_UNCONFIRMED`: the last report says down, but the heartbeat or position is older than 5 s;
  - `MISSING`.
- Exit 3 can also follow a recovery-supervisor STALL or FAULT, when any vehicle is unconfirmed.
- In every case the vehicle may still be airborne.
- Action:
  - `blocked "exit 3: <vehicles>"`;
  - **no §13**;
  - stop the recorder (§12) and record `vehicle_probe.py state`;
  - keep everything running and escalate: **§11 J**.
- Manual LAND: BLOCKED.

**F. Link loss.**
- During the hop, the link-lost vehicle is suspended and the other continues.
- At recovery its guarded return will probably end `TELEMETRY_LOST`: the zone is locked, giving `RECOVERY_UNCONFIRMED` and exit code 3 (case E). UNVERIFIED: the mocks cannot show it.
- If MAVProxy itself lost the vehicle, the probe shows its HEARTBEAT as missing or stale, so its state is UNKNOWN.
- Manual LAND: BLOCKED.

**G. Low battery while waiting in the landing queue.**
- The `LandingScheduler` order is fixed (vehicle 0 first); a waiting vehicle is not moved forward.
- Critical battery with a position gets no automatic action while waiting. Without a position, the existing forced landing applies.
- Probe battery handling:

  | Reading | Meaning |
  |---|---|
  | 0–100 and at most 30 s old | VALID |
  | −1 | UNKNOWN: the autopilot does not know |
  | Missing, stale or out of range | UNKNOWN |

  UNKNOWN is **never** a critical reading and never a fine reading.
- Action: if a waiting vehicle shows a VALID reading at or below 10% and the hop's own logic has not acted: `blocked "queued vehicle battery <pct>%"` and escalate. Manual LAND: BLOCKED.

**Rev 5, battery queue (step C), replacing the first bullet of G:** the order is **no longer fixed**.
- A waiting vehicle whose own battery is CRITICAL or UNKNOWN is released ahead of the default order, **but only when** these all hold:
  - its own position and every other airborne vehicle's position are ≤ 5 s old;
  - its whole path (vertical move, transit, descent column) conflicts with no other airborne vehicle (4.2 m horizontal, 3.9 m vertical);
  - its column and pad are clear of protected zones.
- Otherwise the change is refused, the vehicle keeps holding, and the operator is flagged (exit 4 at best).
- There is **no pre-emption**. A vehicle that turns critical while another descends waits, up to 900 s, and is flagged.
- The rest of G is unchanged.
- All of this is VERIFIED (mock). How real ArduPilot reports `battery_remaining` is UNKNOWN.

**H. Exit code 4 (`RECOVERY_OPERATOR_INTERVENTION`, rev 5, step C).**
- Every vehicle is confirmed landed and disarmed, but a recovery decision needed a human. `recovery_status` is `LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED`.
- The reasons are in `safety_timeline.operator_interventions`. For example:
  - a refused priority change;
  - an urgent battery waiting behind a descent;
  - an unreachable vehicle retired after 15 s;
  - a pad blocked with no command possible;
  - `EMERGENCY_CONFLICT_*`;
  - a refused transition (`recovery_transition_violations`);
  - `_recovery_supervisor` (a STALL or FAULT).
- **It is not a success.** §15.1 counts it as a fail.
- The §13 NORMAL gate **refuses** it (it requires `exit=0`), by design and unchanged.
- Action:
  - `blocked "exit 4: <operator_interventions keys>"`;
  - stop the recorder (§12) and record `vehicle_probe.py state`;
  - keep everything running and escalate: **§11 J**.
- Cleanup needs the user's decision. Revision 6: the only path is the user-authorized, simulator-only teardown in §11 J. The §13 gates are unchanged and still refuse exit 4.

**I. Emergency landing versus a scheduled descent (rev 5, step D).**
- An emergency landing has priority. It stays outside the queue and only EMERGENCY may command that vehicle again.
- A queued vehicle whose path conflicts with an airborne emergency's descent column, or whose separation cannot be verified because a position is stale, is **PAUSED**: it keeps holding and gets no new command.
- After `emergency_wait_wall_s` (default 900 s) it becomes BLOCKED `EMERGENCY_CONFLICT_UNRESOLVED`, with no command, and the operator is flagged. **A timeout never releases a conflicting descent.**
- **An emergency that begins during a descent already under way is not paused (D-B3, BLOCKED).** It is recorded as `EMERGENCY_CONFLICT_DURING_DESCENT` and flagged, and nothing is sent.
- Operator action in every case: record and escalate (§11 J). Manual LAND stays BLOCKED.
- All of this is VERIFIED (mock), UNVERIFIED live.
- **Rev 6: D-B3 is a documented, accepted limitation of this test** (user decision, 2026-11-18). Once a scheduled descent has been released, the mission does not pause or redirect it when an emergency landing begins elsewhere.
  - The two landings can then overlap in time.
  - The mission only records `EMERGENCY_CONFLICT_DURING_DESCENT`, flags the operator and sends nothing more to either vehicle.
  - The run ends at best with exit 4, which is a FAIL.
  - Operator action: watch both vehicles' S4 lines; record with `oplog`; no command; §11 J after S7.
  - It is not resolved by revision 6.

**Any airborne vehicle that needs an intervention:** BLOCKED in revisions 5 and 6, as in revision 4. Record it, keep everything running, escalate (§11 J).

### J. Blocked-run procedure, SIMULATOR ONLY (rev 6, R3)

> **This procedure applies only to UAVSim simulator runs. It must never be applied to real hardware.** It exists because, with E-D1 decided as operator-only recovery, a blocked simulator run otherwise has no defined end state. The Spot worker can also be evicted at any time.

**When it applies:**
- any entry in `$RUN/BLOCKED`;
- S7 with exit 3 or exit 4;
- a mission crash (the process is gone and there is no `mission_exit.txt`);
- a §13 refusal that evidence cannot resolve;
- a failed `up` with no manifest;
- a §4.0 refusal caused by an earlier unresolved run. In that case apply J to **that** run: `source env.sh`, then `export RUN_ID=<earlier id> RUN=$W/bench/2f1c/runs/<earlier id>`.

**J1. Hold. Immediately, and for as long as the run is blocked:**
- Nothing is stopped: no `uavsim down`, `docker stop|restart|rm`, `pkill`, worker restart or deallocation.
- No SIGKILL ever. At most the one SIGINT, through `mission_sigint`, and only where §10 or §11 B prescribes it.
- No MAVLink, MAVProxy, mode or flight command to any vehicle. Manual LAND is prohibited for this test.
- The liveness pane (§12) keeps running.
- `$RUN/BLOCKED` is never edited, truncated or deleted.

**J2. Preserve the evidence.** All of this is read-only. Do it first, then repeat steps (a), (b), (d), (e) and (f) every 15 minutes while blocked. **Rev 7 (RV6-1):** each snapshot is a **frozen copy** `$RUN/70_snapshot_<E>/`, holding the run id and its own `SHA256SUMS`. Only a receipt for the **latest** snapshot of **this** run satisfies the teardown gates.

```bash
# [WORKER] J2 evidence snapshot (repeatable; read-only)
source ~/gpu_worker/bench/2f1c/env.sh; E=$(date +%s)
{ grep -nE "Speed limit configured|Launch complete|STOP REQUESTED|Mission stopped before takeoff|Executing graceful swarm shutdown|return_to_launch ->|Staggered recovery finished|Recovery confirmed|RECOVERY NOT CONFIRMED|CLIMB INTERRUPTED|NOT SENT|DELIVERY UNKNOWN|RECOVERY SUPERVISOR|OPERATOR INTERVENTION" $RUN/mission_console.txt | tail -40
  cat $RUN/mission_exit.txt 2>/dev/null || echo "no exit file"; pgrep -f -- "--log-dir $RUN/run" || echo "no mission process"
  $PY -I $PRJ/scripts/check_mission_liveness.py $RUN/run/mission_liveness.json; echo "liveness exit $?"; } > $RUN/70_blocked_statecheck_$E.txt 2>&1    # (a) (b)
docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -60 -t uavsim-rescue:$w; done' > $RUN/consoles/70_blocked_panes_$E.txt 2>&1   # (d)
docker exec $C find / -xdev -name '*.tlog' -newer $SC -printf '%TY-%Tm-%TdT%TH:%TM %s %p\n' > $RUN/70_blocked_tlogs_$E.txt 2>&1                  # (d) listing only
S=$RUN/70_snapshot_$E; mkdir "$S" &&                                                                               # (e) rev 7: frozen copy
rsync -a --exclude '70_snapshot_*' --exclude '70_copyback_receipt_*' "$RUN"/ "$S"/ && echo "$RUN_ID" > "$S/RUN_ID" &&
(cd "$S" && find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS) &&
echo $E > $RUN/70_blocked_evidence_done && oplog "J2 evidence snapshot $E (frozen in $S)" || blocked "J2 snapshot $E failed"
```

- **(c) Vehicle state probe.** Only if the mission has exited (S7) or is dead (§11 D):
  - stop the recorder by the §12 handover;
  - then run `taskset -c 0,1 $PY -I $A/vehicle_probe.py state --manifest $RUN/manifest.json --seconds 10 > $RUN/probes/70_blocked_state_$E.json`.

  While the mission is alive, the recorder stays the only port owner and no probe is run.
- **(f) Copy back and receipt** after every snapshot (rev 7, RV6-1). On the main VM, the copied snapshot must pass `sha256sum -c`. Only then is a receipt written, bound to the `RUN_ID`, the snapshot id and the manifest hash, and returned to the worker. The frozen copy does not change after it is taken, so any failure is real: no receipt, record it, escalate.

```bash
# [MAIN VM] J2 (f) copy-back with receipt (rev 7, RV6-1). No --delete. Repeat after every snapshot.
P=/home/azureuser/uavx-project; RUN_ID=$(cat $P/phase_reports/phase_2F/evidence/live/CURRENT_RUN_ID); LOCAL_EV=$P/phase_reports/phase_2F/evidence/live/$RUN_ID
. $LOCAL_EV/helpers.sh
rsync -a --exclude '*.tlog*' pushpak-spot:gpu_worker/bench/2f1c/runs/$RUN_ID/ $LOCAL_EV/worker/
rsync -a --include '*/' --include '*.tlog' --exclude '*' pushpak-spot:gpu_worker/bench/2f1c/runs/$RUN_ID/ $LOCAL_EV/worker/   # rev 10 (D4): tlogs separately
E=$(cat $LOCAL_EV/worker/70_blocked_evidence_done)
if REC=$(copyback_receipt $LOCAL_EV/worker "$RUN_ID" "$E"); then
  rsync -a "$REC" pushpak-spot:gpu_worker/bench/2f1c/runs/$RUN_ID/ && echo "receipt for snapshot $E delivered to the worker"
else echo "NO RECEIPT for snapshot $E: copy-back not verified (reason above). Do not proceed to J5 or J5-U"; fi
```

- The worker checks the receipt with `copyback_verified_latest` (§1 helpers). A receipt is refused if any of these hold:
  - a newer snapshot exists;
  - the run id or snapshot id differs;
  - the manifest hash differs;
  - a field is missing or repeated;
  - the result is not `VERIFIED`.
- The old free-text `oplog "copy-back verified"` line is no longer evidence.

**J3. Escalate to the user** at once. Use this content and record the sending with `oplog "escalated to user"`:
- `RUN_ID`; T0 and the elapsed time; the full text of `$RUN/BLOCKED`;
- the highest state reached, S1–S7, and the exit code if any;
- whether `SIGINT_SENT` exists, and its content;
- each vehicle's last known state (armed, altitude, mode, recovery state) from the liveness record and, if taken, the J2 (c) probe;
- the time of the last verified copy-back and the local evidence path;
- a reminder that the worker is Spot (J4);
- the explicit question: **"Do you authorize a SIMULATOR-ONLY teardown of run `<RUN_ID>`? (yes / no / wait)"**.

**J4. Spot eviction risk:**
- `pushpak-spot` is an Azure Spot VM and can be evicted with little or no warning. This runbook does not monitor eviction notices.
- An eviction kills the simulator and the mission at once: an abrupt death (§11 D). It never turns a run into a pass.
- Whether the worker disk survives an eviction depends on the VM's eviction policy, which is UNKNOWN here. Hence the J2 (f) copy-back after every snapshot.
- Do **not** deallocate, stop or restart the worker pre-emptively "to avoid eviction". Any Azure action needs separate user approval.
- After an eviction:
  - record it on the main VM in `$LOCAL_EV/EVICTED.txt` (time noticed, last copy-back);
  - escalate;
  - do not restart the worker without approval.

  When the worker returns, the §4.0 check refuses the next run until this run has `RESOLVED_BY_USER.txt` (J6).

**J5. Explicit shutdown authorization, simulator only:**
- **Only the user** can authorize a teardown of a blocked run.
  - The authorization applies to **one** `RUN_ID`, must say it is simulator-only, and is given after the J3 escalation.
  - The operator cannot self-authorize.
  - Silence or elapsed time never authorizes.
  - An authorization does not carry over to another run.
- Record it verbatim in `$RUN/SHUTDOWN_AUTHORIZATION.txt`. The file must contain:
  - the user's words, including the `RUN_ID` and the word `simulator-only`;
  - the UTC time received;
  - the channel;
  - the operator's role.
- The teardown below runs only inside its gate. The gate requires all of these:
  - the authorization file, naming this `RUN_ID` and `simulator-only`;
  - a J2 snapshot whose copy-back receipt matches the **latest** snapshot of this run (`copyback_verified_latest`, rev 7, RV6-1);
  - **no mission process**;
  - the recorder stopped;
  - no earlier `13_cleanup_done.txt` or `13_authorized_teardown_done.txt`.
- **If the mission process is still running, this procedure does not apply.** It never signals or stops the mission. That case stays BLOCKED for a separate user decision.

```bash
# [WORKER] J5 AUTHORIZED SIMULATOR TEARDOWN: paste as ONE block. SIMULATOR ONLY. Never for real hardware.
source ~/gpu_worker/bench/2f1c/env.sh
teardown_gate() {
  local out=$RUN/70_teardown_gate.txt; echo "== teardown gate $(date -u +%FT%TZ)" >> $out
  refuse() { echo "TEARDOWN_REFUSED: $*" | tee -a $out; return 1; }
  [ -s $RUN/SHUTDOWN_AUTHORIZATION.txt ] && grep -qF "$RUN_ID" $RUN/SHUTDOWN_AUTHORIZATION.txt \
    && grep -qi "simulator-only" $RUN/SHUTDOWN_AUTHORIZATION.txt || { refuse "no authorization naming $RUN_ID and simulator-only"; return 1; }
  [ -s $RUN/70_blocked_evidence_done ] || { refuse "no J2 evidence snapshot"; return 1; }
  copyback_verified_latest >> $out 2>&1 || { refuse "copy-back of the latest snapshot of this run is not verified (see $out)"; return 1; }
  ! pgrep -f -- "--log-dir $RUN/run" > /dev/null || { refuse "mission process still running: J5 never stops it"; return 1; }
  if [ -s $RUN/probes/recorder.pid ] && kill -0 "$(cat $RUN/probes/recorder.pid)" 2> /dev/null; then refuse "recorder still running (§12 handover first)"; return 1; fi
  [ ! -e $RUN/13_cleanup_done.txt ] && [ ! -e $RUN/13_authorized_teardown_done.txt ] || { refuse "already cleaned up or torn down"; return 1; }
  echo "TEARDOWN_PERMITTED $(date -u +%FT%TZ)" | tee -a $out
}
if teardown_gate; then
  oplog "AUTHORIZED SIMULATOR TEARDOWN started (see SHUTDOWN_AUTHORIZATION.txt)"
  kill $(cat $RUN/probes/keeper.pid 2>/dev/null) $(cat $RUN/probes/probes.pids 2>/dev/null) 2>/dev/null
  docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -60 -t uavsim-rescue:$w; done' > $RUN/consoles/70_teardown_consoles_tail.txt 2>&1
  timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/70_teardown_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/70_teardown_down.txt
  N=$(docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"'); echo "remaining simulator processes: $N" | tee -a $RUN/70_teardown_down.txt
  if [ "$N" = 0 ]; then
    echo "authorized simulator teardown done at T0+$(el)s; the run outcome remains FAIL/BLOCKED" | tee $RUN/13_authorized_teardown_done.txt
  else
    blocked "authorized teardown left $N simulator processes"
  fi
else
  oplog "AUTHORIZED TEARDOWN REFUSED: see \$RUN/70_teardown_gate.txt. Everything stays running."
fi
```

- If processes remain after the teardown, the same authorization allows **one** use of the §13 fallback: `docker exec $C bash -c 'pkill -TERM -f "[g]z sim|[a]rducopter|[m]avproxy"'`. Bracketed patterns, inside the container only, never `-9`. If anything still remains: escalate.
- The container is left idle. `docker rm` and any worker deallocation need a separate user decision.
- Finish with a J2 snapshot and a copy-back.

**J5-U. Mission alive but unresponsive: authorized SIMULATOR teardown that leaves the mission untouched (rev 7).**

> **Simulator only. Never applicable to physical UAVs.** On hardware, stopping a simulator has no meaning; the hardware answer remains D-B1/E-D1. A J5-U teardown is **never** a successful flight: the run stays FAIL.

**When it applies:** the mission process is alive (J5 therefore refuses) and **unresponsive**, which the gate checks as all of:
- the single verified SIGINT was sent (`SIGINT_SENT`) **at least 120 s** ago;
- and **either** no `Executing graceful swarm shutdown` line exists (recovery never started), **or** the liveness checker reports **STALE** (exit 2) now.

Thresholds reuse existing values: 120 s is E-D5, and STALE is 10 s.

**Gate requirements (all; anything missing refuses and nothing is stopped):**
- `SHUTDOWN_AUTHORIZATION.txt` naming this `RUN_ID`, `simulator-only` **and** `mission unresponsive`, written verbatim from the user. A plain J5 authorization does not cover J5-U.
- A **J2 snapshot taken at least 120 s after the SIGINT**, so the evidence covers the unresponsive period.
- Its copy-back receipt verified (`copyback_verified_latest`).
- The recorder stopped (§12 handover; the recorder is our probe, not the mission).
- No earlier cleanup or teardown marker.

**What it does:** the J5 simulator teardown (`uavsim down`, then the bracketed `pkill -TERM` fallback once, inside the container only).
- **The mission process is not signalled, killed or restarted**: no second SIGINT, never SIGKILL.
- **No vehicle command** of any kind.
- `13_authorized_teardown_done.txt` records that the mission PID was left running.
- The §4.0 and §5 mission-process check (RV6-3) then refuses every new simulator start while that process exists, so a recovering mission cannot reach new vehicles. What happens to the leftover process is a separate user decision.

```bash
# [WORKER] J5-U AUTHORIZED SIMULATOR TEARDOWN, MISSION LEFT RUNNING: paste as ONE block. SIMULATOR ONLY.
source ~/gpu_worker/bench/2f1c/env.sh
teardown_gate_unresponsive() {
  local out=$RUN/70_teardown_gate.txt sig age e lv; echo "== J5-U teardown gate $(date -u +%FT%TZ)" >> $out
  refuse() { echo "TEARDOWN_REFUSED (J5-U): $*" | tee -a $out; return 1; }
  [ -s $RUN/SHUTDOWN_AUTHORIZATION.txt ] && grep -qF -- "$RUN_ID" $RUN/SHUTDOWN_AUTHORIZATION.txt \
    && grep -qi "simulator-only" $RUN/SHUTDOWN_AUTHORIZATION.txt && grep -qi "mission unresponsive" $RUN/SHUTDOWN_AUTHORIZATION.txt \
    || { refuse "no authorization naming $RUN_ID, simulator-only and mission unresponsive"; return 1; }
  pgrep -f -- "--log-dir $RUN/run" > /dev/null || { refuse "no mission process: use J5, not J5-U"; return 1; }
  [ -s $RUN/SIGINT_SENT ] || { refuse "no verified SIGINT was sent (§11 B)"; return 1; }
  sig=$(stat -c %Y $RUN/SIGINT_SENT); age=$(( $(date +%s) - sig ))
  [ $age -ge 120 ] || { refuse "SIGINT only ${age}s ago (< 120 s)"; return 1; }
  if grep -q "Executing graceful swarm shutdown" $RUN/mission_console.txt 2> /dev/null; then
    "$PY" -I $PRJ/scripts/check_mission_liveness.py $RUN/run/mission_liveness.json > /dev/null 2>&1; lv=$?
    [ $lv -eq 2 ] || { refuse "recovery started and liveness is not STALE (exit $lv): not shown unresponsive"; return 1; }
  fi
  e=$(cat $RUN/70_blocked_evidence_done 2> /dev/null)
  case "$e" in ''|*[!0-9]*) refuse "no J2 snapshot"; return 1;; esac
  [ "$e" -ge $(( sig + 120 )) ] || { refuse "latest snapshot $e predates SIGINT+120 s: take a new J2 snapshot"; return 1; }
  copyback_verified_latest >> $out 2>&1 || { refuse "copy-back of the latest snapshot of this run is not verified (see $out)"; return 1; }
  if [ -s $RUN/probes/recorder.pid ] && kill -0 "$(cat $RUN/probes/recorder.pid)" 2> /dev/null; then refuse "recorder still running (§12 handover first)"; return 1; fi
  [ ! -e $RUN/13_cleanup_done.txt ] && [ ! -e $RUN/13_authorized_teardown_done.txt ] || { refuse "already cleaned up or torn down"; return 1; }
  echo "TEARDOWN_U_PERMITTED $(date -u +%FT%TZ)" | tee -a $out
}
if teardown_gate_unresponsive; then
  MP=$(pgrep -f -- "--log-dir $RUN/run" | tr '\n' ' ')
  oplog "J5-U AUTHORIZED SIMULATOR TEARDOWN started; mission pid(s) $MP left untouched"
  kill $(cat $RUN/probes/keeper.pid 2>/dev/null) $(cat $RUN/probes/probes.pids 2>/dev/null) 2>/dev/null
  docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -60 -t uavsim-rescue:$w; done' > $RUN/consoles/70_teardown_consoles_tail.txt 2>&1
  timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/70_teardown_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/70_teardown_down.txt
  N=$(docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"'); echo "remaining simulator processes: $N" | tee -a $RUN/70_teardown_down.txt
  if [ "$N" = 0 ]; then
    echo "J5-U authorized simulator teardown done at T0+$(el)s; MISSION_LEFT_RUNNING pid(s) $MP; run outcome remains FAIL/BLOCKED" | tee $RUN/13_authorized_teardown_done.txt
  else
    blocked "J5-U teardown left $N simulator processes"
  fi
else
  oplog "J5-U TEARDOWN REFUSED: see \$RUN/70_teardown_gate.txt. Everything stays running."
fi
```

- After J5-U: take a final J2 snapshot and copy-back. Escalate the leftover mission process to the user. The next run's §4.0 refuses while it exists.
- **Status:** enforced by the gate above. VERIFIED by local tests with dummy processes only; UNVERIFIED live.

**J6. Cleanup restrictions and outcome:**
- An authorized teardown is **not** a cleanup pass. The run stays a **FAIL** with every BLOCKED record (§15.1). `13_cleanup_done.txt` is never written by J.
- `70_blocked_*`, `70_snapshot_*`, `13_authorized_teardown_done.txt` (J5 and J5-U) are created only by the blocks above. `70_copyback_receipt_*` is created only by `copyback_receipt` on the main VM (J2 f).
- The only markers written by hand are `SHUTDOWN_AUTHORIZATION.txt` (J5) and `RESOLVED_BY_USER.txt`, and each only with the user's words verbatim.
  - `RESOLVED_BY_USER.txt` is written only when the user explicitly closes a run without a teardown: for example after an eviction, or when they decide none is needed.
  - It contains the user's words, the UTC time and the `RUN_ID`.
- Never create, edit or delete any marker or `BLOCKED` file to get past §4.0, §13 or J5.
- The next run's §4.0 check refuses to start while any earlier run is unresolved.

## 12. Monitoring, port handover and the landed-and-disarmed check

### UDP port ownership (one owner at a time)

- Both extra_out ports (14750 and 14751) are owned exclusively by **one** process at a time:
  - the §7 probe;
  - then the recorder, from mission start;
  - then any `state` or `gate` probe.
- `vehicle_probe.py` binds without `SO_REUSEADDR`, so a second owner is refused with `BLOCKED_PORT_IN_USE` and exit code 2.
- Revision 3's pymavlink-based probes used `SO_REUSEADDR`. A local experiment showed that a second listener then binds silently and receives every datagram while the first receives none (VERIFIED local; revision notes).

### Liveness check (rev 5, step E; read-only; does not touch the UDP ports)

```bash
# [WORKER] any time after §9; safe to repeat
source ~/gpu_worker/bench/2f1c/env.sh
$PY -I $PRJ/scripts/check_mission_liveness.py $RUN/run/mission_liveness.json | tee -a $RUN/probes/45_liveness.jsonl; echo "liveness exit ${PIPESTATUS[0]}"
```

| Exit | Verdict | Meaning | Operator action |
|---|---|---|---|
| 0 | ALIVE | Record updated within 10 s. **Not a safety verdict** | None |
| 0 | FINISHED, `recovery_status` CONFIRMED_LANDED_DISARMED | Final record written after confirmation | Continue with §12 and §13. The gate does its own independent checks |
| 3 | FINISHED, any other status | The mission ended without a confirmed recovery | §11 E or H |
| 2 | STALE | No update for more than 10 s: the mission may be dead or frozen. It lists the vehicles last seen armed or airborne | §11 D. `blocked`, escalate. **The checker sends nothing** |
| 1 | MISSING or CORRUPT | No usable record | Not evidence of anything. Use §10 S7 and `pgrep` |

- The checker reads one JSON file and prints a summary. It opens no socket, sends no MAVLink and signals no process (VERIFIED code; VERIFIED mock: 50-case step E suite).
- It does not use the extra_out ports, so it does not conflict with the recorder.
- The record is written only for the fleet SITL ArduPilot path (`_start_liveness`), so it is expected in this run.
- It has **never** been produced by a live mission: whether it appears in `$RUN/run/` is UNVERIFIED until the first run.
- A MISSING result in a live run is a finding to record, not a stop condition on its own.

### Dedicated liveness pane (rev 6, E-D4 decided)

Open a **third pane** in the worker tmux session right after `mission_sigint` becomes available, i.e. right after §9 has started the mission. Keep it visible next to the console pane until S7 and the final record.

```bash
# [WORKER] dedicated liveness pane (read-only; Ctrl-C stops only this loop)
source ~/gpu_worker/bench/2f1c/env.sh
while true; do
  clear; echo "== liveness $(date -u +%FT%TZ)  T0+$(el)s  run $RUN_ID"
  $PY -I $PRJ/scripts/check_mission_liveness.py $RUN/run/mission_liveness.json | tee -a $RUN/probes/45_liveness.jsonl
  rc=${PIPESTATUS[0]}; echo "liveness exit $rc"
  case $rc in 2) echo ">>> STALE: §11 D, record with oplog/blocked, then §11 J. This pane sends nothing. <<<";;
              3) echo ">>> FINISHED without confirmed recovery: §11 E or H, then §11 J <<<";; esac
  sleep 5
done
```

- **Detection only.** The loop runs the read-only checker every 5 s. It opens no socket, sends no MAVLink and signals no process.
  - Acting on a verdict is the operator's job, using the table above.
  - The pane never triggers a SIGINT or any other action.
- Same host as the mission: a worker eviction removes both (J4). It is not remote alerting; E-D4 deliberately defers that.
- `45_liveness.jsonl` holds each checker's JSON output, plus the checker's plain-text `ALERT:` line on STALE (VERIFIED code: `check_mission_liveness.py` line 38). Treat it as a log, not strict JSON Lines.
- Before the record first appears, the pane shows MISSING (exit 1). That is expected early in the run; see the table.
- Stop the loop with Ctrl-C in this pane after S7, once the final record has been read. It holds no ports and does not block §12 or §13.
- **E-D5 measurement evidence** (no code change). Record from this run:
  - `safety_timeline.recovery_supervisor` (`status`, `steps`, `last_step`);
  - `recovery_started_epoch_s` and `recovery_completed_epoch_s`;
  - the per-vehicle `RTS` console timestamps;
  - the pane's sequence of verdicts.

  The longest gap between progress stamps is **not logged by the code** (VERIFIED: `RecoveryWatch.as_dict()` holds only `status`, `detail`, `last_step`, `steps` and `stall_wall_s`). A mean stamp interval can be derived from the number of steps over the recovery duration; the true maximum gap stays UNKNOWN.

### Stopping the recorder (required before any `state` or `gate` probe)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
R=$(cat $RUN/probes/recorder.pid); kill -TERM $R
for i in $(seq 1 30); do kill -0 $R 2>/dev/null || break; sleep 1; done
if kill -0 $R 2>/dev/null; then
  blocked "recorder pid $R did not exit after SIGTERM; probes cannot take the ports"     # never SIGKILL; escalate
elif ! tail -1 "$(cat $RUN/probes/recorder.csv_path 2>/dev/null || echo $RUN/probes/30_record.csv)" | grep -q "^# vehicle_probe record end .* reason SIGTERM"; then   # rev 10: the CSV this recorder wrote
  blocked "recorder exited without its end marker; recording integrity unknown"
elif [ -n "$(ss -Hlun 'sport = :14750 or sport = :14751')" ] || ! ss -Hlun > /dev/null; then
  blocked "extra_out ports still bound (or ss unavailable) after the recorder exited"
else
  oplog "recorder stopped cleanly; ports 14750/14751 free"
fi
```

- An elapsed duration is **not** evidence that a process has exited. Exit is confirmed by `kill -0`, by the end marker and by `ss`.
- If the recorder has to be stopped in flight (§11), recording resumes afterwards with `--out $RUN/probes/30_record_2.csv`, once the state or gate probe has exited and `ss` shows the ports free.

### After the run

Once S7 has been reached, stop the recorder as above. Then:

```bash
# [WORKER] landed-and-disarmed evidence (fail-closed; recorded, used again by the §13 gate)
source ~/gpu_worker/bench/2f1c/env.sh
taskset -c 0,1 $PY -I $A/vehicle_probe.py state --manifest $RUN/manifest.json --seconds 10 > $RUN/probes/50_state.json; echo "state exit $?"
for i in $(seq 0 $((NV - 1))); do echo "== v$i"; docker exec $C tmux capture-pane -p -S -20 -t uavsim-rescue:ardupilot_iris_gimbal_$i; done > $RUN/consoles/50_panes_after_landing.txt
# acceptance analysis (window: Launch complete .. Executing graceful swarm shutdown)
$PY -I $A/vehicle_probe.py analyze --csv $RUN/probes/30_record.csv --console $RUN/mission_console.txt \
  --t0 $RUN/T0 --tz $(cat $RUN/T0_tz) --layers $([ "$NV" = 1 ] && echo 1=20 || echo 1=20,2=25) | tee $RUN/probes/60_analysis.json
```

**Command isolation (§15)** needs all three of:
1. `fleet_diagnostics.vehicles.<id>.mavlink_isolation` from the summary JSON: `foreign_messages_dropped` 0 or explained, `connect_error` null, no `SYSID_MISMATCH` anywhere.
2. `60_analysis.json` `foreign_rows_by_port` both 0 (the recorder saw no foreign sysid on either vehicle's port).
3. **Tlog evidence:** locate the tlogs (`docker exec $C find / -xdev -name '*.tlog' -newer $SC 2>/dev/null`; the location is UNVERIFIED). Extract `mavlogdump.py --types COMMAND_LONG,SET_POSITION_TARGET_GLOBAL_INT,SET_POSITION_TARGET_LOCAL_NED` and show that every command's `target_system` equals the vehicle's own sysid.
   - If the tlogs cannot be found, or do not contain the mission's commands, command isolation is **UNKNOWN**, not passed.

## 13. Cleanup: two fail-closed paths

The gate script only reads. The cleanup commands exist **only inside** the `if` block, so they run only when the gate exits 0. Paste each block whole. Never run its inner commands separately.

| Path | Use when | The gate requires (all of them; anything missing, contradictory, stale or UNKNOWN refuses) |
|---|---|---|
| **NORMAL COMPLETION** | The mission ran | `$RUN/BLOCKED` empty; no mission process; recorder stopped; manifest present; `mission_exit.txt` = `exit=0`; console has `Recovery confirmed…` and no `RECOVERY NOT CONFIRMED`; summary `recovery_status` = `CONFIRMED_LANDED_DISARMED`, `airborne_after_recovery` = `[]`, termination ≠ `RECOVERY_UNCONFIRMED`; a fresh independent `vehicle_probe.py state` with **both** vehicles `landed_and_disarmed` TRUE (fresh HEARTBEAT, EXTENDED_SYS_STATE ON_GROUND, altitude below 0.5 m) |
| **NEVER-ARMED** | `up` failed after a manifest existed, or a STOP before or at preflight | `$RUN/BLOCKED` empty; no mission process; recorder stopped; manifest present; no manual action in `operator_log.txt`; **positive no-takeoff evidence**: either the mission never started (no `mission.pid`, no console), or it exited with **no** `Speed limit configured` and **no** `takeoff refused` line (every `takeoff()` call logs one of these before arming; VERIFIED code) **and** a recognised pre-takeoff stop line; fresh independent probe: both vehicles `landed_and_disarmed` TRUE |

```bash
# [WORKER] NORMAL COMPLETION (paste as one block)
source ~/gpu_worker/bench/2f1c/env.sh
if bash $A/cleanup_gate.sh normal; then
  oplog "cleanup gate PERMITTED (normal)"
  kill $(cat $RUN/probes/keeper.pid) $(cat $RUN/probes/probes.pids) 2>/dev/null
  docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -60 -t uavsim-rescue:$w; done' > $RUN/consoles/21_consoles_tail.txt 2>&1
  timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/07_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/07_down.txt
  docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' | tee -a $RUN/07_down.txt     # expect 0
  echo "cleanup done at T0+$(el)s" | tee $RUN/13_cleanup_done.txt
else
  oplog "CLEANUP REFUSED (normal): see \$RUN/13_cleanup_gate.txt. Gazebo, Docker and the worker stay running."
fi
```

```bash
# [WORKER] NEVER-ARMED (paste as one block)
source ~/gpu_worker/bench/2f1c/env.sh
if bash $A/cleanup_gate.sh never-armed; then
  oplog "cleanup gate PERMITTED (never-armed)"
  kill $(cat $RUN/probes/keeper.pid) $(cat $RUN/probes/probes.pids) 2>/dev/null
  timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/07_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/07_down.txt
  docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' | tee -a $RUN/07_down.txt     # expect 0
  echo "cleanup done at T0+$(el)s" | tee $RUN/13_cleanup_done.txt
else
  oplog "CLEANUP REFUSED (never-armed): see \$RUN/13_cleanup_gate.txt. Gazebo, Docker and the worker stay running."
fi
```

- A refusal is not an error to work around. Record the reason, keep everything running, and escalate if it cannot be resolved by evidence (for example, by waiting for S7).
- **Rev 6:** a refusal that evidence cannot resolve continues with **§11 J**. The only other teardown path is the user-authorized, simulator-only J5. The §13 gates and `cleanup_gate.sh` are unchanged (sha `5c772201…`).
- **Rev 5:** the gate script is byte-identical to revision 4. With exit 4 the NORMAL gate refuses on `mission exit is not 0`, which is the intended fail-closed result (§11 H). Exit 4 has no cleanup path until the user decides.
- **Never** bypass the gate.
- If simulator processes remain after a **permitted** `uavsim down`: `docker exec $C bash -c 'pkill -TERM -f "[g]z sim|[a]rducopter|[m]avproxy"'`, inside the benchmark container only, bracketed patterns, never `-9`.
- Leave the container idle. Deallocating the worker needs the user's approval.

## 14. Evidence copy-back (no `--delete`)

```bash
# [MAIN VM]
RUN_ID=$(cat $P/phase_reports/phase_2F/evidence/live/CURRENT_RUN_ID); LOCAL_EV=$P/phase_reports/phase_2F/evidence/live/$RUN_ID
rsync -a --exclude '*.tlog*' pushpak-spot:gpu_worker/bench/2f1c/runs/$RUN_ID/ $LOCAL_EV/worker/
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py \
  src/uavx/perception/camera_router.py src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py \
  scripts/run_swarm_mission.py config/uavsim_2uav_short_hop.yaml src/uavx/flight/command_delivery.py \
  src/uavx/flight/recovery_supervisor.py src/uavx/safety/failsafe_policy.py scripts/check_mission_liveness.py config/uavsim_1uav_short_hop.yaml' \
  | diff $LOCAL_EV/00_main_sha.txt - && echo "worker source unchanged"
```

Copy the tlogs separately.

Evidence set:
- **Records:** `00_*`, `01_up.txt`, `07_down.txt`, `manifest.json`, `T0*`, `13_cleanup_gate.txt`, `13_cleanup_done.txt`.
- **Mission:** `mission_console.txt`, `mission_exit.txt`, `mission.pid`, `operator_log.txt`, `BLOCKED` (if any), the summary JSON and the run dir.
- **Probes:** `11_*`, `20_*`, `21_*`, `30_record*.csv`, `31`–`34`, `40_gate.jsonl` (if any), `45_liveness.jsonl` (rev 5, if run), `50_*`, `60_analysis.json`.
- **Liveness record (rev 5):** `run/mission_liveness.json`, which lives in the run dir.
- **Consoles and tlogs.**

## 15. Acceptance criteria

A **successful nominal 2-UAV run** and **permission to scale to 4 UAVs** are separate results.

### 15.1 Nominal 2-UAV mission (2F-1c pass)

All of these are required:
- both vehicles connect with their own sysids and pass preflight;
- they climb to separate layers (20 m and 25 m);
- they fly the hop, independently commanded;
- they return one at a time and land at their own pads;
- exit code 0, `SHORT_HOP_COMPLETE` and `recovery_status: CONFIRMED_LANDED_DISARMED`;
- the §13 NORMAL gate is PERMITTED (this includes the independent fresh landed-and-disarmed probe);
- §6 affinity verified;
- `safety_timeline` complete (any deadline, stop, signal or safety event with its phase and epoch; recovery start and completion epochs).

Results that count as a fail, reported with evidence:
- exit code 3;
- `RECOVERY_UNCONFIRMED`;
- exit code 4 / `RECOVERY_OPERATOR_INTERVENTION` (rev 5);
- any `recovery_transition_violations`, or a `recovery_supervisor` status other than COMPLETED (rev 5);
- any BLOCKED record;
- a cleanup refusal that evidence does not resolve.

A pass shows only that the nominal path worked live **once**. These paths stay mocked-only unless they actually occur and are recorded:
- deadline, SIGINT, battery, link loss, geofence, recovery timeout;
- climb interruption, battery reordering, gate refusal, emergency pause, supervisor STALL or FAULT, liveness STALE (rev 5).

### 15.2 Evidence required before any fleet expansion (2 → 4)

Each item must be measured. **UNKNOWN fails.**

| Check | Rule | Source |
|---|---|---|
| Altitude-hold error | For **each** vehicle independently: the 95th-percentile \|relative altitude − layer\| (nearest rank) over the window from `Launch complete` to `Executing graceful swarm shutdown`, i.e. HOLD + LEG + DWELL combined, each end moved 1 s inward for the 1 s log resolution. Must be ≤ 1.0 m, the `altitude_hold_error_m` the 5 m spacing assumes. If larger: do **not** approve the 5 m spacing for expansion. A separate HOLD/LEG/DWELL breakdown is **UNKNOWN**: the phase changes are not logged (VERIFIED code). Combined is the only defensible window | `60_analysis.json` `vehicles.<id>.p95_abs_error_m`, `altitude_hold_verdict` |
| Airborne RTF | ≥ **0.20** for each vehicle (the Phase 2F progression rule) | `60_analysis.json` `clock.airborne_rtf_ge_0_20` |
| Clock agreement | RTF difference between the vehicles **< 1%** | `clock.agreement_lt_1pct` |
| Command isolation | Own sysid per vehicle, no foreign commands, no identity faults, **tlog evidence inspected** (§12) | Summary, `60_analysis.json`, tlogs. Without tlogs: UNKNOWN, which fails |
| Nominal run | §15.1 passed | — |

A 2F-1c pass with any 15.2 item UNKNOWN or failing **does not** permit 4 UAVs. Scaling also needs its own approval.

Recorded separately:
- time budget: `WITHIN_15_MIN` or `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY`;
- deadline: `NOT_REACHED` or `ACTIVATED_IN_<phase>`;
- every safety event, signal and BLOCKED record;
- rev 6: whether §11 J was entered, the authorization text if any, and the teardown or resolution marker;
- rev 6 (E-D5): the recovery-supervisor measurement evidence listed in §12 (dedicated liveness pane).

## 16. BLOCKED and UNKNOWN conditions

| Item | Status |
|---|---|
| Every 2F-1c0 safety behaviour (deadline, hop safety loop, SIGINT recovery, recovery confirmation, exit code 3) | VERIFIED (code/mock); **UNVERIFIED live** |
| Every 2F-1c-B to E behaviour (§17): climb monitoring and interruption, battery queue, command gate and delivery status, emergency pause, recovery supervisor, strict final confirmation, transition table, exit 4, liveness record | VERIFIED (mock) only. **Never run in SITL or flight** (§18) |
| `vehicle_probe.py` and `cleanup_gate.sh` | VERIFIED (local) logic; **UNVERIFIED** against a vehicle (Appendix A) |
| **Manual LAND (any vehicle, any case)** | **BLOCKED; prohibited for this test by user decision (2026-11-18).** Rev 5 correction: since step A a mission-side position log and a two-source check exist in code. The threshold is unapproved, the streams are unverified, and the gate is not wired to them (§11). Needs a user decision on options (a), (b) or (c) in §11 |
| Manual command delivery via tmux `send-keys` to MAVProxy | **UNVERIFIED.** Validation is defined in Appendix A, which needs separate authorization |
| Deadline or SIGINT during the climb | Rev 5: acts within one 0.5 s tick, with a concurrent interruption and at most 4 s of abort grace (steps B and D). VERIFIED (mock); real autopilot reaction to a mid-climb hold is **UNKNOWN** |
| Safety supervisor during the climb | Rev 5: **monitored every 0.5 s** (step B). VERIFIED (mock); UNVERIFIED live |
| Hold with degraded GPS (climb or hop) | ArduPilot EKF reaction **UNKNOWN** (step B finding 4) |
| Recovery-loop exception or stall | Rev 5: detected (FAULT; STALLED after 120 s), never a success, exit 3 or 4. VERIFIED (mock). E-D5 decided: keep 120 s; collect measurement evidence (§12). The progress stamp is per loop tick, not per physical step (VERIFIED code), so a slow RTF alone should not trip it |
| Emergency begins during a scheduled descent already under way | **BLOCKED (D-B3):** detected and flagged, not paused. Rev 6: documented, accepted limitation for this test (§11 I) |
| Mission-process crash: protection after death | **BLOCKED (D-B1).** E-D1 decided: operator-only recovery for this simulator test, overlay disabled, no watchdog. Only detection (liveness STALE) exists. Then §11 J |
| Liveness checker run automatically | E-D4 decided: dedicated operator liveness pane (§12), checker every 5 s, detection only. Not remote alerting |
| Exit 4 cleanup | §13 gate refuses (unchanged). Rev 6: only the user-authorized, simulator-only teardown of §11 J5 |
| Gate enforcement on the single-vehicle legacy path | Recorded only, not enforced (D-P2). Not used by this 2-UAV run |
| Positions used for separation decisions | Companion view, ≤ 5 s old (D-G3). UNKNOWN live |
| Stop requested but no recovery start; no recovery start by T0+16:30; recovery silent beyond 900 s; mission crash | **BLOCKED** (§10). No SIGKILL. Escalate; §11 J |
| Exit code 3 / `RECOVERY_UNCONFIRMED` | **BLOCKED:** no §13 cleanup. Escalate; §11 J |
| Link-lost vehicle at recovery | Expected exit code 3. **BLOCKED** |
| Low battery in the landing queue | No reordering. A VALID reading of 10% or less means **BLOCKED** and escalate. A battery reading of −1, missing or stale is UNKNOWN |
| EXTENDED_SYS_STATE availability on extra_out | Rev 9: **VERIFIED absent by default** (ArduCopter 4.7.1 source; 0 in run tlogs). **Appendix A step 0** requests it at 1 Hz (telemetry only) and verifies it. Live effect UNVERIFIED until the next authorized Appendix A. The 2F-1c mission procedure does not yet include step 0 (PLANNED); without it, §7 stops |
| Per-phase (HOLD/LEG/DWELL) altitude statistics | **UNKNOWN:** not logged. Combined window used. (Rev 5 note: step A added per-vehicle phase events and per-phase statistics in code, VERIFIED mock. §15.2 has **not** been revised to use them. That is outside this B–E update and is listed in the revision notes) |
| Tlog location and content (command isolation) | **UNKNOWN** until located. Without it, isolation is UNKNOWN |
| Cleanup after a failed `up` with no manifest | **BLOCKED:** the §13 gate cannot check the vehicles. Rev 6: §11 J (user-authorized simulator-only teardown, or `RESOLVED_BY_USER.txt`) |
| Process killed with SIGKILL, process crash, worker eviction | No companion recovery possible. The overlay stays OFF. **BLOCKED**. Rev 6: §11 J; eviction handling in J4 |
| Mission alive but unresponsive with vehicles possibly airborne | Rev 7: **§11 J5-U**, simulator only, with an explicit per-run authorization naming `mission unresponsive`. The mission process is left untouched and the run stays FAIL. Gate VERIFIED (local tests); UNVERIFIED live. **On physical UAVs: still BLOCKED (D-B1)** |
| Surviving mission controller from an earlier run | Rev 7 (RV6-3): §4.0 and §5 refuse to start the simulator; nothing is signalled. VERIFIED (local, dummy processes) |
| Evidence copy-back freshness | Rev 7 (RV6-1): a receipt is bound to `RUN_ID`, snapshot and manifest hash; stale, missing or mismatched receipts refuse. VERIFIED (local) |
| Manual command records | Rev 7 (RV6-2): `MANUAL_CMD` records verified by both cleanup paths; unrecorded, inconsistent or unauthorized records refuse. VERIFIED (local) |
| Earlier run unresolved, or a simulator already running, at §4.0 | Rev 6 (R1): `PRESTART` refusal; nothing removed; §11 J for that run |
| Mission PID not verifiable | Rev 6 (R2): no signal is sent; BLOCKED; §11 J |
| Command injection via tmux (Appendix A only) | Rev 6 (R4): only after a pane capture verified in the same block, disarmed vehicles only; UNVERIFIED until Appendix A |
| Freshness and drift thresholds for manual decisions (Appendix B) | Taken from existing code; their adequacy for **manual** decisions **needs approval** |
| Two camera streams; camera → detection → GCS | Not part of 2F-1c (cameras off); planned for 2F-1d |

## 17. Code behaviour by step, 2F-1c-B to E (rev 5)

Each subsection gives the behaviour, the safety gates, the recovery logic, the limitations and the test evidence. The source is the step report, cross-checked against the code for every console string and threshold quoted in this runbook. **All evidence below is mocked (§18).**

### 17.1 Step B: interruptible climb and in-flight monitoring (`STEP_2F_1C_B_REPORT.md`)

| | |
|---|---|
| Behaviour | The climb is no longer a blind `gather(wait_for(takeoff), 240 s)`. Each takeoff is a task. A monitoring loop runs every 0.5 s through the climb **and** the wait for horizontal release |
| Safety gates | Per tick: deadline, then `FailsafeSupervisor` (its FORCED_LAND or LAND_IF_OPEN_GROUND takes priority), then `_climb_check`, in this order: identity or stale link; GPS (age > 5 s or fix < 3); operator takeover (mode ≠ GUIDED); battery −1; disarmed in the air; overshoot (> layer + 1.5 m); geofence; battery RTH or CRITICAL. Missing telemetry is a problem, never a pass |
| Recovery logic | `_interrupt_climb`: cooperative abort, cancel after 4 s. Then, first match: supervisor landing; operator takeover → isolate, send nothing; not commandable → send nothing; airborne → hold; armed on the ground → land. Any interruption stops the fleet, then staggered recovery and confirmation. `_land_and_isolate` and the recovery's opening hold no longer command a vehicle without a fresh link |
| Limitations | Real ArduPilot reaction to a mid-climb hold or LAND: UNKNOWN. Abort latency on a real link: UNKNOWN (≤ 0.2 s mocked). Hold with degraded GPS: EKF reaction UNKNOWN. Sequential interruption and the supervisor clock were fixed in step D |
| Test evidence | 34 new tests (2, 4 and 6 fakes). Full suite 833 passed, 1 xfailed. 16 of 16 mutations detected. One existing test fake adjusted (no assertion changed; step B §5) |

### 17.2 Step C: battery-aware landing scheduler (`STEP_2F_1C_C_REPORT.md`)

| | |
|---|---|
| Behaviour | Each vehicle's own battery is assessed with its age and validity: NORMAL, LOW (≤ 20 %), CRITICAL (≤ 10 %) or UNKNOWN. UNKNOWN covers −1, no message, older than 30 s, and invalid values. Release order: CRITICAL, UNKNOWN, LOW, NORMAL; within a tier, the default order |
| Safety gates | At most **one** released descent, whatever the configuration says. No release and no stuck-pad landing without a confirmed link and identity. A priority change needs fresh positions for all, a conflict-free whole path (4.2 m / 3.9 m) and a clear column and pad; otherwise it is refused, the vehicle holds and the operator is flagged |
| Recovery logic | Waiting batteries are reviewed every 0.5 s during a descent. There is no pre-emption: an urgent vehicle behind a descent is flagged. An unreachable vehicle is retired after 15 s with no command and its zone protected. Any operator intervention gives `LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED` and **exit 4** |
| Limitations | Battery reporting by real ArduPilot: UNKNOWN. A critical vehicle may wait up to 900 s behind a descent, and nothing automatic acts meanwhile. Fake returns take 0.05–1.4 s; real ones take minutes |
| Test evidence | 100 new cases (2, 4 and 6 fakes, randomised invariants). Full suite 933 passed, 1 xfailed. 17 of 17 mutations detected. Two existing tests adjusted, with no assertion removed (step C §6) |

### 17.3 Step D: link-loss resilience and failure recovery (`STEP_2F_1C_D_REPORT.md`)

| | |
|---|---|
| Behaviour | Every fleet-path command goes through `_dispatch`. Delivery status is never better than the evidence: REQUESTED, SENT (no-ACK protocol, for example a hold), ACKNOWLEDGED (seen from the vehicle), FAILED, or DELIVERY_UNKNOWN. The ledger is in `safety_timeline.commands`. Climb interruptions run concurrently and are deduplicated. One supervisor clock is used for the whole flight, plus a rewind guard |
| Safety gates | Sysid and component 1; HEARTBEAT ≤ 5 s; position ≤ 5 s (not for LAND mode changes); EMERGENCY ownership latch. The interface accepts HEARTBEAT and COMMAND_ACK from component 1 only. An in-place landing (blocked pad, no GPS) is checked against every airborne vehicle below it |
| Recovery logic | Emergency over scheduled: a conflicting or unverifiable path is PAUSED, then BLOCKED `EMERGENCY_CONFLICT_UNRESOLVED` after 900 s. A timeout never releases. A refused release goes back in the queue (`RELEASE_WITHDRAWN`) |
| ArduPilot audit | Official parameters, recorded boot dump: no autopilot failsafe for mission or link loss (`FS_GCS_ENABLE 0`) or low battery (`BATT_FS_*_ACT 0`). `FS_EKF`/`FS_DR` cannot fire with `AHRS_EKF_TYPE 10`. No parameter changed; overlay not activated |
| Limitations | D-B1 (crash), D-B2 (all mocked), D-B3 (no pause of a descent under way), D-G1 (stand-ins without a component are checked by sysid only), D-G2 (unbounded ledger), D-G3 (positions ≤ 5 s old), D-P2 (legacy path recorded only). Two race windows inherent to a radio link remain; both are reported as DELIVERY_UNKNOWN |
| Test evidence | 85 new cases (40 functions; 2, 4 and 6 fakes). Full suite **1018 passed, 1 xfailed**. 21 of 21 mutations detected. No existing test changed. Fixed defects from earlier steps: an empty `asyncio.wait` crash (B), the supervisor clock rewind (B), the stuck-pad link and separation (C) |

### 17.4 Step E: recovery supervisor (`STEP_2F_1C_E_REPORT.md`)

| | |
|---|---|
| Behaviour | `_supervised_recovery` runs the recovery loop under `RecoveryWatch`. An exception becomes FAULT; previously it was silently dropped. 120 s without progress becomes STALLED and the loop is cancelled; previously shutdown waited forever. Neither is ever a success. `ALLOWED_TRANSITIONS` governs every scheduler state change; an illegal one is refused, recorded and flagged. A restarted recovery skips vehicles that are provably landed (no command). The liveness record is written every 1 s, with a final record |
| Safety gates | Final confirmation per vehicle (`assess_final_state`): disarmed, finite altitude ≤ 0.5 m, and heartbeat and position ≤ 5 s old. Anything else is ARMED_OR_AIRBORNE, CONTRADICTORY, STALE_UNCONFIRMED or MISSING, and means exit 3 |
| Recovery logic | Exit 0 needs all vehicles confirmed, the supervisor COMPLETED and no operator item. All confirmed but a supervisor fault or an operator item gives exit 4. Any vehicle unconfirmed gives exit 3. No automatic restart (E-D3) |
| Limitations | **No protection after an abrupt process death** (E-D1). The liveness record is detection only, on the same host, and nothing runs the checker (E-D4). One vehicle's safety event still stops the whole fleet's progression (E-D2, conservative). The stall threshold is not tuned to live timing (E-D5) |
| Test evidence | 50 new cases (18 functions; 2, 4 and 6 fakes). Full suite **1068 passed, 1 xfailed**. 13 of 13 mutations detected, all sources restored and sha-verified. No existing test changed |

## 18. Evidence classification and the step E verification (rev 5)

### 18.1 What kind of evidence exists for steps B–E

| Evidence class | Steps B–E | Notes |
|---|---|---|
| **Mocked tests** (fake vehicles, mocked MAVLink, inside pytest) | **All of it.** 269 new cases (34 + 100 + 85 + 50); full suite 1068 passed, 1 xfailed; 67 of 67 mutations detected (16 + 17 + 21 + 13) | Shows the logic. It says nothing about timing, link behaviour or autopilot reactions |
| Source review | Every log string and threshold in this runbook was checked in the code for revision 5 | |
| Recorded live parameters | Official-parameter failsafe values: 2D-FIX session A boot dump, sha `270b75f5…` | Parameter values only, not behaviour |
| **Disarmed SITL** | **None.** Appendix A has not been run | |
| **Armed SITL flight** | **None** for any step after 2F-1c0. Earlier REPORTED live runs predate steps B–E | |
| **Real flight** | **None** | |

No item in §17 may be described as SITL- or flight-validated until a run under separate authorization records it. **UNKNOWN is never PASS.**

Thin coverage, where a safeguard is caught by exactly one test:
- B: F03, F09, F10, F11, F14, F15, F16 (widened in step D);
- C: C14, C16;
- D: D03, D05, D07, D09, D10, D12, D17, D19, D20, D21;
- E: E10, E12, E13.

### 18.2 Step E checksum and backup verification (re-run 2026-11-16 for revision 5)

The full output is in `evidence/runbook_rev5_validation/01_verification.txt`.

| Check | Result |
|---|---|
| `step_2F_1c_E/SHA256SUMS_after_2F_1c_E` (from the repository root) | **10 of 10 OK**, rc 0: the 5 source and test files, the patch, the two pytest records, the mutation results and the report |
| `backup_before_2F_1c_E/SHA256SUMS` | **6 of 6 OK**, rc 0 |
| `backup_before_2F_1c_D/SHA256SUMS` | 9 of 9 OK |
| `backup_before_2F_1c_C/SHA256SUMS` | 8 of 8 OK |
| `backup_before_2F_1c_B/SHA256SUMS` | 10 of 10 content files OK. **One expected FAILED line:** the file lists its own checksum, which cannot match once written. Not a content change |
| `step_2F_1c_D/SHA256SUMS_after_2F_1c_D` | 8 OK, 2 FAILED: `swarm_orchestrator.py` and `fleet_safety.py`, both changed again in step E. Their step D checksums **match** the pre-step-E backups exactly (`109ce71a…`, `626fb99b…`), so the D → E chain is intact |
| Step E mutation campaign | `ALL RESTORED (sha256 verified)` |
| Official parm | `82fca0591f45…26282f`, unchanged |
| Companion-loss overlay | `a2972bed…34214`, mtime 2026-11-04. It matches the sha recorded in 2D-FIX. It is untracked in git (`??`), never committed, and **not modified**. **Remains DISABLED** |
| Embedded runbook tools | `vehicle_probe.py` `893764dd…`, `cleanup_gate.sh` `5c772201…`: identical to revision 4, before and after the revision 5 edits |

## 19. DECISIONS (E-D1 to E-D5 decided by the user on 2026-11-18; rev 6)

> The user approved the recommended decisions of the independent readiness review (`reports/PHASE_2F_INDEPENDENT_FLIGHT_READINESS_REVIEW.md` §4) and authorized documentation-only preparation of revision 6. **No decision changes code, configuration, parameters or the overlay.** The decisions apply to this **simulator** test (2F-1c). Revisit each one before real hardware.

| ID | Decision (as asked in revision 5) | **Decided (2026-11-18)** | Runbook effect (rev 6) |
|---|---|---|---|
| **E-D1** (= D-B1) | Protection after an abrupt mission-process death: **A** autopilot-native overlay (`FS_GCS_ENABLE 5` = Land, companion heartbeat; lands in place); **B** an independent watchdog process with command authority (same host, needs a lease protocol, second commander); **C** operator procedure only | **C, operator-only recovery for this simulator test, provided R3 is addressed.** The companion-loss overlay is not enabled; no watchdog is built | §11 D, then the simulator-only blocked-run procedure §11 J (R3). Vehicles may still hover with no supervision after an abrupt death: **D-B1 stays unsolved** |
| **E-D2** | Should one vehicle's safety event let the others **continue** their mission instead of stopping fleet progression? | **No.** Stop fleet progression and recover the entire fleet after one UAV's safety event (current behaviour) | §9 safety-event table unchanged |
| **E-D3** | Should the supervisor **automatically restart** recovery after a FAULT or STALL? | **No automatic restart** (current behaviour) | §10 supervisor row unchanged: record, expect exit 3 or 4, escalate (§11 J) |
| **E-D4** | Should anything run `check_mission_liveness.py` **automatically** (cron, operator console), and with what alert path? | **A dedicated operator liveness-monitoring pane** | §12 "Dedicated liveness pane": the checker every 5 s, detection only, same host. No cron, no remote alerting |
| **E-D5** | Is `recovery_stall_wall_s` = 120 s right at the slowest real-time factor? | **Keep 120 s**; collect measurement evidence during future testing | §12 (pane notes) and §15 "Recorded separately". The maximum gap between progress stamps is not logged by the code: UNKNOWN |

Related items:
- **D-B3** (a scheduled descent already under way is not paused for a new emergency): **documented, accepted limitation** for this test (§11 I). Unchanged in code.
- **Manual LAND:** **prohibited for this test** (user decision). Options (a), (b) and (c) in §11 stay open for later tests.
- **Exit 4 cleanup:** the §13 gates still refuse. The only path is the user-authorized, simulator-only teardown (§11 J5).
- **Still open:**
  - Appendix B freshness thresholds for manual decisions need approval. They are not used, because manual LAND is prohibited.
  - A mission that is alive but unresponsive with vehicles possibly airborne has no teardown path (§16).

## Appendix A. Future disarmed SITL validation (needs its own authorization; NOT part of 2F-1c; not run)

**Rev 9/10 order:** §1–§6, then **step 0 = §6b** (telemetry request), then §7 (identity and probe; `EXTENDED_SYS_STATE` must now be fresh), then steps 1–7, then §13 NEVER-ARMED.

**Rev 6:** this appendix stays a **separate, explicitly authorized** disarmed simulator validation. Approving revision 6 does not authorize it, and approving it does not authorize 2F-1c. Before it runs, it also needs the §4.0 pre-start check (R1). Its only commands go through the step 4 capture-verify-send block (R4).

**Purpose:** move the UNVERIFIED tool and command-delivery items to VERIFIED, with **both vehicles disarmed on the ground** for the whole test. This means `uavsim up` with the official 2-UAV scenario and parm, **no mission process**, and no arming or takeoff command.

0. **Telemetry request for `EXTENDED_SYS_STATE`: run §6b** (rev 10: identical step for Appendix A and flight runs; validated live in run `2F1c_20261120T163226Z`). Then stop the recorder with the §12 block.

1. **Ports:** `ss -Hlun 'sport = :14750 or sport = :14751'` is empty. Start `vehicle_probe.py record`; a second `vehicle_probe.py state` must exit 2 with `BLOCKED_PORT_IN_USE`. Stop the recorder with SIGTERM; it must exit with its end marker, and `ss` must show both ports free.
2. **Streams:** `state` for 15 s shows, per vehicle and fresh:
   - HEARTBEAT;
   - **EXTENDED_SYS_STATE** with landed_state ON_GROUND;
   - GLOBAL_POSITION_INT;
   - GPS_RAW_INT fix ≥ 3;
   - SYS_STATUS (record whether `battery_remaining` is VALID or −1).

   Measure each message's receive interval from a 60 s `record` CSV, so the freshness values in Appendix B can be compared with the real rates.
3. **Positions:** each probe position is within 2 m of its pad; foreign map `{}`.
4. **Command routing (the only command in this test, to disarmed vehicles).** **Rev 8: the command is the non-mutating MAVProxy request `long REQUEST_MESSAGE 148`.** It sends one `COMMAND_LONG` `MAV_CMD_REQUEST_MESSAGE` (512) asking for `AUTOPILOT_VERSION` (148) to that pane's own target system (VERIFIED from the MAVProxy 1.8.75 source in the official image, `mavproxy_cmdlong.py` `cmd_long`). It does not arm, move, land or change mode. Routing is proven by the independent recorder: the **target** sysid answers with `COMMAND_ACK` 512 and the **other** sysid does not. `mode LAND` is no longer used. The block refuses any other command (allow-list), and the cleanup gate refuses any record of another command. Rev 6 (R4): every injection goes through the capture-verify-send block below. The pane is identified, captured, checked and sent to **in the same pasted block**, by its tmux **pane id** (`%N`, unique and stable while the pane exists), so the verified pane is exactly the pane that receives the keys.
   1. Before step 4, record the user's written Appendix A authorization verbatim in `$RUN/APPENDIX_A_AUTHORIZATION.txt`. It must contain the `RUN_ID`, `Appendix A` and `disarmed`. Without it, every attempt is recorded as `UNAUTHORIZED` and nothing is sent (rev 7, RV6-2). Then start `record` (it owns the ports for the whole of step 4).
   2. For each send, paste the block with `V`, `EXP_MASTER` and `EXP_SYSID` set; `CMD` stays `long REQUEST_MESSAGE 148`. The first send is vehicle 0. The block refuses to send (**NO SEND**) unless all of these hold:
      - the window `ardupilot_iris_gimbal_$V` exists exactly once in session `uavsim-rescue` and has exactly one pane;
      - that pane's capture, taken in the same block, shows `EXP_MASTER` and the sysid pattern;
      - the capture is at most 5 s old at the moment of sending;
      - the recorder CSV shows, for **both** sysids, a HEARTBEAT from component 1 at most 5 s old with `armed` = 0.
   3. Wait 15 s, then run the offline routing verdict on the recorder CSV, with `--since` = the epoch of this send's ATTEMPT record:
      `SINCE=$(date -d "$(grep ' phase=ATTEMPT ' $RUN/manual_commands.log | tail -1 | sed 's/.* utc=//')" +%s); $PY -I $A/vehicle_probe.py route --csv $RUN/probes/30_record.csv --target $EXP_SYSID --since $SINCE --window 15 | tee -a $RUN/probes/A4_route_$EXP_SYSID.json`
      PASS requires all of these: the target's `COMMAND_ACK` 512 accepted; none from the other sysid; both vehicles' HEARTBEATs present before and during the window, all disarmed, with `custom_mode` unchanged.
   4. Nothing needs restoring, because no state changed. Repeat for vehicle 1 (`V=1`, `EXP_MASTER=tcp:127.0.0.1:5770`, `EXP_SYSID=2`).
   5. Any NO SEND: stop step 4. The attempt and its reason are already recorded (`manual_commands.log`). Do not retry with a different target or a hand-typed `send-keys`; an unrecorded command makes every cleanup gate refuse.
   6. A `route` FAIL is recorded as is, never retried with another command. In particular, any mode change, any arming, or an ACK from the other vehicle: stop and record. Note that `route` FAIL with `target_ack_accepted` false can also mean that MAVProxy does not relay `COMMAND_ACK` to extra_out. That is UNVERIFIED until this step runs; record it as UNKNOWN routing, not PASS.

   The block is printed at the left margin below this list, so that its heredoc terminator works when pasted.

```bash
# [WORKER] Appendix A step 4 (rev 10: R4 + RV6-2 + allow-list; send_verified is in the §1 helpers): ONE request to ONE DISARMED vehicle.
source ~/gpu_worker/bench/2f1c/env.sh
send_verified 0 tcp:127.0.0.1:5760 1 'long REQUEST_MESSAGE 148'; echo "send_verified rc=$?"
# vehicle 2:  send_verified 1 tcp:127.0.0.1:5770 2 'long REQUEST_MESSAGE 148'
```

- The expected master strings (`tcp:127.0.0.1:5760` and `5770`) and the sysid pattern come from revision 4's Appendix A. **Rev 8:** both were seen in the live panes on 2026-11-19 (`--master tcp:127.0.0.1:5760`, `"--sysid" "1"`; run `2F1c_20261119T160152Z`, J2 pane captures).
  - If the pane does not show them, the block refuses. That is the correct outcome.
  - The patterns may be changed only in a reviewed runbook revision, from a recorded capture. Never ad hoc during the test.
- `uavsim-rescue:=$win` uses tmux's exact-name match (`=`), so a prefix such as `ardupilot_iris_gimbal_1` never matches `…_10`. The window-count check also guards this.
- This block exists **only for Appendix A, with both vehicles disarmed**. It is never a flight procedure. Manual LAND stays prohibited in 2F-1c.

5. **Cleanup gate:** with the vehicles disarmed, `cleanup_gate.sh never-armed` (mission never started) must PERMIT. **Rev 7 (RV6-2):**
   - The gate now verifies `manual_commands.log`: every record must belong to this `RUN_ID`, be well formed, be class `APPENDIX_A_DISARMED`, and pair one ATTEMPT with exactly one outcome. `APPENDIX_A_AUTHORIZATION.txt` must exist, and no mission may have been started.
   - Any other manual or `send-keys` mention in `operator_log.txt` refuses.
   - The NORMAL path refuses any manual command record. Manual commands stay prohibited in 2F-1c.
   - The REFUSE check is made against a **separate test directory**: `RUN=$RUN/gate_test`, holding a copy of `manifest.json` and a `BLOCKED` file with the single line `APPENDIX_A_GATE_TEST`. It must REFUSE.
   - Rev 6: the real run's `BLOCKED` file is never written for a test, so that §4.0 and §11 J6 stay meaningful.
   - The Appendix A run ends through the §13 NEVER-ARMED path, which writes `13_cleanup_done.txt`. If the run is under `$W/bench/2f1c/runs/` and reached T0, the next §4.0 check needs that file.
6. **Tlogs:** locate the MAVProxy tlogs, confirm they grow during the test, and check whether they contain the commands sent from the console in step 4. This decides whether tlogs can serve as command-isolation evidence (§12) and as option (b) in §11.
7. Analyse the evidence and write a short report. Only then can the items above be re-labelled VERIFIED (live, disarmed).

## Appendix B. Thresholds and their provenance (nothing new is invented)

| Value | Used for | Source | Status |
|---|---|---|---|
| 5.0 s wall | Maximum age of HEARTBEAT, EXTENDED_SYS_STATE, GLOBAL_POSITION_INT and GPS_RAW_INT for a fresh observation | `LINK_FRESH_WALL_S` (`ardupilot_async_backend.py`) = `RtsPolicy.telemetry_stale_s` (`guarded_rts.py`): what the code itself treats as a current position | VERIFIED (code). Adequacy for **manual** decisions **needs approval**. Real stream rates are UNKNOWN until Appendix A |
| 30 s wall | Maximum age of SYS_STATUS (battery) | `FailsafePolicy.battery_stale_wall_s` | VERIFIED (code) |
| fix ≥ 3 | Position validity | `FailsafePolicy.gps_min_fix` | VERIFIED (code) |
| 4.2 m | Required effective horizontal separation (L2) | `required_horizontal_separation_m` = 2 × 0.35 footprint + 2 × 1.0 position error + 1.5 margin | Value VERIFIED (code); its components are ASSUMED |
| speed × age | Drift subtracted from the measured separation | GLOBAL_POSITION_INT `vx`, `vy` and the observation age | Kinematic, no new constant |
| 0.5 m | On-ground altitude | Shutdown confirmation / LandingScheduler airborne threshold | VERIFIED (code) |
| 1.0 m | Altitude-hold P95 limit for the 5 m spacing | `FleetSafetyConfig.altitude_hold_error_m` | ASSUMED value, to be measured here |
| 0.20 | Airborne RTF for the next fleet size | Phase 2F progression rule | Project rule |
| 1% | RTF agreement between vehicles | Phase 2F clock requirement | Project rule |
| 2 m | Pad check (§7); mission/probe position agreement (L1) | `RtsPolicy.pad_tolerance_m` | VERIFIED (code) |
| 120 s, 900 s, 240 s | Confirmation wait; per-vehicle recovery bound; climb bound | `ShortHop.recovery_confirm_wall_s`, `recovery_timeout_wall_s`, `climb_timeout_wall_s` | VERIFIED (code) |
| 30 s | Wait for the recorder to exit after SIGTERM | Procedural only: the recorder polls every 0.5 s. Not a safety threshold | PLANNED |
| 0.5 s | Safety tick (climb, release wait, hop, recovery) | `ShortHop.safety_tick_wall_s` | VERIFIED (code) |
| 3 s + 1 s | Cooperative abort grace, then cancel (climb interruption) | `ABORT_GRACE_S` (`ardupilot_async_backend.py`) + 1 | VERIFIED (code) |
| 20 % / 10 % / 30 s | Battery LOW / CRITICAL / stale (landing queue) | `FailsafePolicy` (unchanged) | VERIFIED (code) |
| 15 s | Unreachable queued vehicle retired (no command) | `FailsafePolicy` link-lost window | VERIFIED (code) |
| 900 s | Wait before a PAUSED vehicle becomes `EMERGENCY_CONFLICT_UNRESOLVED` | `emergency_wait_wall_s` default = `recovery_timeout_wall_s` | VERIFIED (code) |
| 120 s | Recovery loop with no progress → STALLED | `recovery_stall_wall_s` | VERIFIED (code); value kept by decision E-D5 (2026-11-18); measure live |
| 1 s / 10 s | Liveness write period / STALE threshold of the checker | `liveness_period_s`; `--stale-after-s` default | VERIFIED (code) |
