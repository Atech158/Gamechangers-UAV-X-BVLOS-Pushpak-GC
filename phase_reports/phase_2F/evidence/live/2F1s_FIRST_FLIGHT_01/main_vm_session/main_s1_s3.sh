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
echo "=== S0"
# [MAIN VM], after §1 has defined LOCAL_EV
cd /home/azureuser/uavx-project
git rev-parse HEAD > $LOCAL_EV/00_head.txt; git status --short | sha256sum >> $LOCAL_EV/00_head.txt
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q > $LOCAL_EV/00_pytest_full.txt 2>&1; echo "rc=$?" >> $LOCAL_EV/00_pytest_full.txt
tail -2 $LOCAL_EV/00_pytest_full.txt          # must read: 1245 passed, 1 xfailed ... rc=0
sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py src/uavx/perception/camera_router.py \
  src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py scripts/run_swarm_mission.py \
  config/uavsim_2uav_short_hop.yaml src/uavx/flight/command_delivery.py src/uavx/flight/recovery_supervisor.py \
  src/uavx/safety/failsafe_policy.py scripts/check_mission_liveness.py config/uavsim_1uav_short_hop.yaml > $LOCAL_EV/00_main_sha.txt   # rev 5: + 4 files from steps D, E
sha256sum -c phase_reports/phase_2F/evidence/step_2F_1c_E/SHA256SUMS_after_2F_1c_E   # must be all OK (or STOP and explain)
cd $P; echo "=== S2"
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
# [MAIN VM]
~/uavx-env/bin/python -I -m py_compile $LOCAL_EV/assets/vehicle_probe.py && bash -n $LOCAL_EV/assets/cleanup_gate.sh && echo "tools: syntax OK"
sha256sum $LOCAL_EV/assets/vehicle_probe.py $LOCAL_EV/assets/cleanup_gate.sh    # must equal the shas in the revision notes (rev 8)
rsync -a $LOCAL_EV/assets/ pushpak-spot:gpu_worker/bench/2f1c/assets/             # no delete flag
ssh pushpak-spot 'source ~/gpu_worker/bench/2f1c/env.sh && cd $A && sha256sum official_2uav.yaml official_1uav.yaml gazebo-iris-gimbal.official.parm affinity_keeper.sh 04_start_gpu_container.sh vehicle_probe.py cleanup_gate.sh' \
  | tee $LOCAL_EV/02_worker_assets.txt                                              # must equal the main-VM shas
ssh pushpak-spot 'sha256sum ~/gpu_worker/bench/scripts/04_start_gpu_container.sh 2>&1' | tee -a $LOCAL_EV/02_worker_assets.txt   # rev 6: recorded only; §4 runs the staged copy
echo "=== S3"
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
cp $0 $LOCAL_EV/main_vm_s1_s3.sh 2>/dev/null; true
