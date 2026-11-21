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
