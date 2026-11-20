# [WORKER] Appendix A step 4 (rev 9: R4 + RV6-2 + allow-listed telemetry requests): ONE request to ONE DISARMED vehicle, recorded against this run. Paste as one block.
source ~/gpu_worker/bench/2f1c/env.sh
REC_CSV=$RUN/probes/30_record_A0.csv
V=0; EXP_MASTER=tcp:127.0.0.1:5760; EXP_SYSID=1; CMD='long SET_MESSAGE_INTERVAL 245 1000000'   # parameter line (edited per send, as documented)
A4_ALLOWED=('long REQUEST_MESSAGE 148' 'long SET_MESSAGE_INTERVAL 245 1000000')   # rev 8/9: the ONLY Appendix A commands (telemetry requests, no state change)
REC_CSV=${REC_CSV:-$RUN/probes/30_record.csv}   # rev 9: step 0 uses 30_record_A0.csv
mrec() {   # $1 phase, $2 reason. One MANUAL_CMD line, identical in manual_commands.log and operator_log.txt
  local rs=- line
  [ -n "$2" ] && rs=$(printf '%s' "$2" | base64 -w0)
  line="MANUAL_CMD v=1 run=$RUN_ID id=$id phase=$1 class=$cls vehicle=$V sysid=$EXP_SYSID pane=${pane:--} cmd_b64=$(printf '%s' "$CMD" | base64 -w0) reason_b64=$rs utc=$(date -u +%FT%TZ)"
  echo "$line" | tee -a "$RUN/manual_commands.log" >> "$RUN/operator_log.txt"
}
send_verified() {
  local win=ardupilot_iris_gimbal_$V cap tcap n reason=""; cls=APPENDIX_A_DISARMED; pane=-
  n=$(grep -c ' phase=ATTEMPT ' "$RUN/manual_commands.log" 2>/dev/null); id=$(( ${n:-0} + 1 ))
  [ -s "$RUN/APPENDIX_A_AUTHORIZATION.txt" ] && grep -qF -- "$RUN_ID" "$RUN/APPENDIX_A_AUTHORIZATION.txt" \
    && grep -qi 'appendix a' "$RUN/APPENDIX_A_AUTHORIZATION.txt" && grep -qi 'disarmed' "$RUN/APPENDIX_A_AUTHORIZATION.txt" || cls=UNAUTHORIZED
  mrec ATTEMPT ""                                                    # every attempt is recorded before any check
  if [ "$cls" != APPENDIX_A_DISARMED ]; then reason="no APPENDIX_A_AUTHORIZATION.txt naming $RUN_ID, Appendix A and disarmed"
  elif ! printf '%s\n' "${A4_ALLOWED[@]}" | grep -qxF -- "$CMD"; then reason="command is not on the Appendix A allow-listed non-mutating command list"
  elif [ -e "$RUN/mission.pid" ]; then reason="a mission was started in this run; Appendix A runs without a mission"
  else case "$V:$EXP_SYSID" in 0:1|1:2) ;; *) reason="vehicle $V and sysid $EXP_SYSID do not belong together";; esac; fi
  if [ -z "$reason" ]; then
    n=$(docker exec $C tmux list-windows -t uavsim-rescue -F '#{window_name}' 2>/dev/null | grep -cx "$win")
    [ "$n" = 1 ] || reason="window $win found $n times"
  fi
  if [ -z "$reason" ]; then
    pane=$(docker exec $C tmux list-panes -t "uavsim-rescue:=$win" -F '#{pane_id}' 2>/dev/null)
    [ "$(printf '%s\n' "$pane" | grep -c '^%[0-9][0-9]*$')" = 1 ] || { reason="window $win does not have exactly one pane"; pane=-; }
  fi
  if [ -z "$reason" ]; then
    "$PY" -I - "$REC_CSV" "$EXP_SYSID" <<'EOF' || reason="both vehicles not confirmed disarmed by a fresh HEARTBEAT"
import csv, sys, time
rows = [r for r in csv.reader(l for l in open(sys.argv[1]) if not l.startswith("#"))][1:]
last = {}
for r in rows:
    if r[6] == "HEARTBEAT" and r[5] == "1":
        last[r[4]] = r
now = time.time(); ok = True
for sysid in ("1", "2"):
    r = last.get(sysid)
    fresh = r is not None and now - float(r[0]) <= 5.0
    print(f"sysid {sysid}: heartbeat age {now - float(r[0]):.1f}s armed {r[13]} custom_mode {r[14]}" if r else f"sysid {sysid}: no HEARTBEAT")
    ok = ok and fresh and r[13] == "0"
print("previous custom_mode of target sysid", sys.argv[2], "=", last.get(sys.argv[2], [""] * 15)[14])
sys.exit(0 if ok else 1)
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
send_verified; echo "send_verified rc=$?"

