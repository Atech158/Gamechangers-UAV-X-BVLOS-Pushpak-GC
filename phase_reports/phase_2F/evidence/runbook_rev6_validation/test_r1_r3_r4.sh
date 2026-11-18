#!/bin/bash
# Local stub tests (no docker daemon, no simulator): R1 prestart_check, R3 teardown_gate, R4 send_verified.
S=$1; pass=0; fail=0
check() { if eval "$2"; then echo "PASS $1"; pass=$((pass+1)); else echo "FAIL $1"; fail=$((fail+1)); fi; }
export W=$S/t/w C=meity_uav_challenge PY=$(command -v python3)
el() { echo 0; }; oplog() { echo "oplog: $*" >> $RUN/operator_log.txt; }; blocked() { echo "BLOCKED: $*" >> $RUN/BLOCKED; }
# ---- stubs (shell functions shadow the real commands) ----
docker() { case "$1" in
  info) [ "$ST_INFO" = ok ];;
  ps) echo "stub-container-list";;
  inspect) [ "$ST_STATE" = absent ] && return 1; echo "$ST_STATE";;
  exec) shift; [ "$1" = "$C" ] && shift
        case "$*" in
          *"pgrep -fc"*) [ "$ST_EXEC" = fail ] && return 1; echo "$ST_INNER";;
          *"list-windows"*) printf '%s\n' $ST_WINDOWS;;
          *"list-panes"*) printf '%s\n' $ST_PANES;;
          *"capture-pane"*) printf '%s\n' "$ST_PANE_TEXT";;
          *"send-keys"*) echo "SENDKEYS $*" >> $S/t/sent.txt;;
        esac;;
  esac; }
pgrep() { if [ "$1" = -fc ]; then echo "$ST_HOST"; [ "$ST_HOST" != 0 ]; else command pgrep "$@"; fi; }
ss() { [ "$ST_SS" = none ] && return 0; [ "$ST_SS" = fail ] && return 1; [ $# -gt 1 ] && echo "UNCONN 0 0 127.0.0.1:14750 0.0.0.0:*"; return 0; }
. $S/prestart_check.sh; . $S/teardown_gate.sh; . $S/send_verified.sh
r1() { rm -rf $W; mkdir -p $W/bench/2f1c/runs/cur; export RUN=$W/bench/2f1c/runs/cur
  ST_INFO=ok ST_STATE=absent ST_EXEC=ok ST_INNER=0 ST_HOST=0 ST_SS=none; }
echo "== R1 prestart_check"
r1; check "R1-01 clean host passes" 'prestart_check >/dev/null && grep -q PRESTART_OK $RUN/04_prestart_check.txt'
r1; ST_STATE=exited; check "R1-02 exited container passes" 'prestart_check >/dev/null'
r1; ST_STATE=running ST_INNER=0; check "R1-03 running container with 0 sim processes passes" 'prestart_check >/dev/null'
r1; ST_STATE=running ST_INNER=3; check "R1-04 running simulator refuses" '! prestart_check >/dev/null'
r1; ST_STATE=running ST_EXEC=fail; check "R1-05 failed docker exec refuses (state unknown)" '! prestart_check >/dev/null'
r1; ST_STATE=paused; check "R1-06 unknown container state refuses" '! prestart_check >/dev/null'
r1; ST_INFO=down; check "R1-07 docker not answering refuses" '! prestart_check >/dev/null'
r1; ST_HOST=2; check "R1-08 host-wide simulator process refuses" '! prestart_check >/dev/null'
r1; ST_SS=bound; check "R1-09 extra_out port bound refuses" '! prestart_check >/dev/null'
r1; ST_SS=fail; check "R1-10 ss unavailable refuses" '! prestart_check >/dev/null'
r1; mkdir -p $W/bench/2f1c/runs/old; touch $W/bench/2f1c/runs/old/T0; check "R1-11 earlier run with T0 and no marker refuses" '! prestart_check >/dev/null && grep -q "earlier run old" $RUN/04_prestart_check.txt'
for m in 13_cleanup_done.txt 13_authorized_teardown_done.txt RESOLVED_BY_USER.txt; do
  r1; mkdir -p $W/bench/2f1c/runs/old; touch $W/bench/2f1c/runs/old/T0 $W/bench/2f1c/runs/old/$m; check "R1-12 earlier run resolved by $m passes" 'prestart_check >/dev/null'; done
r1; mkdir -p $W/bench/2f1c/runs/old; check "R1-13 earlier run that never reached T0 is ignored" 'prestart_check >/dev/null'
r1; check "R1-14 refusal path never calls the container script (structure)" 'grep -q "if prestart_check && echo \"138510c2" '"$S"'/../rev6/blocks/b07.sh && ! grep -n "^bash \$A/04_start" '"$S"'/blocks/b07.sh'

echo "== R3 teardown_gate"
r3() { rm -rf $S/t/r3; export RUN=$S/t/r3 RUN_ID=2F1c_TEST; mkdir -p $RUN/probes
  printf 'User: "I authorize a simulator-only teardown of run 2F1c_TEST" 2026-11-18T18:00Z chat, operator\n' > $RUN/SHUTDOWN_AUTHORIZATION.txt
  echo 1 > $RUN/70_blocked_evidence_done; echo "x copy-back verified 1" > $RUN/operator_log.txt; }
r3; check "R3-01 all conditions met: permitted" 'teardown_gate >/dev/null'
r3; rm $RUN/SHUTDOWN_AUTHORIZATION.txt; check "R3-02 no authorization refuses" '! teardown_gate >/dev/null'
r3; sed -i s/2F1c_TEST/2F1c_OTHER/ $RUN/SHUTDOWN_AUTHORIZATION.txt; check "R3-03 authorization for another run refuses" '! teardown_gate >/dev/null'
r3; sed -i s/simulator-only/simulator/ $RUN/SHUTDOWN_AUTHORIZATION.txt; check "R3-04 authorization without simulator-only refuses" '! teardown_gate >/dev/null'
r3; rm $RUN/70_blocked_evidence_done; check "R3-05 no evidence snapshot refuses" '! teardown_gate >/dev/null'
r3; : > $RUN/operator_log.txt; check "R3-06 no verified copy-back refuses" '! teardown_gate >/dev/null'
r3; (exec -a "python fake --log-dir $RUN/run x" sleep 30) & FP=$!; sleep 0.3; check "R3-07 mission process alive refuses" '! teardown_gate >/dev/null'; kill $FP; wait $FP 2>/dev/null
r3; sleep 30 & echo $! > $RUN/probes/recorder.pid; check "R3-08 recorder alive refuses" '! teardown_gate >/dev/null'; kill $(cat $RUN/probes/recorder.pid); wait 2>/dev/null
r3; touch $RUN/13_cleanup_done.txt; check "R3-09 already cleaned up refuses" '! teardown_gate >/dev/null'
r3; touch $RUN/13_authorized_teardown_done.txt; check "R3-10 already torn down refuses" '! teardown_gate >/dev/null'

echo "== R4 send_verified (stubbed tmux; CSV synthesised)"
r4() { rm -rf $S/t/r4 $S/t/sent.txt; export RUN=$S/t/r4; mkdir -p $RUN/probes $RUN/consoles
  V=0 EXP_MASTER=tcp:127.0.0.1:5760 EXP_SYSID=1 CMD='mode LAND'
  ST_WINDOWS="ardupilot_iris_gimbal_0 ardupilot_iris_gimbal_1"; ST_PANES="%3"
  ST_PANE_TEXT=$'Connect tcp:127.0.0.1:5760 source_system=255\nDetected vehicle 1:1 on link 0\nonline system 1\nsysid 1\nGUIDED>'
  csv 0 0 4 4 1 1; }
csv() { # armed1 armed2 mode1 mode2 age1 age2
  local now=$(date +%s); { echo "# vehicle_probe record start x"; echo "wall_epoch,wall_utc,mono,port_sysid,src_sysid,src_comp,type,time_boot_ms,relative_alt_m,lat_e7,lon_e7,vx_cms,vy_cms,armed,custom_mode,landed_state,battery_remaining,fix_type,time_unix_usec"
    echo "$((now-$5)),u,0,1,1,1,HEARTBEAT,,,,,,,$1,$3,,,,"; echo "$((now-$6)),u,0,2,2,1,HEARTBEAT,,,,,,,$2,$4,,,,"; } > $RUN/probes/30_record.csv; }
r4; check "R4-01 verified pane, both disarmed: sends to pane id" 'send_verified >/dev/null && grep -q "SENDKEYS tmux send-keys -t %3 mode LAND Enter" $S/t/sent.txt'
r4; csv 0 1 4 4 1 1; check "R4-02 other vehicle armed: NO SEND" '! send_verified >/dev/null && [ ! -e $S/t/sent.txt ]'
r4; csv 1 0 4 4 1 1; check "R4-03 target armed: NO SEND" '! send_verified >/dev/null && [ ! -e $S/t/sent.txt ]'
r4; csv 0 0 4 4 9 1; check "R4-04 stale heartbeat (9 s): NO SEND" '! send_verified >/dev/null && [ ! -e $S/t/sent.txt ]'
r4; ST_WINDOWS="ardupilot_iris_gimbal_0 ardupilot_iris_gimbal_0"; check "R4-05 window twice: NO SEND" '! send_verified >/dev/null && [ ! -e $S/t/sent.txt ]'
r4; ST_WINDOWS="ardupilot_iris_gimbal_1"; check "R4-06 window missing: NO SEND" '! send_verified >/dev/null && [ ! -e $S/t/sent.txt ]'
r4; ST_PANES="%3 %4"; check "R4-07 two panes: NO SEND" '! send_verified >/dev/null && [ ! -e $S/t/sent.txt ]'
r4; ST_PANE_TEXT=$'Connect tcp:127.0.0.1:5770\nsysid 2'; check "R4-08 pane shows the other vehicle: NO SEND" '! send_verified >/dev/null && [ ! -e $S/t/sent.txt ]'
r4; ST_PANE_TEXT=$'Connect tcp:127.0.0.1:5760\nsysid 12'; check "R4-09 sysid 12 is not sysid 1: NO SEND" '! send_verified >/dev/null && [ ! -e $S/t/sent.txt ]'
r4; rm $RUN/probes/30_record.csv; check "R4-10 no recorder CSV: NO SEND" '! send_verified >/dev/null && [ ! -e $S/t/sent.txt ]'
r4; V=1 EXP_MASTER=tcp:127.0.0.1:5770 EXP_SYSID=2; ST_PANE_TEXT=$'Connect tcp:127.0.0.1:5770\nsysid 2'; check "R4-11 vehicle 1 verified: sends" 'send_verified >/dev/null && grep -q "send-keys -t %3" $S/t/sent.txt'
echo "R1/R3/R4 RESULT: $pass passed, $fail failed"
