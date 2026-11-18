#!/bin/bash
# Local test of rev-6 R2 launcher + helpers with a FAKE mission. set -m emulates the interactive tmux shell (job control).
set -m
S=$1; B=$S/blocks/b11.sh
pass=0; fail=0; check() { if eval "$2"; then echo "PASS $1"; pass=$((pass+1)); else echo "FAIL $1"; fail=$((fail+1)); fi; }
setup() { export RUN=$S/t/runs/$1 RUN_ID=$1 PY=$(command -v python3) PRJ=$S/t/prj W=$S/t; rm -rf $RUN; mkdir -p $RUN/run $RUN/probes
  date +%s > $RUN/T0
  el() { echo $(( $(date +%s) - $(cat $RUN/T0) )); }
  oplog() { echo "$(date -u +%FT%TZ) T0+$(el)s $*" | tee -a $RUN/operator_log.txt; }
  blocked() { echo "$(date -u +%FT%TZ) T0+$(el)s BLOCKED: $*" | tee -a $RUN/BLOCKED $RUN/operator_log.txt; }
  . $S/helpers.sh; }
launch() { sed -e 's#^source ~/gpu_worker/bench/2f1c/env.sh; cd \$PRJ#cd $PRJ#' -e 's/taskset -c 0,1 /taskset -c 0 /' $B > $S/t/launch.sh; . $S/t/launch.sh; }

echo "== case A: normal launch, verify, one SIGINT, second refused"
setup A; launch
P=$(cat $RUN/mission.pid); C=$(tr '\0' ' ' < /proc/$P/cmdline)
check "A1 pid file is the python mission process" '[[ "$C" == *python*" scripts/run_swarm_mission.py "* ]]'
check "A2 mission_pid_verified returns that pid" '[ "$(mission_pid_verified)" = "$P" ]'
check "A3 liveness pid equals pid file" "grep -q \"$P\" $RUN/run/mission_liveness.json"
mission_sigint; for i in $(seq 1 20); do [ -s $RUN/mission_exit.txt ] && break; sleep 0.5; done
check "A4 SIGINT reached python (process ended, exit file written)" "[ -s $RUN/mission_exit.txt ] && ! kill -0 $P 2>/dev/null"
echo "   mission_exit: $(cat $RUN/mission_exit.txt)"; grep -m1 KeyboardInterrupt $RUN/mission_console.txt
check "A5 SIGINT_SENT recorded" "[ -s $RUN/SIGINT_SENT ]"
mission_sigint; check "A6 second mission_sigint refused" "[ \$? -ne 0 ] && grep -q 'NOT sent again' $RUN/operator_log.txt"
check "A7 no BLOCKED in normal case" "[ ! -s $RUN/BLOCKED ]"

echo "== case B: pid file points at another process"
setup B; launch; P=$(cat $RUN/mission.pid); sleep 60 & O=$!; echo $O > $RUN/mission.pid
mission_sigint; check "B1 refused, nothing sent, BLOCKED recorded" "[ ! -e $RUN/SIGINT_SENT ] && grep -q 'is not this run' $RUN/BLOCKED && kill -0 $O && kill -0 $P"
kill -TERM $O $P 2>/dev/null; wait 2>/dev/null

echo "== case C: two processes carry this run's --log-dir"
setup C; launch; P=$(cat $RUN/mission.pid); (cd $PRJ && exec python3 scripts/run_swarm_mission.py --log-dir $RUN/run --deadline-epoch 1 > /dev/null 2>&1) & sleep 1
mission_sigint; check "C1 refused when pgrep finds two" "[ ! -e $RUN/SIGINT_SENT ] && grep -q 'not exactly one' $RUN/BLOCKED"
pkill -TERM -f -- "--log-dir $RUN/run"; wait 2>/dev/null

echo "== case D: liveness record pid differs"
setup D; FAKE_LIVENESS_PID=1 launch; P=$(cat $RUN/mission.pid)
mission_sigint; check "D1 refused on liveness pid mismatch" "[ ! -e $RUN/SIGINT_SENT ] && grep -q 'liveness record pid' $RUN/BLOCKED"
kill -TERM $P; wait 2>/dev/null

echo "== case E: pid file already exists -> launcher refuses to start a second mission"
setup E; echo 99999 > $RUN/mission.pid; launch > $S/t/E.out 2>&1
check "E1 launcher printed STOP and started nothing" "grep -q 'STOP: .*mission.pid already exists' $S/t/E.out && ! pgrep -f -- \"--log-dir $RUN/run\" >/dev/null"

echo "== case F: mission already exited -> not verified, nothing signalled"
setup F; launch; P=$(cat $RUN/mission.pid); kill -TERM $P; sleep 1
mission_sigint; check "F1 refused for a dead pid" "[ ! -e $RUN/SIGINT_SENT ] && grep -q 'is not running' $RUN/BLOCKED"
echo "R2 RESULT: $pass passed, $fail failed"
