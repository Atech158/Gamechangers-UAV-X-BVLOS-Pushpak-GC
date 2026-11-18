#!/usr/bin/env bash
# LOCAL LOGIC TEST: runs the §13 blocks exactly as extracted from the runbook, with stub docker on PATH.
set -u
HERE=$(pwd); T=$(mktemp -d "$HERE/s13.XXXX"); mkdir -p "$T/bin" "$T/A"
cat > "$T/bin/docker" <<'EOF'
#!/bin/sh
echo "STUB docker $*" >> "$STUB_LOG"; echo 0
EOF
chmod +x "$T/bin/docker"
cp extracted/cleanup_gate.sh "$T/A/cleanup_gate.sh"
cat > "$T/A/vehicle_probe.py" <<'EOF'
import json, sys
print(json.dumps({"verdict": "TRUE", "vehicles": {"1": {"landed_and_disarmed": "TRUE"}, "2": {"landed_and_disarmed": "TRUE"}}}))
EOF
NORMAL=$(grep -l "^if bash \$A/cleanup_gate.sh normal; then" blocks/*.sh); NEVER=$(grep -l "^if bash \$A/cleanup_gate.sh never-armed; then" blocks/*.sh); echo "normal=$NORMAL never=$NEVER"
mkrun() { local r=$T/$1; mkdir -p "$r/probes" "$r/consoles" "$r/run"; echo '{}' > "$r/manifest.json"; date +%s > "$r/T0"; : > "$r/operator_log.txt"; echo "$r"; }
env_for() { printf 'export RUN=%s A=%s PY=%s PRJ=%s C=fake SC=/fake.yaml STUB_LOG=%s PATH=%s:$PATH\nel(){ echo 0; }\noplog(){ echo "$*" >> $RUN/operator_log.txt; }\n' "$1" "$T/A" "$HOME/uavx-env/bin/python" "$1" "$1/docker_calls.log" "$T/bin"; }
runblock() {   # $1 block file, $2 RUN
  env_for "$2" > "$2/env.sh"
  sed "s#^source ~/gpu_worker/bench/2f1c/env.sh#source $2/env.sh#" "$1" > "$2/block.sh"
  bash "$2/block.sh" > "$2/block_out.txt" 2>&1
}
pass=0; fail=0
verdict() { if [ "$1" = yes ]; then pass=$((pass+1)); echo "PASS  $2"; else fail=$((fail+1)); echo "FAIL  $2"; fi; }
# 1 NORMAL block, gate refuses (no mission_exit.txt) -> no docker call, no cleanup_done
R=$(mkrun n_refuse); runblock "$NORMAL" "$R"
[ ! -s "$R/docker_calls.log" ] && [ ! -e "$R/13_cleanup_done.txt" ] && grep -q "CLEANUP REFUSED" "$R/operator_log.txt" && v=yes || v=no
verdict $v "NORMAL block with missing exit status: gate refuses, docker never called, no cleanup_done"
# 2 NORMAL block, exit=3 -> refused
R=$(mkrun n_exit3); echo "exit=3 at x" > "$R/mission_exit.txt"; runblock "$NORMAL" "$R"
[ ! -s "$R/docker_calls.log" ] && [ ! -e "$R/13_cleanup_done.txt" ] && v=yes || v=no
verdict $v "NORMAL block with exit=3: refused, docker never called"
# 3 NORMAL block, complete evidence -> permitted -> stub docker called (uavsim down)
R=$(mkrun n_ok); echo "exit=0 at x" > "$R/mission_exit.txt"
printf 'x Recovery confirmed: every vehicle landed and disarmed.\nx [INFO] Summary JSON Log:   %s/s.json\n' "$R" > "$R/mission_console.txt"
echo '{"termination_reason":"SHORT_HOP_COMPLETE","fleet_diagnostics":{"safety_timeline":{"recovery_status":"CONFIRMED_LANDED_DISARMED","airborne_after_recovery":[],"recovery_completed_epoch_s":1}}}' > "$R/s.json"
runblock "$NORMAL" "$R"
grep -q "uavsim down" "$R/docker_calls.log" 2>/dev/null && [ -e "$R/13_cleanup_done.txt" ] && v=yes || v=no
verdict $v "NORMAL block with complete evidence: gate permits, cleanup commands run (stub docker)"
# 4 NEVER-ARMED block, BLOCKED record present -> refused
R=$(mkrun v_blocked); echo "x BLOCKED: test" > "$R/BLOCKED"; runblock "$NEVER" "$R"
[ ! -s "$R/docker_calls.log" ] && [ ! -e "$R/13_cleanup_done.txt" ] && v=yes || v=no
verdict $v "NEVER-ARMED block with a BLOCKED record: refused, docker never called"
# 5 NEVER-ARMED block, mission never started -> permitted
R=$(mkrun v_ok); runblock "$NEVER" "$R"
grep -q "uavsim down" "$R/docker_calls.log" 2>/dev/null && v=yes || v=no
verdict $v "NEVER-ARMED block, mission never started, probe TRUE: permitted (stub docker)"
echo "$pass passed, $fail failed"; rm -rf "$T"; [ $fail = 0 ]
