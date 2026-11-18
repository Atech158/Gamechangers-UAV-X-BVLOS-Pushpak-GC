#!/usr/bin/env bash
# LOCAL LOGIC TEST ONLY: runs cleanup_gate.sh against fake run directories with a STUB probe.
# No docker, uavsim, worker or vehicle is touched (the gate itself only reads files and calls the probe).
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
GATE=$HERE/cleanup_gate.sh
PY=$HOME/uavx-env/bin/python
ROOT=$(mktemp -d "$HERE/gate_test.XXXX")
STUB=$ROOT/stubA; mkdir -p "$STUB"
cp "$GATE" "$STUB/cleanup_gate.sh"
cat > "$STUB/vehicle_probe.py" <<'EOF'
import json, os, sys
mode = os.environ.get("STUB_PROBE", "TRUE")
if mode == "TRUE":
    print(json.dumps({"verdict": "TRUE", "vehicles": {"1": {"landed_and_disarmed": "TRUE"}, "2": {"landed_and_disarmed": "TRUE"}}})); sys.exit(0)
if mode == "LIAR":   # exit 0 but a non-TRUE vehicle: must still be refused
    print(json.dumps({"verdict": "TRUE", "vehicles": {"1": {"landed_and_disarmed": "TRUE"}, "2": {"landed_and_disarmed": "UNKNOWN"}}})); sys.exit(0)
if mode == "PORTS":
    print(json.dumps({"verdict": "BLOCKED_PORT_IN_USE"})); sys.exit(2)
print(json.dumps({"verdict": "UNKNOWN", "vehicles": {"1": {"landed_and_disarmed": "TRUE"}, "2": {"landed_and_disarmed": "UNKNOWN"}}})); sys.exit(1)
EOF
pass=0; fail=0
newrun() {   # $1 name -> prints RUN dir with a complete NORMAL-success layout
  local r=$ROOT/$1; mkdir -p "$r/probes" "$r/run" "$r/prj"
  echo '{"vehicles": []}' > "$r/manifest.json"
  echo "12345" > "$r/mission.pid"
  echo "exit=0 at 2026-11-12T00:00:00Z" > "$r/mission_exit.txt"
  cat > "$r/mission_console.txt" <<EOF
10:00:00 [INFO] (x) Fleet preflight passed. Launch waves [[a, b]]
10:00:01 [INFO] (x) [a] Speed limit configured: OK
10:05:00 [INFO] (x) Executing graceful swarm shutdown...
10:09:00 [INFO] (x) Recovery confirmed: every vehicle landed and disarmed.
10:09:02 [INFO] (SwarmMission) Summary JSON Log:             $r/summary.json
EOF
  echo '{"termination_reason": "SHORT_HOP_COMPLETE", "fleet_diagnostics": {"safety_timeline": {"recovery_status": "CONFIRMED_LANDED_DISARMED", "airborne_after_recovery": [], "recovery_completed_epoch_s": 1.0}}}' > "$r/summary.json"
  : > "$r/operator_log.txt"
  echo "$r"
}
expect() {   # $1 expected exit, $2 name, $3 path, $4 RUN, [$5 STUB_PROBE]
  local out rc
  out=$(RUN=$4 A=$STUB PY=$PY PRJ=$4/prj STUB_PROBE=${5:-TRUE} bash "$STUB/cleanup_gate.sh" "$3" 2>&1); rc=$?
  if [ "$rc" = "$1" ]; then pass=$((pass+1)); echo "PASS  $2  (exit $rc) $(echo "$out" | grep -E 'REFUSED|PERMITTED' | tail -1 | cut -c1-110)"
  else fail=$((fail+1)); echo "FAIL  $2  expected $1 got $rc"; echo "$out" | tail -5; fi
}
# ---------------- NORMAL path
R=$(newrun n1); expect 0 "normal: every condition confirmed -> PERMITTED" normal "$R"
R=$(newrun n2); echo "exit=3 at x" > "$R/mission_exit.txt"; expect 1 "normal: exit 3 -> refused" normal "$R"
R=$(newrun n3); rm "$R/mission_exit.txt"; expect 1 "normal: exit status missing -> refused" normal "$R"
R=$(newrun n4); echo "10:09:01 [CRITICAL] (x) RECOVERY NOT CONFIRMED: [b]" >> "$R/mission_console.txt"; expect 1 "normal: RECOVERY NOT CONFIRMED in console -> refused" normal "$R"
R=$(newrun n5); sed -i 's/CONFIRMED_LANDED_DISARMED/BLOCKED/' "$R/summary.json"; expect 1 "normal: summary recovery_status BLOCKED -> refused" normal "$R"
R=$(newrun n6); expect 1 "normal: probe UNKNOWN -> refused" normal "$R" UNKNOWN
R=$(newrun n7); echo "x T0+700 link lost v1" > "$R/BLOCKED"; expect 1 "normal: unresolved BLOCKED record -> refused" normal "$R"
R=$(newrun n8); "$PY" -c "import time; time.sleep(20)" --log-dir "$R/run" & DUMMY=$!; sleep 0.5
expect 1 "normal: mission process still running -> refused" normal "$R"; kill $DUMMY 2>/dev/null; wait $DUMMY 2>/dev/null
R=$(newrun n9); sleep 20 & echo $! > "$R/probes/recorder.pid"; expect 1 "normal: recorder still running -> refused" normal "$R"; kill "$(cat "$R/probes/recorder.pid")"
R=$(newrun n10); expect 1 "normal: probe exit 0 but a vehicle UNKNOWN (contradiction) -> refused" normal "$R" LIAR
R=$(newrun n11); rm "$R/summary.json"; expect 1 "normal: summary JSON missing -> refused" normal "$R"
R=$(newrun n12); sed -i '/Recovery confirmed/d' "$R/mission_console.txt"; expect 1 "normal: no Recovery confirmed line -> refused" normal "$R"
R=$(newrun n13); sed -i 's/"airborne_after_recovery": \[\]/"airborne_after_recovery": ["b"]/' "$R/summary.json"; expect 1 "normal: summary lists an airborne vehicle -> refused" normal "$R"
R=$(newrun n14); expect 1 "normal: ports owned by another process (probe exit 2) -> refused" normal "$R" PORTS
R=$(newrun n15); rm "$R/manifest.json"; expect 1 "normal: manifest missing -> refused" normal "$R"
# ---------------- NEVER-ARMED path
R=$(newrun v1); rm "$R/mission.pid" "$R/mission_console.txt" "$R/mission_exit.txt"; expect 0 "never-armed: mission never started, probe TRUE -> PERMITTED" never-armed "$R"
R=$(newrun v2); expect 1 "never-armed: console shows takeoff entered -> refused" never-armed "$R"
R=$(newrun v3); printf '10:00:00 [ERROR] (x) Fleet preflight FAILED; nothing takes off: [battery]\n' > "$R/mission_console.txt"; expect 0 "never-armed: preflight failed, no takeoff, probe TRUE -> PERMITTED" never-armed "$R"
R=$(newrun v4); printf '10:00:00 [INFO] (x) something else\n' > "$R/mission_console.txt"; expect 1 "never-armed: no recognised pre-takeoff stop line -> refused" never-armed "$R"
R=$(newrun v5); rm "$R/mission.pid" "$R/mission_console.txt"; echo "x manual LAND v0" > "$R/operator_log.txt"; expect 1 "never-armed: operator log has a manual action -> refused" never-armed "$R"
R=$(newrun v6); rm "$R/mission.pid" "$R/mission_console.txt" "$R/manifest.json"; expect 1 "never-armed: no manifest -> refused" never-armed "$R"
R=$(newrun v7); rm "$R/mission.pid" "$R/mission_console.txt"; expect 1 "never-armed: probe UNKNOWN -> refused" never-armed "$R" UNKNOWN
R=$(newrun v8); printf '10:00:00 [ERROR] (x) Fleet preflight FAILED; nothing takes off\n' > "$R/mission_console.txt"; rm "$R/mission_exit.txt"; expect 1 "never-armed: started but no exit file -> refused" never-armed "$R"
R=$(newrun v9); printf '10:00:00 [ERROR] (x) Fleet preflight FAILED; nothing takes off\n10:00:01 [ERROR] (x) [a] takeoff refused, speed limit not verified\n' > "$R/mission_console.txt"; expect 1 "never-armed: takeoff refused line (takeoff entered) -> refused" never-armed "$R"
# ---------------- misuse
R=$(newrun m1); expect 1 "unknown path argument -> refused" cleanup "$R"
out=$(env -u RUN A=$STUB PY=$PY PRJ=/x bash "$STUB/cleanup_gate.sh" normal 2>&1); rc=$?
[ $rc = 1 ] && { pass=$((pass+1)); echo "PASS  RUN unset -> refused (exit 1)"; } || { fail=$((fail+1)); echo "FAIL  RUN unset: $rc"; }
echo; echo "$pass passed, $fail failed"
rm -rf "$ROOT"
[ $fail = 0 ]
